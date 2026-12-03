"""SSH link from the desktop console to Thor and, through Thor, to the robot's PC2 (paramiko).

All Thor-side work goes through thor_teleopctl.py, which this module uploads
to ~/.sonic_teleop/ on every connect so both sides always match.

PC2 (192.168.123.164) is only reachable on the robot network, so the console
opens its SSH session to PC2 through a direct-tcpip channel of the Thor
connection (like `ssh -J thor unitree@192.168.123.164`).
"""

import json
import os
import posixpath
import shlex
import struct
import threading
import time

import paramiko

CTL_LOCAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "thor_teleopctl.py")

# The brackets keep pgrep/pkill from matching the shell that runs them.
DEX1_PATTERN = "[d]ex1_1_gripper_server"
MARK = "__SONIC_CONSOLE__"  # separates our output from anything a login script prints


class RemoteError(Exception):
    pass


def _exec(client, command, timeout=30.0, stdin_data=None):
    """Run a shell command over an SSH client; returns (exit_code, stdout, stderr).

    stdin is always closed after any data is sent, so login-script prompts
    (such as PC2's ROS version question) read EOF instead of hanging.
    """
    transport = client.get_transport() if client else None
    if not (transport and transport.is_active()):
        raise RemoteError("not connected")
    chan = transport.open_session(timeout=5)
    try:
        chan.settimeout(timeout)
        chan.exec_command(command)
        if stdin_data is not None:
            chan.sendall(stdin_data)
        chan.shutdown_write()
        out, err = bytearray(), bytearray()
        deadline = time.time() + timeout
        while True:
            if chan.recv_ready():
                out += chan.recv(65536)
            elif chan.recv_stderr_ready():
                err += chan.recv_stderr(65536)
            elif chan.exit_status_ready():
                break
            elif time.time() > deadline:
                raise RemoteError("timed out: %s" % command)
            else:
                time.sleep(0.005)
        while chan.recv_ready():
            out += chan.recv(65536)
        while chan.recv_stderr_ready():
            err += chan.recv_stderr(65536)
        return chan.recv_exit_status(), out.decode(errors="replace"), err.decode(errors="replace")
    finally:
        chan.close()


def _after_mark(text):
    return text.split(MARK, 1)[1] if MARK in text else text


def _remote_dir(path):
    """Quote a remote directory, keeping a leading ~/ expandable."""
    if path == "~":
        return '"$HOME"'
    if path.startswith("~/"):
        return '"$HOME"/' + shlex.quote(path[2:])
    return shlex.quote(path)


class Remote:
    def __init__(self):
        self.client = None
        self.home = ""
        self.ctl_path = ""
        self.target = ""
        self._pc2 = None
        self._pc2_key = None
        self._pc2_lock = threading.Lock()

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------
    @property
    def connected(self):
        transport = self.client.get_transport() if self.client else None
        return bool(transport and transport.is_active())

    def connect(self, host, port, user, key_file="", password="", timeout=6.0):
        self.close()
        client = paramiko.SSHClient()
        client.load_system_host_keys()
        # Lab network: trust a host on first use, like `ssh -o StrictHostKeyChecking=accept-new`.
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        kwargs = dict(
            hostname=host,
            port=int(port),
            username=user,
            timeout=timeout,
            banner_timeout=timeout,
            auth_timeout=timeout,
        )
        if key_file:
            kwargs["key_filename"] = os.path.expanduser(key_file)
        if password:
            kwargs["password"] = password
        client.connect(**kwargs)
        client.get_transport().set_keepalive(2)
        self.client = client
        self.target = "%s@%s" % (user, host)
        _, out, _ = self.run('printf %s "$HOME"', timeout=5)
        self.home = out.strip()
        self.ctl_path = posixpath.join(self.home, ".sonic_teleop", "thor_teleopctl.py")
        self.upload_ctl()

    def close(self):
        self.pc2_close()
        if self.client:
            try:
                self.client.close()
            except Exception:
                pass
        self.client = None

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def run(self, command, timeout=30.0, stdin_data=None):
        """Run a shell command on Thor; returns (exit_code, stdout, stderr)."""
        return _exec(self.client, command, timeout, stdin_data)

    def ctl(self, *args, timeout=30.0, sudo_password=None):
        """Run thor_teleopctl.py and return its JSON result (raises on failure)."""
        cmd = "python3 %s %s" % (shlex.quote(self.ctl_path), " ".join(shlex.quote(str(a)) for a in args))
        stdin = None
        if sudo_password is not None:
            cmd = "sudo -S -p '' " + cmd
            stdin = (sudo_password + "\n").encode()
        code, out, err = self.run(cmd, timeout, stdin)
        lines = out.strip().splitlines()
        try:
            result = json.loads(lines[-1]) if lines else None
        except ValueError:
            result = None
        if not isinstance(result, dict):
            raise RemoteError((err or out).strip()[-600:] or "thor_teleopctl exited with %d" % code)
        if not result.get("ok", True) and result.get("error") and result["error"] != "sudo_password_required":
            raise RemoteError(result["error"])
        return result

    def fast_estop(self):
        """Fastest path: type 'O' into the controller's tmux window."""
        code, _, err = self.run("tmux send-keys -t '=sonic:=controller' O", timeout=3)
        if code != 0:
            raise RemoteError(err.strip() or "tmux send-keys failed")

    # ------------------------------------------------------------------
    # Files
    # ------------------------------------------------------------------
    def _sftp_mkdir(self, sftp, path):
        try:
            sftp.stat(path)
        except IOError:
            sftp.mkdir(path)

    def upload_ctl(self):
        sftp = self.client.open_sftp()
        try:
            self._sftp_mkdir(sftp, posixpath.dirname(self.ctl_path))
            sftp.put(CTL_LOCAL, self.ctl_path)
            sftp.chmod(self.ctl_path, 0o755)
        finally:
            sftp.close()

    def write_config(self, cfg):
        path = posixpath.join(posixpath.dirname(self.ctl_path), "console_config.json")
        sftp = self.client.open_sftp()
        try:
            with sftp.open(path + ".tmp", "w") as f:
                f.write(json.dumps(cfg, indent=2, ensure_ascii=False))
            sftp.posix_rename(path + ".tmp", path)
        finally:
            sftp.close()

    # ------------------------------------------------------------------
    # PC2 (through Thor) and the Dex1 gripper service
    # ------------------------------------------------------------------
    def pc2_close(self):
        with self._pc2_lock:
            if self._pc2:
                try:
                    self._pc2.close()
                except Exception:
                    pass
            self._pc2 = None

    def _pc2_client(self, cfg, timeout=6.0):
        key = tuple(str(cfg.get(k, "")) for k in ("host", "port", "user", "password", "key_file"))
        with self._pc2_lock:
            transport = self._pc2.get_transport() if self._pc2 else None
            if transport and transport.is_active() and self._pc2_key == key:
                return self._pc2
            if self._pc2:  # settings changed or link dropped: start over
                try:
                    self._pc2.close()
                except Exception:
                    pass
                self._pc2 = None
            if not self.connected:
                raise RemoteError("not connected to Thor")
            host, port = cfg["host"], int(cfg.get("port") or 22)
            try:
                sock = self.client.get_transport().open_channel(
                    "direct-tcpip", (host, port), ("127.0.0.1", 0), timeout=timeout
                )
            except Exception as e:
                raise RemoteError(
                    "Thor cannot reach PC2 at %s:%d (%s). Check the robot cable and that the robot is on."
                    % (host, port, e)
                )
            client = paramiko.SSHClient()
            client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            kwargs = dict(
                hostname=host,
                port=port,
                username=cfg["user"],
                sock=sock,
                timeout=timeout,
                banner_timeout=timeout,
                auth_timeout=timeout,
                look_for_keys=False,
                allow_agent=False,
            )
            if cfg.get("key_file"):
                kwargs["key_filename"] = os.path.expanduser(cfg["key_file"])
            if cfg.get("password"):
                kwargs["password"] = cfg["password"]
            try:
                client.connect(**kwargs)
            except paramiko.AuthenticationException:
                raise RemoteError("PC2 rejected the login for %s@%s (check user and password)" % (cfg["user"], host))
            client.get_transport().set_keepalive(5)
            self._pc2, self._pc2_key = client, key
            return client

    def pc2_run(self, cfg, command, timeout=15.0):
        client = self._pc2_client(cfg)
        try:
            return _exec(client, command, timeout)
        except RemoteError:
            self.pc2_close()
            raise

    def _sudo(self, cfg, command):
        if not cfg.get("use_sudo", True):
            return command
        if not cfg.get("password"):
            raise RemoteError("the PC2 password is needed for sudo")
        # printf is a shell builtin, so the password never appears in the process list.
        return "printf '%%s\\n' %s | sudo -S -p '' %s" % (shlex.quote(cfg["password"]), command)

    def dex1_status(self, cfg):
        """Is dex1_1_gripper_server running on PC2? Returns {"running", "processes"}."""
        _, out, _ = self.pc2_run(cfg, "echo %s; pgrep -af %s || true" % (MARK, shlex.quote(DEX1_PATTERN)))
        procs = []
        for line in _after_mark(out).strip().splitlines():
            pid, _, cmdline = line.strip().partition(" ")
            if pid.isdigit():
                procs.append({"pid": int(pid), "cmd": cmdline})
        return {"running": bool(procs), "processes": procs}

    def dex1_start(self, cfg):
        """Start the gripper server in the background on PC2 (no log); it keeps running after SSH closes."""
        status = self.dex1_status(cfg)
        if status["running"]:
            return dict(status, started=False, note="already running")
        inner = "nohup setsid %s > /dev/null 2>&1 < /dev/null & echo %s $!" % (cfg["command"], MARK)
        command = "cd %s && %s" % (_remote_dir(cfg["service_dir"]), self._sudo(cfg, "sh -c " + shlex.quote(inner)))
        code, out, err = self.pc2_run(cfg, command, timeout=20)
        if code != 0 or MARK not in out:
            raise RemoteError("could not start the gripper server: %s" % ((err or out).strip()[-400:] or code))
        time.sleep(2.0)  # let it fail fast if it is going to (wrong interface, no serial device, ...)
        status = self.dex1_status(cfg)
        if not status["running"]:
            raise RemoteError(
                "the gripper server exited right after starting. Run it by hand on PC2 to see why:\n"
                "cd %s && sudo %s" % (cfg["service_dir"], cfg["command"])
            )
        return dict(status, started=True)

    def dex1_stop(self, cfg):
        # TERM, not INT: a process started with & by a non-interactive shell ignores SIGINT.
        for signal_name, wait in (("TERM", 5.0), ("KILL", 2.0)):
            code, out, err = self.pc2_run(
                cfg, self._sudo(cfg, "pkill -%s -f %s" % (signal_name, shlex.quote(DEX1_PATTERN)))
            )
            if code > 1:  # pkill: 0 = signalled, 1 = nothing matched
                raise RemoteError("could not stop the gripper server: %s" % ((err or out).strip()[-300:] or code))
            deadline = time.time() + wait
            while time.time() < deadline:
                if not self.dex1_status(cfg)["running"]:
                    return {"stopped": True, "signal": signal_name}
                time.sleep(0.3)
        return {"stopped": False, "note": "the gripper server is still running after SIGKILL"}

    # ------------------------------------------------------------------
    # Camera preview stream
    # ------------------------------------------------------------------
    def open_preview(self, fps=8, key="ego_view"):
        chan = self.client.get_transport().open_session(timeout=5)
        chan.settimeout(5.0)
        chan.exec_command("python3 %s preview --fps %s --key %s" % (shlex.quote(self.ctl_path), fps, shlex.quote(key)))
        return chan


def read_preview_frame(chan):
    """Read one [swap:u8][len:u32][jpeg] frame from a preview channel."""

    def read_exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = chan.recv(n - len(buf))
            if not chunk:
                raise EOFError("preview stream closed")
            buf += chunk
        return bytes(buf)

    swap, size = struct.unpack(">BI", read_exact(5))
    return (read_exact(size) if size else b""), swap
