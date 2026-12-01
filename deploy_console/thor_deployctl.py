#!/usr/bin/env python3
"""Thor-side process manager for the Psi-0 deploy console.

Runs the Psi-0 deployment stack in windows of the tmux session ``sonic`` -- the
same session, state directory and window names (camera, controller,
dex1_monitor) as the teleop console, so both consoles see the same processes
and the e-stop works the same from either one:

    camera         ZED composed camera server (port 5555), as used for recording
    policy_server  Psi-0 RTC policy server (Psi0 repo, port 8014)
    controller     SONIC whole-body controller (deploy.sh in Docker, zmq_manager input)
    policy_client  psi_rtc_sonic_client.py: camera + robot state -> server -> tokens -> controller
    dex1_monitor   checks that Dex1 gripper state arrives

The console (deploy_console.py) calls this script over SSH; it also works by
hand on Thor:

    python3 ~/.sonic_teleop/thor_deployctl.py status
    tmux attach -t sonic

Uses only the Python standard library.  Every command prints one JSON object.
Settings come from ~/.sonic_teleop/deploy_config.json (written by the console)
merged over DEFAULTS.
"""

import argparse
import base64
import json
import os
import re
import shlex
import struct
import subprocess
import sys
import time

SESSION = "sonic"
STATE_DIR = os.path.expanduser("~/.sonic_teleop")  # shared with the teleop console
RUN_DIR = os.path.join(STATE_DIR, "run")
LOG_DIR = os.path.join(STATE_DIR, "logs")
CONFIG_PATH = os.path.join(STATE_DIR, "deploy_config.json")
CONTROLLER_CONTAINER = "sonic-controller"
TOKEN_PORT = 5556  # policy client -> controller (zmq_manager); also the PICO streamer's port
STATE_PORT = 5557  # controller -> policy client (robot state)

COMPONENTS = ["camera", "policy_server", "dex1_monitor", "controller", "policy_client"]
# Controller first: 'O' damps the robot at once; then nothing is left to drive it.
STOP_ORDER = ["controller", "policy_client", "policy_server", "camera", "dex1_monitor"]
# Teleop-console windows that must not run during deployment.
TELEOP_ONLY = ["streamer", "recorder", "pico_service", "keys"]
DEX1_STATE_FILE = os.path.join(RUN_DIR, "dex1_state.json")


def _default_repo():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isdir(os.path.join(here, "gear_sonic")):
        return here
    return os.path.expanduser("~/Lly/GR00T-WholeBodyControl")


DEFAULTS = {
    # SONIC repo used for recording: controller, camera server, Dex1 support.
    "repo": _default_repo(),
    "tensorrt_root": "~/TensorRT",
    "robot_iface": "enP2p1s0",
    "robot_local_cidr": "192.168.123.200/24",
    "robot_ip": "192.168.123.161",
    # Must match the controller the training data was recorded with: the policy
    # predicts this SONIC model's motion tokens.
    "controller": {
        "model": "policy/sonic_v1_1/model",
        "obs_config": "policy/sonic_v1_1/observation_config.yaml",
        "planner": "",
        "motion_data": "",
        "hand_type": "dex1",
        "kp_scale": "4,10=1.5",
        "kd_scale": "4,10=1.5",
    },
    "camera": {"type": "zed", "device_id": "", "fps": 30, "port": 5555, "host": "127.0.0.1"},
    "psi": {
        "repo": "~/Psi0",
        "python": "~/Lly/Psi0/.venv-psi/bin/python",
        "server_script": "src/psi/deploy/serve_psi0_sonic.py",
        "run_dir": "",
        "ckpt_step": 40000,
        "host": "127.0.0.1",
        "port": 8014,
        "action_exec_horizon": 30,
        "gpu": "0",
        # TensorRT engine for the action head (python -m psi.deploy.trt_action_head); empty = PyTorch
        "trt_engine": "",
    },
    "client": {
        "dir": "~/Psi0/third_party/GR00T-WholeBodyControl",
        "python": "~/Lly/GR00T-WholeBodyControl/.venv_teleop/bin/python",
        "instruction": "",
        "state_history": 1,
    },
}


class CtlError(Exception):
    pass


# --------------------------------------------------------------------------
# Config
# --------------------------------------------------------------------------
def _merge(base, override):
    out = dict(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config():
    cfg = DEFAULTS
    if os.path.exists(CONFIG_PATH):
        with open(CONFIG_PATH) as f:
            cfg = _merge(DEFAULTS, json.load(f))
    cfg["repo"] = os.path.expanduser(cfg["repo"])
    return cfg


def xpath(path, base=None):
    """Expand ~ and make a path absolute (relative to base when given)."""
    path = os.path.expanduser(str(path))
    if base and not os.path.isabs(path):
        path = os.path.join(os.path.expanduser(base), path)
    return path


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------
def run(cmd, check=False, timeout=10):
    return subprocess.run(cmd, capture_output=True, text=True, check=check, timeout=timeout)


def tmux(*args, check=True):
    r = run(["tmux", *args])
    if check and r.returncode != 0:
        raise CtlError("tmux %s failed: %s" % (args[0], r.stderr.strip()))
    return r


def target(name):
    return "=%s:=%s" % (SESSION, name)


def read_text(path, default=""):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def tail_bytes(path, n):
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - n))
            return f.read()
    except OSError:
        return b""


# OSC sequences (e.g. rich's hyperlinks "\x1b]8;...\x1b\\") must stop at their own terminator;
# a greedy [^\x07]* would swallow everything up to the last terminator in the log.
ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)|\x1b[()][A-Z0-9]|\x1b[=>]")


def clean_lines(raw):
    text = ANSI_RE.sub("", raw.decode("utf-8", errors="replace"))
    lines = []
    for line in text.split("\n"):
        # Keep what a terminal would show after carriage-return overwrites.
        parts = line.rstrip("\r").split("\r")
        lines.append(parts[-1])
    return lines


def log_path(name):
    return os.path.join(LOG_DIR, name + ".log")


def exit_file(name):
    return os.path.join(RUN_DIR, name + ".exit")


def venv_python(cfg, venv):
    path = os.path.join(cfg["repo"], venv, "bin", "python")
    if not os.path.exists(path):
        raise CtlError("%s is missing; install that environment first" % path)
    return path


# --------------------------------------------------------------------------
# tmux session / windows
# --------------------------------------------------------------------------
def session_exists():
    return tmux("has-session", "-t", "=" + SESSION, check=False).returncode == 0


def ensure_session(cfg):
    os.makedirs(RUN_DIR, exist_ok=True)
    os.makedirs(LOG_DIR, exist_ok=True)
    if not session_exists():
        tmux("new-session", "-d", "-s", SESSION, "-n", "shell", "-x", "220", "-y", "50", "-c", cfg["repo"])
        tmux("set-option", "-t", "=%s:" % SESSION, "history-limit", "20000")


def list_windows():
    if not session_exists():
        return {}
    r = tmux("list-panes", "-s", "-t", "=" + SESSION, "-F", "#{window_name}\t#{pane_pid}\t#{pane_dead}", check=False)
    out = {}
    for line in r.stdout.splitlines():
        parts = line.split("\t")
        if len(parts) == 3:
            out[parts[0]] = {"pane_pid": int(parts[1] or 0), "dead": parts[2] == "1"}
    return out


def is_running(name, windows=None):
    windows = list_windows() if windows is None else windows
    win = windows.get(name)
    return bool(win) and not win["dead"] and not os.path.exists(exit_file(name))


def child_pids(pid):
    r = run(["pgrep", "-P", str(pid)])
    pids = [int(p) for p in r.stdout.split()]
    for p in list(pids):
        pids += child_pids(p)
    return pids


def launch(cfg, name, cwd, argv, env=None, unset=()):
    """Run argv in a new tmux window; output is logged and the exit code recorded."""
    ensure_session(cfg)
    windows = list_windows()
    if is_running(name, windows):
        raise CtlError("%s is already running" % name)
    if name in windows:
        tmux("kill-window", "-t", target(name), check=False)

    go_file = os.path.join(RUN_DIR, name + ".go")
    script_path = os.path.join(RUN_DIR, name + ".sh")
    cmd = " ".join(shlex.quote(a) for a in argv)
    q = shlex.quote
    lines = [
        "#!/usr/bin/env bash",
        "trap 'true' INT  # Ctrl+C stops the component, not this wrapper",
        "while [ ! -e %s ]; do sleep 0.05; done; rm -f %s" % (q(go_file), q(go_file)),
        'finish() { echo "$1" > %s; echo; echo "[deployctl] $(date \'+%%F %%T\') %s exited with code $1"; exec sleep infinity; }'
        % (q(exit_file(name)), name),
        "cd %s || finish 1" % q(cwd),
    ]
    lines += ["unset %s" % var for var in unset]
    lines += ["export %s=%s" % (k, q(str(v))) for k, v in (env or {}).items()]
    lines += [
        "echo \"[deployctl] $(date '+%%F %%T') start %s\"" % name,
        "echo %s" % q("[deployctl] $ " + cmd),
        cmd,
        "finish $?",
    ]
    with open(script_path, "w") as f:
        f.write("\n".join(lines) + "\n")

    for stale in (exit_file(name), go_file):
        if os.path.exists(stale):
            os.remove(stale)
    real_log = os.path.join(LOG_DIR, "%s-%s.log" % (name, time.strftime("%Y%m%d-%H%M%S")))
    link = log_path(name)
    tmp_link = link + ".tmp"
    if os.path.lexists(tmp_link):
        os.remove(tmp_link)
    os.symlink(os.path.basename(real_log), tmp_link)
    os.replace(tmp_link, link)

    tmux("new-window", "-d", "-t", "=" + SESSION + ":", "-n", name, "-c", cwd, "bash " + q(script_path))
    tmux("pipe-pane", "-t", target(name), "-o", "cat >> " + q(real_log), check=False)
    open(go_file, "w").close()
    return {"log": real_log}


def wait_exit(name, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if not is_running(name):
            return True
        time.sleep(0.2)
    return not is_running(name)


def stop_component(name, force=True):
    windows = list_windows()
    if name not in windows:
        return {"stopped": True, "note": "not running"}
    if is_running(name, windows):
        if name == "controller":
            # 'O' is the controller's emergency stop: damping command, then exit.
            tmux("send-keys", "-t", target(name), "O", check=False)
            if not wait_exit(name, 15):
                return {"stopped": False, "note": "controller did not exit after O; check its window"}
        else:
            # A second Ctrl+C ends Python processes whose worker threads keep them alive.
            tmux("send-keys", "-t", target(name), "C-c", check=False)
            if not wait_exit(name, 4):
                tmux("send-keys", "-t", target(name), "C-c", check=False)
            if not wait_exit(name, 6):
                if not force:
                    return {"stopped": False, "note": "%s did not exit after Ctrl+C" % name}
                pids = child_pids(windows[name]["pane_pid"])
                tmux("kill-window", "-t", target(name), check=False)
                time.sleep(1.0)
                for pid in pids:
                    try:
                        os.kill(pid, 9)
                    except OSError:
                        pass
                return {"stopped": True, "note": "%s killed after Ctrl+C timeout" % name}
    tmux("kill-window", "-t", target(name), check=False)
    return {"stopped": True}


# --------------------------------------------------------------------------
# Network helpers
# --------------------------------------------------------------------------
def listening_ports():
    r = run(["ss", "-Hltn"])
    ports = set()
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) >= 4:
            port = fields[3].rsplit(":", 1)[-1]
            if port.isdigit():
                ports.add(int(port))
    return ports


def ipv4_addresses():
    r = run(["ip", "-4", "-o", "addr", "show"])
    out = []
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) >= 4:
            iface, cidr = fields[1], fields[3]
            if iface == "lo" or iface.startswith(("docker", "br-", "veth")):
                continue
            out.append({"iface": iface, "cidr": cidr})
    return out


def net_status(cfg, addrs):
    iface = cfg["robot_iface"]
    base = "/sys/class/net/" + iface
    exists = os.path.isdir(base)
    carrier = read_text(base + "/carrier", "0") == "1" if exists else False
    info = {
        "iface": iface,
        "exists": exists,
        "up": read_text(base + "/operstate") == "up" if exists else False,
        "carrier": carrier,
        "ipv4": [a["cidr"] for a in addrs if a["iface"] == iface],
        "robot_ip": cfg["robot_ip"],
        "robot_ping": None,
    }
    if carrier and cfg.get("robot_ip"):
        info["robot_ping"] = run(["ping", "-c", "1", "-W", "0.5", "-q", cfg["robot_ip"]]).returncode == 0
    return info


def usb_cameras():
    found = []
    for dev in os.listdir("/sys/bus/usb/devices"):
        base = os.path.join("/sys/bus/usb/devices", dev)
        vendor = read_text(os.path.join(base, "idVendor"))
        product = read_text(os.path.join(base, "product"))
        if vendor == "2b03" and "HID" not in product:
            found.append("ZED: " + product)
        elif vendor == "03e7":
            found.append("OAK: " + (product or "Movidius"))
    return sorted(set(found))


# --------------------------------------------------------------------------
# Pre-start checks
# --------------------------------------------------------------------------
def controller_conflict():
    r = run(["docker", "ps", "-q", "-f", "name=^%s$" % CONTROLLER_CONTAINER])
    if r.stdout.strip():
        return "container %s is already running" % CONTROLLER_CONTAINER
    r = run(["pgrep", "-f", "target/release/g1_deploy_onnx_ref"])
    if r.stdout.strip():
        return "another g1_deploy_onnx_ref process is running (pid %s)" % r.stdout.split()[0]
    return None


def server_paths(cfg):
    p = cfg["psi"]
    repo = xpath(p["repo"])
    return {
        "repo": repo,
        "python": xpath(p["python"]),
        "script": xpath(p["server_script"], repo),
        "run_dir": xpath(p["run_dir"]) if p.get("run_dir") else "",
        "ckpt": int(p["ckpt_step"]),
    }


def code_config_fields(repo):
    """Field names of Psi0ModelConfig in the checked-out Psi0 code (None if not found)."""
    try:
        with open(os.path.join(repo, "src", "psi", "config", "model_psi0.py")) as f:
            src = f.read()
    except OSError:
        return None
    m = re.search(r"class Psi0ModelConfig\b.*?(?=\nclass |\Z)", src, re.S)
    return set(re.findall(r"^\s{4}(\w+)\s*:", m.group(0), re.M)) if m else None


def checkpoint_problems(cfg):
    """What is missing for the policy server to start (empty list = fine)."""
    s = server_paths(cfg)
    problems = []
    if not os.path.exists(s["python"]):
        problems.append("Python not found: %s" % s["python"])
    if not os.path.exists(s["script"]):
        problems.append(
            "Server script not found: %s (check the Psi0 branch and Settings > server script)" % s["script"]
        )
    if not s["run_dir"]:
        problems.append("Checkpoint run directory is not set (Settings > Psi-0 policy server)")
        return problems
    if not os.path.isdir(s["run_dir"]):
        problems.append("Run directory not found: %s" % s["run_dir"])
        return problems
    for f in ("argv.txt", "run_config.json"):
        if not os.path.exists(os.path.join(s["run_dir"], f)):
            problems.append("%s is missing in the run directory (copy it from the training run)" % f)
    # The checkpoint must be served by the code version that trained it: model options the
    # checked-out code does not know mean a different architecture (e.g. final_layer_norm).
    try:
        with open(os.path.join(s["run_dir"], "run_config.json")) as f:
            trained = set(json.load(f).get("model", {}))
    except (OSError, ValueError):
        trained = set()
    known = code_config_fields(s["repo"])
    if trained and known is not None and trained - known:
        branch = run(["git", "-C", s["repo"], "branch", "--show-current"]).stdout.strip() or "?"
        problems.append(
            "The checkpoint was trained with different Psi0 code than %s (branch %s): the code lacks the model "
            "options %s. Check out the branch it was trained with." % (s["repo"], branch, ", ".join(sorted(trained - known)))
        )
    weights = os.path.join(s["run_dir"], "checkpoints", "ckpt_%d" % s["ckpt"], "model.safetensors")
    if not os.path.exists(weights):
        problems.append("Weights not found: %s" % weights)
    trt_engine = (cfg["psi"].get("trt_engine") or "").strip()
    if trt_engine:
        plan = xpath(trt_engine)
        meta = os.path.splitext(plan)[0] + ".json"
        if not os.path.exists(plan):
            problems.append("TensorRT engine not found: %s" % plan)
        elif not os.path.exists(meta):
            problems.append("TensorRT engine has no %s next to it" % os.path.basename(meta))
        else:
            try:
                with open(meta) as f:
                    m = json.load(f)
            except (OSError, ValueError):
                m = {}
            if m.get("ckpt_step") != s["ckpt"] or os.path.realpath(m.get("checkpoint", "")) != os.path.realpath(s["run_dir"]):
                problems.append(
                    "TensorRT engine was built from %s step %s, not this checkpoint; rebuild it or clear the setting"
                    % (m.get("checkpoint"), m.get("ckpt_step")))
    return problems


def client_problems(cfg, windows, ports):
    c, p = cfg["client"], cfg["psi"]
    problems = []
    client_dir = xpath(c["dir"])
    script = os.path.join(client_dir, "psi_rtc_sonic_client.py")
    py = xpath(c["python"])
    if not (c.get("instruction") or "").strip():
        problems.append("The task instruction is empty; use the text the model was trained with")
    if not os.path.exists(script):
        problems.append("Client not found: %s" % script)
    else:
        with open(script) as f:
            src = f.read()
        opts = ("--command-mode", "--camera-type", "--state-format", "--wait-for-start")
        if any(opt not in src for opt in opts):
            problems.append("%s lacks the deploy-console patch (%s)" % (script, " / ".join(opts)))
    if not os.path.exists(py):
        problems.append("Python not found: %s" % py)
    elif run([py, "-c", "import websocket"], timeout=20).returncode != 0:
        # uv-made venvs have no pip, so suggest uv.
        problems.append("websocket-client is missing; on Thor run: uv pip install --python %s websocket-client" % py)
    if is_running("streamer", windows):  # the PICO streamer publishes controller commands on the same port
        problems.append("The PICO stream (teleop console) is running; stop it first (it also drives port %d)" % TOKEN_PORT)
    elif TOKEN_PORT in ports:
        problems.append("Port %d is already in use by another process" % TOKEN_PORT)
    if not is_running("controller", windows):
        problems.append("The controller is not running")
    if int(p["port"]) not in ports:
        problems.append("The policy server is not listening on port %s yet" % p["port"])
    return problems


# --------------------------------------------------------------------------
# Component commands
# --------------------------------------------------------------------------
def start_component(cfg, name):
    repo = cfg["repo"]
    if name == "controller":
        conflict = controller_conflict()
        if conflict:
            raise CtlError("Only one controller may drive the robot: " + conflict)
        c = cfg["controller"]
        argv = [
            "bash",
            "docker/run-thor-dev.sh",
            "--",
            "./deploy.sh",
            "--cp",
            c["model"],
            "--obs-config",
            c["obs_config"],
            "--input-type",
            "zmq_manager",  # the policy client speaks the zmq_manager handshake (--command-mode stream)
            "--output-type",
            "zmq",
            "--hand-type",
            c["hand_type"],
        ]
        if c.get("planner"):
            argv += ["--planner", c["planner"]]
        if c.get("motion_data"):
            argv += ["--motion-data", c["motion_data"]]
        if c.get("kp_scale"):
            argv += ["--motor-kp-scale", c["kp_scale"]]
        if c.get("kd_scale"):
            argv += ["--motor-kd-scale", c["kd_scale"]]
        argv.append(cfg["robot_iface"])  # deploy.sh: last positional is the interface
        env = {"TensorRT_ROOT": os.path.expanduser(cfg["tensorrt_root"]), "THOR_CONTAINER_NAME": CONTROLLER_CONTAINER}
        info = launch(cfg, name, os.path.join(repo, "gear_sonic_deploy"), argv, env)
        if c["hand_type"] == "dex1" and not is_running("dex1_monitor"):
            try:
                start_component(cfg, "dex1_monitor")
            except CtlError as e:  # the controller itself started; report the monitor problem only
                info["warning"] = "Dex1 monitor not started: %s" % e
        return info

    if name == "dex1_monitor":
        # Listens to rt/dex1/*/state, published by dex1_1_service on the robot's PC2.
        py = venv_python(cfg, ".venv_teleop")
        iface = "lo" if cfg["robot_iface"] == "sim" else cfg["robot_iface"]
        return launch(cfg, name, repo, [py, "-u", os.path.abspath(__file__), "_dex1mon", iface])

    if name == "camera":
        c = cfg["camera"]
        py = venv_python(cfg, ".venv_camera")
        argv = [
            py,
            "-u",
            "-m",
            "gear_sonic.camera.composed_camera",
            "--ego-view-camera",
            c["type"],
            "--fps",
            str(c["fps"]),
            "--port",
            str(c["port"]),
        ]
        if c.get("device_id"):
            argv += ["--ego-view-device-id", str(c["device_id"])]
        return launch(cfg, name, repo, argv)

    if name == "policy_server":
        problems = checkpoint_problems(cfg)
        p = cfg["psi"]
        if int(p["port"]) in listening_ports():
            problems.append("Port %s is already in use" % p["port"])
        if problems:
            raise CtlError("\n".join(problems))
        s = server_paths(cfg)
        argv = [
            s["python"],
            "-u",
            s["script"],
            "--host",
            str(p["host"]),
            "--port",
            str(p["port"]),
            "--action_exec_horizon",
            str(p["action_exec_horizon"]),
            "--policy",
            "psi",
            "--rtc",
            "--run-dir",
            s["run_dir"],
            "--ckpt-step",
            str(s["ckpt"]),
        ]
        if (p.get("trt_engine") or "").strip():
            argv += ["--trt-action-head", xpath(p["trt_engine"].strip())]
        # PYTHONPATH makes `import psi` use this repo's code, not the copy installed in the venv.
        env = {"PYTHONPATH": os.path.join(s["repo"], "src"), "CUDA_VISIBLE_DEVICES": str(p["gpu"])}
        return launch(cfg, name, s["repo"], argv, env)

    if name == "policy_client":
        problems = client_problems(cfg, list_windows(), listening_ports())
        if problems:
            raise CtlError("\n".join(problems))
        c, p, cam = cfg["client"], cfg["psi"], cfg["camera"]
        argv = [
            xpath(c["python"]),
            "-u",
            "psi_rtc_sonic_client.py",
            "--host",
            "127.0.0.1",
            "--port",
            str(p["port"]),
            "--command-mode",
            "stream",
            "--wait-for-start",  # standby: 'stand' starts control, 'go' starts the policy
            "--camera-type",
            "composed",
            "--camera-host",
            cam["host"],
            "--camera-port",
            str(cam["port"]),
            "--state-history-length",
            str(c["state_history"]),
            # psi0-latest's serve_psi0_sonic.py takes a 1-D state; main's server takes (N, Ds).
            "--state-format",
            "latest" if os.path.basename(server_paths(cfg)["script"]) == "serve_psi0_sonic.py" else "stacked",
            "--instruction",
            c["instruction"].strip(),
        ]
        return launch(cfg, name, xpath(c["dir"]), argv)

    raise CtlError("unknown component: %s" % name)


# --------------------------------------------------------------------------
# Status
# --------------------------------------------------------------------------
CONTROLLER_MARKERS = [
    (r"Proceed with deployment\?", "await_confirm"),
    (r"Starting deployment", "starting"),
    (r"LowState is not available", "waiting_robot"),
    (r"Init Done", "ready"),
    (r"transitioning to CONTROL state", "control"),
    (r"Switched to: PLANNER mode", "control"),
    (r"Switched to: STREAMED MOTION mode", "streaming"),
    (r"EMERGENCY STOP", "estop"),
    (r"Safety check failed|Stopping control system", "error"),
    (r"Deployment cancelled", "cancelled"),
]
CAMERA_MARKERS = [
    (r"Camera init failed", "retrying"),
    (r"Camera initialized successfully", "starting"),
    (r"failed to initialize after", "error"),
]
SERVER_MARKERS = [
    (r"loading action model", "loading"),
    (r"Uvicorn running on", "ready"),
    (r"\[WebSocket\] Client connected", "serving"),
    (r"\[WebSocket\] Client disconnected", "ready"),
    (r"Inference loop crashed|\[FATAL\]", "error"),
]
# Policy client: what it does with the robot ...
CLIENT_MODE_MARKERS = [
    (r"\[client\] STANDBY:", "standby"),
    (r"\[client\] STAND:", "standing"),
    (r"\[client\] STREAMING", "streaming"),
    (r"\[client\] HOLD", "holding"),
    (r"\[client\] RESUME", "resuming"),
    (r"\[client\] OBSERVATION LOOP STOPPED", "obs_failed"),
]
# ... and how its links (server, robot state, camera) are doing.
CLIENT_LINK_MARKERS = [
    (r"\[client\] Connecting to", "connecting"),
    (r"\[client\] Connected, starting observation loop", "connected"),
    (r"\[client\] No robot state yet", "waiting_state"),
    (r"\[client\] Received action", "receiving"),
    (r"No fresh '\w+' image", "camera_error"),
    (r"\[client\] Connection closed|WebSocket error", "closed"),
]
# Per-step lines hidden from the console's log view (still in the log file).
NOISE_RE = re.compile(
    r"recv_action interval|send interval|Received action, version|Image latency for|"
    r"receive_obs interval|send_action interval|\[inference\]\s+latency|latency=[0-9.]+s\s+executed=|"
    r"slower than the delay budget|image dict keys|image keys:|Instruction: "
)


def log_text(name, window):
    """Tail of a component log without ANSI escapes (rich puts colour codes inside key=value pairs)."""
    return ANSI_RE.sub("", tail_bytes(log_path(name), window).decode("utf-8", errors="replace"))


def last_marker(name, markers, window=1_500_000):
    text = log_text(name, window)
    best_pos, best_phase, best_match = -1, None, None
    for rx, phase in markers:
        for m in re.finditer(rx, text):
            if m.start() > best_pos:
                best_pos, best_phase, best_match = m.start(), phase, m
    return best_phase, best_match


def last_number(name, rx, window=200_000):
    text = log_text(name, window)
    found = re.findall(rx, text)
    try:
        return float(found[-1]) if found else None
    except ValueError:
        return None


def dex1_status(monitor_running):
    """Age (s) and position of the last rt/dex1/{left,right}/state message, if the monitor runs."""
    info = {"monitor": monitor_running, "left": None, "right": None}
    if not monitor_running:
        return info
    try:
        with open(DEX1_STATE_FILE) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return info
    now = time.time()
    for side in ("left", "right"):
        s = data.get(side)
        if s:
            info[side] = {"age": round(now - s["t"], 2), "q": s.get("q")}
    return info


def status(cfg):
    windows = list_windows()
    ports = listening_ports()
    addrs = ipv4_addresses()
    comps = {}
    for name in COMPONENTS:
        running = is_running(name, windows)
        code = read_text(exit_file(name)) if name in windows and not running else ""
        comps[name] = {
            "window": name in windows,
            "running": running,
            "exit_code": int(code) if code.lstrip("-").isdigit() else None,
            "phase": "running" if running else ("exited" if name in windows else "off"),
            "log": os.path.realpath(log_path(name)) if os.path.exists(log_path(name)) else "",
        }

    ctrl = comps["controller"]
    if ctrl["window"]:
        phase, _ = last_marker("controller", CONTROLLER_MARKERS)
        if ctrl["running"]:
            ctrl["phase"] = phase or "starting"
        elif phase in ("estop", "error", "cancelled"):
            ctrl["phase"] = phase

    cam = comps["camera"]
    if cam["running"]:
        if cfg["camera"]["port"] in ports:
            cam["phase"] = "streaming"
        else:
            phase, _ = last_marker("camera", CAMERA_MARKERS)
            cam["phase"] = phase or "starting"

    srv = comps["policy_server"]
    psi_port = int(cfg["psi"]["port"])
    if srv["running"]:
        phase, _ = last_marker("policy_server", SERVER_MARKERS)
        if psi_port not in ports:
            srv["phase"] = "error" if phase == "error" else "loading"
        else:
            srv["phase"] = phase if phase in ("serving", "error") else "ready"
        # main: "[inference]  latency=0.1234s  s=..."; psi0-latest: "latency=0.3000s  executed=15  d=9"
        latency = last_number("policy_server", r"latency=([0-9.]+)s\s")
        srv["latency_ms"] = None if latency is None else round(latency * 1000)
        # Training-time RTC: inference slower than max_delay ticks gets clamped (possible jumps at chunk switches).
        srv["over_budget"] = "slower than the delay budget" in log_text("policy_server", 100_000)
        text = log_text("policy_server", 2_000_000)
        # Plain one-line markers printed by serve_psi0_sonic.py (its rich log lines wrap).
        srv["trt"] = ("fallback" if "[TensorRT] not used" in text
                      else "on" if "[TensorRT] in use" in text else None)
    srv["problems"] = checkpoint_problems(cfg)

    cli = comps["policy_client"]
    if cli["running"]:
        mode, _ = last_marker("policy_client", CLIENT_MODE_MARKERS)
        link, _ = last_marker("policy_client", CLIENT_LINK_MARKERS)
        cli["link"] = link
        cli["phase"] = link if link in ("closed", "camera_error") and mode != "obs_failed" else (mode or "starting")
        interval = last_number("policy_client", r"recv_action interval: ([0-9.]+)s")
        cli["action_hz"] = round(1.0 / interval, 1) if interval else None

    teleop = {name: is_running(name, windows) for name in TELEOP_ONLY}
    return {
        "ok": True,
        "time": time.time(),
        "host": os.uname().nodename,
        "session": session_exists(),
        "components": comps,
        "teleop_running": [n for n, r in teleop.items() if r],
        "ports": {str(p): (p in ports) for p in (cfg["camera"]["port"], TOKEN_PORT, STATE_PORT, psi_port)},
        "net": net_status(cfg, addrs),
        "ips": addrs,
        "cameras": usb_cameras(),
        "dex1": dex1_status(comps["dex1_monitor"]["running"]),
        "controller_container": bool(
            run(["docker", "ps", "-q", "-f", "name=^%s$" % CONTROLLER_CONTAINER]).stdout.strip()
        ),
        "checkpoint": {
            "run_dir": server_paths(cfg)["run_dir"],
            "ckpt_step": int(cfg["psi"]["ckpt_step"]),
        },
    }


# --------------------------------------------------------------------------
# Other actions
# --------------------------------------------------------------------------
def estop(send=True, wait=2.0):
    """Send 'O' to the controller, wait until its log confirms the stop, then stop the policy client.

    Each controller run has its own log file, so the marker in the current log
    can only come from this run.  With send=False the console has already sent
    the key over its fast path and only needs the confirmation.
    """
    result = {"sent": False, "confirmed": False}
    if not is_running("controller"):
        result["note"] = "controller is not running"
    else:
        if send:
            tmux("send-keys", "-t", target("controller"), "O", check=False)
        result["sent"] = True
        deadline = time.time() + wait
        while True:
            if b"EMERGENCY STOP" in tail_bytes(log_path("controller"), 300_000):
                result["confirmed"] = True
                break
            if not is_running("controller"):
                result.update(confirmed=True, note="controller exited")
                break
            if time.time() > deadline:
                break
            time.sleep(0.05)
    # The client would otherwise keep publishing and could start control again on Resume.
    if is_running("policy_client"):
        tmux("send-keys", "-t", target("policy_client"), "C-c", check=False)
        result["client_stopped"] = True
    return result


def confirm_deploy():
    if not is_running("controller"):
        raise CtlError("controller is not running")
    phase, _ = last_marker("controller", CONTROLLER_MARKERS)
    if phase != "await_confirm":
        raise CtlError("controller is not waiting for confirmation (phase: %s)" % phase)
    tmux("send-keys", "-t", target("controller"), "C-u", "Y", "Enter", check=False)
    return {"confirmed": True}


def client_command(action):
    if not is_running("policy_client"):
        raise CtlError("the policy client is not running")
    key = {"hold": "h", "resume": "r", "go": "g"}[action]
    tmux("send-keys", "-t", target("policy_client"), key, "Enter", check=False)
    return {"sent": action}


def wait_log(name, rx, timeout):
    """Wait until the component's current log matches rx; False on timeout or if it exits."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        if re.search(rx, log_text(name, 2_000_000)):
            return True
        if not is_running(name):
            return False
        time.sleep(0.1)
    return False


def stand(cfg):
    """Make the robot stand: start the policy client in standby if needed, then start control.

    Equivalent of ']' in the official zmq-input flow, done through zmq_manager's command topic:
    the controller leaves its default pose and the planner keeps the robot standing. Policy
    actions are not sent until 'go'.
    """
    windows = list_windows()
    if not is_running("controller", windows):
        raise CtlError("The controller is not running")
    phase, _ = last_marker("controller", CONTROLLER_MARKERS)
    if phase in ("control", "streaming"):
        return {"stood": True, "note": "the robot is already in control"}
    if phase != "ready":
        raise CtlError("The controller is not ready (state: %s); wait until it shows Ready (default pose)" % phase)
    info = {}
    if not is_running("policy_client", windows):
        info = start_component(cfg, "policy_client")
    # The client first waits for robot state (up to 15 s), then announces STANDBY.
    if not wait_log("policy_client", r"\[client\] STANDBY:|\[client\] STAND:", 25):
        raise CtlError("The policy client did not reach standby (see Logs > Policy client)")
    if not re.search(r"\[client\] STAND:", log_text("policy_client", 2_000_000)):
        tmux("send-keys", "-t", target("policy_client"), "s", "Enter", check=False)
        if not wait_log("policy_client", r"\[client\] STAND:", 5):
            raise CtlError("The policy client did not confirm the stand command (see Logs > Policy client)")
    return dict(info, stood=True)


def net_up(iface, cidr):
    prefix = [] if os.geteuid() == 0 else ["sudo", "-n"]
    for cmd in (["ip", "link", "set", iface, "up"], ["ip", "addr", "replace", cidr, "dev", iface]):
        r = run(prefix + cmd)
        if r.returncode != 0:
            if "password" in r.stderr.lower():
                return {"ok": False, "error": "sudo_password_required"}
            raise CtlError("%s: %s" % (" ".join(cmd), r.stderr.strip()))
    return {"ok": True}


def logs(name, lines, quiet=False):
    raw = tail_bytes(log_path(name), 2_000_000 if quiet else 400_000)
    out = clean_lines(raw)
    if quiet:
        out = [line for line in out if not NOISE_RE.search(line)]
    return {
        "name": name,
        "path": os.path.realpath(log_path(name)) if os.path.exists(log_path(name)) else "",
        "lines": out[-lines:],
    }


# --------------------------------------------------------------------------
# Workers run inside a repo venv (they need pyzmq / msgpack / unitree_sdk2py)
# --------------------------------------------------------------------------
def dex1_monitor_worker(iface):
    """Record when rt/dex1/{left,right}/state last arrived (runs in .venv_teleop)."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorStates_

    ChannelFactoryInitialize(0, iface)
    latest = {"left": None, "right": None}

    def handler(side):
        def on_msg(msg):
            q = float(msg.states[0].q) if msg.states else None
            latest[side] = {"t": time.time(), "q": q}

        return on_msg

    subscribers = []
    for side in ("left", "right"):
        sub = ChannelSubscriber("rt/dex1/%s/state" % side, MotorStates_)
        sub.Init(handler(side), 1)
        subscribers.append(sub)
    print("Listening to rt/dex1/{left,right}/state on %s" % iface, flush=True)
    last_print = 0.0
    while True:
        tmp = DEX1_STATE_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(latest, f)
        os.replace(tmp, DEX1_STATE_FILE)
        if time.time() - last_print > 5:
            last_print = time.time()
            parts = []
            for side in ("left", "right"):
                s = latest[side]
                if not s:
                    parts.append("%s: no data" % side)
                else:
                    q = "?" if s["q"] is None else "%.2f" % s["q"]
                    parts.append("%s: q=%s, %.1fs ago" % (side, q, time.time() - s["t"]))
            print(" | ".join(parts), flush=True)
        time.sleep(0.25)


def preview_worker(host, port, fps):
    """Stream the camera server's ego_view JPEGs to stdout: [swap:u8][len:u32][jpeg]."""
    import msgpack
    import zmq

    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.setsockopt(zmq.CONFLATE, 1)
    sub.setsockopt(zmq.RCVTIMEO, 1000)
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    sub.connect("tcp://%s:%d" % (host, port))
    out = sys.stdout.buffer
    period = 1.0 / max(fps, 1)
    while True:
        t0 = time.time()
        try:
            msg = msgpack.unpackb(sub.recv(), raw=False)
            images = msg.get("images", {})
            key = "ego_view" if "ego_view" in images else next(iter(images), None)
            img = images.get(key) if key else None
            if isinstance(img, str):  # base64 JPEG encoded from an RGB array
                frame, swap = base64.b64decode(img), 1
            elif isinstance(img, (bytes, bytearray)):  # on-device MJPEG, true colors
                frame, swap = bytes(img), 0
            else:
                frame, swap = b"", 0
        except zmq.Again:
            frame, swap = b"", 0
        out.write(struct.pack(">BI", swap, len(frame)) + frame)
        out.flush()
        time.sleep(max(0.0, period - (time.time() - t0)))


def preview(cfg, fps):
    c = cfg["camera"]
    for venv in (".venv_camera", ".venv_data_collection", ".venv_teleop"):
        py = os.path.join(cfg["repo"], venv, "bin", "python")
        if os.path.exists(py):
            os.execv(py, [py, "-u", os.path.abspath(__file__), "_preview", c["host"], str(c["port"]), str(fps)])
    raise CtlError("no venv with pyzmq/msgpack found for preview")


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    s = sub.add_parser("start")
    s.add_argument("name", choices=COMPONENTS)
    s = sub.add_parser("stop")
    s.add_argument("name", choices=COMPONENTS)
    sub.add_parser("stop-all")
    s = sub.add_parser("estop")
    s.add_argument("--no-send", action="store_true", help="only wait for confirmation")
    s.add_argument("--wait", type=float, default=2.0)
    sub.add_parser("confirm-deploy")
    s = sub.add_parser("client-cmd")
    s.add_argument("action", choices=["hold", "resume", "go"])
    sub.add_parser("stand")
    s = sub.add_parser("net-up")
    s.add_argument("iface")
    s.add_argument("cidr")
    s = sub.add_parser("logs")
    s.add_argument("name", choices=COMPONENTS)
    s.add_argument("--lines", type=int, default=300)
    s.add_argument("--quiet", action="store_true", help="hide per-step lines")
    s = sub.add_parser("preview")
    s.add_argument("--fps", type=float, default=8)
    sub.add_parser("config")
    s = sub.add_parser("_preview")
    s.add_argument("host")
    s.add_argument("port", type=int)
    s.add_argument("fps", type=float)
    s = sub.add_parser("_dex1mon")
    s.add_argument("iface")
    args = p.parse_args()

    if args.cmd == "_preview":
        return preview_worker(args.host, args.port, args.fps)
    if args.cmd == "_dex1mon":
        return dex1_monitor_worker(args.iface)

    try:
        if args.cmd == "net-up":  # may run as root via sudo; needs no config
            result = net_up(args.iface, args.cidr)
        else:
            cfg = load_config()
            if args.cmd == "status":
                result = status(cfg)
            elif args.cmd == "start":
                result = start_component(cfg, args.name)
            elif args.cmd == "stop":
                result = stop_component(args.name)
            elif args.cmd == "stop-all":
                result = {n: stop_component(n) for n in STOP_ORDER}
            elif args.cmd == "estop":
                result = estop(send=not args.no_send, wait=args.wait)
            elif args.cmd == "confirm-deploy":
                result = confirm_deploy()
            elif args.cmd == "client-cmd":
                result = client_command(args.action)
            elif args.cmd == "stand":
                result = stand(cfg)
            elif args.cmd == "logs":
                result = logs(args.name, args.lines, args.quiet)
            elif args.cmd == "preview":
                return preview(cfg, args.fps)
            elif args.cmd == "config":
                result = cfg
        result.setdefault("ok", True)
    except CtlError as e:
        result = {"ok": False, "error": str(e)}
    except Exception as e:  # report anything else to the console instead of a traceback
        result = {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}
    print(json.dumps(result))


if __name__ == "__main__":
    main()
