#!/usr/bin/env python3
"""Thor-side process manager for the SONIC teleop console.

Every teleop component runs in its own window of the tmux session ``sonic``,
so processes keep running if the SSH connection or the desktop console drops.
The console (teleop_console.py) calls this script over SSH; it also works by
hand on Thor:

    python3 teleop_console/thor_teleopctl.py status
    python3 teleop_console/thor_teleopctl.py start camera
    tmux attach -t sonic        # watch or type into any component window

Uses only the Python standard library.  Every command prints one JSON object.
Settings come from ~/.sonic_teleop/console_config.json (written by the
console) merged over DEFAULTS.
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
STATE_DIR = os.path.expanduser("~/.sonic_teleop")
RUN_DIR = os.path.join(STATE_DIR, "run")
LOG_DIR = os.path.join(STATE_DIR, "logs")
CONFIG_PATH = os.path.join(STATE_DIR, "console_config.json")
CONTROLLER_CONTAINER = "sonic-controller"
PICO_SERVICE_PORT = 63901
KEYBOARD_PORT = 5580

# Start order; stop-all uses its own order (controller first).
COMPONENTS = ["pico_service", "streamer", "controller", "camera", "recorder", "keys", "dex1_monitor"]
STOP_ORDER = ["controller", "recorder", "keys", "streamer", "camera", "pico_service", "dex1_monitor"]
DEX1_STATE_FILE = os.path.join(RUN_DIR, "dex1_state.json")


def _default_repo():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isdir(os.path.join(here, "gear_sonic")):
        return here
    return os.path.expanduser("~/Lly/GR00T-WholeBodyControl")


DEFAULTS = {
    "repo": _default_repo(),
    "tensorrt_root": "~/TensorRT",
    "robot_iface": "enP2p1s0",
    "robot_local_cidr": "192.168.123.200/24",
    "robot_ip": "192.168.123.161",
    "pico_display": "",  # empty: run PC Service headless (Qt offscreen)
    "controller": {
        "model": "policy/sonic_v1_1/model",
        "obs_config": "policy/sonic_v1_1/observation_config.yaml",
        "planner": "",
        "motion_data": "",
        "hand_type": "dex1",
        "kp_scale": "4,10=1.5",
        "kd_scale": "4,10=1.5",
    },
    "camera": {
        "type": "zed",
        "device_id": "",
        "fps": 30,
        "port": 5555,
        "host": "127.0.0.1",
        # Wrist cameras: type "none" = not used. USB devices are /dev/video indices or
        # /dev/v4l/by-path/...-video-index0 paths (stable per physical port).
        "left_wrist_type": "none",
        "left_wrist_device": "",
        "right_wrist_type": "none",
        "right_wrist_device": "",
    },
    "recorder": {
        "task_prompt": "demo",
        "output_dir": "~/sonic_recordings",
        "dataset_name": "",
        "frequency": 50,
        "wrist_cameras": False,
        "tts": True,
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


ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b\][^\x07]*(\x07|\x1b\\)|\x1b[()][A-Z0-9]|\x1b[=>]")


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
        'finish() { echo "$1" > %s; echo; echo "[teleopctl] $(date \'+%%F %%T\') %s exited with code $1"; exec sleep infinity; }'
        % (q(exit_file(name)), name),
        "cd %s || finish 1" % q(cwd),
    ]
    lines += ["unset %s" % var for var in unset]
    lines += ["export %s=%s" % (k, q(str(v))) for k, v in (env or {}).items()]
    lines += [
        "echo \"[teleopctl] $(date '+%%F %%T') start %s\"" % name,
        "echo %s" % q("[teleopctl] $ " + cmd),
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
            # A second Ctrl+C ends Python processes whose worker threads keep them alive
            # (the camera server does this after the first KeyboardInterrupt).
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
# Component commands
# --------------------------------------------------------------------------
def controller_conflict():
    r = run(["docker", "ps", "-q", "-f", "name=^%s$" % CONTROLLER_CONTAINER])
    if r.stdout.strip():
        return "container %s is already running" % CONTROLLER_CONTAINER
    r = run(["pgrep", "-f", "target/release/g1_deploy_onnx_ref"])
    if r.stdout.strip():
        return "another g1_deploy_onnx_ref process is running (pid %s)" % r.stdout.split()[0]
    return None


def start_component(cfg, name):
    repo = cfg["repo"]
    if name == "pico_service":
        env, unset = {}, ["DISPLAY", "WAYLAND_DISPLAY"]
        if cfg.get("pico_display"):
            env["DISPLAY"] = cfg["pico_display"]
            unset = ["WAYLAND_DISPLAY"]
        else:
            env["QT_QPA_PLATFORM"] = "offscreen"
        return launch(cfg, name, repo, ["bash", "install_scripts/start_pico_service.sh"], env, unset)

    if name == "streamer":
        py = venv_python(cfg, ".venv_teleop")
        return launch(cfg, name, repo, [py, "-u", "gear_sonic/scripts/pico_manager_thread_server.py", "--manager"])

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
            "zmq_manager",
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
        for side in ("left", "right"):
            wrist_type = c.get("%s_wrist_type" % side) or "none"
            if wrist_type != "none":
                argv += ["--%s-wrist-camera" % side, wrist_type]
                if c.get("%s_wrist_device" % side):
                    argv += ["--%s-wrist-device-id" % side, str(c["%s_wrist_device" % side])]
        return launch(cfg, name, repo, argv)

    if name == "recorder":
        r, c = cfg["recorder"], cfg["camera"]
        py = venv_python(cfg, ".venv_data_collection")
        argv = [
            py,
            "-u",
            "gear_sonic/scripts/run_data_exporter.py",
            "--task-prompt",
            r["task_prompt"],
            "--root-output-dir",
            os.path.expanduser(r["output_dir"]),
            "--camera-host",
            c["host"],
            "--camera-port",
            str(c["port"]),
            "--sonic-zmq-host",
            "127.0.0.1",
            "--state-zmq-host",
            "127.0.0.1",
            "--data-collection-frequency",
            str(r["frequency"]),
            "--record-wrist-cameras" if r["wrist_cameras"] else "--no-record-wrist-cameras",
            "--text-to-speech" if r["tts"] else "--no-text-to-speech",
        ]
        if r.get("dataset_name"):
            argv += ["--dataset-name", r["dataset_name"]]
        info = launch(cfg, name, repo, argv)
        if not is_running("keys"):
            start_component(cfg, "keys")
        return info

    if name == "keys":
        py = venv_python(cfg, ".venv_data_collection")
        return launch(cfg, name, repo, [py, "-u", os.path.abspath(__file__), "_keypub"])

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
    (r"EMERGENCY STOP", "estop"),  # zmq_manager / gamepad_manager wording differs
    (r"Safety check failed|Stopping control system", "error"),
    (r"Deployment cancelled", "cancelled"),
]
RECORDER_MARKERS = [
    (r"Waiting for robot_config", "waiting_controller"),
    (r"Recording to ", "idle"),
    (r"Waiting for message\. Avail msg: proprio (\w+) \| image (\w+)", "waiting_data"),
    (r"Started recording (\d+)", "recording"),
    (r"Stopping recording, preparing to save", "saving"),
    (r"Finished saving episode|Saved episode and back to idle state|Skipping save", "idle"),
    (r"Discarded episode", "idle"),
    (r"Error saving episode", "error"),
]
CAMERA_MARKERS = [
    (r"Camera init failed", "retrying"),
    (r"Camera initialized successfully", "starting"),
    (r"failed to initialize after", "error"),
]


def last_marker(name, markers, window=1_500_000):
    text = tail_bytes(log_path(name), window).decode("utf-8", errors="replace")
    best_pos, best_phase, best_match = -1, None, None
    for rx, phase in markers:
        for m in re.finditer(rx, text):
            if m.start() > best_pos:
                best_pos, best_phase, best_match = m.start(), phase, m
    return best_phase, best_match


def first_in_log(name, rx):
    r = run(["grep", "-a", "-m1", "-o", "-E", rx, log_path(name)])
    return r.stdout.strip()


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


def pico_peers():
    r = run(["ss", "-Htn", "state", "established", "( sport = :%d )" % PICO_SERVICE_PORT])
    peers = []
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) >= 4:
            peers.append(fields[3].rsplit(":", 1)[0].replace("[::ffff:", "").strip("[]"))
    return sorted(set(peers))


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
        elif vendor == "8086" and "RealSense" in product:
            found.append("RealSense: " + product.replace("Intel(R) RealSense(TM) ", ""))
    return sorted(set(found))


def video_devices():
    """USB webcams for the wrist-camera choices, keyed by their stable per-port path.

    RealSense nodes are left out (the RealSense driver opens those cameras itself), and
    each /dev/videoN is listed once even though udev gives it two by-path names
    (legacy "usb-0:..." and newer "usbv2-0:...").
    """
    base = "/dev/v4l/by-path"
    by_dev = {}
    if not os.path.isdir(base):
        return []
    for name in sorted(os.listdir(base)):
        if not name.endswith("-video-index0"):
            continue
        path = os.path.join(base, name)
        dev = os.path.realpath(path)
        label = read_text("/sys/class/video4linux/%s/name" % os.path.basename(dev))
        if "RealSense" in label:
            continue
        usb_port = re.search(r"usb(?:v2)?-\d+:([\d.]+):", name)
        entry = {"path": path, "dev": dev, "name": label, "usb_port": usb_port.group(1) if usb_port else ""}
        if dev not in by_dev or "usbv2-" in by_dev[dev]["path"]:
            by_dev[dev] = entry  # prefer the legacy name, which older udev versions also create
    # A /dev/v4l/by-id name follows the camera itself (vendor/product/serial), so it survives
    # moving a camera to another port. Use it only when every camera has its own; identical
    # cameras without serial numbers share one name, and then the per-port path is the only
    # reliable choice.
    by_id = {}
    id_base = "/dev/v4l/by-id"
    if os.path.isdir(id_base):
        for name in os.listdir(id_base):
            if name.endswith("-video-index0"):
                by_id[os.path.realpath(os.path.join(id_base, name))] = os.path.join(id_base, name)
    if by_dev and all(dev in by_id for dev in by_dev):
        for dev, entry in by_dev.items():
            entry["port_path"] = entry["path"]
            entry["path"] = by_id[dev]
    return sorted(by_dev.values(), key=lambda d: d["usb_port"])


def session_info(path):
    info = {"path": path, "name": os.path.basename(path.rstrip("/"))}
    try:
        with open(os.path.join(path, "meta", "info.json")) as f:
            meta = json.load(f)
        info["episodes"] = meta.get("total_episodes", 0)
        info["discarded"] = len(meta.get("discarded_episode_indices", []))
        info["frames"] = meta.get("total_frames", 0)
        info["fps"] = meta.get("fps")
    except (OSError, ValueError):
        info["episodes"] = info["discarded"] = info["frames"] = 0
    return info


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

    peers = pico_peers()
    if comps["pico_service"]["running"]:
        comps["pico_service"]["phase"] = "listening" if PICO_SERVICE_PORT in ports else "starting"
    if comps["streamer"]["running"]:
        comps["streamer"]["phase"] = "publishing" if 5556 in ports else "starting"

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

    rec = comps["recorder"]
    recorder = {"session_dir": "", "episode_index": None}
    if rec["window"]:
        match = first_in_log("recorder", r"Recording to [^[:cntrl:]]+")
        if match:
            recorder["session_dir"] = match[len("Recording to ") :].strip()
            recorder.update({k: v for k, v in session_info(recorder["session_dir"]).items() if k != "path"})
        if rec["running"]:
            phase, m = last_marker("recorder", RECORDER_MARKERS)
            rec["phase"] = phase or "starting"
            if phase == "recording" and m and m.groups():
                recorder["episode_index"] = int(m.group(1))
            if phase == "waiting_data" and m:
                recorder["missing"] = [
                    name for name, avail in (("robot_state", m.group(1)), ("image", m.group(2))) if avail != "True"
                ]

    return {
        "ok": True,
        "time": time.time(),
        "host": os.uname().nodename,
        "session": session_exists(),
        "components": comps,
        "ports": {str(p): (p in ports) for p in (5555, 5556, 5557, KEYBOARD_PORT, PICO_SERVICE_PORT)},
        "net": net_status(cfg, addrs),
        "ips": addrs,
        "pico": {"headset_peers": peers},
        "cameras": usb_cameras(),
        "video_devices": video_devices(),
        "recorder": recorder,
        "dex1": dex1_status(comps["dex1_monitor"]["running"]),
        "controller_container": bool(
            run(["docker", "ps", "-q", "-f", "name=^%s$" % CONTROLLER_CONTAINER]).stdout.strip()
        ),
    }


# --------------------------------------------------------------------------
# Other actions
# --------------------------------------------------------------------------
def estop(send=True, wait=2.0):
    """Send 'O' to the controller and wait until its log confirms the stop.

    Each controller run has its own log file, so the marker in the current
    log can only come from this run.  With send=False the console has already
    sent the key over its fast path and only needs the confirmation.
    """
    if send:
        if not is_running("controller"):
            return {"sent": False, "confirmed": False, "note": "controller is not running"}
        tmux("send-keys", "-t", target("controller"), "O", check=False)
    deadline = time.time() + wait
    while True:
        if b"EMERGENCY STOP" in tail_bytes(log_path("controller"), 300_000):
            return {"sent": True, "confirmed": True}
        if not is_running("controller"):
            return {"sent": True, "confirmed": True, "note": "controller exited"}
        if time.time() > deadline:
            return {"sent": True, "confirmed": False}
        time.sleep(0.05)


def confirm_deploy():
    if not is_running("controller"):
        raise CtlError("controller is not running")
    phase, _ = last_marker("controller", CONTROLLER_MARKERS)
    if phase != "await_confirm":
        raise CtlError("controller is not waiting for confirmation (phase: %s)" % phase)
    tmux("send-keys", "-t", target("controller"), "C-u", "Y", "Enter", check=False)
    return {"confirmed": True}


def episode(action):
    if not is_running("recorder"):
        raise CtlError("recorder is not running")
    if not is_running("keys"):
        raise CtlError("keyboard publisher is not running; restart the recorder")
    key = {"toggle": "c", "discard": "x"}[action]
    tmux("send-keys", "-t", target("keys"), key, "Enter", check=False)
    return {"sent": key}


def net_up(iface, cidr):
    prefix = [] if os.geteuid() == 0 else ["sudo", "-n"]
    for cmd in (["ip", "link", "set", iface, "up"], ["ip", "addr", "replace", cidr, "dev", iface]):
        r = run(prefix + cmd)
        if r.returncode != 0:
            if "password" in r.stderr.lower():
                return {"ok": False, "error": "sudo_password_required"}
            raise CtlError("%s: %s" % (" ".join(cmd), r.stderr.strip()))
    return {"ok": True}


def logs(name, lines):
    raw = tail_bytes(log_path(name), 400_000)
    return {
        "name": name,
        "path": os.path.realpath(log_path(name)) if os.path.exists(log_path(name)) else "",
        "lines": clean_lines(raw)[-lines:],
    }


def sessions(cfg, limit):
    root = os.path.expanduser(cfg["recorder"]["output_dir"])
    if not os.path.isdir(root):
        return {"root": root, "sessions": []}
    dirs = [os.path.join(root, d) for d in os.listdir(root) if os.path.isdir(os.path.join(root, d, "meta"))]
    dirs.sort(key=os.path.getmtime, reverse=True)
    out = []
    for d in dirs[:limit]:
        info = session_info(d)
        info["mtime"] = os.path.getmtime(d)
        r = run(["du", "-sb", d], timeout=20)
        info["bytes"] = int(r.stdout.split()[0]) if r.returncode == 0 and r.stdout else None
        out.append(info)
    return {"root": root, "sessions": out}


# --------------------------------------------------------------------------
# Workers run inside a repo venv (they need pyzmq / msgpack)
# --------------------------------------------------------------------------
def keypub_worker():
    import zmq

    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind("tcp://127.0.0.1:%d" % KEYBOARD_PORT)
    print("Episode key publisher on port %d: c = start/stop episode, x = discard" % KEYBOARD_PORT, flush=True)
    for line in sys.stdin:
        key = line.strip()
        if key:
            pub.send_string(key)
            print("sent: %s" % key, flush=True)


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


def preview_worker(host, port, fps, key="ego_view"):
    """Stream one camera's JPEGs from the camera server to stdout: [swap:u8][len:u32][jpeg].

    key: ego_view, left_wrist or right_wrist.  An empty frame means that view is not published.
    """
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
            name = key
            if name not in images and key == "ego_view":
                name = next(iter(images), None)  # single-camera servers may use another key
            img = images.get(name) if name else None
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


def preview(cfg, fps, key="ego_view"):
    c = cfg["camera"]
    for venv in (".venv_camera", ".venv_data_collection"):
        py = os.path.join(cfg["repo"], venv, "bin", "python")
        if os.path.exists(py):
            argv = [py, "-u", os.path.abspath(__file__), "_preview", c["host"], str(c["port"]), str(fps), key]
            os.execv(py, argv)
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
    s = sub.add_parser("episode")
    s.add_argument("action", choices=["toggle", "discard"])
    s = sub.add_parser("net-up")
    s.add_argument("iface")
    s.add_argument("cidr")
    s = sub.add_parser("logs")
    s.add_argument("name", choices=COMPONENTS)
    s.add_argument("--lines", type=int, default=300)
    s = sub.add_parser("sessions")
    s.add_argument("--limit", type=int, default=50)
    s = sub.add_parser("preview")
    s.add_argument("--fps", type=float, default=8)
    s.add_argument("--key", default="ego_view", choices=["ego_view", "left_wrist", "right_wrist"])
    sub.add_parser("config")
    sub.add_parser("_keypub")
    s = sub.add_parser("_preview")
    s.add_argument("host")
    s.add_argument("port", type=int)
    s.add_argument("fps", type=float)
    s.add_argument("key", nargs="?", default="ego_view")
    s = sub.add_parser("_dex1mon")
    s.add_argument("iface")
    args = p.parse_args()

    if args.cmd == "_keypub":
        return keypub_worker()
    if args.cmd == "_preview":
        return preview_worker(args.host, args.port, args.fps, args.key)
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
            elif args.cmd == "episode":
                result = episode(args.action)
            elif args.cmd == "logs":
                result = logs(args.name, args.lines)
            elif args.cmd == "sessions":
                result = sessions(cfg, args.limit)
            elif args.cmd == "preview":
                return preview(cfg, args.fps, args.key)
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
