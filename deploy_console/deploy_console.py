#!/usr/bin/env python3
"""Psi-0 deploy console: run on your PC, deploy a Psi-0 checkpoint on the G1 through Thor over SSH.

    pip install -r deploy_console/requirements.txt
    python deploy_console/deploy_console.py

Everything on Thor runs in the tmux session ``sonic`` (see thor_deployctl.py),
so closing this window or losing Wi-Fi does not stop the robot stack.
"""

from concurrent.futures import ThreadPoolExecutor
import copy
import json
import os
import sys
import threading
import time

from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QFont, QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from remote import Remote, read_preview_frame  # noqa: E402

SETTINGS_PATH = os.path.expanduser("~/.psi_deploy_console.json")
AUTO_CONFIRM_WINDOW_S = 15 * 60  # first TensorRT engine builds can take several minutes
DEX1_FRESH_S = 1.0

DEFAULT_SETTINGS = {
    "connection": {"host": "192.168.50.209", "port": 22, "user": "tracelab", "key_file": ""},
    "thor": {
        "repo": "/home/tracelab/Lly/GR00T-WholeBodyControl",
        "tensorrt_root": "~/TensorRT",
        "robot_iface": "enP2p1s0",
        "robot_local_cidr": "192.168.123.200/24",
        "robot_ip": "192.168.123.161",
        "controller": {
            "model": "policy/sonic_v1_1/model",
            "obs_config": "policy/sonic_v1_1/observation_config.yaml",
            "planner": "",
            "motion_data": "",
            "hand_type": "dex1",
            "kp_scale": "4,10=1.5",
            "kd_scale": "4,10=1.5",
            "auto_confirm": True,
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
            "trt_engine": "",
        },
        "client": {
            "dir": "~/Psi0/third_party/GR00T-WholeBodyControl",
            "python": "~/Lly/GR00T-WholeBodyControl/.venv_teleop/bin/python",
            "instruction": "",
            "state_history": 1,
        },
    },
    # The robot's PC2, reached through Thor; runs the Dex1 gripper service. Not sent to Thor.
    "pc2": {
        "host": "192.168.123.164",
        "port": 22,
        "user": "unitree",
        "password": "",  # asked once per session; can be saved under Settings
        "key_file": "",
        "service_dir": "~/dex1_1_service/bin",
        "command": "./dex1_1_gripper_server --network eth0",
        "use_sudo": True,
    },
}

PC2_SETTINGS_SPEC = [
    (
        "Dex1 gripper service (robot PC2, reached through Thor)",
        [
            (("host",), "PC2 IP", "str"),
            (("user",), "User", "str"),
            (("password",), "Password (saved in plain text on this PC; empty = ask)", "password"),
            (("key_file",), "Private key (optional)", "str"),
            (("service_dir",), "Service directory", "str"),
            (("command",), "Start command", "str"),
            (("use_sudo",), "Run with sudo", "bool"),
        ],
    ),
]

# (path inside settings["thor"], label, kind)
SETTINGS_SPEC = [
    (
        "Psi-0 policy server (paths on Thor)",
        [
            (("psi", "run_dir"), "Checkpoint run directory (contains argv.txt, run_config.json, checkpoints/)", "str"),
            (("psi", "ckpt_step"), "Checkpoint step", ("int", 0, 10_000_000)),
            (("psi", "trt_engine"), "TensorRT action-head engine (.plan on Thor; empty = PyTorch)", "str"),
            (("psi", "repo"), "Psi0 repository", "str"),
            (("psi", "python"), "Python (venv with torch for Thor)", "str"),
            (("psi", "server_script"), "Server script (relative to the Psi0 repository)", "str"),
            (("psi", "port"), "Port", ("int", 1, 65535)),
            (("psi", "host"), "Bind address (127.0.0.1 = only Thor)", "str"),
            (("psi", "action_exec_horizon"), "Action execution horizon", ("int", 1, 100)),
            (("psi", "gpu"), "CUDA_VISIBLE_DEVICES", "str"),
        ],
    ),
    (
        "Policy client (psi_rtc_sonic_client.py)",
        [
            (("client", "dir"), "Directory containing psi_rtc_sonic_client.py", "str"),
            (("client", "python"), "Python (needs pyzmq, msgpack, cv2, websocket-client)", "str"),
            (("client", "state_history"), "State history length", ("int", 1, 50)),
        ],
    ),
    (
        "Thor",
        [
            (("repo",), "SONIC repository used for recording (on Thor)", "str"),
            (("tensorrt_root",), "TensorRT_ROOT", "str"),
        ],
    ),
    (
        "Robot network",
        [
            (("robot_iface",), "Interface", "str"),
            (("robot_local_cidr",), "Thor address on that interface", "str"),
            (("robot_ip",), "Robot IP (for ping)", "str"),
        ],
    ),
    (
        "Controller (deploy.sh, input type zmq_manager) — keep it identical to the recording setup",
        [
            (("controller", "model"), "--cp", "str"),
            (("controller", "obs_config"), "--obs-config", "str"),
            (("controller", "planner"), "--planner (empty = default)", "str"),
            (("controller", "motion_data"), "--motion-data (empty = default)", "str"),
            (("controller", "hand_type"), "--hand-type", ("choice", ["dex1", "dex3", "none"])),
            (("controller", "kp_scale"), "--motor-kp-scale", "str"),
            (("controller", "kd_scale"), "--motor-kd-scale", "str"),
            (("controller", "auto_confirm"), "Answer the deploy.sh [Y/n] prompt automatically", "bool"),
        ],
    ),
    (
        "Camera — keep it identical to the recording setup",
        [
            (("camera", "type"), "Type", ("choice", ["zed", "oak", "oak_mono", "realsense", "usb"])),
            (("camera", "device_id"), "Device ID (ZED serial; empty = first)", "str"),
            (("camera", "fps"), "FPS", ("int", 1, 120)),
            (("camera", "port"), "Port", ("int", 1, 65535)),
            (("camera", "host"), "Camera server IP (127.0.0.1 = Thor)", "str"),
        ],
    ),
]

COLORS = {"off": "#9aa0a6", "ok": "#1e8e3e", "busy": "#f29900", "error": "#d93025", "info": "#1a73e8"}

CONTROLLER_TEXT = {
    "starting": ("busy", "Starting (Docker / build / loading models)"),
    "await_confirm": ("busy", "Waiting for deploy confirmation: check the controller log, then click Confirm deploy"),
    "waiting_robot": ("busy", "Waiting for robot state: check the cable and robot power"),
    "ready": ("ok", "Ready (default pose): click Stand up"),
    "control": ("info", "In control: the planner holds the robot standing; click ▶ Start policy in step 6"),
    "streaming": ("ok", "In control: following the Psi-0 policy"),
    "estop": ("error", "Emergency-stopped (damping)"),
    "error": ("error", "Stopped or error (damping), see the log"),
    "cancelled": ("off", "Deployment cancelled"),
}
SERVER_TEXT = {
    "starting": ("busy", "Starting"),
    "loading": ("busy", "Loading the model (about a minute)…"),
    "ready": ("ok", "Ready, waiting for the policy client"),
    "serving": ("ok", "Serving the policy client"),
    "error": ("error", "Inference error, see the log"),
}
CLIENT_TEXT = {
    "starting": ("busy", "Starting (waiting for robot state from the controller, port 5557)"),
    "standby": ("busy", "Standby: the robot is still in its default pose"),
    "standing": ("info", "Standing: the planner holds the robot; click ▶ Start policy"),
    "streaming": ("ok", "● Psi-0 policy is driving the robot"),
    "holding": ("info", "HOLD: the planner keeps the robot standing; policy actions are ignored"),
    "resuming": ("busy", "Resuming: the policy takes over at its next action"),
    "camera_error": ("error", "No fresh camera image: check the camera row"),
    "closed": ("error", "Lost the policy server; the client stops"),
    "obs_failed": (
        "error",
        "Observation loop stopped (camera, robot state or server link): the client switched to Hold, the planner "
        "keeps the robot standing. Stop the policy, fix the cause (see the log), then start it again.",
    ),
}
CLIENT_LINK_TEXT = {
    "connecting": "connecting to the policy server",
    "connected": "connected, waiting for the first action",
    "waiting_state": "waiting for robot state",
    "receiving": "receiving actions",
}
SAFETY_CHECKLIST = (
    "Before you continue, make sure:\n"
    "• the robot hangs on the gantry (or is held)\n"
    "• nobody and nothing is near the robot\n"
    "• someone can stop it right away (F12 here, or the hardware e-stop)"
)


def get_path(d, path):
    for key in path:
        d = d[key]
    return d


def set_path(d, path, value):
    for key in path[:-1]:
        d = d.setdefault(key, {})
    d[path[-1]] = value


def merge(base, override):
    out = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


class Bridge(QObject):
    """Delivers results from worker threads to the GUI thread."""

    done = Signal(object, object, object)
    frame = Signal(bytes, int)
    preview_ended = Signal(str)


class StepRow(QFrame):
    def __init__(self, index, title):
        super().__init__()
        self.setFrameShape(QFrame.StyledPanel)
        grid = QGridLayout(self)
        grid.setContentsMargins(10, 8, 10, 8)
        self.lamp = QLabel()
        self.lamp.setFixedSize(16, 16)
        name = QLabel("%d. %s" % (index, title))
        name.setStyleSheet("font-weight: bold; font-size: 14px;")
        self.detail = QLabel()
        self.detail.setWordWrap(True)
        self.detail.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.buttons = QHBoxLayout()
        self.buttons.setSpacing(6)
        self.extra = QVBoxLayout()
        grid.addWidget(self.lamp, 0, 0, Qt.AlignTop)
        grid.addWidget(name, 0, 1)
        grid.addLayout(self.buttons, 0, 2, Qt.AlignRight)
        grid.addWidget(self.detail, 1, 1, 1, 2)
        grid.addLayout(self.extra, 2, 1, 1, 2)
        grid.setColumnStretch(1, 1)
        self.set_state("off", "Not running")

    def add_button(self, text, slot, tooltip=""):
        btn = QPushButton(text)
        btn.clicked.connect(slot)
        btn.setToolTip(tooltip)
        self.buttons.addWidget(btn)
        return btn

    def set_state(self, color, text):
        self.lamp.setStyleSheet("background:%s; border-radius:8px;" % COLORS[color])
        self.detail.setText(text)


class Console(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Psi-0 Deploy Console")
        self.resize(1440, 900)
        self.settings = self.load_settings()
        self.remote = Remote()
        self.bridge = Bridge()
        self.bridge.done.connect(self._dispatch)
        self.bridge.frame.connect(self._on_frame)
        self.bridge.preview_ended.connect(self._on_preview_ended)
        self.pool = ThreadPoolExecutor(max_workers=4)
        self.status = None
        self.want_connected = False
        self.password = ""
        self._status_busy = False
        self._logs_busy = False
        self._reconnecting = False
        self._auto_confirm = None  # {"log": basename of the controller run's log, "deadline": t}
        self.pc2_state = None  # {"running", "processes"} or {"error"}; None = not checked
        self._pc2_busy = False
        self._pc2_password = ""  # asked once per session when no password is saved
        self._preview_chan = None
        self._preview_stop = threading.Event()
        self._frames = 0
        self._frames_t0 = time.time()
        self.setting_widgets = {}

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.addLayout(self._build_top())
        self.banner = QLabel()
        self.banner.setWordWrap(True)
        self.banner.setVisible(False)
        root.addWidget(self.banner)

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_steps())
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_logs(), "Logs")
        self.tabs.addTab(self._build_preview(), "Camera preview")
        self.tabs.addTab(self._build_settings(), "Settings")
        splitter.addWidget(self.tabs)
        # The step rows need about 720 px for their title plus up to four buttons.
        splitter.setSizes([760, 680])
        root.addWidget(splitter, 1)

        bottom = QHBoxLayout()
        self.stop_all_btn = QPushButton("Stop all")
        self.stop_all_btn.clicked.connect(self.on_stop_all)
        bottom.addWidget(self.stop_all_btn)
        hint = QLabel(
            "F12 = E-STOP · F9 = Hold. Run <code>tmux attach -t sonic</code> on Thor to watch each process. "
            "Closing this window does not stop anything on Thor."
        )
        hint.setStyleSheet("color:#5f6368;")
        bottom.addWidget(hint, 1)
        root.addLayout(bottom)

        QShortcut(QKeySequence("F12"), self, activated=self.on_estop, context=Qt.ApplicationShortcut)
        QShortcut(QKeySequence("F9"), self, activated=self.on_hold, context=Qt.ApplicationShortcut)

        self.status_timer = QTimer(self, interval=1000, timeout=self.poll_status)
        self.status_timer.start()
        self.logs_timer = QTimer(self, interval=1500, timeout=self.poll_logs)
        self.logs_timer.start()
        self.reconnect_timer = QTimer(self, interval=3000, timeout=self.try_reconnect)
        self.reconnect_timer.start()
        self.pc2_timer = QTimer(self, interval=3000, timeout=self.poll_pc2)
        self.pc2_timer.start()
        self.update_ui()

    # ------------------------------------------------------------------
    # Settings
    # ------------------------------------------------------------------
    def load_settings(self):
        try:
            with open(SETTINGS_PATH) as f:
                return merge(DEFAULT_SETTINGS, json.load(f))
        except (OSError, ValueError):
            return copy.deepcopy(DEFAULT_SETTINGS)

    def save_settings(self):
        self._read_settings_widgets()
        with open(SETTINGS_PATH, "w") as f:
            json.dump(self.settings, f, indent=2, ensure_ascii=False)

    def _read_settings_widgets(self):
        conn = self.settings["connection"]
        conn["host"] = self.host_edit.text().strip()
        conn["port"] = self.port_spin.value()
        conn["user"] = self.user_edit.text().strip()
        conn["key_file"] = self.key_edit.text().strip()
        self.settings["thor"]["client"]["instruction"] = self.instr_edit.text().strip()
        for (root, path), (kind, widget) in self.setting_widgets.items():
            if kind == "str":
                value = widget.text().strip()
            elif kind == "bool":
                value = widget.isChecked()
            elif kind == "int":
                value = widget.value()
            else:
                value = widget.currentText()
            set_path(self.settings[root], path, value)

    def _thor(self):
        return self.settings["thor"]

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build_top(self):
        top = QHBoxLayout()
        box = QGroupBox("Connect to Thor (SSH)")
        row = QHBoxLayout(box)
        conn = self.settings["connection"]
        self.host_edit = QLineEdit(conn["host"])
        self.host_edit.setPlaceholderText("Thor IP")
        self.port_spin = QSpinBox()
        self.port_spin.setRange(1, 65535)
        self.port_spin.setValue(int(conn["port"]))
        self.user_edit = QLineEdit(conn["user"])
        self.user_edit.setFixedWidth(110)
        self.key_edit = QLineEdit(conn["key_file"])
        self.key_edit.setPlaceholderText("Private key (empty = default keys / ssh-agent)")
        key_btn = QPushButton("…")
        key_btn.setFixedWidth(30)
        key_btn.clicked.connect(self._pick_key)
        self.pass_edit = QLineEdit()
        self.pass_edit.setEchoMode(QLineEdit.Password)
        self.pass_edit.setPlaceholderText("Password (optional, not saved)")
        self.pass_edit.setFixedWidth(190)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.on_connect)
        self.conn_label = QLabel("Not connected")
        for w in (
            QLabel("Host"),
            self.host_edit,
            QLabel("Port"),
            self.port_spin,
            QLabel("User"),
            self.user_edit,
            self.key_edit,
            key_btn,
            self.pass_edit,
            self.connect_btn,
            self.conn_label,
        ):
            row.addWidget(w)
        top.addWidget(box, 1)

        self.estop_btn = QPushButton("E-STOP (O)\nF12")
        self.estop_btn.setMinimumSize(190, 76)
        self.estop_btn.clicked.connect(self.on_estop)
        self.estop_btn.setToolTip(
            "Sends O to the controller: it sends a damping command and exits. The robot goes limp and falls "
            "unless supported. The policy client is stopped as well.\n"
            "This does not replace the hardware e-stop."
        )
        top.addWidget(self.estop_btn)
        return top

    def _pick_key(self):
        path, _ = QFileDialog.getOpenFileName(self, "Choose SSH private key", os.path.expanduser("~/.ssh"))
        if path:
            self.key_edit.setText(path)

    def _build_steps(self):
        wrap = QWidget()
        col = QVBoxLayout(wrap)
        col.setSpacing(8)
        self.thor_ip_label = QLabel("Thor: —")
        self.thor_ip_label.setStyleSheet("font-size:13px;")
        self.thor_ip_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        col.addWidget(self.thor_ip_label)

        self.row_net = StepRow(1, "Robot network")
        self.net_btn = self.row_net.add_button("Configure interface", self.on_net_up)
        self.row_dex1 = StepRow(2, "Dex1 grippers (gripper service on PC2)")
        self.dex1_svc_start = self.row_dex1.add_button(
            "Start service", self.on_dex1_service_start, "SSH to PC2 through Thor and start the gripper server"
        )
        self.dex1_svc_stop = self.row_dex1.add_button("Stop service", self.on_dex1_service_stop)
        self.dex1_check = self.row_dex1.add_button(
            "Check", lambda: self.start("dex1_monitor"), "Listen to rt/dex1/{left,right}/state on the robot network"
        )
        self.row_cam = StepRow(3, "Camera")
        self.cam_start = self.row_cam.add_button("Start", lambda: self.start("camera"))
        self.cam_stop = self.row_cam.add_button("Stop", lambda: self.stop("camera"))
        self.row_server = StepRow(4, "Psi-0 policy server")
        self.server_start = self.row_server.add_button("Start", lambda: self.start("policy_server"))
        self.server_stop = self.row_server.add_button("Stop", self.on_stop_server)
        self.row_ctrl = StepRow(5, "Controller (SONIC whole-body)")
        self.ctrl_start = self.row_ctrl.add_button("Start", self.on_start_controller)
        self.ctrl_confirm = self.row_ctrl.add_button(
            "Confirm deploy", self.on_confirm_deploy, "Answers Y to deploy.sh's 'Proceed with deployment?' prompt"
        )
        self.ctrl_stand = self.row_ctrl.add_button(
            "Stand up",
            self.on_stand_up,
            "Start control: the robot leaves its default pose and the planner keeps it standing "
            "(like ']' in the official flow). The policy does not run yet.",
        )
        self.ctrl_stop = self.row_ctrl.add_button("Stop", self.on_stop_controller)
        self.row_policy = StepRow(6, "Policy")
        self.policy_start = self.row_policy.add_button(
            "▶ Start policy",
            self.on_start_policy,
            "The robot follows Psi-0 from the next action (like Enter in the official flow); also resumes after Hold",
        )
        self.policy_hold = self.row_policy.add_button(
            "Hold (F9)", self.on_hold, "The planner keeps the robot standing; policy actions are ignored"
        )
        self.policy_stop = self.row_policy.add_button(
            "Stop policy", self.on_stop_policy, "Stops the client; once in control it sends stop: the robot goes limp"
        )

        instr_row = QHBoxLayout()
        instr_row.addWidget(QLabel("Instruction"))
        self.instr_edit = QLineEdit(self._thor()["client"]["instruction"])
        self.instr_edit.setPlaceholderText("Task text exactly as in the training data")
        self.instr_edit.setToolTip(
            "Used when the policy client starts (at Stand up); stop the policy and stand up again to change it"
        )
        instr_row.addWidget(self.instr_edit, 1)
        self.row_policy.extra.addLayout(instr_row)

        self.rows = (self.row_net, self.row_dex1, self.row_cam, self.row_server, self.row_ctrl, self.row_policy)
        for r in self.rows:
            col.addWidget(r)
        col.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(wrap)
        return scroll

    def _build_logs(self):
        w = QWidget()
        col = QVBoxLayout(w)
        row = QHBoxLayout()
        self.log_combo = QComboBox()
        for key, title in [
            ("policy_client", "Policy client"),
            ("policy_server", "Policy server"),
            ("controller", "Controller"),
            ("camera", "Camera"),
            ("dex1_monitor", "Dex1 monitor"),
        ]:
            self.log_combo.addItem(title, key)
        self.log_combo.currentIndexChanged.connect(lambda: self.poll_logs(force=True))
        self.log_follow = QCheckBox("Auto-refresh")
        self.log_follow.setChecked(True)
        self.log_quiet = QCheckBox("Hide per-step lines")
        self.log_quiet.setChecked(True)
        self.log_quiet.setToolTip("Hides the lines printed for every action / observation (they stay in the log file)")
        self.log_quiet.stateChanged.connect(lambda: self.poll_logs(force=True))
        self.log_path_label = QLabel()
        self.log_path_label.setStyleSheet("color:#5f6368;")
        self.log_path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        row.addWidget(self.log_combo)
        row.addWidget(self.log_follow)
        row.addWidget(self.log_quiet)
        row.addWidget(self.log_path_label, 1)
        col.addLayout(row)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setLineWrapMode(QPlainTextEdit.NoWrap)
        font = QFont("Monospace")
        font.setStyleHint(QFont.TypeWriter)
        self.log_view.setFont(font)
        col.addWidget(self.log_view, 1)
        return w

    def _build_preview(self):
        w = QWidget()
        col = QVBoxLayout(w)
        row = QHBoxLayout()
        self.preview_btn = QPushButton("Start preview")
        self.preview_btn.clicked.connect(self.toggle_preview)
        self.preview_info = QLabel(
            "Shows the Thor camera server (port 5555) over SSH at about 8 fps. Check that the view matches "
            "the training data (camera mount and pitch)."
        )
        self.preview_info.setWordWrap(True)
        self.preview_info.setStyleSheet("color:#5f6368;")
        row.addWidget(self.preview_btn)
        row.addWidget(self.preview_info, 1)
        col.addLayout(row)
        self.preview_label = QLabel("No preview")
        self.preview_label.setAlignment(Qt.AlignCenter)
        self.preview_label.setMinimumSize(320, 240)
        self.preview_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.preview_label.setStyleSheet("background:#202124; color:#bdc1c6;")
        col.addWidget(self.preview_label, 1)
        return w

    def _build_settings(self):
        inner = QWidget()
        col = QVBoxLayout(inner)
        specs = [("thor", group) for group in SETTINGS_SPEC] + [("pc2", group) for group in PC2_SETTINGS_SPEC]
        for root, (title, fields) in specs:
            box = QGroupBox(title)
            form = QFormLayout(box)
            for path, label, kind in fields:
                value = get_path(self.settings[root], path)
                if kind in ("str", "password"):
                    widget = QLineEdit(str(value))
                    if kind == "password":
                        widget.setEchoMode(QLineEdit.Password)
                    key = "str"
                elif kind == "bool":
                    widget = QCheckBox()
                    widget.setChecked(bool(value))
                    key = "bool"
                elif kind[0] == "int":
                    widget = QSpinBox()
                    widget.setRange(kind[1], kind[2])
                    widget.setValue(int(value))
                    key = "int"
                else:
                    widget = QComboBox()
                    widget.addItems(kind[1])
                    widget.setCurrentText(str(value))
                    key = "choice"
                self.setting_widgets[(root, path)] = (key, widget)
                form.addRow(label, widget)
            col.addWidget(box)
        note = QLabel(
            "Settings are saved on this PC in %s and copied to Thor (~/.sonic_teleop/deploy_config.json) before each "
            "component starts. Changes apply to components started afterwards; restart running components to "
            "apply them." % SETTINGS_PATH
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#5f6368;")
        col.addWidget(note)
        save = QPushButton("Save settings")
        save.clicked.connect(self.on_save_settings)
        col.addWidget(save)
        col.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(inner)
        return scroll

    # ------------------------------------------------------------------
    # Worker plumbing
    # ------------------------------------------------------------------
    def submit(self, fn, on_done=None):
        def task():
            try:
                result, error = fn(), None
            except Exception as e:  # delivered to the GUI thread
                result, error = None, e
            self.bridge.done.emit(on_done, result, error)

        self.pool.submit(task)

    def _dispatch(self, callback, result, error):
        if callback:
            callback(result, error)
        elif error:
            self.show_error(str(error))

    def show_error(self, text):
        self.statusBar().showMessage("Error: " + text.splitlines()[0], 15000)
        QMessageBox.warning(self, "Action failed", text)

    def notify(self, text):
        self.statusBar().showMessage(text, 8000)

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------
    def on_connect(self):
        if self.want_connected:
            self.want_connected = False
            self.stop_preview()
            self.remote.close()
            self.status = None
            self.pc2_state = None
            self.update_ui()
            return
        self.save_settings()
        self.password = self.pass_edit.text()
        self.pass_edit.clear()
        self.want_connected = True
        self.connect_btn.setEnabled(False)
        self.conn_label.setText("Connecting…")
        self._do_connect(first=True)

    def _do_connect(self, first=False):
        conn = self.settings["connection"]
        thor_cfg = copy.deepcopy(self._thor())

        def work():
            self.remote.connect(conn["host"], conn["port"], conn["user"], conn["key_file"], self.password)
            self.remote.write_config(thor_cfg)
            return True

        def done(_, error):
            self._reconnecting = False
            self.connect_btn.setEnabled(True)
            if error:
                if first:
                    self.want_connected = False
                    self.show_error("Cannot connect to %s: %s" % (conn["host"], error))
                self.update_ui()
                return
            self.notify("Connected to %s" % self.remote.target)
            self.poll_status()
            self.update_ui()

        self.submit(work, done)

    def try_reconnect(self):
        if self.want_connected and not self.remote.connected and not self._reconnecting:
            self._reconnecting = True
            self.conn_label.setText("Reconnecting…")
            self._do_connect()

    # ------------------------------------------------------------------
    # Status polling
    # ------------------------------------------------------------------
    def poll_status(self):
        if not self.remote.connected or self._status_busy:
            if self.want_connected and not self.remote.connected:
                self.update_ui()
            return
        self._status_busy = True
        t0 = time.time()

        def done(result, error):
            self._status_busy = False
            if error:
                self.status = None
                if not self.remote.connected:
                    self.remote.close()
                    self.pc2_state = None
                else:
                    self.notify("Status query failed: %s" % error)
            else:
                self.status = result
                self.conn_label.setText("Connected to %s · %d ms" % (self.remote.target, (time.time() - t0) * 1000))
                self._maybe_auto_confirm()
            self.update_ui()

        self.submit(lambda: self.remote.ctl("status", timeout=8), done)

    def comp(self, name):
        if not self.status:
            return {"running": False, "window": False, "phase": "off", "exit_code": None, "log": ""}
        return self.status["components"][name]

    def update_ui(self):
        connected = self.remote.connected
        s = self.status if connected else None
        self.connect_btn.setText("Disconnect" if self.want_connected else "Connect")
        for w in (self.host_edit, self.port_spin, self.user_edit, self.key_edit, self.pass_edit):
            w.setEnabled(not self.want_connected)
        if not self.want_connected:
            self.conn_label.setText("Not connected")

        # Banner and e-stop availability
        if self.want_connected and not connected:
            self.banner.setText(
                "⚠ SSH connection to Thor lost: the e-stop on this PC is unavailable! Processes on Thor keep "
                "running. Use the hardware e-stop. Reconnecting…"
            )
            self.banner.setStyleSheet("background:#d93025; color:white; padding:8px; font-weight:bold;")
            self.banner.setVisible(True)
        elif s and self.comp("controller")["running"] and not s["net"]["carrier"]:
            self.banner.setText("⚠ The controller is running, but the robot interface has no link.")
            self.banner.setStyleSheet("background:#f29900; color:black; padding:8px; font-weight:bold;")
            self.banner.setVisible(True)
        elif s and s.get("teleop_running"):
            self.banner.setText(
                "⚠ Teleop components are running (%s). Stop them in the teleop console before starting the "
                "policy: the PICO stream drives the same controller port." % ", ".join(s["teleop_running"])
            )
            self.banner.setStyleSheet("background:#f29900; color:black; padding:8px; font-weight:bold;")
            self.banner.setVisible(True)
        else:
            self.banner.setVisible(False)
        self.estop_btn.setEnabled(connected)
        self.estop_btn.setStyleSheet(
            "QPushButton{background:#d93025;color:white;font-size:20px;font-weight:bold;border-radius:8px;}"
            "QPushButton:pressed{background:#a50e0e;}"
            "QPushButton:disabled{background:#9aa0a6;color:#e8eaed;}"
        )
        self.estop_btn.setText("E-STOP (O)\nF12" if connected else "E-STOP unavailable\n(not connected)")

        enabled = connected and s is not None
        for btn in (
            self.net_btn,
            self.dex1_svc_start,
            self.dex1_svc_stop,
            self.dex1_check,
            self.cam_start,
            self.cam_stop,
            self.server_start,
            self.server_stop,
            self.ctrl_start,
            self.ctrl_confirm,
            self.ctrl_stand,
            self.ctrl_stop,
            self.policy_start,
            self.policy_hold,
            self.policy_stop,
            self.stop_all_btn,
        ):
            btn.setEnabled(enabled)
        if not enabled:
            for row in self.rows:
                row.set_state("off", "—")
            self.thor_ip_label.setText("Thor: —")
            return

        self._update_net(s)
        self._update_dex1(s)
        self._update_camera(s)
        self._update_server(s)
        self._update_controller(s)
        self._update_policy(s)

    def _exited_text(self, c):
        return "Exited (code %s), see the log" % c["exit_code"]

    def _update_net(self, s):
        self.thor_ip_label.setText("Thor: <b>%s</b> · %s" % (s["host"], ", ".join(a["cidr"] for a in s["ips"])))
        n = s["net"]
        if not n["exists"]:
            self.row_net.set_state("error", "Interface %s does not exist; change it under Settings" % n["iface"])
        elif not n["carrier"]:
            self.row_net.set_state("error", "%s has no link (check the cable and robot power)" % n["iface"])
        elif not n["ipv4"]:
            self.row_net.set_state("busy", "%s has a link but no IP address: click Configure interface" % n["iface"])
        elif n["robot_ping"] is False:
            self.row_net.set_state(
                "busy", "%s · %s · robot %s not responding" % (n["iface"], ", ".join(n["ipv4"]), n["robot_ip"])
            )
        else:
            self.row_net.set_state(
                "ok", "%s · %s · robot %s reachable" % (n["iface"], ", ".join(n["ipv4"]), n["robot_ip"])
            )
        self.net_btn.setEnabled(n["exists"])

    def _dex1_fresh(self, side):
        v = ((self.status or {}).get("dex1") or {}).get(side)
        return bool(v) and v["age"] < DEX1_FRESH_S

    def _dex1_ok(self):
        return self._dex1_fresh("left") and self._dex1_fresh("right")

    def _pc2_running(self):
        return bool(self.pc2_state and self.pc2_state.get("running"))

    def _update_dex1(self, s):
        hand = self._thor()["controller"]["hand_type"]
        c = self.comp("dex1_monitor")
        d = s.get("dex1") or {}
        svc = self.pc2_state
        if hand != "dex1":
            self.row_dex1.set_state("off", "Not used (hand type: %s)" % hand)
            for btn in (self.dex1_svc_start, self.dex1_svc_stop, self.dex1_check):
                btn.setEnabled(False)
            return

        if svc is None and not s["net"]["carrier"]:
            svc_text = "Service on PC2: unknown (robot interface has no link)"
        elif svc is None and not self.settings["pc2"].get("password") and not self._pc2_password:
            svc_text = "Service on PC2: not checked (no PC2 password saved; Start service asks for it)"
        elif svc is None:
            svc_text = "Service on PC2: checking…"
        elif svc.get("error"):
            svc_text = "PC2: %s" % svc["error"]
        elif svc["running"]:
            svc_text = "Service on PC2: running (pid %s)" % ", ".join(str(p["pid"]) for p in svc["processes"])
        else:
            svc_text = "Service on PC2: not running. Click Start service."

        if c["running"]:
            parts = []
            for side in ("left", "right"):
                v = d.get(side)
                if not v:
                    parts.append("%s: no data" % side)
                elif v["age"] >= DEX1_FRESH_S:
                    parts.append("%s: stale (%.0f s)" % (side, v["age"]))
                else:
                    parts.append("%s: q=%s" % (side, "?" if v["q"] is None else "%.2f" % v["q"]))
            state_text = "Gripper state: " + " · ".join(parts)
            if not self._dex1_ok():
                state_text += " (the grippers will not move, and the policy sees gripper state 0)"
        elif c["window"]:
            state_text = "Gripper state check " + self._exited_text(c).lower()
        else:
            state_text = "Gripper state: not checked (starts with the controller, or click Check)"

        if self._pc2_running() and self._dex1_ok():
            color = "ok"
        elif (svc and (svc.get("error") or not svc["running"])) or (c["running"] and not self._dex1_ok()):
            color = "error"
        else:
            color = "busy"
        self.row_dex1.set_state(color, svc_text + "\n" + state_text)
        self.dex1_svc_start.setEnabled(s["net"]["carrier"] and not self._pc2_running() and not self._pc2_busy)
        self.dex1_svc_stop.setEnabled(self._pc2_running() and not self._pc2_busy)
        self.dex1_check.setEnabled(not c["running"])

    def _camera_local(self):
        return self._thor()["camera"]["host"] in ("127.0.0.1", "localhost")

    def _update_camera(self, s):
        c = self.comp("camera")
        cams = ", ".join(s["cameras"]) or "no ZED / OAK detected"
        if not self._camera_local():
            self.row_cam.set_state(
                "info", "Camera server runs on %s (not managed by this console)" % self._thor()["camera"]["host"]
            )
        elif c["running"]:
            text = {
                "streaming": "Streaming (port %d)" % self._thor()["camera"]["port"],
                "retrying": "Initialization failed, retrying",
                "error": "Initialization failed",
            }.get(c["phase"], "Starting")
            self.row_cam.set_state("ok" if c["phase"] == "streaming" else "busy", "%s · %s" % (text, cams))
        elif c["window"]:
            self.row_cam.set_state("error", self._exited_text(c))
        else:
            self.row_cam.set_state("off", "Not running · detected: %s" % cams)
        self.cam_start.setEnabled(self._camera_local() and not c["running"])
        self.cam_stop.setEnabled(c["window"])

    def _update_server(self, s):
        c = self.comp("policy_server")
        ck = s.get("checkpoint") or {}
        where = "%s · step %s" % (ck.get("run_dir") or "(run directory not set)", ck.get("ckpt_step"))
        problems = c.get("problems") or []
        if c["running"]:
            color, text = SERVER_TEXT.get(c["phase"], ("busy", c["phase"]))
            if c.get("latency_ms") is not None:
                text += " · inference %d ms" % c["latency_ms"]
            if c.get("trt") == "on":
                text += " · TensorRT"
            elif c.get("trt") == "fallback":
                color = "busy" if color == "ok" else color
                text += (
                    "\n⚠ TensorRT engine not used: this instruction's length differs from the engine's, so the "
                    "action head runs in PyTorch. Rebuild the engine with this instruction."
                )
            if c.get("over_budget"):
                color = "busy" if color == "ok" else color
                text += (
                    "\n⚠ Inference is slower than the RTC delay the model was trained with (max_delay); the server "
                    "clamps it, so motion may jump at chunk switches. Use MAXN power mode + jetson_clocks."
                )
        elif c["window"]:
            color, text = "error", self._exited_text(c)
        elif problems:
            color, text = "error", "Cannot start:\n• " + "\n• ".join(problems)
        else:
            color, text = "off", "Not running"
        self.row_server.set_state(color, "%s\n%s" % (text, where))
        self.server_start.setEnabled(not c["running"] and not problems)
        self.server_stop.setEnabled(c["window"])

    def _update_controller(self, s):
        c = self.comp("controller")
        if c["running"]:
            color, text = CONTROLLER_TEXT.get(c["phase"], ("busy", c["phase"]))
            if c["phase"] == "await_confirm" and self._auto_confirm:
                text = "Answering the deploy prompt automatically…"
        elif c["phase"] in CONTROLLER_TEXT:
            color, text = CONTROLLER_TEXT[c["phase"]]
            text += " (process exited)"
        elif c["window"]:
            color, text = "error", self._exited_text(c)
        elif s.get("controller_container"):
            color, text = "error", "A controller container (sonic-controller) not managed by a console is running"
        else:
            color, text = "off", "Not running"
        self.row_ctrl.set_state(color, text)
        self.ctrl_start.setEnabled(not c["running"] and not s.get("controller_container"))
        self.ctrl_confirm.setEnabled(c["running"] and c["phase"] == "await_confirm")
        self.ctrl_confirm.setStyleSheet("background:#f29900;font-weight:bold;" if self.ctrl_confirm.isEnabled() else "")
        cli = self.comp("policy_client")
        self.ctrl_stand.setEnabled(
            c["running"]
            and c["phase"] == "ready"
            and self.comp("policy_server")["phase"] in ("ready", "serving")
            and (not cli["running"] or cli["phase"] in ("starting", "standby"))
        )
        self.ctrl_stand.setStyleSheet(
            "background:#1a73e8;color:white;font-weight:bold;" if self.ctrl_stand.isEnabled() else ""
        )
        if c["running"] and c["phase"] == "ready" and self.comp("policy_server")["phase"] not in ("ready", "serving"):
            self.row_ctrl.set_state("ok", "Ready (default pose): start the policy server (step 4) before Stand up")
        self.ctrl_stop.setEnabled(c["window"])

    def _update_policy(self, s):
        c = self.comp("policy_client")
        if c["running"]:
            color, text = CLIENT_TEXT.get(c["phase"], ("busy", c["phase"]))
            if c["phase"] in ("streaming", "resuming") and c.get("action_hz"):
                text += " · %.1f actions/s" % c["action_hz"]
            if c["phase"] in ("standby", "standing", "holding") and c.get("link") in CLIENT_LINK_TEXT:
                text += " · " + CLIENT_LINK_TEXT[c["link"]]
        elif c["window"]:
            color, text = "error", self._exited_text(c) + " (if the robot was in control, the client sent stop: damping)"
        else:
            color, text = "off", "Not running: click Stand up in step 5"
        self.row_policy.set_state(color, text)
        self.policy_start.setEnabled(c["running"] and c["phase"] in ("standing", "holding"))
        self.policy_start.setText("▶ Resume policy" if c["phase"] == "holding" else "▶ Start policy")
        self.policy_start.setStyleSheet(
            "background:#1e8e3e;color:white;font-weight:bold;" if self.policy_start.isEnabled() else ""
        )
        self.policy_hold.setEnabled(c["running"] and c["phase"] in ("streaming", "resuming"))
        self.policy_stop.setEnabled(c["window"])

    # ------------------------------------------------------------------
    # Actions
    # ------------------------------------------------------------------
    def _thor_cfg(self):
        self.save_settings()
        return copy.deepcopy(self._thor())

    def start(self, name, then=None):
        cfg = self._thor_cfg()

        def work():
            self.remote.write_config(cfg)
            return self.remote.ctl("start", name, timeout=60)

        def done(result, error):
            if error:
                self.show_error("Could not start %s:\n%s" % (name, error))
            else:
                self.notify("Started %s" % name)
                if result.get("warning"):
                    self.show_error(result["warning"])
                if then:
                    then(result)
            self.poll_status()

        self.notify("Starting %s…" % name)
        self.submit(work, done)

    def stop(self, name):
        def done(result, error):
            if error:
                self.show_error("Could not stop %s: %s" % (name, error))
            elif not result.get("stopped"):
                self.show_error(result.get("note", "%s did not stop" % name))
            else:
                self.notify("Stopped %s %s" % (name, result.get("note", "")))
            self.poll_status()

        self.notify("Stopping %s…" % name)
        self.submit(lambda: self.remote.ctl("stop", name, timeout=40), done)

    def _ask(self, title, text, icon=QMessageBox.Warning):
        box = QMessageBox(icon, title, text, QMessageBox.Yes | QMessageBox.Cancel, self)
        box.setDefaultButton(QMessageBox.Cancel)
        return box.exec() == QMessageBox.Yes

    def on_stop_server(self):
        if self.comp("policy_client")["running"] and not self._ask(
            "Stop policy server",
            "The policy client is running. Without the server it loses its connection and sends stop: the "
            "robot goes limp.\n\nStop the server anyway?",
        ):
            return
        self.stop("policy_server")

    def on_start_controller(self):
        self._read_settings_widgets()  # use what the form shows, even if not saved yet
        s = self.status
        auto = self._thor()["controller"]["auto_confirm"]
        notes = []
        if not s["net"]["carrier"]:
            notes.append("• The robot interface has no link; the controller will wait for robot state.")
        if self._thor()["controller"]["hand_type"] == "dex1" and not self._pc2_running():
            notes.append("• The Dex1 gripper service on PC2 is not running (step 2); the grippers will not move.")
        if s.get("teleop_running"):
            notes.append("• Teleop components are running: %s." % ", ".join(s["teleop_running"]))
        text = "Runs deploy.sh in Docker on interface %s (input type zmq_manager).\n\n" % self._thor()["robot_iface"]
        if auto:
            text += (
                "The deploy.sh [Y/n] prompt will be answered automatically. As soon as the build finishes and "
                "robot state arrives, the robot moves to its default pose (about 3 s); the grippers close, "
                "then open. The policy does not run until you click Start policy.\n\n" + SAFETY_CHECKLIST
            )
        else:
            text += "It stops at the deploy prompt; the robot does not move until you click Confirm deploy."
        if notes:
            text += "\n\nNote:\n" + "\n".join(notes)
        if not self._ask("Start controller", text, QMessageBox.Warning if auto else QMessageBox.Question):
            return

        def started(result):
            if auto:
                self._auto_confirm = {
                    "log": os.path.basename(result.get("log", "")),
                    "deadline": time.time() + AUTO_CONFIRM_WINDOW_S,
                }
            self._show_log("controller")

        self.start("controller", then=started)

    def _maybe_auto_confirm(self):
        """Answer deploy.sh's prompt once, only for the controller run this console started."""
        ac = self._auto_confirm
        if not ac:
            return
        c = self.comp("controller")
        if time.time() > ac["deadline"]:
            self._auto_confirm = None
            return
        if os.path.basename(c.get("log", "")) != ac["log"]:
            return  # a status from before this run started; wait for a fresh one
        if c["window"] and not c["running"]:
            self._auto_confirm = None  # this run already exited
            return
        if c["running"] and c["phase"] == "await_confirm":
            self._auto_confirm = None

            def done(_, error):
                if error:
                    self.show_error("Could not answer the deploy prompt: %s\nClick Confirm deploy instead." % error)
                else:
                    self.notify("deploy.sh prompt answered (Y)")
                self.poll_status()

            self.submit(lambda: self.remote.ctl("confirm-deploy", timeout=10), done)

    def on_confirm_deploy(self):
        text = (
            "Start the deployment on the real robot?\n\nThe robot will immediately move to its default pose "
            "(about 3 s); the grippers close, then open.\n\n" + SAFETY_CHECKLIST + "\n\n"
            "Check the deployment configuration under Logs > Controller."
        )
        if not self._ask("Confirm deploy", text):
            return
        self._auto_confirm = None

        def done(_, error):
            if error:
                self.show_error(str(error))
            self.poll_status()

        self.submit(lambda: self.remote.ctl("confirm-deploy", timeout=10), done)

    def on_stop_controller(self):
        c = self.comp("controller")
        if c["running"] and not self._ask(
            "Stop controller",
            "Stopping sends O (e-stop): the controller sends a damping command and exits. The robot goes limp "
            "and falls unless supported.\n\nStop the controller?",
        ):
            return
        self._auto_confirm = None
        self.stop("controller")

    def on_stand_up(self):
        self._read_settings_widgets()
        instruction = self._thor()["client"]["instruction"]
        if not instruction:
            self.show_error("Enter the task instruction in step 6 first (the text the model was trained with).")
            return
        notes = []
        if self._camera_local() and self.comp("camera")["phase"] != "streaming":
            notes.append("• The camera is not streaming; the policy client cannot observe.")
        if self._thor()["controller"]["hand_type"] == "dex1" and not self._dex1_ok():
            notes.append("• No Dex1 gripper state: the grippers will not move and the policy sees gripper state 0.")
        text = (
            "The controller starts control: the robot leaves its default pose and the SONIC planner keeps it "
            "standing in place. The Psi-0 policy does not run yet (that is ▶ Start policy).\n\n"
            "Lower the robot until its feet are flat, but keep the gantry slightly taut.\n\n"
            "This also starts the policy client with the instruction «%s».\n\n" % instruction
        ) + SAFETY_CHECKLIST
        if notes:
            text += "\n\nNote:\n" + "\n".join(notes)
        if not self._ask("Stand up", text):
            return
        cfg = self._thor_cfg()
        self.ctrl_stand.setEnabled(False)

        def work():
            self.remote.write_config(cfg)
            return self.remote.ctl("stand", timeout=45)

        def done(result, error):
            if error:
                self.show_error("Could not stand up:\n%s" % error)
            else:
                self.notify("Standing: %s" % result.get("note", "the planner holds the robot"))
            self.poll_status()

        self.notify("Standing up (starting the policy client first)…")
        self._show_log("policy_client")
        self.submit(work, done)

    def on_start_policy(self):
        c = self.comp("policy_client")
        resuming = c["phase"] == "holding"
        text = (
            "Instruction: «%s» (set when the client started; to change it, stop the policy and stand up again)\n\n"
            "From the next action, the robot follows the Psi-0 policy.\n\n"
            "• Hold (F9): the planner keeps the robot standing; policy actions are ignored.\n"
            "• Stop policy: the client sends stop; the robot goes limp and the controller exits.\n"
            "• E-STOP (F12): the same, fastest path.\n\n" % self._thor()["client"]["instruction"]
        ) + SAFETY_CHECKLIST
        if not self._ask("Resume policy" if resuming else "Start policy", text):
            return
        self._client_cmd("go")

    def _client_cmd(self, action):
        def done(_, error):
            if error:
                self.show_error("Could not send %s: %s" % (action, error))
            else:
                self.notify("Sent %s to the policy client" % action)
            self.poll_status()

        self.submit(lambda: self.remote.ctl("client-cmd", action, timeout=8), done)

    def on_hold(self):
        if not (self.remote.connected and self.comp("policy_client")["running"]):
            return
        self._client_cmd("hold")

    def on_stop_policy(self):
        c = self.comp("policy_client")
        if c["running"] and c["phase"] not in ("starting", "standby") and not self._ask(
            "Stop policy",
            "Stopping the client sends stop to the controller: it sends a damping command and exits. The robot "
            "goes limp and falls unless supported.\n\nTo pause and keep the robot standing, use Hold instead.\n\n"
            "Stop the policy?",
        ):
            return
        self.stop("policy_client")

    def on_stop_all(self):
        if not self._ask(
            "Stop all",
            "Stops, in order: controller (sends O; the robot goes limp), policy client, policy server, camera, "
            "Dex1 monitor.\n\nMake sure the robot is supported.\n\nStop everything?",
        ):
            return
        self._auto_confirm = None

        def done(result, error):
            if error:
                self.show_error(str(error))
            else:
                problems = [
                    "%s: %s" % (k, v.get("note"))
                    for k, v in result.items()
                    if isinstance(v, dict) and not v.get("stopped", True)
                ]
                if problems:
                    self.show_error("\n".join(problems))
                else:
                    self.notify("Everything stopped")
            self.poll_status()

        self.notify("Stopping everything…")
        self.submit(lambda: self.remote.ctl("stop-all", timeout=120), done)

    def on_net_up(self):
        self._read_settings_widgets()
        t = self._thor()
        if not self._ask(
            "Configure interface",
            "Runs on Thor:\n\nsudo ip link set %s up\nsudo ip addr replace %s dev %s"
            % (t["robot_iface"], t["robot_local_cidr"], t["robot_iface"]),
            QMessageBox.Question,
        ):
            return
        self._net_up(t["robot_iface"], t["robot_local_cidr"], None)

    def _net_up(self, iface, cidr, password):
        def done(result, error):
            if error:
                self.show_error("Could not configure the interface: %s" % error)
            elif result.get("error") == "sudo_password_required":
                pw, ok = QInputDialog.getText(
                    self,
                    "sudo password required",
                    "sudo password for %s on Thor:" % self.settings["connection"]["user"],
                    QLineEdit.Password,
                )
                if ok and pw:
                    self._net_up(iface, cidr, pw)
            else:
                self.notify("Interface configured")
            self.poll_status()

        self.submit(lambda: self.remote.ctl("net-up", iface, cidr, timeout=20, sudo_password=password), done)

    def on_save_settings(self):
        cfg = self._thor_cfg()
        if self.remote.connected:
            self.submit(
                lambda: self.remote.write_config(cfg),
                lambda _, e: self.show_error(str(e)) if e else self.notify("Settings saved and copied to Thor"),
            )
        else:
            self.notify("Settings saved")

    # ------------------------------------------------------------------
    # Dex1 gripper service on PC2 (through Thor)
    # ------------------------------------------------------------------
    def _pc2_cfg(self, ask, read_form=True):
        """PC2 settings with a usable password, or None (asks once per session if allowed)."""
        if read_form:
            self._read_settings_widgets()
        cfg = copy.deepcopy(self.settings["pc2"])
        if not cfg.get("password"):
            cfg["password"] = self._pc2_password
        needs_password = cfg.get("use_sudo", True) or not cfg.get("key_file")
        if needs_password and not cfg["password"]:
            if not ask:
                return None
            pw, ok = QInputDialog.getText(
                self,
                "PC2 password",
                "Password for %s@%s (also used for sudo):" % (cfg["user"], cfg["host"]),
                QLineEdit.Password,
            )
            if not ok or not pw:
                return None
            self._pc2_password = cfg["password"] = pw
        return cfg

    def poll_pc2(self):
        s = self.status
        if self._pc2_busy or not self.remote.connected or not s:
            return
        if self._thor()["controller"]["hand_type"] != "dex1":
            return
        if not s["net"]["carrier"]:  # PC2 is unreachable; don't wait for SSH timeouts
            self.pc2_state = None
            return
        cfg = self._pc2_cfg(ask=False, read_form=False)
        if cfg is None:
            return
        self._pc2_busy = True

        def done(result, error):
            self._pc2_busy = False
            self.pc2_state = {"error": str(error)} if error else result
            self.update_ui()

        self.submit(lambda: self.remote.dex1_status(cfg), done)

    def on_dex1_service_start(self):
        cfg = self._pc2_cfg(ask=True)
        if cfg is None:
            return
        self._pc2_busy = True
        self.update_ui()

        def done(result, error):
            self._pc2_busy = False
            if error:
                self.pc2_state = {"error": str(error)}
                self.show_error("Could not start the Dex1 gripper service: %s" % error)
            else:
                self.pc2_state = {"running": True, "processes": result["processes"]}
                self.notify("Dex1 gripper service " + ("was already running" if not result["started"] else "started"))
                if not self.comp("dex1_monitor")["running"]:
                    self.start("dex1_monitor")  # confirm that gripper state reaches Thor
            self.update_ui()

        self.notify("Starting the Dex1 gripper service on PC2…")
        self.submit(lambda: self.remote.dex1_start(cfg), done)

    def on_dex1_service_stop(self):
        if not self._ask(
            "Stop Dex1 service",
            "Stop dex1_1_gripper_server on PC2? The grippers stop responding until it is started again.",
        ):
            return
        cfg = self._pc2_cfg(ask=True)
        if cfg is None:
            return
        self._pc2_busy = True
        self.update_ui()

        def done(result, error):
            self._pc2_busy = False
            if error:
                self.show_error("Could not stop the Dex1 gripper service: %s" % error)
            elif not result["stopped"]:
                self.show_error(result["note"])
            else:
                self.pc2_state = {"running": False, "processes": []}
                self.notify("Dex1 gripper service stopped")
            self.update_ui()

        self.notify("Stopping the Dex1 gripper service on PC2…")
        self.submit(lambda: self.remote.dex1_stop(cfg), done)

    # ------------------------------------------------------------------
    # Emergency stop
    # ------------------------------------------------------------------
    def on_estop(self):
        if not self.remote.connected:
            QMessageBox.critical(
                self,
                "E-stop unavailable",
                "Not connected to Thor: the e-stop on this PC is unavailable!\n\nUse the hardware e-stop now.",
            )
            return
        self._auto_confirm = None
        self.estop_btn.setText("Sending E-STOP…")

        def worker():
            try:
                t0 = time.time()
                try:
                    self.remote.fast_estop()
                    fast_error = None
                except Exception as e:
                    fast_error = e
                sent_ms = (time.time() - t0) * 1000
                # Confirm from the log (this also stops the policy client); resend via ctl if the fast path failed.
                args = ["estop", "--wait", "2"] if fast_error else ["estop", "--no-send", "--wait", "2"]
                result = self.remote.ctl(*args, timeout=8)
                result["sent_ms"] = sent_ms
                result["total_ms"] = (time.time() - t0) * 1000
                error = None
            except Exception as e:
                result, error = None, e
            self.bridge.done.emit(self._on_estop_done, result, error)

        threading.Thread(target=worker, daemon=True).start()

    def _on_estop_done(self, result, error):
        self.update_ui()
        if error:
            QMessageBox.critical(
                self,
                "E-stop failed",
                "Could not send the e-stop: %s\n\nUse the hardware e-stop now!" % error,
            )
        elif result.get("note") == "controller is not running":
            self.notify(
                "The controller is not running; nothing to stop"
                + ("; policy client stopped" if result.get("client_stopped") else "")
            )
        elif result.get("confirmed"):
            self.notify(
                "E-stop confirmed: sent in %.0f ms, confirmed in %.0f ms" % (result["sent_ms"], result["total_ms"])
            )
        else:
            QMessageBox.critical(
                self,
                "E-stop not confirmed",
                "O was sent, but the controller log did not show the e-stop within 2 s.\n\n"
                "Use the hardware e-stop now!",
            )
        self.poll_status()

    # ------------------------------------------------------------------
    # Logs
    # ------------------------------------------------------------------
    def _show_log(self, name):
        idx = self.log_combo.findData(name)
        if idx >= 0:
            self.log_combo.setCurrentIndex(idx)
        self.tabs.setCurrentIndex(0)

    def poll_logs(self, force=False):
        if not self.remote.connected or self._logs_busy or self.tabs.currentIndex() != 0:
            return
        if not force and not self.log_follow.isChecked():
            return
        name = self.log_combo.currentData()
        args = ["logs", name, "--lines", "400"] + (["--quiet"] if self.log_quiet.isChecked() else [])
        self._logs_busy = True

        def done(result, error):
            self._logs_busy = False
            if error or result.get("name") != self.log_combo.currentData():
                return
            self.log_path_label.setText(result.get("path") or "(no log yet)")
            text = "\n".join(result["lines"])
            if text == self.log_view.toPlainText():
                return
            bar = self.log_view.verticalScrollBar()
            at_bottom = bar.value() >= bar.maximum() - 4
            old = bar.value()
            self.log_view.setPlainText(text)
            bar.setValue(bar.maximum() if at_bottom else old)

        self.submit(lambda: self.remote.ctl(*args, timeout=10), done)

    # ------------------------------------------------------------------
    # Camera preview
    # ------------------------------------------------------------------
    def toggle_preview(self):
        if self._preview_chan:
            self.stop_preview()
            return
        if not self.remote.connected:
            self.show_error("Not connected")
            return
        try:
            chan = self.remote.open_preview(fps=8)
        except Exception as e:
            self.show_error("Could not open the preview: %s" % e)
            return
        self._preview_chan = chan
        self._preview_stop.clear()
        self._frames, self._frames_t0 = 0, time.time()
        self.preview_btn.setText("Stop preview")
        threading.Thread(target=self._preview_loop, args=(chan,), daemon=True).start()

    def _preview_loop(self, chan):
        reason = ""
        try:
            while not self._preview_stop.is_set():
                data, swap = read_preview_frame(chan)
                self.bridge.frame.emit(data, swap)
        except Exception as e:
            reason = "" if self._preview_stop.is_set() else str(e)
        self.bridge.preview_ended.emit(reason)

    def stop_preview(self):
        self._preview_stop.set()
        if self._preview_chan:
            try:
                self._preview_chan.close()
            except Exception:
                pass
        self._preview_chan = None
        self.preview_btn.setText("Start preview")

    def _on_preview_ended(self, reason):
        if self._preview_chan:
            self.stop_preview()
        if reason:
            self.preview_label.setText("Preview stopped: %s" % reason)

    def _on_frame(self, data, swap):
        if not data:
            self.preview_label.setPixmap(QPixmap())
            self.preview_label.setText("No image (is the camera server running?)")
            return
        image = QImage.fromData(data, "JPG")
        if image.isNull():
            return
        if swap:  # the camera server JPEG-encodes RGB arrays as if they were BGR
            image = image.rgbSwapped()
        self._frames += 1
        elapsed = time.time() - self._frames_t0
        if elapsed > 2:
            self.preview_info.setText("%d×%d · %.1f fps" % (image.width(), image.height(), self._frames / elapsed))
            self._frames, self._frames_t0 = 0, time.time()
        self.preview_label.setPixmap(
            QPixmap.fromImage(image).scaled(self.preview_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        )

    # ------------------------------------------------------------------
    def closeEvent(self, event):
        running = [n for n in ("controller", "policy_client") if self.status and self.comp(n)["running"]]
        if running and not self._ask(
            "Close console",
            "%s still running on Thor. After closing, the e-stop on this PC is unavailable (processes on Thor "
            "keep running).\n\nClose anyway?" % " and ".join(running),
        ):
            event.ignore()
            return
        self.save_settings()
        self.stop_preview()
        self.remote.close()
        self.pool.shutdown(wait=False, cancel_futures=True)
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("Psi-0 Deploy Console")
    window = Console()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
