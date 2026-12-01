# Psi-0 Deploy Console

A desktop app for your PC that deploys a fine-tuned Psi-0 checkpoint on the G1 through Thor over SSH:
robot interface, Dex1 gripper service, camera, Psi-0 policy server, SONIC controller and the policy
client, plus an e-stop, a hold button, logs and a camera preview. It is the deployment counterpart of
the teleop console in the SONIC repository used for recording (`~/Lly/GR00T-WholeBodyControl/teleop_console/`).

```
PC: deploy_console.py (GUI)
   │ SSH
   ▼
Thor: ~/.sonic_teleop/thor_deployctl.py (uploaded on every connect)
   └─ tmux session "sonic": camera / policy_server / controller / policy_client / dex1_monitor

camera (ZED, port 5555) ──► policy_client ──obs──► policy_server (Psi-0, port 8014)
controller ──state 5557──►        │      ◄──actions──┘
     ▲                            │
     └────── tokens + commands, port 5556 (zmq_manager)
```

Every process runs in the tmux session `sonic` on Thor, the same session and window names the teleop
console uses for the controller, camera and Dex1 monitor. Both consoles therefore see the same
processes, only one controller can run, and the e-stop works from either console. Closing the console
or losing Wi-Fi does not stop anything. Run `tmux attach -t sonic` on Thor to watch any window.

## Install (on your PC)

Python 3.9 or newer on Windows, Ubuntu, or macOS. Copy the `deploy_console/` folder to your PC, then:

```bash
cd deploy_console
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python deploy_console.py
```

## Requirements on Thor

Everything the teleop console needs (see `~/Lly/GR00T-WholeBodyControl/teleop_console/README.md`): SSH,
the Docker image, `.venv_teleop` and `.venv_camera` (with `pyzed`) in the SONIC repository
`~/Lly/GR00T-WholeBodyControl` (**Settings > Thor**). The controller, camera server and Dex1 monitor run
from that repository. In addition:

1. **The checkpoint run directory.** The policy server needs more than the weights. Copy these files
   from the training run, keeping this layout, and enter the directory under
   **Settings > Psi-0 policy server**:

   ```
   <run directory>/
   ├── argv.txt
   ├── run_config.json            # also holds the action/state normalization statistics
   └── checkpoints/ckpt_40000/model.safetensors
   ```

2. **The Psi0 code that trained the checkpoint.** A checkpoint must be served by the code version
   that trained it; the recipe name alone does not tell you which. Compare the `model` section of
   `run_config.json` with the code: if it has options such as `final_layer_norm`, `qk_norm` or
   `state_as_action_token`, it was trained with `psi0-latest`, and the server is
   `src/psi/deploy/serve_psi0_sonic.py` (the default):

   ```bash
   cd ~/Psi0 && git switch psi0-latest
   ```

   The console refuses to start the server when `run_config.json` has model options the checked-out
   code does not know. The server runs with `~/Lly/Psi0/.venv-psi` (torch for Thor) and
   `PYTHONPATH=~/Psi0/src`, so the checked-out code is used instead of the copy installed in that venv.

3. **The patched policy client.** `~/Psi0/third_party/GR00T-WholeBodyControl/psi_rtc_sonic_client.py`
   needs the `--command-mode stream` and `--camera-type composed` options; the console refuses to start
   an unpatched client. It also needs `websocket-client`:

   ```bash
   uv pip install --python ~/Lly/GR00T-WholeBodyControl/.venv_teleop/bin/python websocket-client
   ```

The console checks all of this before starting a component and lists what is missing.

### Keep the controller and camera identical to the recording setup

The policy predicts the SONIC encoder's motion tokens and was trained on the recorded camera view.
The controller model (`policy/sonic_v1_1/model`), hand type (`dex1`), gains, camera type (`zed`) and
the camera's mount and pitch must match the data collection. The defaults match the teleop console.
Use **Camera preview** to compare the view with the training videos.

## Workflow

1. **Connect**: enter the Thor IP and user, click **Connect**.
2. **Robot network**: with the cable connected and the robot powered on, click **Configure interface**.
3. **Dex1 grippers**: click **Start service** (before the controller).
4. **Camera**: click **Start**. Check **Camera preview**.
5. **Psi-0 policy server**: click **Start**. Loading takes about a minute; the row turns green when the
   server listens.
6. **Controller**: hang the robot on the gantry, click **Start** and confirm. When the row says
   **Ready**, the robot is in its default pose.
7. **Instruction**: in the Policy row, enter the task text exactly as in the training data. It is used
   when the policy client starts at the next step.
8. **Stand up** (Controller row): lower the robot until the feet are flat but keep the gantry slightly
   taut, click **Stand up** and confirm. The console starts the policy client in standby, then starts
   control: the robot leaves its default pose and the SONIC planner keeps it standing. The policy does
   not drive the robot yet. This is the `]` step of the official flow.
9. **▶ Start policy** (Policy row): the robot follows Psi-0 from the next action. This is the Enter
   step of the official flow. The row shows the action rate and the server row shows the inference
   latency.
10. **Finish**: click **Hold**, support the robot, then **Stop all**.

The official Psi0 Dex1 flow (`real/SONIC/DEPLOYMENT.md`: controller with `--input-type zmq`, `]`, then
Enter) uses `policy/release` and a dense virtual hand14 for Dex1. Data recorded with the teleop console
uses `policy/sonic_v1_1` and the controller's Dex1 mapping (gripper position in hand slot 4), so this
console keeps the recording controller (`zmq_manager`) and sends the same two steps as commands.

## Hold, stop and e-stop

| Action | What happens |
|---|---|
| **Stand up** | Starts control in planner mode: the robot stands in place, no policy actions. |
| **Hold** (F9) | The client switches the controller back to planner mode and stops sending policy actions. The robot keeps standing; inference continues. **▶ Resume policy** hands control back to the policy. |
| **Stop policy** | The client exits. If the robot was in control, it sends `stop`: the controller sends a damping command and exits. **The robot goes limp and falls unless supported.** Stopping before Stand up sends nothing; the controller keeps the default pose. |
| **E-STOP** (F12) | Sends `O` to the controller (damping, then exit), checks its log for the stop, and stops the policy client. If the stop is not confirmed within 2 s, the console shows an alarm. |

The PC e-stop goes through Wi-Fi, SSH and the controller process. It is a backup and **does not
replace** the hardware e-stop. When SSH drops, a red banner appears and the button is disabled.

If the camera stops delivering fresh images (the newest is older than 0.5 s) or sending observations fails, the
client switches to **Hold** by itself, because the server would otherwise keep acting on its last
observation. **Resume** is then refused; stop the policy, fix the cause, and start it again. If the
policy server dies, the client loses its connection and exits, which sends `stop`: the robot goes limp.
Keep the robot on the gantry.

## Optional: TensorRT for the action head

The action head (the denoiser that runs 8 times per inference) can run as a TensorRT engine. On Thor
this cut the model inference from about 127 to 97 ms. Build the engine once per checkpoint and
instruction, on Thor, with the TensorRT that is installed in the policy venv:

```bash
uv pip install --python ~/Lly/Psi0/.venv-psi/bin/python "tensorrt-cu13==10.16.*" onnx   # once
cd ~/Psi0
PYTHONPATH=src ~/Lly/Psi0/.venv-psi/bin/python -m psi.deploy.trt_action_head \
  --run-dir <run directory> --ckpt-step 40000 --instruction "<the instruction you deploy with>"
```

It takes about a minute, writes `<run directory>/trt/action_head_ckpt<step>_seq<N>_trt<version>.plan`
plus a `.json`, and prints a comparison with PyTorch. Enter the `.plan` path under **Settings > Psi-0
policy server > TensorRT action-head engine** and restart the policy server; its row then shows
**TensorRT**.

- The server refuses an engine built from another checkpoint or step.
- The engine is built for one VLM sequence length, which depends on the instruction's length. With
  another instruction the server runs the action head in PyTorch and the row shows a warning; rebuild
  the engine with that instruction.
- Clear the setting to go back to PyTorch.

## Running alongside the teleop console

Do not run the PICO stream during deployment: it sends controller commands on the same port (5556).
The deploy console shows a banner and refuses to start the policy while it runs. The controller,
camera and Dex1 monitor are shared: one started from either console is visible and controllable from
the other.

## Files

| File | Purpose |
|---|---|
| `deploy_console.py` | GUI (PySide6) |
| `remote.py` | SSH link (paramiko), same as the teleop console's |
| `thor_deployctl.py` | Thor-side control script, standard library only. Also usable on Thor: `python3 ~/Psi0/deploy_console/thor_deployctl.py status` |

Logs are in `~/.sonic_teleop/logs/` on Thor (a new file per start). The console's settings are saved on
the PC in `~/.psi_deploy_console.json` and copied to Thor as `~/.sonic_teleop/deploy_config.json`.
