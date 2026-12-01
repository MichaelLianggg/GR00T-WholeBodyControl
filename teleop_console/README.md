# SONIC Teleop Console

A desktop app for your PC that runs the whole G1 teleoperation and recording workflow on Thor
over SSH: robot interface, PICO service, PICO stream, controller, Dex1 gripper check, camera, and
recording, plus an e-stop, logs, camera preview, and a list of recorded sessions.

```
PC: teleop_console.py (GUI)
   │ SSH
   ▼
Thor: ~/.sonic_teleop/thor_teleopctl.py (uploaded on every connect)
   └─ tmux session "sonic": pico_service / streamer / controller / dex1_monitor / camera / recorder / keys
```

Every process runs in the tmux session `sonic` on Thor. Closing the console or losing Wi-Fi does not
stop anything. Run `tmux attach -t sonic` on Thor to watch or type into any window.

## Install (on your PC)

Python 3.9 or newer on Windows, Ubuntu, or macOS. Copy the `teleop_console/` folder to your PC, then:

```bash
cd teleop_console
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python teleop_console.py
```

## Requirements on Thor

Complete the one-time setup in `THOR_G1_TELEOP_RECORDING.md`: the Docker image is built;
`.venv_teleop`, `.venv_data_collection`, and `.venv_camera` (with `pyzed`) exist; PC Service is installed.

Also:

- SSH must be enabled on Thor. Key login is easiest: `ssh-copy-id tracelab@<Thor IP>`.
- Optional: configure the robot interface without a password. Otherwise the console asks for the sudo
  password when you click **Configure interface** (the password is not saved).

  ```bash
  echo 'tracelab ALL=(root) NOPASSWD: /usr/sbin/ip' | sudo tee /etc/sudoers.d/sonic-teleop
  ```

- For Dex1 grippers, the console starts `dex1_1_gripper_server` on the robot's PC2 (192.168.123.164)
  over SSH through Thor (Thor's sshd must allow TCP forwarding, which is the default). PC2 login and the
  start command are under **Settings > Dex1 gripper service**; the defaults are user `unitree`,
  `~/dex1_1_service/bin`, and `sudo ./dex1_1_gripper_server --network eth0`. No password is stored by
  default: the console asks for the PC2 password once per session (you can save it under Settings,
  in plain text on your PC). The service runs in the background without a log and keeps running when
  the console disconnects.

## Workflow

1. **Connect**: enter the Thor IP and user, click **Connect**.
2. **Robot network**: with the cable connected and the robot powered on, click **Configure interface**.
3. **PICO service**: click **Start** (runs headless), then enter the Thor IP shown in the console in
   XRoboToolkit on the PICO. The row turns green once the headset connects.
4. **PICO stream**: click **Start**.
5. **Controller**: hang the robot on the gantry, then click **Start** and confirm the safety dialog.
   The console answers the `deploy.sh` `[Y/n]` prompt for you (setting: *Answer the deploy.sh [Y/n]
   prompt automatically*). Once the build finishes and robot state arrives, the robot moves to its
   default pose in about 3 s. When the row says **Ready**, lower the robot until its feet are flat but
   keep the gantry slightly taut, then press A+B+X+Y on the PICO to start the policy. With the setting
   off, the controller waits until you click **Confirm deploy**.
6. **Dex1 grippers**: click **Start service** (best before starting the controller) to start the gripper
   server on PC2; the gripper state check then starts on Thor (or click **Check**). Green means the
   service runs and gripper state arrives. Red means the grippers will not move and gripper data would
   be recorded as 0. **Stop all** leaves the PC2 service running; use **Stop service** to stop it.
7. **Camera**: click **Start** (ZED by default). Use **Camera preview** to aim it.
8. **Recording**: enter the task prompt and click **Start**. Then use **Start episode / Stop and save
   episode** and **Discard episode**, or Left Grip + A / B on the PICO.
9. **Finish**: stop and save the current episode, raise the gantry, then click **Stop all**.

## E-stop

- The red button, or **F12**, sends `O` to the controller and checks the controller log for the stop.
  If it is not confirmed within 2 s, the console shows an alarm.
- `O` makes the controller send a damping command and exit: **the robot goes limp and falls unless
  supported**.
- The PC e-stop goes through Wi-Fi, SSH, and the controller process. It is a backup and **does not
  replace** PICO A+B+X+Y or the hardware e-stop. When SSH drops, a red banner appears and the button is
  disabled.

## Files

| File | Purpose |
|---|---|
| `teleop_console.py` | GUI (PySide6) |
| `remote.py` | SSH link (paramiko) |
| `thor_teleopctl.py` | Thor-side control script, standard library only. Also usable directly on Thor: `python3 teleop_console/thor_teleopctl.py status` |

Logs are in `~/.sonic_teleop/logs/` on Thor (a new file per start). Console settings are saved on the PC
in `~/.sonic_teleop_console.json`.
