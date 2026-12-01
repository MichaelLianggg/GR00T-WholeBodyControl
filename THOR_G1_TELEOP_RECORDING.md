**Thor + physical G1: Docker, PICO teleoperation, and recording**

This guide uses one checkout throughout:

```text
/home/tracelab/Lly/GR00T-WholeBodyControl
```

Use this checkout consistently on the host and in Docker. The Thor launcher
mounts the repository containing the launcher, including its models and source.

| Component | Where it runs |
|---|---|
| G1 controller | CUDA 13 Docker container on Thor |
| XRoboToolkit PC Service | Thor host desktop |
| PICO Python streamer | Thor host, `.venv_teleop` |
| Camera server | Computer physically connected to the camera |
| Data recorder | Thor host, `.venv_data_collection` |

Checked on October 20, 2026: `~/TensorRT` contains TensorRT 10.13.3.9;
teleop dependency imports and the recorder's `--help` command pass. The full
controller build and its usage-only startup pass in the CUDA 13 image, with no
missing shared libraries. A standalone GPU check successfully creates a
TensorRT 10.13.3 builder in that image.
The complete robot/camera/recording sequence has not been validated end to end.
Camera type, camera-server IP, and robot Ethernet interface must match your hardware.

**1. One-time preparation — Thor host terminal**

Use the existing TensorRT 10.13 package. The project's
[installation guide](https://nvlabs.github.io/GR00T-WholeBodyControl/getting_started/installation_deploy.html)
requires this version for Thor. Your system-installed 10.16 package is a
different version.

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl
export TensorRT_ROOT="$HOME/TensorRT"

test -f "$TensorRT_ROOT/include/NvInferVersion.h"
test -f /opt/onnxruntime/lib/libonnxruntime.so

git lfs pull --include='gear_sonic_deploy/reference/example/**,gear_sonic_deploy/thirdparty/unitree_sdk2/lib/aarch64/*,gear_sonic_deploy/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/*,gear_sonic_deploy/thirdparty/roboticsservice_1.0.0.0_arm64.deb,gear_sonic/data/robot_model/model_data/g1/**,external_dependencies/XRoboToolkit-PC-Service-Pybind_X86_and_ARM64/lib/aarch64/*' --exclude=''

file gear_sonic_deploy/thirdparty/unitree_sdk2/lib/aarch64/libunitree_sdk2.a
```

The last command must report `current ar archive`. `ASCII text` means the
library is still a Git LFS placeholder.

Your v1.1 models and planner are already present. If they are missing in a
fresh checkout, download them with:

```bash
.venv_teleop/bin/python download_from_hf.py --sonic-v1-1
```

This guide now uses the `sonic-v1.1-dex1` branch with `policy/sonic_v1_1`
and the motor-gain flags in that branch's Dex1 instructions.

Your `.venv_teleop` and `.venv_data_collection` currently exist. On a fresh setup,
the corresponding installers are:

```bash
# Run only for an environment that has not been installed.
bash install_scripts/install_pico.sh
bash install_scripts/install_data_collection.sh
```

The data-collection installer replaces an existing `.venv_data_collection`;
skip it during normal startup.

Install XRoboToolkit PC Service if `/opt/apps/roboticsservice/runService.sh`
does not exist:

```bash
sudo dpkg -i gear_sonic_deploy/thirdparty/roboticsservice_1.0.0.0_arm64.deb
```

**2. Open the corrected Thor Docker environment — host terminal**

Docker and the NVIDIA runtime must already be installed. The Thor launcher
uses CUDA 13.0 / Ubuntu 24.04 and mounts the full TensorRT 10.13.3 TAR directory,
including its builder resource library. It uses ZMQ without ROS2.

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl/gear_sonic_deploy
export TensorRT_ROOT="$HOME/TensorRT"
bash docker/run-thor-dev.sh
```

The first run builds `sonic-thor-dev:cuda13`. Every run opens a fresh container
with persistent named volumes for `build/` and `target/`. These volumes keep
container artifacts separate from host builds. The usual `run-ros2-dev.sh`
now delegates to this launcher when it detects Thor.

**3. Build — inside Docker**

```bash
cd /workspace/g1_deploy
cmake --build build -j4
ldd target/release/g1_deploy_onnx_ref
```

Check for a successful build and no `not found` libraries. TensorRT libraries
must resolve under `/opt/TensorRT/lib`. The launcher configures CMake with
Thor support, CUDA 13, and the correct TensorRT paths before opening the shell.
`deploy.sh` can then reuse this build directory.

For a build without opening an interactive shell, run on the host:

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl/gear_sonic_deploy
TensorRT_ROOT="$HOME/TensorRT" bash docker/run-thor-dev.sh --build-only
```

If TensorRT reports an incompatible serialized engine, move the affected
`.trt` cache to a backup location so it can be regenerated from ONNX.
Keep the `.onnx` files. Initial engine generation can take time.

**4. Connect the G1 Ethernet cable — Thor host, each session**

```bash
ip -brief link
ip -brief -4 address
```

Find the wired interface connected to the robot. It must have carrier; an
interface showing `NO-CARRIER` does not have a working Ethernet link.

The following example assumes the robot network is `192.168.123.0/24`, the
interface is `enP2p1s0`, and `192.168.123.200` is unused. Change these values
to match your setup. Skip address assignment if the correct address is
already configured. This manual address may need to be reapplied after reboot.

```bash
export ROBOT_IF=enP2p1s0
sudo ip link set "$ROBOT_IF" up
sudo ip addr replace 192.168.123.200/24 dev "$ROBOT_IF"
ip -brief -4 address show "$ROBOT_IF"
```

Run only one controller connected to the physical robot. Stop any simulation
or earlier controller before starting this session.

**5. Start PICO — host terminal A**

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl
bash install_scripts/start_pico_service.sh
ip -brief -4 address
```

In the PICO XRoboToolkit application, enter the Thor's current Wi-Fi address
as the PC Service IP. It was previously `192.168.50.209`; verify it each
session. PICO and Thor must be able to communicate on that network.
Complete headset/body-tracker calibration and check the service connection.

Then start the Python streamer in this terminal:

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pico_manager_thread_server.py --manager
```

Leave it running. It publishes on port 5556 and receives controller feedback
on port 5557. Docker uses host networking, so the default localhost addresses
work for these processes on the same Thor.

**6. Start the physical G1 controller — Docker terminal B**

Use the shell from step 2. For another session, repeat step 2 to open a new
container with the saved build and executable volumes.

This command selects SONIC v1.1 and Dex1-1 grippers on the `sonic-v1.1-dex1`
branch. It assumes the branch's calibrated gripper limits: q=5.1 open and
q=0 closed. Use the stock PICO streamer; do not simultaneously run Psi0's
separate Dex1 controller.

Inside Docker, replace `enP2p1s0` if your robot uses a different interface:

```bash
cd /workspace/g1_deploy
./deploy.sh \
  --cp policy/sonic_v1_1/model \
  --obs-config policy/sonic_v1_1/observation_config.yaml \
  --input-type zmq_manager \
  --output-type zmq \
  --hand-type dex1 \
  --motor-kp-scale 4,10=1.5 \
  --motor-kd-scale 4,10=1.5 \
  --default-motion neutral_kick_R_001__A543 \
  enP2p1s0
```

Verify the resolved Ethernet interface before confirming deployment. Wait for
`Init done`. Keep the controller terminal accessible for the `O` stop key.
Before engaging the policy, support the robot according to your hardware
procedure, clear its movement area, and have an operator ready to stop it.

Follow the project's
[PICO teleoperation sequence](https://nvlabs.github.io/GR00T-WholeBodyControl/tutorials/vr_wholebody_teleop.html):

1. Stand upright with feet together, upper arms at your sides, elbows bent
   90 degrees forward, and palms facing inward.
2. Press **A+B+X+Y** to engage the policy and perform initial calibration.
3. Align your body and arms with the robot, then press **A+X** for POSE tracking.
4. **A+X** again returns to planner mode; it is not the stop command.
5. Press **O** in the controller terminal, or **A+B+X+Y** while active, to stop.

**7. Start the camera server — camera computer, terminal C**

Recording needs a camera stream. This example uses an OAK camera, the
project's documented camera setup. Other camera types need their own driver
configuration.

On the computer physically connected to the camera, use its local repository
root. If that computer is this Thor:

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl

# One-time setup; follow the device-selection prompts.
bash install_scripts/install_camera_server.sh
```

If you configured its systemd service, start/check it with:

```bash
sudo systemctl start composed_camera_server.service
systemctl status composed_camera_server.service
```

If you chose manual operation, use the following instead of the service:

```bash
source .venv_camera/bin/activate
python -c 'import depthai as dai; print(dai.Device.getAllAvailableDevices())'

# Replace YOUR_CAMERA_MXID with the device ID printed above.
python -m gear_sonic.camera.composed_camera \
  --ego-view-camera oak \
  --ego-view-device-id YOUR_CAMERA_MXID \
  --port 5555
```

Run one camera server, either the service or the manual command.
The camera server's IP is the address of this computer, which may differ
from the robot's motor-control interface address.

**8. Start data recording — Thor host terminal D**

Keep the controller, PICO streamer, and camera server running.
Set `CAMERA_HOST` to `127.0.0.1` if the camera server runs on the Thor;
otherwise use the other camera computer's actual IP.

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl
source .venv_data_collection/bin/activate
export CAMERA_HOST=127.0.0.1

python gear_sonic/scripts/run_data_exporter.py \
  --task-prompt "pick up the cup" \
  --root-output-dir "$HOME/sonic_recordings" \
  --camera-host "$CAMERA_HOST" \
  --camera-port 5555 \
  --sonic-zmq-host 127.0.0.1 \
  --state-zmq-host 127.0.0.1
```

Change the task prompt to describe your task. The exporter receives robot
state/configuration on port 5557, PICO poses on 5556, and images on 5555.
Launching it prepares recording; start an episode with the PICO controls:

| PICO input | Recording action |
|---|---|
| Left Grip + A | Start an episode |
| Left Grip + A again | Stop and save the episode |
| Left Grip + B | Flag the episode as discarded for later filtering |

Wait for saving to complete. Datasets are stored in:

```text
/home/tracelab/sonic_recordings/<session-timestamp>/
```

These steps follow the project's
[data collection guide](https://nvlabs.github.io/GR00T-WholeBodyControl/tutorials/data_collection.html).

**9. Finish a session**

1. Stop and save the current episode with **Left Grip + A**; wait for completion.
2. Stop the robot policy using **O** in the controller terminal or the active
   policy's **A+B+X+Y** stop control. Support the robot according to its procedure.
3. End the recorder, streamer, and controller processes with `Ctrl+C` after
   saving and stopping the robot. Close PC Service when no longer needed.
4. End a manually started camera server with `Ctrl+C`. If it runs as a service
   and you want to stop it, use `sudo systemctl stop composed_camera_server.service`
   on the camera computer.
5. Type `exit` in the original Docker shell when finished. Docker keeps
   the named build volumes; the image retains its installed packages.

After one-time setup, repeat steps **4–9**. Rebuild only after controller code
or build dependencies change.

**10. Common problems**

| Symptom | What to check |
|---|---|
| `.venv_teleop/bin/activate` missing | Use the exact repository path at the top of this guide. |
| `No module named msgpack` | Activate `.venv_teleop` before starting the PICO streamer. |
| Unitree library reports `file format not recognized` | Fetch Git LFS files in the checkout actually mounted by Docker. |
| Container reports CUDA 12.4 or enables DLA | Open a new container with `bash docker/run-thor-dev.sh`. |
| Recorder waits for robot configuration | Check controller startup, `--output-type zmq`, host networking, and port 5557. |
| No images | Check camera server, its IP, camera connection, and port 5555. |
| PICO does not connect | Check PC Service and the current Thor Wi-Fi IP entered in PICO. |

For missing-library errors, use `ldd` inside the container as in step 3.
For recorder startup errors, check its environment without starting collection:

```bash
cd /home/tracelab/Lly/GR00T-WholeBodyControl
.venv_data_collection/bin/python gear_sonic/scripts/run_data_exporter.py --help
```
