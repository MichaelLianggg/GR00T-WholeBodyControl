import os
import sys
import time
import threading
import json
import signal
import struct
from collections import deque

import cv2
import numpy as np
import zmq
import msgpack
from websocket import WebSocketApp

# Add project root to sys.path so `gear_sonic` is importable regardless of cwd.
# This file lives at the repo root (next to the gear_sonic/ package).
_GROOT_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _GROOT_ROOT)
from gear_sonic.utils.teleop.zmq.zmq_planner_sender import (
    pack_pose_message,
    build_command_message,
)

# ---------------- Configuration ----------------
TASK_INSTRUCTION = "default/grasp_the_silver_bottle_and_pour_water_into_the_kettle"

# FSQ configuration (must match g1_sonic_client / encoder)
FSQ_MIN = -0.625
FSQ_MAX = 0.625
FSQ_STEP = 0.0625  # = 1/16


def fsq_quantize(continuous_value, fsq_min=FSQ_MIN, fsq_max=FSQ_MAX, fsq_step=FSQ_STEP):
    clipped = np.clip(continuous_value, fsq_min, fsq_max)
    quantized = np.round(clipped / fsq_step) * fsq_step
    quantized = np.clip(quantized, fsq_min, fsq_max)
    return quantized

# ---------------- Serialization utilities ----------------
from base64 import b64encode, b64decode
from numpy.lib.format import dtype_to_descr, descr_to_dtype


def numpy_serialize(o):
    if isinstance(o, (np.ndarray, np.generic)):
        data = o.data if o.flags["C_CONTIGUOUS"] else o.tobytes()
        return {
            "__numpy__": b64encode(data).decode(),
            "dtype": dtype_to_descr(o.dtype),
            "shape": o.shape,
        }
    raise TypeError(f"Object of type {o.__class__.__name__} is not JSON serializable")


def numpy_deserialize(dct):
    if "__numpy__" in dct:
        np_obj = np.frombuffer(b64decode(dct["__numpy__"]), descr_to_dtype(dct["dtype"]))
        return np_obj.reshape(dct["shape"]) if dct["shape"] else np_obj[0]
    return dct


def convert_numpy_in_dict(data, func):
    if isinstance(data, dict):
        if "__numpy__" in data:
            return func(data)
        return {key: convert_numpy_in_dict(value, func) for key, value in data.items()}
    elif isinstance(data, list):
        return [convert_numpy_in_dict(item, func) for item in data]
    elif isinstance(data, (np.ndarray, np.generic)):
        return func(data)
    else:
        return data


# ---------------- RSCamera ----------------
class RSCamera:
    def __init__(self, address="tcp://192.168.123.164:5558"):
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.connect(address)

    def get_frame(self):
        self.socket.send(b"get_frame")
        rgb_bytes, _, _ = self.socket.recv_multipart()
        rgb_array = np.frombuffer(rgb_bytes, np.uint8)
        rgb_image = cv2.imdecode(rgb_array, cv2.IMREAD_COLOR)
        return rgb_image


# ---------------- ComposedCamera (e.g. ZED) ----------------
class ComposedCamera:
    """Ego-view frames from the composed camera server (gear_sonic.camera.composed_camera).

    This is the same ZMQ PUB stream (default port 5555) that run_data_exporter.py records,
    so deploy-time frames get the exact preprocessing the training data had (for the ZED
    driver: rectified left view, 720p center-cropped to 4:3, resized to 640x480).
    get_frame() returns BGR, like RSCamera, because the caller converts BGR->RGB.
    """

    def __init__(self, host="localhost", port=5555, image_key="ego_view", timeout_s=5.0, stale_s=0.5):
        from gear_sonic.camera.composed_camera import ComposedCameraClientSensor

        self._sensor = ComposedCameraClientSensor(server_ip=host, port=port)
        self._image_key = image_key
        self._timeout_s = timeout_s
        self._stale_s = stale_s

    def get_frame(self):
        """Newest frame. Raises at once if the newest frame is older than stale_s, or after
        timeout_s if no frame has arrived at all (startup).

        The sensor hands back its cached message when nothing new arrived, so without the age
        check a dead camera server would feed the policy the same frozen image forever. Capture
        times are host-clock seconds, so a camera server on another machine needs synced clocks.
        """
        deadline = time.time() + self._timeout_s
        while True:
            msg = self._sensor.read()  # newest frame, or the cached one if none arrived
            if msg is not None and self._image_key in msg.get("images", {}):
                captured = msg.get("timestamps", {}).get(self._image_key)
                age = time.time() - captured if captured else 0.0
                if age > self._stale_s:
                    raise RuntimeError(
                        f"No fresh '{self._image_key}' image: the newest one is {age:.2f}s old "
                        f"(limit {self._stale_s}s); is the camera server still running?"
                    )
                rgb = msg["images"][self._image_key]
                return np.ascontiguousarray(rgb[..., ::-1])
            if time.time() > deadline:
                raise RuntimeError(
                    f"No fresh '{self._image_key}' image from the camera server within "
                    f"{self._timeout_s}s; check that it is running and reachable."
                )
            time.sleep(0.005)


# ---------------- RobotStateSubscriber ----------------
class RobotStateSubscriber:
    """Subscribe to robot state published by g1_deploy_onnx_ref on ZMQ PUB port."""

    def __init__(self, host="localhost", port=5557, topic="g1_debug", queue_size=30):
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.SUB)
        self._socket.connect(f"tcp://{host}:{port}")
        self._socket.setsockopt_string(zmq.SUBSCRIBE, topic)
        self._socket.setsockopt(zmq.RCVTIMEO, 100)  # 100ms timeout (for fast shutdown)
        self._socket.setsockopt(zmq.RCVHWM, 1)

        self._topic = topic
        self._lock = threading.Lock()
        self._state_queue = deque(maxlen=queue_size)
        self._running = True
        self._thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._thread.start()

    def _recv_loop(self):
        while self._running:
            try:
                msg = self._socket.recv()
            except zmq.Again:
                continue
            except zmq.ZMQError:
                break

            # Strip topic prefix
            topic_bytes = self._topic.encode("utf-8")
            if msg.startswith(topic_bytes):
                payload = msg[len(topic_bytes):]
            else:
                payload = msg

            try:
                state = msgpack.unpackb(payload, raw=False)
                with self._lock:
                    self._state_queue.append(state)
            except Exception as e:
                print(f"[StateSubscriber] Unpack error: {e}")

    def get_state(self):
        """Return the latest robot state dict, or None if queue is empty."""
        with self._lock:
            return self._state_queue[-1] if self._state_queue else None

    def get_all_states(self):
        """Return a list of all queued robot states, padded with earliest frame to reach queue_size."""
        with self._lock:
            if not self._state_queue:
                return []
            states = list(self._state_queue)
            if len(states) < self._state_queue.maxlen:
                earliest = states[0]
                padding = [earliest] * (self._state_queue.maxlen - len(states))
                return padding + states
            return states

    def get_state_queue(self):
        """Return a copy of the state queue (as deque)."""
        with self._lock:
            return deque(self._state_queue)

    def clear_states(self):
        """Clear all queued states."""
        with self._lock:
            self._state_queue.clear()

    def stop(self):
        self._running = False
        self._thread.join(timeout=0.5)
        self._socket.close(linger=0)
        self._context.term()


# ---------------- TokenPublisher ----------------
class TokenPublisher:
    """ZMQ publisher for token-only streaming (Protocol v4), same as g1_sonic_client."""

    def __init__(self, host="*", port=5556, topic="pose"):
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.PUB)
        self._socket.bind(f"tcp://{host}:{port}")
        self._topic = topic
        self._frame_index = 0
        # ZMQ sockets are not thread-safe; tokens come from the WebSocket thread and
        # hold/resume commands from the stdin thread.
        self._lock = threading.Lock()

    def send_command(self, start=False, stop=False, planner=False):
        msg = build_command_message(start=start, stop=stop, planner=planner)
        with self._lock:
            self._socket.send(msg)
        print(f"[TokenPublisher] Command: start={start} stop={stop} planner={planner}", flush=True)

    def publish_token(self, action):
        """
        Publish action token message (Protocol v4).

        Args:
            action: np.ndarray of shape (78,) — hand_joints(14) + token(64)
        """
        action = action.astype(np.float32).reshape(1, -1)
        pose_data = {
            "token_state": action[:, :64],       # (1, 64)
            "left_hand_joints": action[:, 64:71],    # (1, 7)
            "right_hand_joints": action[:, 71:78], # (1, 7)
        }
        msg = pack_pose_message(pose_data, topic=self._topic, version=4)
        with self._lock:
            self._socket.send(msg)
        self._frame_index += 1

    def stop(self):
        self._socket.close()
        self._context.term()

# ---------------- Global state ----------------
running = threading.Event()
running.set()


# ---------------- RTCWebSocketClient ----------------
class RTCWebSocketClient:
    def __init__(self, server_url, state_subscriber, camera, token_publisher, command_mode="planner",
                 state_format="stacked", wait_for_start=False):
        self.server_url = server_url
        self._running = True
        self._connected = threading.Event()
        self._ws = None
        self._send_lock = threading.Lock()
        self.start_time = time.time()

        self._state_sub = state_subscriber
        self._camera = camera
        self._token_publisher = token_publisher

        # command_mode "stream" follows the zmq_manager handshake used by the PICO streamer:
        # start in PLANNER mode (robot stands), then switch to STREAMED_MOTION once the first
        # token has been published; zmq_manager ignores pose-topic tokens in PLANNER mode.
        self._command_mode = command_mode
        # "stacked": send (N, Ds) state history (psi_serve_rtc_token-sonic.py on main);
        # "latest": send the newest (Ds,) state (serve_psi0_sonic.py on psi0-latest expects 1-D).
        self._state_format = state_format
        self._mode_lock = threading.Lock()
        self._streaming = False
        self._obs_dead = False
        # wait_for_start: standby until stand(): no start command and no tokens. main() sends
        # start itself otherwise. Like ']' (stand) then Enter (stream) in the official zmq flow.
        self._started = not wait_for_start
        self._holding = wait_for_start

    def stand(self):
        """Start control in planner mode: the controller leaves its default pose and the planner
        keeps the robot standing. Policy actions are not sent until resume()."""
        with self._mode_lock:
            if self._started:
                print("[client] Already in control", flush=True)
                return
            self._token_publisher.send_command(start=True, stop=False, planner=True)
            self._started = True
        print("[client] STAND: control started, the planner holds the robot standing", flush=True)

    def _observation_failed(self, reason):
        """The observation loop stopped: the server would keep acting on its last observation."""
        self._obs_dead = True
        self.hold()
        print(f"[client] OBSERVATION LOOP STOPPED ({reason}); holding. Restart the policy to continue.", flush=True)

    def hold(self):
        """Stop driving the robot with policy tokens; in stream mode the planner holds it standing."""
        with self._mode_lock:
            self._holding = True
            # Never start control from here: before stand() the robot must stay in its default pose.
            if self._command_mode == "stream" and self._started:
                self._token_publisher.send_command(start=True, stop=False, planner=True)
            self._streaming = False
        print("[client] HOLD: policy actions are not sent to the robot", flush=True)

    def resume(self):
        if self._obs_dead:
            print("[client] Cannot resume: the observation loop stopped. Restart the policy.", flush=True)
            return
        if not self._started:
            print("[client] Cannot start the policy: the robot is not standing yet (send 'stand' first).", flush=True)
            return
        with self._mode_lock:
            self._holding = False
        print("[client] RESUME: policy actions will drive the robot again", flush=True)

    def execute_action(self, action):
        """
        Publish action token (78D: hand_joints(14) + token(64)) via Protocol v4.
        """
        if action.ndim > 1:
            action = action[0]

        hand_joints = action[64:78]
        token_ori = action[:64]
        token_qtz = fsq_quantize(token_ori)

        action_out = np.concatenate([token_qtz, hand_joints])
        with self._mode_lock:
            if self._holding:
                return
            self._token_publisher.publish_token(action_out)
            if self._command_mode == "stream" and not self._streaming:
                # Data first, then the mode switch (same order as the PICO streamer).
                self._token_publisher.send_command(start=True, stop=False, planner=False)
                self._streaming = True
                print("[client] STREAMING: policy actions now drive the robot", flush=True)

    def _on_open(self, ws):
        print("[client] Connected!")
        self._connected.set()

    def _on_message(self, ws, message):
        interval = time.time() - self.start_time
        self.start_time = time.time()
        print(f"[client] recv_action interval: {interval:.3f}s")

        try:
            data = json.loads(message)
            action_data = data.get("action")
            version = data.get("version", -1)

            if action_data is not None:
                action = convert_numpy_in_dict(action_data, numpy_deserialize)
                if isinstance(action, np.ndarray):
                    self.execute_action(action)
                    print(f"[client] Received action, version={version}, shape={action.shape}")

        except Exception as e:
            print(f"[client] Message processing error: {e}")

    def _on_error(self, ws, error):
        print(f"[client] WebSocket error: {error}")

    def _on_close(self, ws, close_status_code, close_msg):
        print(f"[client] Connection closed: {close_status_code} - {close_msg}")
        self._running = False
        running.clear()

    def _send_thread(self):
        print("[client] Send thread started, waiting for connection...")
        self._connected.wait()
        print("[client] Connected, starting observation loop")

        prev_tick = time.perf_counter()

        while self._running and running.is_set():
            try:
                # Get robot state
                # state = self._state_sub.get_state()
                states = self._state_sub.get_all_states()
                if len(states) == 0:
                    print("[client] No robot state yet, waiting...")
                    time.sleep(0.1)
                    continue
                
                # states_np = np.zeros((len(states), 38), dtype=np.float32)
                states_list = []
                for state in states:
                    body_q    = np.array(state["body_q_measured"],   dtype=np.float32)
                    left_hand_states = np.array(state["left_hand_q"], dtype=np.float32)
                    right_hand_states = np.array(state["right_hand_q"], dtype=np.float32)

                    state = np.concatenate((body_q, left_hand_states, right_hand_states), axis=0)
                    states_list.append(state)

                states_np = np.stack(states_list, axis=0)  # (N, Ds)
                if self._state_format == "latest":
                    states_np = states_np[-1]  # (Ds,)

                # Get camera frame
                frame = self._camera.get_frame()
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                frame = frame.astype(np.uint8)

                # Build observation payload
                img_obs = {"observation.images.egocentric": frame}
                state_obs = {"states": states_np}

                payload = {
                    "image": img_obs,
                    "state": state_obs,
                    "gt_action": None,
                    "dataset_name": None,
                    "instruction": TASK_INSTRUCTION,
                    "history": None,
                    "condition": None,
                    "timestamp": None,
                }
                payload = convert_numpy_in_dict(payload, numpy_serialize)
                message = json.dumps(payload)

                # Send (thread-safe)
                with self._send_lock:
                    if self._ws and self._ws.sock and self._ws.sock.connected:
                        self._ws.send(message)
                    else:
                        print("[client] WebSocket not connected, skipping send")
                        self._observation_failed("WebSocket not connected")
                        break

            except Exception as e:
                print(f"[client] Send error: {e}")
                self._observation_failed(str(e))
                break

            now = time.perf_counter()
            interval = now - prev_tick
            prev_tick = now
            print(f"[client] send interval: {interval:.3f}s")

        print("[client] Send thread stopped")

    def run(self):
        print(f"[client] Connecting to {self.server_url}")

        self._ws = WebSocketApp(
            self.server_url,
            on_open=self._on_open,
            on_message=self._on_message,
            on_error=self._on_error,
            on_close=self._on_close,
        )

        send_thread = threading.Thread(target=self._send_thread, daemon=True)
        send_thread.start()

        self._ws.run_forever()

        self._running = False
        send_thread.join(timeout=0.5)
        print("[client] Client stopped")

    def stop(self):
        self._running = False
        if self._ws:
            self._ws.close()


# ---------------- Main ----------------
def main(server_url, zmq_host, zmq_pub_port, zmq_sub_port, zmq_topic, zmq_sub_topic,
         camera_address, history_length=1, camera_type="realsense",
         camera_host="localhost", camera_port=5555, command_mode="planner", state_format="stacked",
         wait_for_start=False):
    print("[MAIN] Initializing components...")

    # 1. Initialize token publisher (ZMQ PUB, Protocol v4)
    token_publisher = TokenPublisher(host="*", port=zmq_pub_port, topic=zmq_topic)
    print(f"[MAIN] TokenPublisher bound on port {zmq_pub_port}, topic='{zmq_topic}'")

    # 2. Initialize robot state subscriber (ZMQ SUB)
    state_sub = RobotStateSubscriber(host=zmq_host, port=zmq_sub_port, topic=zmq_sub_topic, queue_size=history_length)
    print(f"[MAIN] State subscriber connected to {zmq_host}:{zmq_sub_port}, topic='{zmq_sub_topic}'")

    # 3. Initialize camera
    if camera_type == "composed":
        camera = ComposedCamera(host=camera_host, port=camera_port)
        print(f"[MAIN] Subscribed to composed camera server at {camera_host}:{camera_port}")
    else:
        camera = RSCamera(address=camera_address)
        print(f"[MAIN] Camera connected to {camera_address}")

    # 4. Wait briefly for ZMQ PUB socket to establish connections
    time.sleep(1.0)

    # 5. Send start command (planner mode for token streaming); in standby, stand() sends it later
    if not wait_for_start:
        token_publisher.send_command(start=True, stop=False, planner=True)

    # 6. Wait for first robot state
    print("[MAIN] Waiting for robot state...")
    for i in range(30):
        state = state_sub.get_state()
        if state is not None:
            print(f"[MAIN] Got robot state with keys: {list(state.keys())}")
            body_q = np.array(state.get("body_q_measured", []))
            print(f"[MAIN] body_q_measured shape: {body_q.shape}")
            break
        time.sleep(0.5)
    else:
        print("[MAIN] WARNING: No robot state received after 15s, proceeding anyway...")

    # 7. Start WebSocket client
    client = RTCWebSocketClient(
        server_url=server_url,
        state_subscriber=state_sub,
        camera=camera,
        token_publisher=token_publisher,
        command_mode=command_mode,
        state_format=state_format,
        wait_for_start=wait_for_start,
    )
    if wait_for_start:
        print("[client] STANDBY: the robot is not in control; send 'stand' to start control", flush=True)

    def websocket_thread():
        client.run()
        print("[WS] WebSocket thread stopped")

    t_ws = threading.Thread(target=websocket_thread, daemon=True)
    t_ws.start()

    # Type a command + Enter in this terminal (the deploy console does it through tmux):
    #   s / stand       start control in planner mode (only with --wait-for-start)
    #   g / go          start or resume driving the robot with policy actions (same as resume)
    #   h / hold        stop sending policy actions (stream mode: the planner holds the robot standing)
    #   r / resume      send policy actions again
    def stdin_thread():
        for line in sys.stdin:
            cmd = line.strip().lower()
            if cmd in ("s", "stand"):
                client.stand()
            elif cmd in ("h", "hold"):
                client.hold()
            elif cmd in ("r", "resume", "g", "go"):
                client.resume()
            elif cmd:
                print(f"[MAIN] Unknown command '{cmd}' (s = stand, g = go, h = hold, r = resume)", flush=True)

    threading.Thread(target=stdin_thread, daemon=True).start()

    print("[MAIN] Running. Ctrl+C to stop.")

    # 8. Wait for shutdown
    def signal_handler(sig, frame):
        print("\n[MAIN] Caught signal, shutting down...")
        running.clear()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        while running.is_set():
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("[MAIN] Caught Ctrl+C, exiting...")
        running.clear()

    # 9. Shutdown
    print("[MAIN] Shutting down...")
    client.stop()

    # Send stop command (damping + controller exit). Skipped if control never started: in standby
    # the robot is still in its default pose, and stopping the client should not end the controller.
    if client._started:
        try:
            token_publisher.send_command(start=False, stop=True, planner=True)
        except Exception as e:
            print(f"[MAIN] Error sending stop command: {e}")
    else:
        print("[MAIN] Control was never started; not sending stop to the controller")

    state_sub.stop()
    token_publisher.stop()
    print("[MAIN] Shutdown complete.")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="VLA Policy Inference with WBC Stabilization")
    parser.add_argument("--host", type=str, default="localhost",
                        help="VLA policy server host")
    parser.add_argument("--port", type=int, default=8014,
                        help="VLA policy server port")
    parser.add_argument("--zmq-host", type=str, default="localhost",
                        help="ZMQ host for robot state subscriber")
    parser.add_argument("--zmq-pub-port", type=int, default=5556,
                        help="ZMQ PUB port for sending pose to WBC")
    parser.add_argument("--zmq-sub-port", type=int, default=5557,
                        help="ZMQ SUB port for receiving robot state")
    parser.add_argument("--zmq-topic", type=str, default="pose",
                        help="ZMQ topic for pose messages")
    parser.add_argument("--zmq-sub-topic", type=str, default="g1_debug",
                        help="ZMQ topic for robot state subscription")
    parser.add_argument("--camera-address", type=str, default="tcp://192.168.123.164:5558",
                        help="Camera ZMQ address (realsense_server.py, used with --camera-type realsense)")
    parser.add_argument("--camera-type", type=str, choices=["realsense", "composed"],
                        default="realsense",
                        help="realsense: REQ/REP realsense_server.py; composed: subscribe to the "
                             "gear_sonic composed camera server (e.g. ZED), the stream used for recording")
    parser.add_argument("--camera-host", type=str, default="localhost",
                        help="Composed camera server host (with --camera-type composed)")
    parser.add_argument("--camera-port", type=int, default=5555,
                        help="Composed camera server port (with --camera-type composed)")
    parser.add_argument("--command-mode", type=str, choices=["planner", "stream"], default="planner",
                        help="planner: original behaviour (start in planner mode only). stream: for a "
                             "controller run with --input-type zmq_manager; start in planner mode, then "
                             "switch to streamed motion after the first token so the tokens are used")
    parser.add_argument("--wait-for-start", action="store_true",
                        help="Standby: do not start control until 's'/'stand' is typed, and do not send "
                             "policy actions until 'g'/'go' (use with --command-mode stream)")
    parser.add_argument("--state-format", type=str, choices=["stacked", "latest"], default="stacked",
                        help="stacked: send the (N, Ds) state history (main's psi_serve_rtc_token-sonic.py). "
                             "latest: send only the newest (Ds,) state (psi0-latest's serve_psi0_sonic.py)")
    parser.add_argument("--instruction", type=str, default=None,
                        help="Task instruction for VLA policy")
    parser.add_argument("--state-history-length", type=int, default=1,
                        help="Number of past frames to include in state history")

    args = parser.parse_args()

    if args.instruction:
        TASK_INSTRUCTION = args.instruction

    server_url = f"ws://{args.host}:{args.port}/ws"
    main(
        server_url=server_url,
        zmq_host=args.zmq_host,
        zmq_pub_port=args.zmq_pub_port,
        zmq_sub_port=args.zmq_sub_port,
        zmq_topic=args.zmq_topic,
        zmq_sub_topic=args.zmq_sub_topic,
        camera_address=args.camera_address,
        history_length=args.state_history_length,
        camera_type=args.camera_type,
        camera_host=args.camera_host,
        camera_port=args.camera_port,
        command_mode=args.command_mode,
        state_format=args.state_format,
        wait_for_start=args.wait_for_start,
    )
