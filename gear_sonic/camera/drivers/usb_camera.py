"""Generic USB webcam driver using OpenCV.

No hardware SDK needed — works with any UVC-compatible camera visible as
``/dev/video*``.  Only requires ``opencv-python``.

The device can be a ``/dev/video*`` index or a path.  For cameras whose role
matters (left / right wrist), prefer a ``/dev/v4l/by-path/...-video-index0``
path: it is tied to the physical USB port, so the roles survive reboots and
replugging, while ``/dev/videoN`` numbers can change.

Frames are always published at ``image_dim`` (default 640x480): if the camera
delivers another size, the frame is center-cropped to the target aspect ratio
and resized, so recordings match the dataset schema.
"""

import os
import re
import time
from typing import Any

import cv2
import numpy as np

try:
    import gymnasium as gym
except ImportError:
    gym = None  # type: ignore[assignment]

from gear_sonic.camera.sensor import Sensor
from gear_sonic.camera.sensor_server import CameraMountPosition


class USBCameraConfig:
    """Configuration for generic USB camera."""

    image_dim: tuple = (640, 480)
    fps: int = 30
    device_index: int = 0
    fourcc: str | None = "MJPG"
    """Requested pixel format; MJPG needs far less USB bandwidth than raw YUYV.
    Cameras without MJPG fall back to their default format. None = don't request."""
    crop_to_aspect: bool = True
    """Center-crop to the image_dim aspect ratio before resizing (no stretching)."""


def resolve_device(device: int | str | None) -> int | str:
    """Turn an index, a digit string, or a path into what ``_open_capture`` expects."""
    if device is None or device == "":
        return 0
    if isinstance(device, int):
        return device
    text = str(device).strip()
    return int(text) if text.isdigit() else text


def _open_capture(device: int | str) -> cv2.VideoCapture:
    if isinstance(device, int):
        return cv2.VideoCapture(device)
    if not os.path.exists(device):
        raise RuntimeError(f"Camera device {device} does not exist (unplugged or wrong port?)")
    # /dev/v4l/by-path and by-id entries are symlinks to /dev/videoN; open the
    # V4L2 device by number so OpenCV does not treat the path as a video file.
    match = re.fullmatch(r"/dev/video(\d+)", os.path.realpath(device))
    if match:
        return cv2.VideoCapture(int(match.group(1)), cv2.CAP_V4L2)
    return cv2.VideoCapture(device)  # e.g. a video file for testing


class USBCameraSensor(Sensor):
    """Sensor for generic USB cameras using OpenCV VideoCapture."""

    def __init__(
        self,
        config: USBCameraConfig | None = None,
        mount_position: str = CameraMountPosition.EGO_VIEW.value,
        device_index: int | None = None,
        device: int | str | None = None,
    ):
        self.config = config or USBCameraConfig()
        self.mount_position = mount_position
        self.cap = None

        if device is None:
            device = device_index if device_index is not None else self.config.device_index
        self.device = resolve_device(device)

        self.cap = _open_capture(self.device)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open USB camera {self.device}")

        # The pixel format must be requested before the frame size.
        if self.config.fourcc:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.config.fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.image_dim[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.image_dim[1])
        self.cap.set(cv2.CAP_PROP_FPS, self.config.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        print(f"[{mount_position}] Warming up USB camera...")
        for _ in range(10):
            ret, _ = self.cap.read()
            if ret:
                break
            time.sleep(0.1)

        width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        fourcc_text = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4)).strip("\x00") or "?"
        print(f"[{mount_position}] USB camera opened: {self.device}")
        print(f"  Capture: {width}x{height} {fourcc_text} @ {self.cap.get(cv2.CAP_PROP_FPS):.0f} FPS")
        if (width, height) != tuple(self.config.image_dim):
            print(f"  Frames are cropped/resized to {self.config.image_dim[0]}x{self.config.image_dim[1]}")

    def _to_output(self, frame_bgr: np.ndarray) -> np.ndarray:
        out_w, out_h = self.config.image_dim
        img = frame_bgr
        if self.config.crop_to_aspect:
            h, w = img.shape[:2]
            target = out_w / out_h
            if w / h > target:
                crop_w = int(round(h * target))
                x0 = (w - crop_w) // 2
                img = img[:, x0 : x0 + crop_w]
            elif w / h < target:
                crop_h = int(round(w / target))
                y0 = (h - crop_h) // 2
                img = img[y0 : y0 + crop_h, :]
        if img.shape[1] != out_w or img.shape[0] != out_h:
            img = cv2.resize(img, (out_w, out_h), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    def read(self) -> dict[str, Any] | None:
        ret, frame = self.cap.read()
        if not ret or frame is None:
            print(f"[{self.mount_position}] USB camera read failed: ret={ret}")
            return None

        return {
            "timestamps": {self.mount_position: time.time()},
            "images": {self.mount_position: self._to_output(frame)},
        }

    def serialize(self, data: dict[str, Any]) -> dict[str, Any]:
        from gear_sonic.camera.sensor_server import ImageMessageSchema

        serialized_msg = ImageMessageSchema(timestamps=data["timestamps"], images=data["images"])
        return serialized_msg.serialize()

    def observation_space(self):
        if gym is None:
            return None
        return gym.spaces.Dict(
            {
                "color_image": gym.spaces.Box(
                    low=0,
                    high=255,
                    shape=(self.config.image_dim[1], self.config.image_dim[0], 3),
                    dtype=np.uint8,
                ),
            }
        )

    def close(self):
        if self.cap is not None:
            self.cap.release()
