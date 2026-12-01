"""Stereolabs ZED camera driver (ZED 2 / 2i / X / Mini).

Publishes the SDK-rectified left image as an RGB frame.  By default the
720p frame is center-cropped to 4:3 and resized to 640x480, matching the
``observation.images.ego_view`` feature used by the data exporter.

Requires the ZED SDK (``/usr/local/zed``) and its ``pyzed`` Python API,
installed into the camera venv with::

    source .venv_camera/bin/activate
    python /usr/local/zed/get_python_api.py
"""

from dataclasses import dataclass
import time
from typing import Any

import cv2
import numpy as np

try:
    import gymnasium as gym
except ImportError:
    gym = None  # type: ignore[assignment]

import pyzed.sl as sl

from gear_sonic.camera.sensor import Sensor
from gear_sonic.camera.sensor_server import CameraMountPosition, ImageMessageSchema


@dataclass
class ZEDConfig:
    """Configuration for the ZED camera."""

    resolution: str = "HD720"
    """Capture resolution: a ``sl.RESOLUTION`` name such as HD720, HD1080 or VGA."""

    fps: int = 30
    """Capture frame rate; must be supported at the selected resolution."""

    image_dim: tuple[int, int] = (640, 480)
    """Published (width, height)."""

    crop_to_aspect: bool = True
    """Center-crop to the output aspect ratio before resizing (no stretching)."""


class ZEDSensor(Sensor):
    """Sensor for Stereolabs ZED stereo cameras, using the rectified left view."""

    def __init__(
        self,
        config: ZEDConfig | None = None,
        mount_position: str = CameraMountPosition.EGO_VIEW.value,
        device_id: str | None = None,
    ):
        self.config = config or ZEDConfig()
        self.mount_position = mount_position

        devices = sl.Camera.get_device_list()
        if not devices:
            raise RuntimeError("No ZED cameras found")
        for device in devices:
            print(f"ZED device: {device.camera_model}, serial {device.serial_number}")

        init = sl.InitParameters()
        init.camera_resolution = getattr(sl.RESOLUTION, self.config.resolution.upper())
        init.camera_fps = self.config.fps
        init.depth_mode = sl.DEPTH_MODE.NONE  # images only; avoids depth GPU load
        init.sdk_verbose = 0
        if device_id:
            init.set_from_serial_number(int(device_id))

        self.zed = sl.Camera()
        err = self.zed.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            self.zed = None
            raise RuntimeError(f"Failed to open ZED camera (serial {device_id or 'any'}): {err}")

        self._runtime = sl.RuntimeParameters()
        self._mat = sl.Mat()

        info = self.zed.get_camera_information()
        res = info.camera_configuration.resolution
        print(
            f"[{mount_position}] ZED opened: serial {info.serial_number}, "
            f"{res.width}x{res.height} @ {info.camera_configuration.fps} FPS -> "
            f"{self.config.image_dim[0]}x{self.config.image_dim[1]}"
        )

    def _to_output(self, bgra: np.ndarray) -> np.ndarray:
        out_w, out_h = self.config.image_dim
        img = bgra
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
        # New contiguous array; does not alias the SDK buffer reused by the next grab.
        return cv2.cvtColor(img, cv2.COLOR_BGRA2RGB)

    def read(self) -> dict[str, Any] | None:
        err = self.zed.grab(self._runtime)
        if err != sl.ERROR_CODE.SUCCESS:
            print(f"[{self.mount_position}] ZED grab failed: {err}")
            return None

        self.zed.retrieve_image(self._mat, sl.VIEW.LEFT)
        frame = self._mat.get_data()
        if frame is None or frame.size == 0:
            print(f"[{self.mount_position}] ZED returned an empty image")
            return None

        # Host-clock (Unix epoch) capture time of this image.
        capture_ns = self.zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
        capture_time = capture_ns / 1e9 if capture_ns > 0 else time.time()

        return {
            "timestamps": {self.mount_position: capture_time},
            "images": {self.mount_position: self._to_output(frame)},
        }

    def serialize(self, data: dict[str, Any]) -> dict[str, Any]:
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
        if self.zed is not None:
            self.zed.close()
            self.zed = None
