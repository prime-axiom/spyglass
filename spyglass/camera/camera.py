from collections.abc import Callable
from typing import Any

import libcamera
from picamera2 import Picamera2
from picamera2.encoders import Quality

from spyglass.camera.base import BaseCamera, ServerConfig
from spyglass.camera_options import process_controls


class Camera(BaseCamera):
    """Picamera2 (libcamera) camera base class.

    The generic server plumbing (HTTP endpoints, WHEP track wiring) lives in
    :class:`spyglass.camera.base.BaseCamera`. This class only adds the
    picamera2 specific control handling.
    """

    def __init__(self, picam2: Picamera2) -> None:
        from spyglass.server.webrtc_whep import PicameraStreamTrack

        super().__init__(media_track=PicameraStreamTrack(), picam2=picam2)

    def create_controls(
        self,
        fps: int,
        autofocus: libcamera.controls.AfModeEnum,
        lens_position: float,
        autofocus_speed: libcamera.controls.AfSpeedEnum,
    ) -> dict[str, Any]:
        controls = {}

        if "FrameDurationLimits" in self.picam2.camera_controls:
            controls["FrameRate"] = fps

        if "AfMode" in self.picam2.camera_controls:
            controls["AfMode"] = autofocus
            controls["AfSpeed"] = autofocus_speed
            if autofocus == libcamera.controls.AfModeEnum.Manual:
                controls["LensPosition"] = lens_position
        else:
            from spyglass import logger

            logger.warning("Attached camera does not support autofocus")

        return controls

    def configure(
        self,
        width: int,
        height: int,
        fps: int,
        autofocus: libcamera.controls.AfModeEnum,
        lens_position: float,
        autofocus_speed: libcamera.controls.AfSpeedEnum,
        control_list: list[list[str]] | None = None,
        upsidedown: bool = False,
        flip_horizontal: bool = False,
        flip_vertical: bool = False,
    ) -> None:
        if control_list is None:
            control_list = []

        controls = self.create_controls(fps, autofocus, lens_position, autofocus_speed)
        c = process_controls(self.picam2, [(ctrl[0], ctrl[1]) for ctrl in control_list])
        controls.update(c)

        transform = libcamera.Transform(
            hflip=flip_horizontal or upsidedown,
            vflip=flip_vertical or upsidedown,
        )

        main_cfg = self._main_stream_config(width, height)
        self.picam2.configure(
            self.picam2.create_video_configuration(
                main=main_cfg, controls=controls, transform=transform
            )
        )

    def _main_stream_config(self, width: int, height: int) -> dict[str, Any]:
        """Picamera2 main-stream config dict. Subclasses override to pick the
        most efficient pixel format supported by their camera and encoders."""
        return {"size": (width, height)}

    def start_and_run_server(
        self,
        config: "ServerConfig",
        use_sw_encoding: bool = False,
        mjpeg_linger_seconds: float = -1,
        webrtc_linger_seconds: float = 5,
        mjpg_quality: Quality | None = None,
        h264_quality: Quality | None = None,
    ) -> None:
        pass

    def stop(self) -> None:
        pass
