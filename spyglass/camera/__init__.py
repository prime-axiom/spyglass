from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from spyglass.camera.camera import Camera


def __getattr__(name: str):
    # PEP 562: keep 'spyglass.camera.Camera' importable (csi.py/usb.py
    # reference it via 'import spyglass.camera as camera') without forcing a
    # picamera2 import at package import time.
    if name == "Camera":
        from spyglass.camera.camera import Camera

        return Camera
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def init_camera(camera_num: int, tuning_filter=None, tuning_filter_dir=None) -> "Camera":
    # Everything is imported lazily so that backends without a libcamera
    # stack (for example the generic V4L2 backend) can use the
    # spyglass.camera package on boards where picamera2 is not installed.
    from picamera2 import Picamera2

    from spyglass.camera.csi import CSI
    from spyglass.camera.usb import USB

    tuning = None

    if tuning_filter:
        params = {"tuning_file": tuning_filter}
        if tuning_filter_dir is not None:
            params["dir"] = tuning_filter_dir
        tuning = Picamera2.load_tuning_file(**params)

    picam2 = Picamera2(camera_num, tuning=tuning)
    if picam2._is_rpi_camera():
        cam = CSI(picam2)
    else:
        cam = USB(picam2)
    return cam
