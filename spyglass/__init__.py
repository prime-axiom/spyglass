"""init py module."""

import importlib.util
import logging

try:
    from picamera2.encoders import _hw_encoder_available
except ImportError:
    # Boards without a libcamera/picamera2 stack (for example the generic
    # V4L2 backend) still need to import spyglass.
    _hw_encoder_available = False

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

WEBRTC_ENABLED = False
if importlib.util.find_spec("aiortc"):
    WEBRTC_ENABLED = _hw_encoder_available


def set_webrtc_enabled(enabled: bool) -> None:
    global WEBRTC_ENABLED
    WEBRTC_ENABLED = enabled
