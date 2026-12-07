"""Backend-agnostic camera base classes.

This module must stay importable without picamera2 or libcamera so that
backends which do not use them (for example the generic V4L2 backend) can
run on boards without a libcamera stack.
"""

from __future__ import annotations

import threading
from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, TYPE_CHECKING

from spyglass import logger

if TYPE_CHECKING:
    from aiortc import MediaStreamTrack

    from spyglass.server.http_server import StreamingHandler, StreamingServer


@dataclass
class ServerConfig:
    bind_address: str = "0.0.0.0"
    port: int = 8080
    stream_url: str = "/?action=stream"
    snapshot_url: str = "/?action=snapshot"
    webrtc_url: str = "/webrtc"
    orientation_exif: int = 0


class BaseCamera(ABC):
    """Common server plumbing for all camera backends.

    :param media_track: aiortc track fed with pre-encoded H.264 frames
        (used by the WHEP layer) or ``None`` when WebRTC is disabled.
    :param picam2: optional Picamera2 instance (libcamera backends only).
    """

    def __init__(self, media_track: MediaStreamTrack | None = None, picam2: Any | None = None) -> None:
        self.picam2 = picam2
        self.media_track = media_track

    def _run_server(
        self,
        config: ServerConfig,
        streaming_handler: type[StreamingHandler],
        get_frame: Callable[[StreamingHandler], bytes],
    ):
        from spyglass.server.http_server import StreamingHandler, StreamingServer
        from spyglass import WEBRTC_ENABLED

        logger.info(f"Server listening on {config.bind_address}:{config.port}")
        logger.info(f"Streaming endpoint: {config.stream_url}")
        logger.info(f"Snapshot endpoint: {config.snapshot_url}")
        if WEBRTC_ENABLED:
            logger.info(f"WebRTC endpoint: {config.webrtc_url}")
        logger.info("Controls endpoint: /controls")
        address = (config.bind_address, config.port)
        streaming_handler.picam2 = self.picam2
        streaming_handler.media_track = self.media_track
        streaming_handler.get_frame = get_frame
        streaming_handler.stream_url = config.stream_url
        streaming_handler.snapshot_url = config.snapshot_url
        streaming_handler.webrtc_url = config.webrtc_url

        streaming_handler.exif_header = None
        if config.orientation_exif > 0:
            from spyglass.exif import create_exif_header

            streaming_handler.exif_header = create_exif_header(config.orientation_exif)
        current_server = StreamingServer(address, streaming_handler)
        # The aiortc event loop thread must be a daemon thread and the
        # listening socket must be closed explicitly: otherwise an exception
        # in serve_forever() (e.g. KeyboardInterrupt from SIGINT) leaves the
        # process alive in threading._shutdown(), waiting for run_forever(),
        # while port 8080 stays in LISTEN state with nobody calling accept().
        # Clients then connect but never get a response, and a restarted
        # spyglass fails to bind with EADDRINUSE.
        loop = StreamingHandler.loop
        async_loop = threading.Thread(
            target=loop.run_forever, name="aiortc-loop", daemon=True
        )
        async_loop.start()
        try:
            current_server.serve_forever()
        finally:
            current_server.server_close()
            loop.call_soon_threadsafe(loop.stop)
            async_loop.join(timeout=2)

    @abstractmethod
    def start_and_run_server(
        self,
        config: ServerConfig,
        use_sw_encoding: bool = False,
        mjpeg_linger_seconds: float = -1,
        webrtc_linger_seconds: float = 5,
        mjpg_quality: Any | None = None,
        h264_quality: Any | None = None,
    ) -> None:
        pass

    @abstractmethod
    def stop(self) -> None:
        pass
