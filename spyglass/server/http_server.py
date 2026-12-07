from __future__ import annotations

import asyncio
import socketserver
from collections.abc import Callable, Coroutine
from http import HTTPStatus, server
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from picamera2 import Picamera2

    from spyglass.camera.lazy_encoder import LazyEncoder

from spyglass import WEBRTC_ENABLED
from spyglass.server import controls, jpeg, webrtc_whep
from spyglass.url_parsing import check_urls_match


class StreamingServer(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class StreamingHandler(server.BaseHTTPRequestHandler):
    loop = asyncio.new_event_loop()
    mjpeg_encoder: LazyEncoder
    h264_encoder: LazyEncoder | None
    picam2: Picamera2
    stream_url: str
    snapshot_url: str
    webrtc_url: str
    media_track: webrtc_whep.PicameraStreamTrack
    exif_header: bytes | None
    # Optional backend hook, called by the WHEP layer with the new
    # RTCPeerConnection after its stream track is set up (used by the
    # generic V4L2 backend for PLI handling and keyframe gating).
    on_webrtc_peer_connected: Callable[[Any], None] | None = None

    def get_frame(self, /) -> bytes: ...

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)

    def do_GET(self) -> None:
        if self.path.split("?")[0] == "/debug/stats":
            self._debug_json()
        elif self.path.split("?")[0] == "/debug/qp":
            self._debug_qp()
        elif self.path.split("?")[0] == "/debug/keyframe":
            backend = getattr(self, "v4l2_backend", None)
            if backend is not None:
                backend.debug_force_keyframe()
                self.send_response(HTTPStatus.NO_CONTENT)
                self.end_headers()
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        elif self.check_url(self.stream_url) or self.check_url("/stream"):
            jpeg.start_streaming(self)
        elif self.check_url(self.snapshot_url) or self.check_url("/snapshot"):
            jpeg.send_snapshot(self)
        elif self.check_url("/controls"):
            controls.do_GET(self)
        elif self.check_webrtc():
            pass
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def _debug_json(self) -> None:
        backend = getattr(self, "v4l2_backend", None)
        if backend is None:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "application/json")
        body = backend.debug_stats_json()
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body.encode("utf-8"))

    def _debug_qp(self) -> None:
        import urllib.parse

        backend = getattr(self, "v4l2_backend", None)
        if backend is None:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        query = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        try:
            qp_i = int(query.get("i", ["26"])[0])
            qp_p = int(query.get("p", ["28"])[0])
        except ValueError:
            self.send_error(HTTPStatus.BAD_REQUEST, "i and p must be integers")
            return
        backend.debug_set_qp(qp_i, qp_p)
        self.send_response(HTTPStatus.NO_CONTENT)
        self.end_headers()

    def do_OPTIONS(self) -> None:
        if self.check_webrtc():
            webrtc_whep.do_OPTIONS(self, self.webrtc_url)
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:
        if self.check_webrtc():
            self.run_async_request(webrtc_whep.do_POST_async)
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_PATCH(self) -> None:
        if self.check_webrtc():
            self.run_async_request(webrtc_whep.do_PATCH_async)
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def check_url(self, url: str, match_full_path: bool = True) -> bool:
        return check_urls_match(url, self.path, match_full_path)

    def check_webrtc(self) -> bool:
        return WEBRTC_ENABLED and (
            self.check_url(self.webrtc_url, match_full_path=False)
            or self.check_url("/webrtc", match_full_path=False)
        )

    def run_async_request(
        self,
        method: Callable[[StreamingHandler], Coroutine[Any, Any, None]],
    ) -> None:
        asyncio.run_coroutine_threadsafe(method(self), StreamingHandler.loop).result()
