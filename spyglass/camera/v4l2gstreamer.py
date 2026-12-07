"""Generic V4L2/GStreamer camera backend.

Targets boards without a libcamera stack (for example Allwinner H616/H618
with Armbian mainline kernels): a UVC MJPG webcam plus a V4L2 stateful M2M
H.264 encoder (cedrus-enc).

Pipeline (one GStreamer pipeline, the camera device has a single owner):

    v4l2src (MJPG) ! tee !
        queue ! appsink "mjpeg"          -> /stream and /snapshot (passthrough)
        queue ! jpegdec ! videoconvert ! NV12 ! appsink "nv12"   (H.264 branch)

The H.264 branch is linked only while at least one WebRTC client is
connected (with a linger delay on stop, mirroring the libcamera backends).
The NV12 frames are fed into a raw single-fd V4L2 M2M encoder
(:class:`CedrusH264Encoder`, the exact protocol validated in the hwstream
P2.2/P2.3 test harnesses) and the encoded Annex-B access units are pushed
into an aiortc track served by the WHEP layer.

Using a raw V4L2 encoder element (instead of GStreamer's v4l2h264enc) is
deliberate: the driver's control handlers are per-fd (P2.2 F4), so
runtime QP changes (with the driver's stale-value double-set workaround,
P2.2 F3), forced keyframes for PLI handling and prepend_sps_and_pps_to_idr
must be set on the streaming fd, which a GStreamer element does not allow.
"""

from __future__ import annotations

import ctypes
import fcntl
import logging
import mmap
import os
import queue
import select
import threading
import time
from collections import deque
from fractions import Fraction
from typing import TYPE_CHECKING, Any

from spyglass import logger
from spyglass.camera.base import BaseCamera, ServerConfig

if TYPE_CHECKING:
    from spyglass.server.http_server import StreamingHandler


def _webrtc_enabled() -> bool:
    """Current WebRTC enablement flag.

    Read at call time (not import time): the CLI enables WebRTC for the
    V4L2 backend after this module has been imported.
    """
    from spyglass import WEBRTC_ENABLED

    return WEBRTC_ENABLED

try:
    import gi

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
except Exception:  # pragma: no cover - depends on system GStreamer

    Gst = None

try:
    from aiortc import MediaStreamTrack
    from av.packet import Packet
except ImportError:  # pragma: no cover - WebRTC disabled on this install

    class MediaStreamTrack:  # type: ignore[no-redef]
        def __init__(self) -> None:
            pass

    class Packet:  # type: ignore[no-redef]
        pass


# ---------------------------------------------------------------------------
# V4L2 (ctypes, single-planar M2M)
#
# Struct layouts follow the 6.18 headers as installed on the target
# (verified with ctypes against /usr/include/linux/videodev2.h):
#   sizeof(v4l2_buffer) == 88, sizeof(v4l2_format) == 52,
#   sizeof(v4l2_requestbuffers) == 20, sizeof(v4l2_control) == 8.
# ---------------------------------------------------------------------------


def _ioc(direction: int, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (0x56 << 8) | nr


class _v4l2_timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_uint64), ("tv_usec", ctypes.c_int64)]


class _v4l2_timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class _v4l2_buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp", _v4l2_timeval),
        ("timecode", _v4l2_timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", ctypes.c_uint64),  # union { offset; userptr; planes; fd }
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class _v4l2_pix_format(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
    ]


class _v4l2_format(ctypes.Structure):
    # C layout (6.18, aarch64, verified with gcc offsetof):
    #   __u32 type;                    @0
    #   <4 bytes alignment pad>        @4
    #   union fmt { v4l2_pix_format; .. raw_data[200]; }  @8, size 200
    #   sizeof(struct v4l2_format) == 208
    # The ioctl request encodes the struct size; a wrong size makes the
    # kernel answer ENOTTY.
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
        ("_tail", ctypes.c_uint8 * 152),
    ]

    @property
    def pix(self) -> _v4l2_pix_format:
        """Convenience view over the pix fields (offsets verified)."""
        return _v4l2_pix_format.from_address(
            ctypes.addressof(self) + 8
        )

    @pix.setter
    def pix(self, value: _v4l2_pix_format) -> None:
        ctypes.memmove(ctypes.addressof(self) + 8, ctypes.addressof(value), ctypes.sizeof(_v4l2_pix_format))


class _v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class _v4l2_control(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("value", ctypes.c_int32)]


# Buffer type values per <linux/videodev2.h> on the target kernel
# (Allwinner sunxi64 headers: VIDEO_CAPTURE=1, VIDEO_OUTPUT=2).
_V4L2_BUF_TYPE_VIDEO_OUTPUT = 2
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
_V4L2_MEMORY_MMAP = 1
_V4L2_BUF_FLAG_KEYFRAME = 0x8
_V4L2_PIX_FMT_NV12 = 0x3231564E  # 'NV12'
_V4L2_PIX_FMT_H264 = 0x34363248  # 'H264'

VIDIOC_S_FMT = _ioc(3, 5, 208)  # _IOWR, sizeof(struct v4l2_format) == 208
VIDIOC_G_FMT = _ioc(3, 4, 208)
VIDIOC_REQBUFS = _ioc(3, 8, 20)
VIDIOC_QUERYBUF = _ioc(3, 9, 88)
VIDIOC_QBUF = _ioc(3, 15, 88)
VIDIOC_DQBUF = _ioc(3, 17, 88)
VIDIOC_STREAMON = _ioc(1, 18, 4)
VIDIOC_STREAMOFF = _ioc(1, 19, 4)
VIDIOC_S_CTRL = _ioc(3, 28, 8)
VIDIOC_G_CTRL = _ioc(3, 27, 8)

# Control IDs, read from the cedrus-enc device on the Zero3 (v4l2-ctl -l).
_CID_GOP_SIZE = 0x009909CB
_CID_GOP_CLOSURE = 0x009909CC
_CID_FORCE_KEY_FRAME = 0x009909E5
_CID_H264_I_FRAME_QP = 0x00990A5E
_CID_H264_P_FRAME_QP = 0x00990A5F
_CID_H264_MIN_QP = 0x00990A61
_CID_H264_MAX_QP = 0x00990A62
_CID_PREPEND_SPSPPS_TO_IDR = 0x00990B84


def find_encoder_device(preferred_name: str = "cedrus-enc") -> str | None:
    """Resolve the H.264 M2M encoder device by node name, never by number.

    Device numbers change across reboots (P2.2 T8); node names under
    /sys/class/video4linux/ are stable.
    """
    best: str | None = None
    try:
        nodes = os.listdir("/sys/class/video4linux")
    except OSError:
        return None
    for node in nodes:
        try:
            with open(f"/sys/class/video4linux/{node}/name", encoding="ascii") as f:
                name = f.read().strip()
        except OSError:
            continue
        if name == preferred_name:
            return f"/dev/{node}"
        if "cedrus" in name and "enc" in name:
            best = f"/dev/{node}"
    return best


class CedrusH264Encoder:
    """Raw single-fd V4L2 stateful M2M H.264 encoder.

    Protocol (identical to the P2.2/P2.3 C harness): S_FMT on both
    directions, REQBUFS + mmap, prefill and queue all buffers, STREAMON on
    both queues, then per frame: DQBUF(CAP) -> consume -> QBUF(CAP) ->
    DQBUF(OUT) -> fill -> QBUF(OUT). All controls are set on this same fd
    before STREAMON (control handlers are per-fd, P2.2 F4).
    """

    def __init__(
        self,
        device: str,
        width: int,
        height: int,
        qp_i: int = 26,
        qp_p: int = 28,
        gop_size: int = 30,
        gop_closure: int = 1,
        prepend_spspps: int = 1,
        min_qp: int = 10,
        max_qp: int = 40,
        cap_buffers: int = 4,
    ) -> None:
        self.device = device
        self.width = width
        self.height = height
        self.qp_i = qp_i
        self.qp_p = qp_p
        self.gop_size = gop_size
        self.gop_closure = gop_closure
        self.prepend_spspps = prepend_spspps
        self.min_qp = min_qp
        self.max_qp = max_qp
        self.cap_buffers = cap_buffers

        self.frame_q: queue.Queue[tuple[bytes, int]] = queue.Queue(maxsize=4)
        self.on_frame: Any = None  # callback(data: bytes, keyframe: bool, pts_us: int)

        self.stats = {
            "frames": 0,
            "bytes": 0,
            "keyframes": 0,
            "drops": 0,
            "started": 0.0,
        }

        self._fd: int | None = None
        self._out_map: list[mmap.mmap] = []
        self._cap_map: list[mmap.mmap] = []
        self._out_size = 0
        self._bpl = 0
        self._coded_h = 0
        self._running = False
        self._thread: threading.Thread | None = None
        self._ctl_lock = threading.Lock()
        self._qp = (qp_i, qp_p)
        # Pipeline timestamps: M2M is FIFO, so the CAP output order equals
        # the OUT input order. The queue below carries each frame's pts
        # through the encoder pipeline depth (up to cap_buffers frames).
        self._pts_q: queue.Queue[int] = queue.Queue()

    # -- control helpers ---------------------------------------------------

    def _s_ctrl(self, cid: int, value: int) -> int:
        if self._fd is None:
            return -1
        c = _v4l2_control()
        c.id = cid
        c.value = value
        try:
            fcntl.ioctl(self._fd, VIDIOC_S_CTRL, c)
            return 0
        except OSError as e:
            logger.warning("S_CTRL 0x%08x=%d failed: %s", cid, value, e)
            return -1

    def _g_ctrl(self, cid: int) -> int:
        if self._fd is None:
            return -1
        c = _v4l2_control()
        c.id = cid
        c.value = 0
        try:
            fcntl.ioctl(self._fd, VIDIOC_G_CTRL, c)
            return c.value
        except OSError as e:
            logger.warning("G_CTRL 0x%08x failed: %s", cid, e)
            return -1

    def set_qp(self, qp_i: int, qp_p: int) -> None:
        """Runtime QP change.

        The 6.18 cedrus driver has a stale-value bug in
        cedrus_enc_h264_ctrl_prepare (reads ctrl->cur.val instead of the new
        value, so the handler sees the previously committed value). The
        P2.2-validated workaround: issue the target value and then target+1;
        the second call sees the (now committed) target. Applied QP therefore
        lags one S_CTRL step, which is acceptable for a stepping regulator.
        """
        with self._ctl_lock:
            if self._fd is None:
                return
            self._s_ctrl(_CID_H264_I_FRAME_QP, qp_i)
            self._s_ctrl(_CID_H264_I_FRAME_QP, qp_i + 1)
            self._s_ctrl(_CID_H264_P_FRAME_QP, qp_p)
            self._s_ctrl(_CID_H264_P_FRAME_QP, qp_p + 1)
            read_i = self._g_ctrl(_CID_H264_I_FRAME_QP)
            read_p = self._g_ctrl(_CID_H264_P_FRAME_QP)
            logger.info(
                "set_qp(%d, %d) committed: i=%d p=%d (double-set)",
                qp_i, qp_p, read_i, read_p,
            )
            self._qp = (qp_i, qp_p)

    def force_keyframe(self) -> None:
        with self._ctl_lock:
            if self._fd is None:
                return
            self._s_ctrl(_CID_FORCE_KEY_FRAME, 1)

    # -- lifecycle ---------------------------------------------------------

    def start(self, first_frame: bytes, first_pts_us: int = 0) -> None:
        if self._running:
            return
        fd = os.open(self.device, os.O_RDWR | os.O_CLOEXEC)
        self._fd = fd

        # OUTPUT: NV12
        fmt = _v4l2_format()
        fmt.type = _V4L2_BUF_TYPE_VIDEO_OUTPUT
        fmt.pix.width = self.width
        fmt.pix.height = self.height
        fmt.pix.pixelformat = _V4L2_PIX_FMT_NV12
        fcntl.ioctl(fd, VIDIOC_S_FMT, fmt)
        self._bpl = fmt.pix.bytesperline
        self._coded_h = fmt.pix.height
        self._out_size = fmt.pix.sizeimage
        logger.info(
            "Encoder OUT negotiated: %dx%d NV12 bpl=%d size=%d (coded height %d)",
            fmt.pix.width,
            fmt.pix.height,
            self._bpl,
            self._out_size,
            self._coded_h,
        )

        # CAPTURE: H264
        cf = _v4l2_format()
        cf.type = _V4L2_BUF_TYPE_VIDEO_CAPTURE
        cf.pix.width = self.width
        cf.pix.height = self.height
        cf.pix.pixelformat = _V4L2_PIX_FMT_H264
        cf.pix.sizeimage = 8 * 1024 * 1024
        fcntl.ioctl(fd, VIDIOC_S_FMT, cf)

        # Pre-stream controls on the streaming fd (P2.2 F2).
        self._s_ctrl(_CID_GOP_SIZE, self.gop_size)
        self._s_ctrl(_CID_GOP_CLOSURE, self.gop_closure)
        self._s_ctrl(_CID_PREPEND_SPSPPS_TO_IDR, self.prepend_spspps)
        self._s_ctrl(_CID_H264_MIN_QP, self.min_qp)
        self._s_ctrl(_CID_H264_MAX_QP, self.max_qp)
        self._s_ctrl(_CID_H264_I_FRAME_QP, self.qp_i)
        self._s_ctrl(_CID_H264_P_FRAME_QP, self.qp_p)

        n = self.cap_buffers
        # OUTPUT buffers
        rb = _v4l2_requestbuffers()
        rb.count = n
        rb.type = _V4L2_BUF_TYPE_VIDEO_OUTPUT
        rb.memory = _V4L2_MEMORY_MMAP
        fcntl.ioctl(fd, VIDIOC_REQBUFS, rb)
        n = int(rb.count)
        self._out_map = []
        for i in range(n):
            b = _v4l2_buffer()
            b.type = _V4L2_BUF_TYPE_VIDEO_OUTPUT
            b.memory = _V4L2_MEMORY_MMAP
            b.index = i
            fcntl.ioctl(fd, VIDIOC_QUERYBUF, b)
            if b.length == 0:
                raise RuntimeError(f"encoder OUT buffer {i} has length 0 (bad struct layout?)")
            self._out_map.append(
                mmap.mmap(fd, b.length, flags=mmap.MAP_SHARED, offset=b.m & 0xFFFFFFFF)
            )
        # CAPTURE buffers
        rc = _v4l2_requestbuffers()
        rc.count = n
        rc.type = _V4L2_BUF_TYPE_VIDEO_CAPTURE
        rc.memory = _V4L2_MEMORY_MMAP
        fcntl.ioctl(fd, VIDIOC_REQBUFS, rc)
        n = int(rc.count)
        self._cap_map = []
        for i in range(n):
            b = _v4l2_buffer()
            b.type = _V4L2_BUF_TYPE_VIDEO_CAPTURE
            b.memory = _V4L2_MEMORY_MMAP
            b.index = i
            fcntl.ioctl(fd, VIDIOC_QUERYBUF, b)
            if b.length == 0:
                raise RuntimeError(f"encoder CAP buffer {i} has length 0 (bad struct layout?)")
            self._cap_map.append(
                mmap.mmap(fd, b.length, prot=mmap.PROT_READ, flags=mmap.MAP_SHARED, offset=b.m & 0xFFFFFFFF)
            )

        # Prefill all OUTPUT buffers with the first real frame, queue all.
        for i in range(n):
            self._fill_out(i, first_frame)
            self._pts_q.put(first_pts_us)
        for i in range(n):
            b = _v4l2_buffer()
            b.type = _V4L2_BUF_TYPE_VIDEO_OUTPUT
            b.memory = _V4L2_MEMORY_MMAP
            b.index = i
            fcntl.ioctl(fd, VIDIOC_QBUF, b)
        for i in range(n):
            b = _v4l2_buffer()
            b.type = _V4L2_BUF_TYPE_VIDEO_CAPTURE
            b.memory = _V4L2_MEMORY_MMAP
            b.index = i
            fcntl.ioctl(fd, VIDIOC_QBUF, b)

        type_out = ctypes.c_int(_V4L2_BUF_TYPE_VIDEO_OUTPUT)
        type_cap = ctypes.c_int(_V4L2_BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(fd, VIDIOC_STREAMON, type_out)
        fcntl.ioctl(fd, VIDIOC_STREAMON, type_cap)

        self._running = True
        self.stats["started"] = time.monotonic()
        # Counters are cumulative over encoder sessions (bench deltas rely on
        # it); remember where this session started for the fps figure.
        self.stats["session_start_frames"] = self.stats["frames"]
        self._thread = threading.Thread(target=self._worker, name="v4l2-enc", daemon=True)
        self._thread.start()
        logger.info("H.264 encoder streaming (%s)", self.device)

    def stop(self) -> None:
        if not self._running:
            return
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=3)
            self._thread = None
        try:
            self._pts_q = queue.Queue()
            fd = self._fd
            if fd is not None:
                type_out = ctypes.c_int(_V4L2_BUF_TYPE_VIDEO_OUTPUT)
                type_cap = ctypes.c_int(_V4L2_BUF_TYPE_VIDEO_CAPTURE)
                try:
                    fcntl.ioctl(fd, VIDIOC_STREAMOFF, type_cap)
                    fcntl.ioctl(fd, VIDIOC_STREAMOFF, type_out)
                except OSError:
                    pass
                os.close(fd)
        finally:
            for m in self._out_map:
                m.close()
            for m in self._cap_map:
                m.close()
            self._out_map = []
            self._cap_map = []
            self._fd = None
        elapsed = time.monotonic() - self.stats["started"]
        s = self.stats
        session_frames = s["frames"] - s.get("session_start_frames", 0)
        logger.info(
            "H.264 encoder stopped: %d frames in %.1f s (%.2f fps), %d keyframes, %d drops, %d kB",
            session_frames,
            elapsed,
            session_frames / elapsed if elapsed > 0 else 0,
            s["keyframes"],
            s["drops"],
            s["bytes"] // 1024,
        )

    # -- frame path ---------------------------------------------------------

    def _fill_out(self, index: int, frame: bytes) -> None:
        dst = self._out_map[index]
        expected = self._bpl * self.height * 3 // 2
        # Fast path: tight NV12 layout, no coded-height rounding
        # (the 1280x720 benchmark case).
        if self._bpl == self.width and self._coded_h == self.height and len(frame) == expected:
            dst[:len(frame)] = frame
            return
        # General path: copy row by row, handling bytesperline padding and
        # coded-height rounding (for example 1920x1080 coded as 1920x1088).
        # The driver places the UV plane at bpl * coded_height (16-aligned).
        y_size = self._bpl * self.height
        dst[:y_size] = frame[: min(y_size, len(frame))]
        src_uv = frame[y_size : y_size + y_size // 2]
        uv_base = self._bpl * self._coded_h
        for r in range(self.height // 2):
            off = r * self._bpl
            if off + self._bpl > len(src_uv):
                break
            dst[uv_base + off : uv_base + off + self._bpl] = src_uv[off : off + self._bpl]

    @staticmethod
    def _dqbuf(fd: int, b: "_v4l2_buffer") -> bool:
        for _ in range(50):
            try:
                fcntl.ioctl(fd, VIDIOC_DQBUF, b)
                return True
            except BlockingIOError:
                time.sleep(0.02)
            except OSError as e:
                logger.warning("DQBUF failed: %s", e)
                return False
        return False

    def _worker(self) -> None:
        assert self._fd is not None
        fd = self._fd
        while self._running:
            try:
                frame, pts_us = self.frame_q.get(timeout=0.5)
            except queue.Empty:
                continue

            # 1) collect one encoded access unit (paces the pipeline)
            rlist, _, _ = select.select([fd], [], [], 0.5)
            if not rlist:
                self.stats["drops"] += 1
                continue
            b = _v4l2_buffer()
            b.type = _V4L2_BUF_TYPE_VIDEO_CAPTURE
            b.memory = _V4L2_MEMORY_MMAP
            if not self._dqbuf(fd, b):
                break
            frame_pts = self._pts_q.get()
            data = bytes(self._cap_map[b.index][: b.bytesused])
            keyframe = bool(b.flags & _V4L2_BUF_FLAG_KEYFRAME)
            self.stats["frames"] += 1
            self.stats["bytes"] += b.bytesused
            if keyframe:
                self.stats["keyframes"] += 1
            if self.on_frame is not None:
                try:
                    self.on_frame(data, keyframe, frame_pts)
                except Exception:  # noqa: BLE001
                    logger.exception("on_frame callback failed")
            fcntl.ioctl(fd, VIDIOC_QBUF, b)

            # 2) take an empty OUTPUT buffer, fill it, queue it
            ob = _v4l2_buffer()
            ob.type = _V4L2_BUF_TYPE_VIDEO_OUTPUT
            ob.memory = _V4L2_MEMORY_MMAP
            if not self._dqbuf(fd, ob):
                self.stats["drops"] += 1
                continue
            self._fill_out(ob.index, frame)
            self._pts_q.put(pts_us)
            fcntl.ioctl(fd, VIDIOC_QBUF, ob)


# ---------------------------------------------------------------------------
# aiortc track fed with pre-encoded H.264 access units (Annex-B)
# ---------------------------------------------------------------------------


class H264Track(MediaStreamTrack):
    """aiortc track fed with pre-encoded H.264 (Annex-B) access units.

    Same shape as the libcamera backends' track: a bounded queue of
    (data, keyframe, pts) tuples, pushed thread-safely from the encoder
    worker, drained by aiortc's RTP sender via recv().
    """

    kind = "video"

    def __init__(self, loop: Any) -> None:
        super().__init__()
        import asyncio

        self._loop = loop
        self._queue: deque[tuple[bytes, bool, int]] = deque(maxlen=60)
        # The condition must be created against the server event loop (which
        # runs in its own thread); this mirrors the upstream track, which
        # calls asyncio.set_event_loop(StreamingHandler.loop) before
        # constructing the condition on the main thread.
        asyncio.set_event_loop(loop)
        self.condition: Any = asyncio.Condition()

    def outputframe(self, frame: bytes, keyframe: bool, pts_us: int) -> None:
        """Thread-safe, called from the encoder worker thread."""
        import asyncio

        asyncio.run_coroutine_threadsafe(self._put(frame, keyframe, pts_us), self._loop)

    async def _put(self, frame: bytes, keyframe: bool, pts_us: int) -> None:
        async with self.condition:
            self._queue.append((frame, keyframe, pts_us))
            self.condition.notify_all()

    async def recv(self) -> "Packet":
        async with self.condition:
            await self.condition.wait_for(lambda: len(self._queue) > 0)
        img, keyframe, pts_us = self._queue.popleft()
        packet = Packet(img)
        packet.pts = pts_us
        packet.time_base = Fraction(1, 1000000)
        packet.is_keyframe = keyframe
        return packet


# ---------------------------------------------------------------------------
# MJPEG frame source (shared by all /stream and /snapshot clients)
# ---------------------------------------------------------------------------


class MjpegFrameSource:
    def __init__(self) -> None:
        self._cv = threading.Condition()
        self._latest: bytes | None = None
        self._seq = 0
        self.frames = 0

    def push(self, data: bytes) -> None:
        with self._cv:
            self._latest = data
            self._seq += 1
            self.frames += 1
            self._cv.notify_all()

    def get(self, timeout: float = 2.0) -> bytes:
        """Wait until a frame newer than the last delivered one arrives.

        Blocking keeps the MJPEG stream paced to the camera frame rate
        (the picamera2 backends' get_frame blocks the same way). Raises
        TimeoutError when no new frame arrives within `timeout` seconds.
        """
        with self._cv:
            last_seq = self._seq
            if self._latest is not None and last_seq == 0:
                return self._latest
            if not self._cv.wait_for(lambda: self._seq > last_seq, timeout):
                raise TimeoutError("no new MJPG frame")
            return self._latest  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# V4L2 camera backend
# ---------------------------------------------------------------------------


class V4L2(BaseCamera):
    def __init__(
        self,
        device: str,
        encoder_device: str | None,
        width: int,
        height: int,
        fps: int,
        webrtc_linger_seconds: float = 5,
        qp_i: int = 26,
        qp_p: int = 28,
        gop_size: int = 30,
        prepend_spspps: int = 1,
        min_qp: int = 10,
        max_qp: int = 40,
        enable_webrtc: bool = True,
    ) -> None:
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps
        self.webrtc_linger_seconds = webrtc_linger_seconds

        self.mjpeg_source = MjpegFrameSource()
        self.nv12_q: queue.Queue[tuple[bytes, int]] = queue.Queue(maxsize=4)
        self._nv12_counter = 0

        self.encoder: CedrusH264Encoder | None = None
        if encoder_device and enable_webrtc:
            self.encoder = CedrusH264Encoder(
                encoder_device,
                width,
                height,
                qp_i=qp_i,
                qp_p=qp_p,
                gop_size=gop_size,
                prepend_spspps=prepend_spspps,
                min_qp=min_qp,
                max_qp=max_qp,
            )

        track: H264Track | None = None
        if enable_webrtc and _webrtc_enabled():
            from spyglass.server.http_server import StreamingHandler

            track = H264Track(loop=StreamingHandler.loop)
            if self.encoder is not None:
                self.encoder.on_frame = track.outputframe
        super().__init__(media_track=track, picam2=None)

        self._pipeline: Any = None
        self._tee: Any = None
        self._h264_elems: list[Any] = []
        self._branch_active = False
        self._branch_thread: threading.Thread | None = None
        self._branch_lock = threading.Lock()
        self._branch_refs = 0
        self._stop_timer: threading.Timer | None = None
        self._stop_token = 0
        self._last_keyframe_request = 0.0

    # -- GStreamer pipeline --------------------------------------------------

    def _build_pipeline(self) -> None:
        if Gst is None:
            raise RuntimeError("GStreamer Python bindings are not available (python3-gi / gir1.2-gst-1.0)")
        Gst.init(None)
        pipeline = Gst.Pipeline()
        bus = pipeline.get_bus()
        bus.connect("message", self._on_bus_message)

        v4l2src = Gst.ElementFactory.make("v4l2src", "cam")
        assert v4l2src is not None, "v4l2src element not found (gstreamer1.0-plugins-good?)"
        v4l2src.set_property("device", self.device)
        v4l2src.set_property("do-timestamp", True)

        tee = Gst.ElementFactory.make("tee", "tee")
        assert tee is not None

        mqueue = Gst.ElementFactory.make("queue", "mjpegq")
        mqueue.set_property("max-size-buffers", 4)
        mqueue.set_property("leaky", 2)  # LEAKY_DOWNSTREAM

        mjpeg_sink = Gst.ElementFactory.make("appsink", "mjpeg")
        mjpeg_sink.set_property("sync", False)
        mjpeg_sink.set_property("max-buffers", 2)
        mjpeg_sink.set_property("drop", True)
        mjpeg_sink.set_property("emit-signals", True)
        mjpeg_sink.connect("new-sample", self._on_mjpeg_sample)

        caps = Gst.Caps.from_string(
            f"image/jpeg,width={self.width},height={self.height},framerate={self.fps}/1"
        )
        capsfilter = Gst.ElementFactory.make("capsfilter", "jpegcaps")
        capsfilter.set_property("caps", caps)

        for el in (v4l2src, capsfilter, tee, mqueue, mjpeg_sink):
            pipeline.add(el)
        v4l2src.get_static_pad("src").link(capsfilter.get_static_pad("sink"))
        capsfilter.get_static_pad("src").link(tee.get_static_pad("sink"))
        tee.get_request_pad("src_0").link(mqueue.get_static_pad("sink"))
        mqueue.get_static_pad("src").link(mjpeg_sink.get_static_pad("sink"))

        self._pipeline = pipeline
        self._tee = tee
        pipeline.set_state(Gst.State.PLAYING)
        ret, state, pending = pipeline.get_state(Gst.SECOND)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError(
                f"GStreamer pipeline failed to reach PLAYING (state={state}, pending={pending}); "
                "check the camera device is not busy"
            )
        logger.info("GStreamer pipeline running (camera %s, %dx%d@%d MJPG)", self.device, self.width, self.height, self.fps)

    def _on_bus_message(self, _bus: Any, message: Any) -> bool:
        if message.type == Gst.MessageType.ERROR:
            err, dbg = message.parse_error()
            logger.error("GStreamer error: %s (%s)", err, dbg)
        elif message.type == Gst.MessageType.EOS:
            logger.info("GStreamer pipeline reached EOS")
        return True

    @staticmethod
    def _buffer_to_bytes(buf: Any) -> bytes | None:
        """Copy a Gst.Buffer's mapped data into a Python bytes object."""
        try:
            m = buf.map(Gst.MapFlags.READ)
            data = bytes(m.data[: m.size])
            buf.unmap(m)
            return data
        except Exception:  # noqa: BLE001
            logger.debug("failed to map buffer", exc_info=True)
            return None

    def _on_mjpeg_sample(self, sink: Any) -> bool:
        try:
            sample = sink.emit("pull-sample")
            buf = sample.get_buffer()
            data = self._buffer_to_bytes(buf)
            if data is not None:
                self.mjpeg_source.push(data)
        except Exception:  # noqa: BLE001
            logger.error("mjpeg sample handler error", exc_info=True)
        return False

    def _on_nv12_sample(self, sink: Any) -> bool:
        try:
            sample = sink.emit("pull-sample")
            buf = sample.get_buffer()
            data = self._buffer_to_bytes(buf)
            if data is None:
                return
            dts = buf.dts if hasattr(buf, "dts") else buf.get_dts()
            if dts is None or dts >= (1 << 63):
                # Pipeline timebase is 1/10 ns; fall back to a 30 fps counter.
                pts_us = self._nv12_counter * 1_000_000 // self.fps
                self._nv12_counter += 1
            else:
                pts_us = dts // 10
            try:
                self.nv12_q.put_nowait((data, pts_us))
            except queue.Full:
                pass  # encoder is slower than the camera; drop this frame
        except Exception:  # noqa: BLE001
            logger.error("nv12 sample handler error", exc_info=True)
        return False

    def start_h264_branch(self) -> None:
        """Link the H.264 branch (jpegdec -> NV12 appsink) and start the
        raw V4L2 encoder. Called from a background thread."""
        if self._branch_active:
            return
        assert self.encoder is not None and self._pipeline is not None and self._tee is not None

        hqueue = Gst.ElementFactory.make("queue", "h264q")
        hqueue.set_property("max-size-buffers", 4)
        hqueue.set_property("leaky", 2)
        jpegdec = Gst.ElementFactory.make("jpegdec", "jpegdec")
        vconvert = Gst.ElementFactory.make("videoconvert", "vconvert")
        capsfilter = Gst.ElementFactory.make("capsfilter", "nvcaps")
        capsfilter.set_property(
            "caps",
            Gst.Caps.from_string(
                f"video/x-raw,format=NV12,width={self.width},height={self.height},framerate={self.fps}/1"
            ),
        )
        nv12_sink = Gst.ElementFactory.make("appsink", "nv12")
        nv12_sink.set_property("sync", False)
        nv12_sink.set_property("max-buffers", 4)
        nv12_sink.set_property("drop", True)
        nv12_sink.set_property("emit-signals", True)
        nv12_sink.connect("new-sample", self._on_nv12_sample)

        elems = (hqueue, jpegdec, vconvert, capsfilter, nv12_sink)
        for el in elems:
            assert el is not None, "missing GStreamer element (plugins-base/good/bad?)"
            self._pipeline.add(el)
        self._tee.get_request_pad("src_1").link(hqueue.get_static_pad("sink"))
        hqueue.get_static_pad("src").link(jpegdec.get_static_pad("sink"))
        jpegdec.get_static_pad("src").link(vconvert.get_static_pad("sink"))
        vconvert.get_static_pad("src").link(capsfilter.get_static_pad("sink"))
        capsfilter.get_static_pad("src").link(nv12_sink.get_static_pad("sink"))
        self._h264_elems = list(elems)
        # Bring the new branch up with a full pipeline PAUSED -> PLAYING
        # flush. Setting the individual elements to PLAYING while the
        # pipeline is already PLAYING is a race: caps negotiation on the
        # tee branch can complete out of order and the branch then never
        # receives data. The flush forces the new elements to preroll
        # through the complete chain before the tee resumes.
        if self._pipeline.set_state(Gst.State.PAUSED) == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError("pipeline failed to set PAUSED after branch add")
        ret, _state, _pending = self._pipeline.get_state(Gst.SECOND * 5)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError("pipeline did not settle in PAUSED after branch add")
        if self._pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError("pipeline failed to set PLAYING after branch add")
        ret, _state, _pending = self._pipeline.get_state(Gst.SECOND * 5)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError("pipeline did not settle in PLAYING after branch add")
        logger.info("H.264 branch linked (jpegdec -> videoconvert -> NV12 appsink)")

        # Wait for the first NV12 frame to prefill the encoder OUTPUT buffers.
        try:
            first_frame, first_pts = self.nv12_q.get(timeout=10.0)
        except queue.Empty:
            raise RuntimeError("no NV12 frames from the H.264 branch")
        # The encoder worker consumes the same NV12 queue the GStreamer
        # appsink fills; the first frame above was used to prefill the
        # encoder OUTPUT buffers.
        self.encoder.frame_q = self.nv12_q
        self.encoder.start(first_frame, first_pts)
        with self._branch_lock:
            self._branch_active = True

    def _tee_pad_by_name(self, name: str) -> Any:
        """Find a tee pad by name (get_pad_by_name is unavailable in Gst 1.26)."""
        for pad in self._tee.pads:
            if pad.get_name() == name:
                return pad
        return None

    def _remove_branch_elems(self) -> None:
        """Remove the H.264 branch elements from the pipeline."""
        if self._pipeline is None:
            return
        for el in reversed(self._h264_elems):
            try:
                el.set_state(Gst.State.NULL)
                self._pipeline.remove(el)
            except Exception:  # noqa: BLE001
                logger.debug("failed to remove h264 branch element", exc_info=True)
        self._h264_elems = []
        try:
            pad = self._tee_pad_by_name("src_1")
            if pad is not None:
                if pad.is_linked():
                    peer = pad.get_peer()
                    if peer is not None:
                        pad.unlink(peer)
                # Destroy the requested pad; without this the tee keeps a
                # pad named src_1 and the next get_request_pad("src_1")
                # returns None (GStreamer-CRITICAL, undefined behaviour).
                self._tee.release_request_pad(pad)
        except Exception:  # noqa: BLE001
            logger.debug("failed to unlink/release tee src_1", exc_info=True)
        # Let the pipeline re-settle without the branch.
        try:
            self._pipeline.set_state(Gst.State.PLAYING)
        except Exception:  # noqa: BLE001
            logger.debug("failed to re-set pipeline state", exc_info=True)

    def stop_h264_branch(self) -> None:
        with self._branch_lock:
            if not self._branch_active:
                return
            self._branch_active = False
        if self.encoder is not None:
            self.encoder.stop()
        self._remove_branch_elems()
        logger.info("H.264 branch stopped")

    # -- on-demand WebRTC branch control (LazyEncoder-compatible) -----------
    # The WHEP layer (webrtc_whep.do_POST_async) calls acquire()/release()
    # with the same semantics as the libcamera LazyEncoder.

    def acquire(self) -> None:
        self.acquire_webrtc()

    def release(self) -> None:
        self.release_webrtc()

    def acquire_webrtc(self) -> None:
        with self._branch_lock:
            self._cancel_linger_locked()
            self._branch_refs += 1
            starting = (
                self._branch_refs == 1
                and not self._branch_active
                and self._branch_thread is None
                and self.encoder is not None
            )
        if starting:
            self._branch_thread = threading.Thread(
                target=self._start_branch_safe, name="h264-branch", daemon=True
            )
            self._branch_thread.start()

    def _start_branch_safe(self) -> None:
        try:
            self.start_h264_branch()
        except Exception:  # noqa: BLE001
            logger.exception("H.264 branch failed to start")
            # Remove the half-linked branch so it cannot stall the tee.
            try:
                self._remove_branch_elems()
            except Exception:  # noqa: BLE001
                logger.debug("branch cleanup failed", exc_info=True)
        finally:
            with self._branch_lock:
                if not self._branch_active:
                    self._branch_thread = None

    def release_webrtc(self) -> None:
        with self._branch_lock:
            if self._branch_refs <= 0:
                return
            self._branch_refs -= 1
            if self._branch_refs > 0 or self.webrtc_linger_seconds < 0:
                return
            if self.webrtc_linger_seconds == 0:
                self._stop_locked()
            else:
                self._schedule_linger_locked()

    def _cancel_linger_locked(self) -> None:
        if self._stop_timer is not None:
            self._stop_timer.cancel()
            self._stop_timer = None
        self._stop_token += 1

    def _schedule_linger_locked(self) -> None:
        self._stop_token += 1
        token = self._stop_token
        timer = threading.Timer(self.webrtc_linger_seconds, self._linger_callback, args=(token,))
        timer.daemon = True
        self._stop_timer = timer
        timer.start()

    def _linger_callback(self, token: int) -> None:
        with self._branch_lock:
            if self._stop_token != token or self._branch_refs > 0:
                return
            self._stop_timer = None
            self._stop_locked()

    def _stop_locked(self) -> None:
        if not self._branch_active and not self._branch_thread:
            return
        self._branch_thread = None

        def _do() -> None:
            self.stop_h264_branch()

        threading.Thread(target=_do, name="h264-stop", daemon=True).start()

    # -- WebRTC peer hooks (WHEP layer calls these) --------------------------

    @staticmethod
    def _use_host_ice_candidates_only() -> None:
        """Clear aiortc's default (external STUN) ICE servers.

        The streamer runs on the printer's LAN; the WHEP layer waits for
        ICE gathering to complete before answering, and with the default
        stun.l.google.com server that can stall indefinitely when STUN is
        unreachable. With host candidates only, gathering completes
        immediately (MediaMTX behaves the same way). Browsers then connect
        directly to the server's host candidates.
        """
        try:
            from aiortc import RTCIceGatherer

            RTCIceGatherer.getDefaultIceServers = classmethod(lambda cls: [])
            logger.info("WebRTC: using host candidates only (no external STUN)")
        except Exception:  # noqa: BLE001
            logger.debug("could not clear default ICE servers", exc_info=True)

    def _on_peer_connected(self, pc: Any) -> None:
        """Called by the WHEP layer after a new peer's track is set up."""
        sender = None
        for t in pc.getTransceivers():
            if getattr(t, "kind", None) == "video" and getattr(t, "sender", None) is not None:
                sender = t.sender
                break
        if sender is not None:
            self._hook_pli(sender)
        self.request_keyframe("new client connected")

    def _hook_pli(self, sender: Any) -> None:
        """Wrap the sender's RTCP handler so PLI/FIR triggers a forced
        keyframe (rate limited). The driver latency for force_key_frame is
        about 2-3 frames (P2.2 F5)."""
        if getattr(sender, "_spyglass_pli_hooked", False):
            return
        try:
            from aiortc.rtp import RTCP_PSFB_FIR, RTCP_PSFB_PLI, RtcpPsfbPacket
        except ImportError:  # pragma: no cover
            return

        original = sender._handle_rtcp_packet

        async def patched(packet: Any) -> None:
            if isinstance(packet, RtcpPsfbPacket) and packet.fmt in (RTCP_PSFB_PLI, RTCP_PSFB_FIR):
                logger.info("PLI/FIR received from client")
                self.request_keyframe("PLI")
            await original(packet)

        sender._handle_rtcp_packet = patched
        sender._spyglass_pli_hooked = True

    def request_keyframe(self, reason: str) -> None:
        now = time.monotonic()
        if now - self._last_keyframe_request < 0.25:
            return
        self._last_keyframe_request = now
        if self.encoder is not None and self._branch_active:
            logger.info("force_key_frame (%s)", reason)
            self.encoder.force_keyframe()

    # -- server ---------------------------------------------------------------

    def configure(self, *args: Any, **kwargs: Any) -> None:
        # libcamera style configure(); resolution/fps are set in __init__.
        return None

    def start_and_run_server(
        self,
        config: ServerConfig,
        use_sw_encoding: bool = False,
        mjpeg_linger_seconds: float = -1,
        webrtc_linger_seconds: float = 5,
        mjpg_quality: Any | None = None,
        h264_quality: Any | None = None,
    ) -> None:
        if use_sw_encoding:
            logger.warning("Software encoding flag is not applicable to the V4L2 backend and is ignored.")
        self.webrtc_linger_seconds = webrtc_linger_seconds

        if Gst is None:
            raise RuntimeError("GStreamer Python bindings are not available (python3-gi / gir1.2-gst-1.0)")

        if _webrtc_enabled():
            self._use_host_ice_candidates_only()

        self._build_pipeline()

        from spyglass.server.http_server import StreamingHandler

        handler_cls = type("V4L2StreamingHandler", (StreamingHandler,), {"v4l2_backend": self})
        handler_cls.mjpeg_encoder = None
        if _webrtc_enabled() and self.encoder is not None:
            handler_cls.h264_encoder = self
            handler_cls.on_webrtc_peer_connected = self._on_peer_connected
        else:
            handler_cls.h264_encoder = None

        def get_frame(handler: StreamingHandler) -> bytes:
            return self.mjpeg_source.get()

        self._run_server(config, handler_cls, get_frame)

    def stop(self) -> None:
        self.stop_h264_branch()
        if self._pipeline is not None:
            try:
                self._pipeline.set_state(Gst.State.NULL)
            except Exception:  # noqa: BLE001
                pass

    # -- spike debug endpoints -------------------------------------------------

    def debug_stats_json(self) -> str:
        enc = self.encoder.stats if self.encoder is not None else {}
        now = time.monotonic()
        session_frames = enc.get("frames", 0) - enc.get("session_start_frames", 0)
        fps = session_frames / (now - enc["started"]) if enc.get("started") else 0
        qp = self.encoder._qp if self.encoder is not None else (0, 0)
        return (
            '{"encoder": %s, "fps": %.2f, "mjpeg_frames": %d, '
            '"h264_branch_active": %s, "webrtc_refs": %d, "qp": [%d, %d]}'
        ) % (
            str(enc).replace("'", '"'),
            fps,
            self.mjpeg_source.frames,
            str(self._branch_active).lower(),
            self._branch_refs,
            qp[0],
            qp[1],
        )

    def debug_force_keyframe(self) -> None:
        self.request_keyframe("debug")

    def debug_set_qp(self, qp_i: int, qp_p: int) -> None:
        if self.encoder is not None:
            logger.info("debug: set_qp(%d, %d)", qp_i, qp_p)
            self.encoder.set_qp(qp_i, qp_p)


# ---------------------------------------------------------------------------
# CLI helpers
# ---------------------------------------------------------------------------


def create_v4l2_camera(args: Any, width: int, height: int, encoder_device: str | None) -> V4L2:
    """Build the generic V4L2 backend from CLI args.

    WebRTC enablement is read at call time via _webrtc_enabled(); the CLI
    calls set_webrtc_enabled() before this function runs.
    """
    return V4L2(
        device=args.v4l2_device,
        encoder_device=encoder_device if (encoder_device and not args.no_h264) else None,
        width=width,
        height=height,
        fps=args.fps,
        webrtc_linger_seconds=args.webrtc_linger_seconds,
        qp_i=args.h264_qp_i,
        qp_p=args.h264_qp_p,
        gop_size=args.h264_gop,
        prepend_spspps=args.h264_prepend,
        min_qp=args.h264_min_qp,
        max_qp=args.h264_max_qp,
        enable_webrtc=_webrtc_enabled(),
    )
