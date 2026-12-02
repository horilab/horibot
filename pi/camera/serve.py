"""카메라 파이 서비스 (docs/decisions/0048-pendant-screen.md의 5, 0039, 0044의 5): 꽂힌 카메라의 미리보기를 HTTPS로
화면에 내고(horibot_camera.preview), D405면 PC로 가는 원본(컬러·뎁스, 0039)도 낸다. 유닛 horilab-camera가 늘 띄운다.

uv run serve.py [--tls /var/lib/horilab/tls/home.pem] [--port 443] [--camera auto|d405|uvc] [--device /dev/video0]
                [--raw-port 5555]

- 카메라는 켤 때 고른다(auto): RealSense가 있으면 D405, 없으면 MJPEG를 내는 USB 카메라(UVC, 셀 카메라).
- 카메라는 보는 쪽(화면, PC의 원본 받기)이 있을 때만 켠다. 원본은 zmq XPUB라 PC가 구독하면 보는 쪽으로 센다.
- 원본(D405): 포트에 영상(머리 + 뎁스 Z16 + 컬러 YUYV, horibot_camera.message), 포트 + 1에 시계 재기. 받는 쪽은
  PC의 tools/d405_view.py와 horibot_camera.receiver다.
- 미리보기(D405): 컬러 YUYV를 Y, U, V 평면으로 나눠 simplejpeg로 누른다. 보낼 장만 누른다.
- 미리보기(UVC): 카메라가 낸 640×480 MJPEG를 다시 누르지 않고 보낸다 (장마다 16 kB쯤, hori3 2026-12-01).
- D405는 장이 STALL_S 동안 오지 않으면 카메라를 다시 연다 (꽂고 처음 켤 때 영상이 오지 않을 때가 있다, 0031).
- 10분마다 보는 쪽, 낸 장, 빠진 장, 온도를 한 줄 쓴다 (journalctl -u horilab-camera).
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import queue
import signal
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import zmq

from horibot_camera import preview
from horibot_camera.message import Header, encode, end_message, exposure_middle
from horibot_camera.preview import Hub, Picture, Sink

RAW_QUEUE = 30  # 원본을 보내는 쪽 큐 (장). 넘으면 버리므로 메모리와 늦음이 끝없이 늘지 않는다
FIRST_FRAME_MS = 5000  # 카메라를 연 뒤 첫 장을 기다리는 시간
STALL_S = 5.0  # 이만큼 장이 오지 않으면 카메라를 다시 연다
OPEN_TRIES = 4
RETRY_S = 10.0  # 카메라를 열지 못했을 때 다시 해 보기까지
REPORT_S = 600.0


def temperature() -> float | None:
    try:
        return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        return None


# --- PC로 가는 원본 (D405) ----------------------------------------------------------------------------


class Raw:
    """원본을 PC로 보내는 zmq XPUB 하나와 시계 재기 REP. 소켓은 제 스레드에서만 쓴다: 카메라 스레드는 큐에 넣는다.

    구독하는 쪽이 생기면(XPUB는 첫 구독과 마지막 구독 끊김만 알린다) demand(+1), 다 떠나면 demand(-1)을 부른다.
    """

    def __init__(self, port: int) -> None:
        self.port = port
        self.ctx = zmq.Context()
        self.queue: queue.Queue[list[Any]] = queue.Queue(maxsize=RAW_QUEUE)
        self.demand: Callable[[int], None] = lambda _: None
        self.subscribed = False
        self._stop = threading.Event()
        self._threads = [
            threading.Thread(target=self._publish, daemon=True),
            threading.Thread(target=self._clock, daemon=True),
        ]

    def start(self) -> None:
        for thread in self._threads:
            thread.start()

    def send(self, parts: list[Any]) -> None:
        with contextlib.suppress(queue.Full):
            self.queue.put_nowait(parts)

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(2)
        self.ctx.term()

    def _publish(self) -> None:
        pub = self.ctx.socket(zmq.XPUB)
        pub.setsockopt(zmq.SNDHWM, RAW_QUEUE)
        pub.bind(f"tcp://*:{self.port}")
        poller = zmq.Poller()
        poller.register(pub, zmq.POLLIN)
        try:
            while not self._stop.is_set():
                if poller.poll(20):
                    event = pub.recv()
                    if event[:1] == b"\x01" and not self.subscribed:
                        self.subscribed = True
                        self.demand(+1)
                    elif event[:1] == b"\x00" and self.subscribed:
                        self.subscribed = False
                        self.demand(-1)
                while True:
                    try:
                        parts = self.queue.get_nowait()
                    except queue.Empty:
                        break
                    with contextlib.suppress(zmq.Again):
                        pub.send_multipart(parts, zmq.NOBLOCK)
        finally:
            pub.close(linger=1000)

    def _clock(self) -> None:
        rep = self.ctx.socket(zmq.REP)
        rep.bind(f"tcp://*:{self.port + 1}")
        try:
            while not self._stop.is_set():
                if rep.poll(200):
                    rep.recv()
                    rep.send(repr(time.time()).encode())
        finally:
            rep.close(0)


# --- D405 ---------------------------------------------------------------------------------------------


def lens_values(stream: Any) -> dict[str, Any]:
    """흐름(pyrealsense2 stream_profile)의 공장 렌즈 값: 원본 머리에 실어 기록이 렌즈 값을 같이 남긴다 (0049)."""
    i = stream.as_video_stream_profile().get_intrinsics()
    return {
        "fx": i.fx,
        "fy": i.fy,
        "cx": i.ppx,
        "cy": i.ppy,
        "width": i.width,
        "height": i.height,
        "model": str(i.model),
        "coeffs": [float(c) for c in i.coeffs],
    }


class D405:
    """D405: 뎁스와 컬러(YUYV)를 같이 받아 원본은 PC로, 컬러는 미리보기로 넘긴다."""

    camera = "D405"

    def __init__(self, width: int, height: int, fps: int, raw: Raw | None) -> None:
        self.width, self.height, self.fps = width, height, fps
        self.raw = raw
        self.seq = 0  # 원본을 보낸 번호 (서비스가 켜질 때 0부터. 카메라를 다시 켜도 이어 센다)
        self.gaps = {"depth": 0, "color": 0, "depth_repeats": 0}
        self.reopened = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, sink: Sink) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, args=(sink,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(5)

    def _open(self) -> tuple[Any, float, dict[str, Any]]:
        import pyrealsense2 as rs

        for attempt in range(1, OPEN_TRIES + 1):
            config = rs.config()
            config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
            config.enable_stream(rs.stream.color, self.width, self.height, rs.format.yuyv, self.fps)
            pipe = rs.pipeline()
            profile = pipe.start(config)
            ok, _ = pipe.try_wait_for_frames(FIRST_FRAME_MS)
            if ok:
                scale = profile.get_device().first_depth_sensor().get_depth_scale()
                lens = {
                    name: lens_values(profile.get_stream(stream))
                    for name, stream in (("color", rs.stream.color), ("depth", rs.stream.depth))
                }
                return pipe, scale, lens
            pipe.stop()
            print(
                f"D405를 열었지만 {FIRST_FRAME_MS} ms 안에 장이 오지 않았다 ({attempt}번째)",
                flush=True,
            )
        raise RuntimeError(f"D405를 {OPEN_TRIES}번 열었지만 영상이 오지 않았다")

    def _run(self, sink: Sink) -> None:
        import pyrealsense2 as rs

        meta_key = rs.frame_metadata_value

        def meta(frame: Any, key: Any) -> float | None:
            return frame.get_frame_metadata(key) if frame.supports_frame_metadata(key) else None

        while not self._stop.is_set():
            try:
                pipe, scale, lens = self._open()
            except RuntimeError as error:
                sink.status(False, str(error))
                self._stop.wait(RETRY_S)
                continue
            sink.status(True)
            last: tuple[int, int] | None = None
            last_frame = time.monotonic()
            try:
                while not self._stop.is_set():
                    ok, frames = pipe.try_wait_for_frames(1000)
                    now = time.monotonic()
                    if not ok:
                        if now - last_frame > STALL_S:
                            print(
                                f"{STALL_S:.0f}초 동안 장이 오지 않아 D405를 다시 연다", flush=True
                            )
                            sink.status(False, "장이 오지 않아 카메라를 다시 여는 중")
                            self.reopened += 1
                            break
                        continue
                    received = time.time()
                    depth, color = frames.get_depth_frame(), frames.get_color_frame()
                    if not depth or not color:
                        continue
                    last_frame = now
                    numbers = (depth.get_frame_number(), color.get_frame_number())
                    if last is not None:
                        self.gaps["depth"] += max(0, numbers[0] - last[0] - 1)
                        self.gaps["color"] += max(0, numbers[1] - last[1] - 1)
                        self.gaps["depth_repeats"] += numbers[0] == last[0]
                    last = numbers
                    captured = exposure_middle(
                        depth.get_timestamp(),
                        meta(depth, meta_key.frame_timestamp),
                        meta(depth, meta_key.sensor_timestamp),
                    )
                    color_bytes = bytes(color.get_data())
                    if self.raw is not None and self.raw.subscribed:
                        header = Header(
                            seq=self.seq,
                            depth_no=numbers[0],
                            color_no=numbers[1],
                            width=self.width,
                            height=self.height,
                            depth_scale=scale,
                            captured=captured,
                            received=received,
                            sent=time.time(),
                            intrinsics=lens,
                        )
                        self.raw.send(encode(header, bytes(depth.get_data()), color_bytes))
                        self.seq += 1
                    sink.picture(
                        Picture(
                            captured_ms=(captured if captured is not None else received) * 1000,
                            width=self.width,
                            height=self.height,
                            make_jpeg=lambda data=color_bytes: preview.yuyv_jpeg(
                                data, self.width, self.height
                            ),
                        )
                    )
            finally:
                pipe.stop()
        sink.status(False)

    def summary(self) -> dict[str, Any]:
        return {"sent": self.seq, "gaps": self.gaps, "reopened": self.reopened}


# --- USB 카메라 (UVC) -----------------------------------------------------------------------------------


class Uvc:
    """MJPEG를 내는 USB 카메라: 카메라가 낸 장을 다시 누르지 않고 미리보기로 넘긴다."""

    def __init__(self, device: str, width: int = 640, height: int = 480, fps: int = 30) -> None:
        self.device, self.width, self.height, self.fps = device, width, height, fps
        self.camera = (
            Path(f"/sys/class/video4linux/{Path(device).name}/name")
            .read_text(errors="replace")
            .split(":")[0]
            .strip()
            or "USB 카메라"
        )
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, sink: Sink) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, args=(sink,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3)

    def _run(self, sink: Sink) -> None:
        from linuxpy.video.device import BufferType, Device, PixelFormat

        while not self._stop.is_set():
            try:
                with Device(self.device) as cam:
                    cam.set_format(
                        BufferType.VIDEO_CAPTURE, self.width, self.height, PixelFormat.MJPEG
                    )
                    cam.set_fps(BufferType.VIDEO_CAPTURE, self.fps)
                    sink.status(True)
                    for frame in cam:
                        if self._stop.is_set():
                            break
                        # 장의 시각은 단조 시계다: 지금과의 차이로 유닉스 시각으로 옮긴다
                        captured_s = time.time() - (time.monotonic() - frame.timestamp)
                        data = preview.trim_jpeg(bytes(frame))
                        sink.picture(
                            Picture(
                                captured_ms=captured_s * 1000,
                                width=frame.width,
                                height=frame.height,
                                make_jpeg=lambda data=data: data,
                            )
                        )
            except OSError as error:
                sink.status(False, f"카메라를 열지 못했다: {error}")
                self._stop.wait(RETRY_S)
        sink.status(False)


def pick_camera(choice: str) -> str:
    """auto: RealSense가 있으면 d405, 없으면 uvc."""
    if choice != "auto":
        return choice
    try:
        import pyrealsense2 as rs

        if len(rs.context().query_devices()) > 0:
            return "d405"
    except Exception:  # 휠이 없거나 장치를 못 읽으면 USB 카메라로 본다
        pass
    return "uvc"


async def serve(source: preview.Source, raw: Raw | None, args: argparse.Namespace) -> None:
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    assert task is not None
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, task.cancel)

    def started(hub: Hub) -> None:
        if raw is not None:
            raw.demand = lambda delta: loop.call_soon_threadsafe(
                hub.acquire if delta > 0 else hub.release
            )
            raw.start()

    await preview.run(source, None, args.port, args.tls, started=started, report_s=REPORT_S)


def main() -> None:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument(
        "--tls", type=Path, help="열쇠와 인증서 사슬을 묶은 PEM (없으면 HTTP, 시험용)"
    )
    parser.add_argument("--port", type=int, default=443)
    parser.add_argument("--camera", choices=("auto", "d405", "uvc"), default="auto")
    parser.add_argument("--device", default="/dev/video0", help="USB 카메라 (uvc)")
    parser.add_argument(
        "--raw-port", type=int, default=5555, help="D405 원본 (포트 + 1은 시계 재기)"
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    kind = pick_camera(args.camera)
    raw: Raw | None = None
    if kind == "d405":
        raw = Raw(args.raw_port)
        source: preview.Source = D405(args.width, args.height, args.fps, raw)
    else:
        source = Uvc(args.device, args.width, args.height)
    print(f"카메라: {source.camera} ({kind}), 온도 {temperature()} °C", flush=True)
    try:
        with contextlib.suppress(asyncio.CancelledError, KeyboardInterrupt):
            asyncio.run(serve(source, raw, args))
    finally:
        if raw is not None and isinstance(source, D405):
            summary = source.summary()
            for _ in range(3):
                raw.send(end_message(summary))
            time.sleep(0.3)
            raw.close()
            print(f"끝: {summary}", flush=True)


if __name__ == "__main__":
    main()
