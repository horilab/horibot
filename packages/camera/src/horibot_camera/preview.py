"""카메라 파이의 미리보기 (docs/decisions/0048-pendant-screen.md의 5, 0039, 0044의 5): 화면이 그렸다고 알린 만큼만
가장 새 장을 JPEG로 보낸다. 메시지는 horibot_bus.api의 타입이다 (원본은 crates/api의 camera).

- 장은 바이너리 메시지 하나다: [머리 길이 4바이트 (빅 엔디언)][머리 JSON (camera_frame)][JPEG]. 카메라 상태는 텍스트
  메시지(camera_status)로 붙자마자 한 번, 바뀔 때마다 보낸다.
- 아직 그려지지 않은 장이 IN_FLIGHT보다 적을 때만 그때의 가장 새 장을 보낸다. 그 사이에 온 장은 버린다. 보는 쪽마다
  초당 MAX_FPS장을 넘지 않는다. 보는 쪽이 주소에 장 수를 고르면(`/preview?fps=30`) VIEWER_MAX_FPS까지 그 값이다
  (PC의 셀 카메라 모듈이 손끝 떨림을 볼 때, docs/decisions/0053-camera-module.md). JPEG는 보낼 장만 누른다 (D405는 YUYV를 받아 누르고, 스스로 JPEG를 내는 카메라는
  그대로 보낸다).
- 원천(카메라)은 보는 쪽이 있을 때만 켠다: 마지막 쪽이 떠나고 IDLE_OFF_S 뒤에 끈다 (열과 전기). PC로 원본을 받는
  쪽(D405)도 보는 쪽으로 센다 (pi/camera/serve.py).
- 출처 검사 (0048의 8): 브라우저가 연 연결은 Origin이 이 파이와 같은 컴퓨터이거나, 같은 집 안 이름 영역(앞 이름만
  다른 https 주소, hori1.home.… 과 hori2.home.…)이어야 받는다. Origin이 없는 손님(명령 줄 도구)은 받는다.
- 1초마다 웹소켓 핑을 보낸다: 장이 멈춘 동안 조용한 연결을 끊는 출입구가 있다 (0048의 5, 조사 6).
- 인증서 파일(열쇠와 사슬을 묶은 PEM)이 바뀌면 30초 안에 다시 읽는다. 처음에 없으면 생길 때까지 기다린다.

PC에서 가짜 원천(번호 막대가 움직이는 그림)으로 띄운다 (화면 개발, 끝에서 끝까지 시험):

    uv run python -m horibot_camera.preview --fake [--host 127.0.0.1] [--port 5801]
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import contextlib
import http
import os
import ssl
import struct
import sys
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol
from urllib.parse import parse_qs, urlsplit

import numpy as np
import simplejpeg
from horibot_bus import api
from pydantic import TypeAdapter, ValidationError
from websockets.asyncio.server import ServerConnection, serve
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Request, Response

PATH = "/preview"
# 아직 그려지지 않았는데 보낸 장의 상한 (crates/api의 PREVIEW_IN_FLIGHT와 같다)
IN_FLIGHT = 2
PING_S = 1.0
# 마지막 보는 쪽이 떠난 뒤 원천을 끄기까지 [s]: 화면을 잠깐 바꾸거나 다시 붙을 때 카메라를 다시 열지 않는다
IDLE_OFF_S = 10.0
CERT_CHECK_S = 30.0
# 처음 값 (0048의 5, 가정): 폰 LTE에서 재서 고친다
QUALITY = 70
MAX_FPS = 10.0
# 보는 쪽이 주소로 고를 수 있는 가장 큰 장 수: 이동 확인 판에서 손끝 떨림을 셀 영상으로 본다 (0053)
VIEWER_MAX_FPS = 30.0

TO_CAMERA: TypeAdapter[api.CameraDrawnMsg] = TypeAdapter(api.ToCameraEnvelope)


def now_ms() -> int:
    return int(time.time() * 1000)


@dataclass
class Picture:
    """원천이 낸 장 하나. JPEG는 보낼 때 한 번만 만든다 (보내지 않는 장은 누르지 않는다)."""

    captured_ms: float  # 찍은 때 (이 컴퓨터 시계의 유닉스 시각 [ms])
    width: int
    height: int
    make_jpeg: Callable[[], bytes]
    _jpeg: bytes | None = field(default=None, repr=False)
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def jpeg(self) -> bytes:
        with self._lock:
            if self._jpeg is None:
                self._jpeg = self.make_jpeg()
            return self._jpeg


def yuyv_jpeg(data: bytes, width: int, height: int, quality: int = QUALITY) -> bytes:
    """YUYV(화소 둘이 Y0 U Y1 V) 한 장을 RGB로 바꾸지 않고 Y, U, V 평면으로 나눠 JPEG(4:2:2)로 누른다 (D405 컬러,
    0048의 5)."""
    raw = np.frombuffer(data, dtype=np.uint8).reshape(height, width * 2)
    y = np.ascontiguousarray(raw[:, 0::2])
    u = np.ascontiguousarray(raw[:, 1::4])
    v = np.ascontiguousarray(raw[:, 3::4])
    return simplejpeg.encode_jpeg_yuv_planes(y, u, v, quality=quality)


def trim_jpeg(data: bytes) -> bytes:
    """카메라가 낸 JPEG에서 끝 표시(FF D9) 뒤에 채운 바이트를 뗀다 (UVC 카메라는 0으로 채워 낸다)."""
    end = data.rfind(b"\xff\xd9")
    return data[: end + 2] if end >= 0 else data


class Sink(Protocol):
    """원천이 장과 상태를 넘기는 곳. 원천의 스레드에서 부른다."""

    def picture(self, picture: Picture) -> None: ...

    def status(self, streaming: bool, detail: str | None = None) -> None: ...


class Source(Protocol):
    """카메라: 켜면 제 스레드에서 장과 상태를 sink로 넘긴다."""

    camera: str  # 모델 이름 ("D405")

    def start(self, sink: Sink) -> None: ...

    def stop(self) -> None: ...


def frame_message(seq: int, picture: Picture, jpeg: bytes) -> bytes:
    """장 메시지: [머리 길이 4바이트 (빅 엔디언)][머리 JSON][JPEG]."""
    head = api.CameraFrameMsg(
        seq=seq,
        t=now_ms(),
        body=api.CameraFrame(
            captured_ms=round(picture.captured_ms, 1),
            width=picture.width,
            height=picture.height,
        ),
    ).model_dump_json(exclude_none=True)
    raw = head.encode()
    return struct.pack(">I", len(raw)) + raw + jpeg


def status_message(seq: int, camera: str, streaming: bool, detail: str | None) -> str:
    return api.CameraStatusMsg(
        seq=seq,
        t=now_ms(),
        body=api.CameraStatus(camera=camera, streaming=streaming, detail=detail),
    ).model_dump_json(exclude_none=True)


def _hostname(netloc: str) -> str:
    """주소의 이름 부분 (포트와 IPv6 괄호를 뗀다)."""
    host = netloc.strip().lower()
    if host.startswith("["):
        return host[1 : host.find("]")] if "]" in host else host
    return host.rsplit(":", 1)[0] if host.count(":") == 1 else host


def allowed_origin(origin: str | None, host: str | None) -> bool:
    """브라우저가 붙인 출처를 받는가 (0048의 8). 출처가 없으면 브라우저가 아니라 받는다."""
    if origin is None:
        return True
    if host is None:
        return False
    parts = urlsplit(origin)
    origin_host = (parts.hostname or "").lower()
    own = _hostname(host)
    if not origin_host:
        return False
    if origin_host == own:  # 같은 컴퓨터 (PC 개발, 시험)
        return True
    # 같은 집 안 이름 영역: https이고, 앞 이름만 다르다 (hori1.home.… ↔ hori2.home.…). 영역은 이름이 둘 이상이다
    origin_zone = origin_host.split(".", 1)
    own_zone = own.split(".", 1)
    return (
        parts.scheme == "https"
        and len(origin_zone) == 2
        and len(own_zone) == 2
        and origin_zone[1] == own_zone[1]
        and "." in own_zone[1]
    )


class Hub:
    """원천과 보는 쪽들 사이: 가장 새 장과 카메라 상태를 들고, 보는 쪽이 있을 때만 원천을 켠다.

    원천의 스레드는 picture()와 status()만 부르고(이벤트 루프로 넘긴다), 나머지는 이벤트 루프에서 부른다.
    """

    def __init__(
        self,
        source: Source,
        loop: asyncio.AbstractEventLoop,
        idle_off_s: float = IDLE_OFF_S,
        max_fps: float = MAX_FPS,
    ) -> None:
        self.source = source
        self.loop = loop
        self.idle_off_s = idle_off_s
        self.min_gap_s = 1.0 / max_fps
        self.latest: Picture | None = None
        self.version = 0  # 새 장마다 하나씩
        self.streaming = False
        self.detail: str | None = "카메라를 켜는 중"
        self.users = 0
        self.running = False
        self.pictures = 0  # 원천이 낸 장 (알림 줄)
        self._waiters: set[asyncio.Event] = set()
        self._off: asyncio.TimerHandle | None = None

    # 원천의 스레드에서 부른다
    def picture(self, picture: Picture) -> None:
        self.loop.call_soon_threadsafe(self._put, picture)

    def status(self, streaming: bool, detail: str | None = None) -> None:
        self.loop.call_soon_threadsafe(self._set_status, streaming, detail)

    # 이벤트 루프에서 부른다
    def _put(self, picture: Picture) -> None:
        if not self.running:
            return
        self.latest = picture
        self.version += 1
        self.pictures += 1
        self._wake()

    def _set_status(self, streaming: bool, detail: str | None) -> None:
        if not self.running and streaming:
            return
        if (streaming, detail) != (self.streaming, self.detail):
            self.streaming, self.detail = streaming, detail
            self._wake()

    def _wake(self) -> None:
        for waiter in self._waiters:
            waiter.set()

    def listen(self, waiter: asyncio.Event) -> None:
        self._waiters.add(waiter)

    def unlisten(self, waiter: asyncio.Event) -> None:
        self._waiters.discard(waiter)

    def acquire(self) -> None:
        """보는 쪽이 하나 늘었다: 원천이 꺼져 있으면 켠다."""
        self.users += 1
        if self._off is not None:
            self._off.cancel()
            self._off = None
        if not self.running:
            self.running = True
            self.detail = "카메라를 켜는 중"
            self._wake()
            self.source.start(self)

    def release(self) -> None:
        """보는 쪽이 하나 줄었다: 아무도 없으면 조금 뒤에 원천을 끈다."""
        self.users = max(0, self.users - 1)
        if self.users == 0 and self.running and self._off is None:
            self._off = self.loop.call_later(self.idle_off_s, self._stop)

    def _stop(self) -> None:
        self._off = None
        if self.users > 0 or not self.running:
            return
        self.running = False
        self.source.stop()
        self.latest = None
        self.streaming, self.detail = False, "보는 쪽이 없어 카메라를 껐다"

    def close(self) -> None:
        if self._off is not None:
            self._off.cancel()
            self._off = None
        if self.running:
            self.running = False
            self.source.stop()


def viewer_gap(path: str | None, default_gap: float) -> float:
    """보는 쪽이 주소에 고른 장 수(`?fps=30`)의 간격 [s]. 없거나 틀리거나 VIEWER_MAX_FPS를 넘으면 기본."""
    values = parse_qs(urlsplit(path or "").query).get("fps", [])
    try:
        fps = float(values[0])
    except (IndexError, ValueError):
        return default_gap
    if not 0 < fps <= VIEWER_MAX_FPS:
        return default_gap
    return 1.0 / fps


async def handle(hub: Hub, ws: ServerConnection) -> None:
    """보는 쪽 하나: 상태를 알리고, 그렸다는 알림이 온 만큼만 가장 새 장을 보낸다."""
    gap = viewer_gap(ws.request.path if ws.request is not None else None, hub.min_gap_s)
    wake = asyncio.Event()
    hub.listen(wake)
    hub.acquire()
    seq = 0
    pending: collections.deque[int] = (
        collections.deque()
    )  # 보냈는데 아직 그렸다는 알림이 없는 장의 번호
    sent_version = 0
    sent_at = -1e9  # 마지막 장을 보낸 때 (루프 시계)
    told: tuple[bool, str | None] | None = None
    loop = asyncio.get_running_loop()
    timer: asyncio.TimerHandle | None = None

    async def read() -> None:
        async for message in ws:
            if isinstance(message, bytes):
                continue
            try:
                drawn = TO_CAMERA.validate_json(message)
            except ValidationError:
                continue
            while pending and pending[0] <= drawn.body.frame:
                pending.popleft()
            wake.set()

    reader = asyncio.create_task(read())
    try:
        while not reader.done():
            wake.clear()
            if (hub.streaming, hub.detail) != told:
                told = (hub.streaming, hub.detail)
                await ws.send(status_message(seq, hub.source.camera, *told))
                seq += 1
            picture = hub.latest
            if picture is not None and hub.version != sent_version and len(pending) < IN_FLIGHT:
                early = sent_at + gap - loop.time()
                if early <= 0:
                    sent_version = hub.version
                    sent_at = loop.time()
                    jpeg = await asyncio.to_thread(picture.jpeg)
                    await ws.send(frame_message(seq, picture, jpeg))
                    pending.append(seq)
                    seq += 1
                    continue
                if timer is None or timer.cancelled() or timer.when() < loop.time():
                    timer = loop.call_later(early, wake.set)
            waiting = asyncio.create_task(wake.wait())
            await asyncio.wait({waiting, reader}, return_when=asyncio.FIRST_COMPLETED)
            waiting.cancel()
    except ConnectionClosed:
        pass
    finally:
        if timer is not None:
            timer.cancel()
        reader.cancel()
        with contextlib.suppress(asyncio.CancelledError, ConnectionClosed):
            await reader
        hub.unlisten(wake)
        hub.release()


def check_request(connection: ServerConnection, request: Request) -> Response | None:
    """미리보기 길이 아니거나 출처가 다르면 받지 않는다 (0048의 8)."""
    if urlsplit(request.path).path != PATH:
        return connection.respond(http.HTTPStatus.NOT_FOUND, "미리보기는 /preview다\n")
    if not allowed_origin(request.headers.get("Origin"), request.headers.get("Host")):
        return connection.respond(http.HTTPStatus.FORBIDDEN, "다른 출처의 화면은 받지 않는다\n")
    return None


class Certificate:
    """HTTPS의 열쇠와 인증서 사슬 (한 PEM 파일). 바뀌면 새 연결부터 새것을 쓴다."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        self.context.minimum_version = ssl.TLSVersion.TLSv1_2
        self.loaded: int | None = None

    def reload(self) -> bool:
        """바뀌었으면 다시 읽는다. 읽었으면 참."""
        try:
            stamp = os.stat(self.path).st_mtime_ns
        except OSError:
            return False
        if stamp == self.loaded:
            return False
        self.context.load_cert_chain(self.path)
        self.loaded = stamp
        return True


async def run(
    source: Source,
    host: str | None,
    port: int,
    certificate: Path | None = None,
    started: Callable[[Hub], None] | None = None,
    report_s: float = 60.0,
    idle_off_s: float = IDLE_OFF_S,
    max_fps: float = MAX_FPS,
) -> None:
    """미리보기 서버를 띄우고 끝날 때까지 돈다 (SIGTERM, Ctrl+C)."""
    loop = asyncio.get_running_loop()
    hub = Hub(source, loop, idle_off_s, max_fps)
    tls: Certificate | None = None
    if certificate is not None:
        tls = Certificate(certificate)
        waited = 0.0
        while not tls.reload():
            if waited % 60 == 0:
                print(f"인증서를 기다린다: {certificate}", flush=True)
            await asyncio.sleep(5)
            waited += 5
    try:
        async with serve(
            lambda ws: handle(hub, ws),
            host,
            port,
            ssl=None if tls is None else tls.context,
            process_request=check_request,
            compression=None,  # JPEG는 더 줄지 않는다
            ping_interval=PING_S,
            ping_timeout=20,
            max_size=4096,  # 받는 것은 그렸다는 짧은 글뿐이다
        ):
            scheme = "ws" if tls is None else "wss"
            print(f"미리보기: {scheme}://{host or '*'}:{port}{PATH} ({source.camera})", flush=True)
            if started is not None:
                started(hub)
            last = time.monotonic()
            while True:
                await asyncio.sleep(CERT_CHECK_S if tls is not None else report_s)
                if tls is not None and tls.reload():
                    print("인증서를 다시 읽었다", flush=True)
                if time.monotonic() - last >= report_s:
                    last = time.monotonic()
                    print(
                        f"보는 쪽 {hub.users}, 카메라 {'켜짐' if hub.running else '꺼짐'}, 낸 장 "
                        f"{hub.pictures}, {hub.detail or ''}",
                        flush=True,
                    )
    finally:
        hub.close()


class FakeSource:
    """가짜 원천: 회색 바탕에 장 번호만큼 옮겨 가는 막대. 화면 개발과 시험에 쓴다."""

    camera = "가짜 카메라"

    def __init__(self, width: int = 320, height: int = 240, fps: float = 10.0) -> None:
        self.width, self.height, self.fps = width, height, fps
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, sink: Sink) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, args=(sink,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2)

    def _run(self, sink: Sink) -> None:
        sink.status(True)
        n = 0
        while not self._stop.wait(1.0 / self.fps):
            image = np.full((self.height, self.width, 3), 90, dtype=np.uint8)
            x = (n * 8) % self.width
            image[:, x : x + 8] = (240, 160, 40)
            picture = Picture(
                captured_ms=time.time() * 1000,
                width=self.width,
                height=self.height,
                make_jpeg=lambda image=image: simplejpeg.encode_jpeg(image, quality=QUALITY),
            )
            sink.picture(picture)
            n += 1


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--fake", action="store_true", help="가짜 원천 (지금은 이것만)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5801)
    parser.add_argument("--tls", type=Path, help="열쇠와 인증서 사슬을 묶은 PEM")
    args = parser.parse_args(argv)
    if not args.fake:
        parser.error("PC에서는 --fake로 띄운다 (카메라 파이는 pi/camera/serve.py)")
    with contextlib.suppress(KeyboardInterrupt):
        asyncio.run(run(FakeSource(), args.host, args.port, args.tls))


if __name__ == "__main__":
    sys.exit(main())
