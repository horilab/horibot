"""셀 카메라의 원천: 카메라 파이 미리보기(WSS `/preview`, 0048의 5)의 손님 (docs/decisions/0053-camera-module.md).

- 카메라 파이는 그렸다는 알림(`camera_drawn`)만큼만 가장 새 장을 JPEG로 보낸다 (아직 그리지 않은 장 2장까지). 받는
  대로 알림을 보내, 파이가 낼 수 있는 빠르기로 받는다. 장은 카메라가 낸 JPEG 그대로다 (다시 누르지 않는다).
- 보는 쪽이 있을 때만 파이가 카메라를 켠다. 그래서 장을 바라는 동안만 붙는다: 물음(장 묻기, 미리보기)이 오거나
  영상 기록이 켜져 있는 동안이고(`wants`), 마지막으로 바란 뒤 `idle_s`가 지나면 끊는다.
- 시각: hori3에는 시계를 묻는 통로가 없다. 장 머리의 보낸 때(봉투의 `t`, 파이 시계)와 PC가 받은 때(벽시계)의 차
  가운데 가장 작은 값을 시계 차로 쓴다: 가장 짧은 망 지연만큼 늦게 본다 (유선 랜에서 1 ms 안팎, 어림).
- 주소는 인자로 받는다 (`wss://<파이>.<집 안 이름 영역>/preview`, 인증서는 Let's Encrypt라 PC의 기본 인증서로 확인한다).
"""

from __future__ import annotations

import asyncio
import queue
import ssl
import struct
import threading
import time
from typing import Any

from horibot_bus import api
from pydantic import ValidationError
from websockets.asyncio.client import ClientConnection, connect
from websockets.exceptions import ConnectionClosed, InvalidHandshake, InvalidURI

from horibot_camera_module.source import SourceFrame, SourcePlane

IDLE_S = (
    10.0  # 마지막으로 바란 뒤 이만큼 지나면 끊는다 (파이도 보는 쪽이 떠나고 10 s 뒤 카메라를 끈다)
)
RETRY_S = 2.0  # 붙지 못하면 이만큼 뒤에 다시
HEAD = struct.Struct(">I")


class PreviewSource:
    """카메라 파이 미리보기의 손님."""

    kind = "preview"

    def __init__(
        self,
        url: str,
        *,
        model: str = "셀 카메라",
        insecure: bool = False,
        idle_s: float = IDLE_S,
    ) -> None:
        self.url = url
        self.detail = url
        self.model = model
        self.idle_s = idle_s
        self._ssl: ssl.SSLContext | None = None
        if url.startswith("wss://"):
            self._ssl = ssl.create_default_context()
            if insecure:
                self._ssl.check_hostname = False
                self._ssl.verify_mode = ssl.CERT_NONE
        self._frames: queue.Queue[SourceFrame] = queue.Queue(maxsize=20)
        self._lock = threading.Lock()
        self._wanted_until = 0.0
        self._offset_ms: float | None = None  # PC 벽시계 − 파이 시계의 가장 작은 값 [ms]
        self.status: str | None = None
        self.connected = False
        self.connections = 0
        self.dropped = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="preview-source", daemon=True)
        self._thread.start()

    # 원천

    def read(self, timeout_s: float) -> SourceFrame | None:
        try:
            return self._frames.get(timeout=timeout_s)
        except queue.Empty:
            return None

    def control(self, command: dict[str, Any]) -> dict[str, Any]:
        return {"ok": False, "error": "셀 카메라 미리보기는 노출과 모드를 바꾸지 않는다"}

    def wants(self, tag: str | None, count: int) -> None:
        with self._lock:
            self._wanted_until = time.monotonic() + self.idle_s

    def missed(self) -> int:
        return self.dropped

    def close(self) -> None:
        self._stop.set()
        self._thread.join(5)

    # 붙기

    def _wanted(self) -> bool:
        with self._lock:
            return time.monotonic() < self._wanted_until

    def _run(self) -> None:
        asyncio.run(self._loop())

    async def _loop(self) -> None:
        while not self._stop.is_set():
            if not self._wanted():
                await asyncio.sleep(0.05)
                continue
            try:
                async with connect(self.url, ssl=self._ssl, open_timeout=5, max_size=None) as ws:
                    self.connected = True
                    self.connections += 1
                    await self._receive(ws)
            except (OSError, ConnectionClosed, InvalidHandshake, InvalidURI, TimeoutError) as error:
                self.status = f"붙지 못했다: {error}"
                await asyncio.sleep(RETRY_S)
            finally:
                self.connected = False

    async def _receive(self, ws: ClientConnection) -> None:
        drawn_seq = 0
        while not self._stop.is_set() and self._wanted():
            try:
                message = await asyncio.wait_for(ws.recv(), timeout=0.2)
            except TimeoutError:
                continue
            if isinstance(message, str):
                self._on_status(message)
                continue
            received_pc = time.perf_counter()
            received_ms = time.time() * 1000
            frame = self._frame(message, received_pc, received_ms)
            if frame is None:
                continue
            # 받는 대로 그렸다고 알린다: 파이가 다음 장을 보낸다
            drawn = api.CameraDrawnMsg(
                seq=drawn_seq,
                t=round(received_ms),
                body=api.CameraDrawn(frame=frame.extra["seq"]),
            )
            drawn_seq += 1
            await ws.send(drawn.model_dump_json(exclude_none=True))
            try:
                self._frames.put_nowait(frame)
            except queue.Full:
                self.dropped += 1

    def _on_status(self, text: str) -> None:
        try:
            status = api.CameraStatusMsg.model_validate_json(text).body
        except ValidationError:
            return
        self.status = status.detail or ("장이 온다" if status.streaming else "장이 오지 않는다")

    def _frame(self, data: bytes, received_pc: float, received_ms: float) -> SourceFrame | None:
        view = memoryview(data)
        (size,) = HEAD.unpack_from(view, 0)
        try:
            message = api.CameraFrameMsg.model_validate_json(
                bytes(view[HEAD.size : HEAD.size + size])
            )
        except ValidationError:
            return None
        head = message.body
        jpeg = view[HEAD.size + size :]
        offset = received_ms - message.t
        if self._offset_ms is None or offset < self._offset_ms:
            self._offset_ms = offset
        captured_wall_ms = head.captured_ms + self._offset_ms
        captured_pc = received_pc - (received_ms - captured_wall_ms) / 1000
        return SourceFrame(
            planes={"color": SourcePlane("color", "jpeg", head.width, head.height, jpeg)},
            captured_pc=captured_pc,
            received_pc=received_pc,
            captured_source_s=head.captured_ms / 1000,
            extra={"seq": message.seq},
        )
