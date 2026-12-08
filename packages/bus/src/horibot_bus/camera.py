"""카메라 도우미 (docs/decisions/0053-camera-module.md): 응용과 캘리브레이션 모듈이 버스(Zenoh)로 카메라 모듈에 장을
묻고, 노출을 바꾸고, 미리보기를 받는다.

- 장 묻기(`frames`)의 답은 흐름마다 하나씩, 찍히는 대로 온다. 바이너리다: [머리 길이 4바이트 (빅 엔디언)][머리:
  봉투 JSON][흐름 바이트]. 미리보기와 영상 흘림도 같은 꼴이다 (`pack`, `unpack`).
- 답 합치기를 끄고 묻는다: Zenoh의 기본은 답을 물음이 끝난 뒤에 모으고 같은 키의 답은 마지막 하나만 남긴다.
- 흐름 바이트는 카메라가 낸 꼴 그대로다 (머리의 `format`): 깊이 Z16(u16 리틀 엔디언, 한 칸이 `depth_scale_m`),
  왼쪽 눈 영상 UYVY, 컬러 YUYV, 셀 카메라 JPEG. 화소로 바꾸는 것은 받는 쪽이 한다.
- 다 내지 못한 물음(기다림 상한을 넘었다, 장이 오지 않는다)은 끝에 `camera_reply`가 온다: `CameraError`에 그때까지
  받은 장을 싣는다.
"""

import struct
import threading
import time
from dataclasses import dataclass, field

import zenoh
from pydantic import TypeAdapter

from horibot_bus import bus

HEAD = struct.Struct(">I")
"""바이너리 메시지 앞의 머리 길이 (4바이트, 빅 엔디언: 카메라 파이 미리보기와 같다)"""

QUERY_MARGIN = 2.0
"""물음의 기다림 상한에 더해 기다리는 몫 [s] (카메라 모듈이 상한에서 끝내는 답이 오가는 동안)"""

_MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)

type ExposureCondition = bus.ExposureAny | bus.ExposureSettled | bus.ExposureValue
"""장 묻기의 노출 조건 (아무 장, 가라앉은 장, 준 값)"""
type ExposureSetting = bus.ExposureAuto | bus.ExposureLock | bus.ExposureFixed
"""조작의 노출 설정 (자동, 마지막 장의 값으로 고정, 준 값으로 고정)"""

CAMERA_KEYS = (
    "camera_info",
    "camera_health",
    "camera_frames",
    "camera_control",
    "camera_preview",
    "camera_video",
    "camera_record",
)


def keys(camera: str) -> dict[str, str]:
    """카메라 이름을 넣은 키 (`bus.KEYS`의 camera_ 꼴)."""
    return {name: bus.KEYS[name].replace("{camera}", camera) for name in CAMERA_KEYS}


def pack(head: str | bytes, data: bytes | bytearray | memoryview) -> bytes:
    """바이너리 메시지: [머리 길이][머리 JSON][바이트]."""
    raw = head.encode() if isinstance(head, str) else head
    return b"".join((HEAD.pack(len(raw)), raw, data))


def unpack(payload: bytes | bytearray | memoryview) -> tuple[bus.BusMessage, memoryview]:
    """바이너리 메시지 → (머리 메시지, 뒤의 바이트). 바이트는 복사하지 않는다."""
    view = memoryview(payload)
    (size,) = HEAD.unpack_from(view, 0)
    head = _MESSAGE.validate_json(bytes(view[HEAD.size : HEAD.size + size]))
    return head, view[HEAD.size + size :]


@dataclass(frozen=True)
class Plane:
    """흐름 하나: 머리와 바이트 (카메라가 낸 꼴 그대로)."""

    head: bus.PlaneHead
    data: memoryview


@dataclass
class Frame:
    """장 하나: 물은 흐름들."""

    frame: int
    """카메라 모듈이 매긴 장 번호"""
    index: int
    """물음의 몇째 장인가 (0부터)"""
    captured_ms: float
    """찍은 때 [ms] (버스 시각)"""
    planes: dict[str, Plane] = field(default_factory=dict)


class CameraError(RuntimeError):
    """카메라 모듈이 다 답하지 못했다 (답의 갈래와 까닭). `frames`는 그때까지 받은 장이다."""

    def __init__(self, reply: bus.CameraReply, frames: list[Frame] | None = None) -> None:
        super().__init__(f"{reply.code}: {reply.detail or ''}")
        self.reply = reply
        self.frames = frames or []


class CameraTimeout(TimeoutError):
    """카메라 모듈이 상한 안에 답하지 않았다 (떠 있지 않거나 멈췄다)."""


class Camera:
    """카메라 모듈 하나와 말한다. 한 모듈(`sender`)에 카메라마다 하나를 쓴다: 물음 번호는 보내는 모듈이 매긴다."""

    def __init__(self, session: zenoh.Session, camera: str, *, sender: str) -> None:
        self.camera = camera
        self.sender = sender
        self.keys = keys(camera)
        self._session = session
        self._lock = threading.Lock()
        self._seq: dict[str, int] = {}
        self._next_id = 0

    def _envelope(self, key: str, message: str, body: object) -> tuple[int, str]:
        with self._lock:
            seq = self._seq.get(key, 0)
            self._seq[key] = seq + 1
            request_id = self._next_id
            self._next_id += 1
        fields = {
            "sender": self.sender,
            "id": request_id,
            "seq": seq,
            "t": int(time.time() * 1000),
            "type": message,
            "body": body,
        }
        envelope = _MESSAGE.validate_python(fields)
        return request_id, envelope.model_dump_json(by_alias=True, exclude_none=True)

    def frames(
        self,
        count: int,
        *,
        after_ms: float | None = None,
        streams: list[str] | None = None,
        exposure: ExposureCondition | None = None,
        timeout_ms: int | None = None,
        tag: str | None = None,
    ) -> list[Frame]:
        """`after_ms`(버스 시각, 없으면 지금) 뒤에 찍힌 장 `count`개. 노출 조건(`exposure`)을 지나는 장만 센다."""
        query = bus.FramesQuery(
            after_ms=after_ms,
            count=count,
            streams=list(streams or []),
            exposure=exposure,
            timeout_ms=timeout_ms,
            tag=tag,
        )
        body = query.model_dump(by_alias=True, exclude_none=True)
        request_id, payload = self._envelope(self.keys["camera_frames"], "frames", body)
        wait = (timeout_ms if timeout_ms is not None else 2000 + 1000 * count) / 1000 + QUERY_MARGIN
        frames: dict[int, Frame] = {}
        answered = False
        for reply in self._session.get(
            self.keys["camera_frames"],
            payload=payload,
            consolidation=zenoh.ConsolidationMode.NONE,
            timeout=wait,
        ):
            if reply.ok is None:
                continue
            raw = reply.ok.payload.to_bytes()
            answered = True
            if raw[:1] == b"{":
                message = _MESSAGE.validate_json(raw)
                if isinstance(message, bus.CameraReplyMsg) and message.id == request_id:
                    if message.body.code != bus.ReplyCode.ok:
                        raise CameraError(message.body, _ordered(frames))
                continue
            head, data = unpack(raw)
            if not isinstance(head, bus.PlaneMsg) or head.id != request_id:
                continue
            plane = head.body
            frame = frames.setdefault(
                plane.frame, Frame(plane.frame, plane.index, plane.captured_ms)
            )
            frame.planes[plane.stream] = Plane(plane, data)
        if not answered:
            raise CameraTimeout(f"{self.keys['camera_frames']}: {wait:g} s 안에 답이 없다")
        return _ordered(frames)

    def control(
        self,
        *,
        exposure: ExposureSetting | None = None,
        mode: str | None = None,
        timeout: float = 25.0,
    ) -> bus.CameraReply:
        """노출이나 모드를 바꾼다. 답은 새 값이 실린 첫 장을 본 뒤에 온다. 받지 않았으면 `CameraError`."""
        body = bus.CameraControl(exposure=exposure, mode=mode).model_dump(
            by_alias=True, exclude_none=True
        )
        request_id, payload = self._envelope(self.keys["camera_control"], "camera_control", body)
        for reply in self._session.get(
            self.keys["camera_control"], payload=payload, timeout=timeout
        ):
            if reply.ok is None:
                continue
            message = _MESSAGE.validate_json(reply.ok.payload.to_bytes())
            if isinstance(message, bus.CameraReplyMsg) and message.id == request_id:
                if message.body.code != bus.ReplyCode.ok:
                    raise CameraError(message.body)
                return message.body
        raise CameraTimeout(f"{self.keys['camera_control']}: {timeout:g} s 안에 답이 없다")

    def info(self, timeout: float = 2.0) -> bus.CameraModuleInfo:
        """카메라 모듈 정보 (원천, 모드, 흐름, 렌즈 값, 기록 설정)."""
        for reply in self._session.get(self.keys["camera_info"], timeout=timeout):
            if reply.ok is None:
                continue
            message = _MESSAGE.validate_json(reply.ok.payload.to_bytes())
            if isinstance(message, bus.CameraModuleInfoMsg):
                return message.body
        raise CameraTimeout(f"{self.keys['camera_info']}: {timeout:g} s 안에 답이 없다")

    def preview(
        self, after: int | None = None, *, timeout_ms: int | None = None
    ) -> tuple[bus.PictureHead, bytes]:
        """`after` 장 번호 뒤의 장 하나 (JPEG)."""
        body = bus.PreviewQuery(after=after, timeout_ms=timeout_ms).model_dump(
            by_alias=True, exclude_none=True
        )
        request_id, payload = self._envelope(self.keys["camera_preview"], "preview", body)
        wait = (timeout_ms if timeout_ms is not None else 2000) / 1000 + QUERY_MARGIN
        for reply in self._session.get(self.keys["camera_preview"], payload=payload, timeout=wait):
            if reply.ok is None:
                continue
            raw = reply.ok.payload.to_bytes()
            if raw[:1] == b"{":
                message = _MESSAGE.validate_json(raw)
                if isinstance(message, bus.CameraReplyMsg) and message.id == request_id:
                    raise CameraError(message.body)
                continue
            head, data = unpack(raw)
            if isinstance(head, bus.PictureMsg) and head.id == request_id:
                return head.body, bytes(data)
        raise CameraTimeout(f"{self.keys['camera_preview']}: {wait:g} s 안에 답이 없다")


def _ordered(frames: dict[int, Frame]) -> list[Frame]:
    return sorted(frames.values(), key=lambda frame: frame.index)
