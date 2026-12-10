"""카메라 모듈 (docs/decisions/0053-camera-module.md): 카메라 하나의 최근 장을 들고 버스(Zenoh)로 묻고 답한다.

- 버퍼: 최근 `bus.CAMERA_BUFFER_MS`의 장을 든다 (원천이 받은 버퍼 그대로, 복사하지 않는다).
- 장 묻기(`frames`): "이 버스 시각 뒤에 찍힌 장 n개". 버퍼에 이미 맞는 장이 있으면 바로, 없으면 찍히는 대로 흐름마다
  답 하나를 낸다. 노출 조건(아무 장, 가라앉은 장, 준 값의 5 % 안)을 지나는 장만 센다. 기다림 상한을 넘으면 낸
  데까지 내고 `camera_reply`(failed)로 끝낸다. 물은 시각이 버퍼보다 앞이면 버퍼의 가장 이른 장부터 내고 `early`를 단다.
- 조작(`control`): 원천(카메라 파이 조작 통로)에 넘기고, 새 값이 실린 첫 장을 본 뒤에 답한다.
- 미리보기(`preview`): 그 장 번호 뒤의 장 하나를 JPEG로.
- 영상 흘림(`video`): 왼쪽 눈 영상(없으면 컬러)을 JPEG 품질 90으로 정한 장 수까지 흘린다 (찍은 때의 격자로
  고른다, `FrameRate`). 카메라가 낸 JPEG는 그대로.
- 무손실 기록: `asked`는 물음에 답한 장만, `all`은 받은 장을 다 판 폴더에 쓴다 (`lossless.py`).
- 기록 멈춤: 팔이 꺼져 있거나(로봇 상태의 흐름이 off) 사람 확인 잠금이 걸린 동안, 로봇 상태를 모르는 동안은 영상과
  무손실 장을 쓰지 않는다 (사람 차례의 영상은 없다, 0046의 3). 물음에는 그동안에도 답한다. 시험과 재기에서는 끈다.
- 시각: 장의 찍은 때를 버스 시각 [ms]로 바꿔 싣는다. 셀 시계(`cell/clock`)를 받고 있으면 그것, 아니면 PC 벽시계다
  (실물의 버스 시각, 0050의 11).
- 건강(`health`)은 1 Hz, 정보(`info`)는 바뀔 때와 물을 때, 묻고 답한 것(`record`)은 물음이 끝날 때 낸다.
"""

from __future__ import annotations

import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from importlib import metadata
from pathlib import Path
from typing import Any

import numpy as np
import simplejpeg
import zenoh
from horibot_bus import bus
from horibot_bus.camera import keys as camera_keys
from horibot_bus.camera import pack
from pydantic import TypeAdapter, ValidationError

from horibot_camera.control import mode_name, parse_mode
from horibot_camera_module.lossless import LosslessWriter
from horibot_camera_module.source import Source, SourceFrame, SourcePlane

_MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)

SETTLED_FRAMES = 3  # 가라앉은 장: 그 장까지 잇단 이만큼의 노출이 맞는다 (analysis.md 6절의 규칙)
EXPOSURE_SHARE = 0.05  # 노출이 맞는다: 노출 시간과 게인이 5 % 안
DEFAULT_WAIT_MS = 2000  # 기다림 상한의 바탕 (여기에 장 수 × 장 간격을 더한다)
CONTROL_TIMEOUT_S = (
    20.0  # 조작 뒤 새 값이 실린 장을 기다리는 상한 (모드 바꾸기는 카메라를 다시 연다)
)
STATE_STALE_S = 1.0  # 로봇 상태가 이만큼 오지 않으면 모른다 (상태는 100 Hz)
CLOCK_STALE_S = 1.0  # 셀 시계가 이만큼 오지 않으면 PC 벽시계를 쓴다
JPEG_QUALITY = 90  # 손목 영상 (0053: 왼쪽 눈 영상 품질 90이 108 kB, 2.2 ms)
# 영상 장 수 한도의 여유: 카메라가 이름 값보다 조금 빨리 찍어도 다 흘린다. D405 5장/s가 평균 199.78 ms마다
# 찍었다 (0.11 % 빠름, 2026-12-08 손목 10분 재기). 1 %는 그것을 아홉 배쯤 덮는 어림이다.
VIDEO_RATE_SLACK = 0.01
TICK_S = 0.05  # 기다림 상한과 건강을 보는 간격
ARMED_PHASES = {bus.Phase.waking, bus.Phase.ready, bus.Phase.resting}


class BusClock:
    """버스 시각 [ms]: 셀 시계를 받고 있으면 그것을 PC 시계로 이어 가고, 아니면 PC 벽시계다."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last: tuple[float, float] | None = None  # (버스 시각 [ms], 받은 PC 시각 [s])

    def heard(self, bus_ms: float) -> None:
        with self._lock:
            self._last = (bus_ms, time.perf_counter())

    def at(self, pc: float) -> float:
        """PC 시각(perf_counter [s])의 버스 시각 [ms]."""
        with self._lock:
            last = self._last
        now = time.perf_counter()
        if last is not None and now - last[1] < CLOCK_STALE_S:
            return last[0] + (pc - last[1]) * 1000
        return (pc + (time.time() - now)) * 1000

    def now(self) -> float:
        return self.at(time.perf_counter())


@dataclass
class Entry:
    """버퍼의 장 하나."""

    number: int
    frame: SourceFrame
    captured_ms: float
    settled: bool


@dataclass
class PendingFrames:
    """기다리는 장 묻기."""

    query: zenoh.Query
    request: Any  # bus.FramesMsg
    after_ms: float
    count: int
    streams: list[str]
    condition: Any
    deadline: float  # PC 시각 [s]
    tag: str | None
    early: bool = False
    sent: list[int] = field(default_factory=list)
    heads: list[bus.PlaneHead] = field(default_factory=list)
    after_pc: float | None = None
    """때를 주지 않은 물음(지금 뒤)을 받은 PC 시각 [s]: 장의 찍은 PC 시각과 견준다 (`after`)"""

    def after(self, entry: Entry) -> bool:
        """그 장이 물은 때 뒤에 찍혔다. "지금 뒤"는 PC 시계로 견준다: 셀 시계로 바꾼 버스 시각은 표본마다 흔들려
        (시뮬레이션 셀 시계에서 ±10 ms, 2026-12-10 jenga 톡 리허설) 물은 직후의 장을 앞으로 셀 수 있고, 물은 수만큼만
        장을 내는 원천(기록 재생)은 그 장을 다시 내지 않는다."""
        if self.after_pc is not None:
            return entry.frame.captured_pc > self.after_pc
        return entry.captured_ms > self.after_ms


@dataclass
class PendingPreview:
    query: zenoh.Query
    request: Any  # bus.PreviewMsg
    after: int | None
    deadline: float


@dataclass
class ControlWait:
    """조작 뒤 새 값이 실린 첫 장을 기다린다."""

    first: int  # 이 장 번호부터 본다
    exposure: Any  # bus.ExposureAuto | ExposureLock | ExposureFixed | None
    mode: str | None
    found: Entry | None = None
    done: threading.Event = field(default_factory=threading.Event)


def exposure_close(a: float | None, b: float | None) -> bool:
    if a is None or b is None:
        return False
    return abs(a - b) <= EXPOSURE_SHARE * max(abs(a), abs(b), 1e-9)


def fits(entry: Entry, condition: Any) -> bool:
    """노출 조건을 지나는가."""
    if condition is None or isinstance(condition, bus.ExposureAny):
        return True
    if isinstance(condition, bus.ExposureSettled):
        return entry.settled
    exposure = entry.frame.exposure or {}
    if not exposure_close(exposure.get("exposure_us"), condition.exposure_us):
        return False
    return condition.gain is None or exposure_close(exposure.get("gain"), condition.gain)


class FrameRate:
    """영상 흘림의 장 수 한도: 찍은 때의 격자로 1초에 `fps`장까지 고른다.

    지난 흘린 장에서 한 주기가 지났는지로 고르면, 카메라가 같은 장 수로 찍어도 간격이 1~2 ms 짧은 장을 건너뛴다
    (2026-12-08 손목 10분 재기에서 3047장 중 115장). 그래서 차례보다 반 주기까지 이른 장도 받고, 다음 차례는
    이번 차례와 이번 장 중 늦은 쪽에서 한 주기 뒤로 둔다. 빠른 원천은 차례의 격자대로 골라지고, 끊겼다 이어진
    원천은 몰아서 흘리지 않는다. 찍은 때가 거꾸로 가면(시계를 갈아 탐) 차례를 다시 잡는다.
    """

    def __init__(self, fps: float) -> None:
        self.period_ms = 1000 / fps * (1 - VIDEO_RATE_SLACK)
        self._due: float | None = None

    def due(self, captured_ms: float) -> bool:
        """이 장을 흘릴 차례인가. 차례는 지난 흘린 장에서 한 주기 반 안이라, 그보다 이르면 찍은 때가 거꾸로 갔다."""
        if self._due is None:
            return True
        early = self._due - captured_ms
        return early <= self.period_ms / 2 or early > 1.5 * self.period_ms

    def took(self, captured_ms: float) -> None:
        """흘린 장을 적는다."""
        due = self._due
        if due is None or due - captured_ms > 1.5 * self.period_ms:
            self._due = captured_ms + self.period_ms
        else:
            self._due = max(due, captured_ms) + self.period_ms


def layout(frame: SourceFrame | None) -> tuple[Any, ...] | None:
    """정보를 다시 낼 꼴: 모드와 흐름마다의 꼴·크기. 모드가 없는 원천(셀 카메라 미리보기)도 첫 장에서 흐름을 알린다."""
    if frame is None:
        return None
    return (frame.mode, tuple((n, p.format, p.width, p.height) for n, p in frame.planes.items()))


def module_label() -> str:
    """프로그램과 커밋 (기록에 남긴다)."""
    label = f"horibot-camera-module {metadata.version('horibot-camera-module')}"
    try:
        commit = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=Path(__file__).parent,
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        commit = ""
    return f"{label} ({commit})" if commit else label


def jpeg_of(plane: SourcePlane, quality: int = JPEG_QUALITY) -> bytes:
    """흐름 하나를 JPEG로: UYVY·YUYV는 색을 바꾸지 않고 YUV 평면으로 누른다 (4:2:2)."""
    if plane.format == "jpeg":
        return bytes(plane.data)
    if plane.format in ("uyvy", "yuyv"):
        packed = plane.array()
        y_at, c_at = (1, 0) if plane.format == "uyvy" else (0, 1)
        y = np.ascontiguousarray(packed[:, :, y_at])
        u = np.ascontiguousarray(packed[:, 0::2, c_at])
        v = np.ascontiguousarray(packed[:, 1::2, c_at])
        return simplejpeg.encode_jpeg_yuv_planes(y, u, v, quality=quality)
    if plane.format == "bgr8":
        return simplejpeg.encode_jpeg(plane.array(), quality=quality, colorspace="BGR")
    raise ValueError(f"{plane.name}: {plane.format}는 JPEG로 누르지 않는다")


class CameraModule:
    """카메라 모듈 하나. `start`로 돌고 `close`로 멈춘다."""

    def __init__(
        self,
        session: zenoh.Session,
        camera: str,
        source: Source,
        *,
        robot: str = "horibot",
        lossless: bus.LosslessPolicy = bus.LosslessPolicy.off,
        record: Path | None = None,
        video: bool = True,
        video_fps: float = 5.0,
        preview_stream: str | None = None,
        pause_when_idle: bool = True,
    ) -> None:
        self.camera = camera
        self.source = source
        self.sender = f"camera-module/{camera}"
        self.keys = camera_keys(camera)
        self.video = video
        self.video_fps = video_fps
        self.preview_stream = preview_stream
        self.pause_when_idle = pause_when_idle
        self.lossless = lossless if record is not None else bus.LosslessPolicy.off
        self.record = record
        self.clock = BusClock()
        self._session = session
        self._robot_state_key = bus.KEYS["state"].replace("{robot}", robot)
        self._label = module_label()
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._seq: dict[str, int] = {}
        self._buffer: deque[Entry] = deque()
        self._number = 0
        self._received = 0
        self._last: Entry | None = None
        self._last_pc: float | None = None
        self._pending: list[PendingFrames] = []
        self._previews: list[PendingPreview] = []
        self._controls: list[ControlWait] = []
        self._info: bus.CameraModuleInfo | None = None
        self._info_layout: tuple[Any, ...] | None = None
        self._state: tuple[float, Any] | None = None  # (받은 PC 시각, bus.RobotState)
        self._video_rate = FrameRate(video_fps)
        self._video_sent = 0
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._declared: list[Any] = []
        self.writer = (
            LosslessWriter(record, source=f"{source.kind}: {source.detail}")
            if record is not None and self.lossless != bus.LosslessPolicy.off
            else None
        )

    # 띄우기와 멈추기

    def start(self) -> None:
        s = self._session
        self._declared = [
            s.declare_queryable(self.keys["camera_frames"], self._on_frames),
            s.declare_queryable(self.keys["camera_control"], self._on_control),
            s.declare_queryable(self.keys["camera_preview"], self._on_preview),
            s.declare_queryable(self.keys["camera_info"], self._on_info),
            s.declare_subscriber(self._robot_state_key, self._on_robot_state),
            s.declare_subscriber(bus.KEYS["clock"], self._on_clock),
        ]
        self._publish_info(force=True)
        for name, target in (("reader", self._read_loop), ("ticker", self._tick_loop)):
            thread = threading.Thread(target=target, name=f"camera-{name}", daemon=True)
            thread.start()
            self._threads.append(thread)

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(5)
        for declared in self._declared:
            declared.undeclare()
        with self._lock:
            pending, self._pending = self._pending, []
            previews, self._previews = self._previews, []
        for item in pending:
            self._finish_frames(item, self._reply(bus.ReplyCode.failed, "카메라 모듈이 멈췄다"))
        for item in previews:
            item.query.drop()
        self.source.close()
        if self.writer is not None:
            self.writer.close({"camera": self.camera, "module": self._label})

    def __enter__(self) -> CameraModule:
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # 내기

    def _envelope(self, key: str, kind: str, body: Any, *, id: int | None = None) -> str:
        with self._send_lock:
            seq = self._seq.get(key, 0)
            self._seq[key] = seq + 1
        fields: dict[str, Any] = {
            "sender": self.sender,
            "seq": seq,
            "t": round(self.clock.now()),
            "type": kind,
            "body": body,
        }
        if id is not None:
            fields["id"] = id
        message = _MESSAGE.validate_python(fields)
        return message.model_dump_json(by_alias=True, exclude_none=True)

    def _put(self, key_name: str, kind: str, body: Any) -> None:
        key = self.keys[key_name]
        self._session.put(key, self._envelope(key, kind, body))

    def _reply(
        self, code: bus.ReplyCode, detail: str | None = None, **more: Any
    ) -> bus.CameraReply:
        return bus.CameraReply(code=code, detail=detail, **more)

    def _answer(
        self, query: zenoh.Query, key_name: str, request: Any, reply: bus.CameraReply
    ) -> None:
        key = self.keys[key_name]
        query.reply(key, self._envelope(key, "camera_reply", reply, id=request.id))

    def _record(
        self,
        key_name: str,
        request: Any,
        *,
        planes: list[bus.PlaneHead] | None = None,
        picture: bus.PictureHead | None = None,
        reply: bus.CameraReply | None = None,
    ) -> None:
        body = bus.CameraRecord.model_validate(
            {
                "key": self.keys[key_name],
                "request": request.model_dump(by_alias=True, exclude_none=True),
                "planes": [p.model_dump(by_alias=True, exclude_none=True) for p in planes or []],
                "picture": None if picture is None else picture.model_dump(exclude_none=True),
                "reply": None if reply is None else reply.model_dump(exclude_none=True),
                "reply_t": round(self.clock.now()),
            }
        )
        self._put("camera_record", "camera_record", body)

    # 로봇 상태와 셀 시계

    def _on_robot_state(self, sample: zenoh.Sample) -> None:
        try:
            message = _MESSAGE.validate_json(sample.payload.to_bytes())
        except ValidationError:
            return
        if isinstance(message, bus.RobotStateMsg):
            with self._lock:
                self._state = (time.perf_counter(), message.body)

    def _on_clock(self, sample: zenoh.Sample) -> None:
        try:
            message = _MESSAGE.validate_json(sample.payload.to_bytes())
        except ValidationError:
            return
        if isinstance(message, bus.ClockMsg):
            self.clock.heard(message.t)

    def pause_reason(self) -> str | None:
        """기록을 멈출 까닭 (쓸 수 있으면 None)."""
        if not self.pause_when_idle:
            return None
        with self._lock:
            state = self._state
        if state is None or time.perf_counter() - state[0] > STATE_STALE_S:
            return "로봇 상태를 모른다"
        robot = state[1]
        if not robot.connected or robot.controller is None:
            return "컨트롤러에 붙지 않았다"
        if robot.controller.phase not in ARMED_PHASES:
            return "팔이 꺼져 있다"
        if robot.controller.lock is not None:
            return "사람 확인 잠금이 걸려 있다"
        return None

    # 장 받기

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                frame = self.source.read(0.2)
            except Exception as error:
                print(f"{self.camera}: 원천에서 장을 받지 못했다: {error}", flush=True)
                time.sleep(0.5)
                continue
            if frame is not None:
                self._accept(frame)

    def _accept(self, frame: SourceFrame) -> None:
        captured_ms = self.clock.at(frame.captured_pc)
        with self._lock:
            entry = Entry(self._number, frame, captured_ms, self._settled(frame))
            self._number += 1
            self._received += 1
            self._buffer.append(entry)
            while self._buffer and captured_ms - self._buffer[0].captured_ms > bus.CAMERA_BUFFER_MS:
                self._buffer.popleft()
            self._last = entry
            self._last_pc = time.perf_counter()
            pending = list(self._pending)
            previews = [p for p in self._previews if p.after is None or entry.number > p.after]
            self._previews = [p for p in self._previews if p not in previews]
            controls = list(self._controls)
        for control in controls:
            if (
                control.found is None
                and entry.number >= control.first
                and self._shows(entry, control)
            ):
                control.found = entry
                control.done.set()
        allowed = self.pause_reason() is None
        if self.writer is not None and self.lossless == bus.LosslessPolicy.all and allowed:
            self.writer.write(frame, entry.number, captured_ms, None)
        for item in pending:
            if item.after(entry) and fits(entry, item.condition):
                self._send_frame(item, entry)
        for preview in previews:
            self._send_preview(preview, entry)
        if layout(frame) != self._info_layout:
            self._publish_info()
        if self.video and allowed:
            self._stream_video(entry)

    def _settled(self, frame: SourceFrame) -> bool:
        """그 장까지 잇단 SETTLED_FRAMES장의 노출 시간과 게인이 맞는다 (잠금을 쥐고 부른다)."""
        recent = [e.frame.exposure or {} for e in list(self._buffer)[-(SETTLED_FRAMES - 1) :]]
        if len(recent) < SETTLED_FRAMES - 1:
            return False
        exposure = frame.exposure or {}
        return all(
            exposure_close(e.get("exposure_us"), exposure.get("exposure_us"))
            and exposure_close(e.get("gain"), exposure.get("gain"))
            for e in recent
        )

    def _shows(self, entry: Entry, control: ControlWait) -> bool:
        """조작한 값이 이 장에 실렸다."""
        if control.mode is not None and entry.frame.mode != control.mode:
            return False
        exposure = entry.frame.exposure or {}
        setting = control.exposure
        if isinstance(setting, bus.ExposureAuto):
            return exposure.get("auto_exposure") is True
        if isinstance(setting, bus.ExposureLock):
            return exposure.get("auto_exposure") is False
        if isinstance(setting, bus.ExposureFixed):
            return exposure.get("auto_exposure") is False and exposure_close(
                exposure.get("exposure_us"), setting.exposure_us
            )
        return True

    # 장 묻기

    def _on_frames(self, query: zenoh.Query) -> None:
        try:
            message = _MESSAGE.validate_json(
                bytes(query.payload.to_bytes()) if query.payload else b""
            )
        except ValidationError as error:
            query.reply_err(f"장 묻기를 읽지 못했다: {error}")
            query.drop()
            return
        if not isinstance(message, bus.FramesMsg):
            query.reply_err(f"이 키는 frames만 받는다: {message.type}")
            query.drop()
            return
        request = message
        body = request.body
        refusal = self._check_frames(body)
        if refusal is not None:
            reply = self._reply(bus.ReplyCode.bad_value, refusal)
            self._answer(query, "camera_frames", request, reply)
            query.drop()
            self._record("camera_frames", request, reply=reply)
            return
        now_pc = time.perf_counter()
        after_ms = body.after_ms if body.after_ms is not None else self.clock.at(now_pc)
        period_ms = self._period_ms()
        wait_ms = (
            body.timeout_ms
            if body.timeout_ms is not None
            else DEFAULT_WAIT_MS + body.count * period_ms
        )
        item = PendingFrames(
            query=query,
            request=request,
            after_ms=after_ms,
            count=body.count,
            streams=list(body.streams or []),
            condition=body.exposure,
            deadline=now_pc + wait_ms / 1000,
            tag=body.tag,
            after_pc=now_pc if body.after_ms is None else None,
        )
        # 버퍼에 이미 맞는 장은 잠금 안에서 먼저 번호를 매긴다: 그사이 새 장이 앞 차례를 가져가지 않는다
        with self._lock:
            buffered = list(self._buffer)
            if buffered and item.after(buffered[0]):
                item.early = True
            ready = [e for e in buffered if item.after(e) and fits(e, item.condition)][: item.count]
            item.sent.extend(e.number for e in ready)
            finished = len(item.sent) >= item.count
            if not finished:
                self._pending.append(item)
        for index, entry in enumerate(ready):
            self._emit(item, entry, index)
        if finished:
            self._finish_frames(item, None)
        else:
            self.source.wants(body.tag, body.count - len(ready))

    def _check_frames(self, body: Any) -> str | None:
        if not 1 <= body.count <= bus.CAMERA_MAX_FRAMES:
            return f"장 수는 1 ~ {bus.CAMERA_MAX_FRAMES}다: {body.count}"
        known = {"depth", "left", "color"}
        unknown = [s for s in body.streams or [] if s not in known]
        if unknown:
            return f"모르는 흐름이다: {', '.join(unknown)} ({', '.join(sorted(known))})"
        return None

    def _period_ms(self) -> float:
        """장 간격 [ms] (버퍼의 장에서. 모르면 5장/s)."""
        with self._lock:
            entries = list(self._buffer)
        if len(entries) >= 2:
            span = entries[-1].captured_ms - entries[0].captured_ms
            if span > 0:
                return span / (len(entries) - 1)
        return 200.0

    def _send_frame(self, item: PendingFrames, entry: Entry) -> None:
        """기다리는 물음에 새 장 하나를 낸다. 다 냈으면 끝낸다."""
        with self._lock:
            if (
                item not in self._pending
                or entry.number in item.sent
                or len(item.sent) >= item.count
            ):
                return
            index = len(item.sent)
            item.sent.append(entry.number)
            finished = len(item.sent) >= item.count
            if finished:
                self._pending.remove(item)
        self._emit(item, entry, index)
        if finished:
            self._finish_frames(item, None)

    def _emit(self, item: PendingFrames, entry: Entry, index: int) -> None:
        """장 하나를 흐름마다 답 하나로 낸다 (물음의 `index`째 장)."""
        frame = entry.frame
        names = item.streams or list(frame.planes)
        key = self.keys["camera_frames"]
        for name in names:
            plane = frame.planes.get(name)
            if plane is None:
                continue
            head = bus.PlaneHead(
                frame=entry.number,
                index=index,
                stream=name,
                format=bus.PixelFormat(plane.format),
                width=plane.width,
                height=plane.height,
                bytes=plane.data.nbytes,
                captured_ms=entry.captured_ms,
                captured_source_s=frame.captured_source_s,
                clock_bound_ms=frame.clock_bound_ms,
                exposure=None if frame.exposure is None else bus.CameraExposure(**_exposure(frame)),
                mode=frame.mode,
                depth_scale_m=frame.depth_scale_m if name == "depth" else None,
                early=item.early and index == 0,
                tag=item.tag,
            )
            item.heads.append(head)
            item.query.reply(
                key, pack(self._envelope(key, "plane", head, id=item.request.id), plane.data)
            )
        if self.writer is not None and self.lossless == bus.LosslessPolicy.asked:
            if self.pause_reason() is None:
                self.writer.write(frame, entry.number, entry.captured_ms, item.tag)

    def _finish_frames(self, item: PendingFrames, reply: bus.CameraReply | None) -> None:
        if reply is not None:
            self._answer(item.query, "camera_frames", item.request, reply)
        item.query.drop()
        self._record("camera_frames", item.request, planes=item.heads, reply=reply)

    # 조작

    def _on_control(self, query: zenoh.Query) -> None:
        try:
            message = _MESSAGE.validate_json(
                bytes(query.payload.to_bytes()) if query.payload else b""
            )
        except ValidationError as error:
            query.reply_err(f"조작을 읽지 못했다: {error}")
            query.drop()
            return
        if not isinstance(message, bus.CameraControlMsg):
            query.reply_err(f"이 키는 camera_control만 받는다: {message.type}")
            query.drop()
            return
        threading.Thread(
            target=self._control, args=(query, message), name="camera-control", daemon=True
        ).start()

    def _control(self, query: zenoh.Query, request: Any) -> None:
        body = request.body
        commands: list[dict[str, Any]] = []
        mode: str | None = None
        try:
            if body.mode is not None:
                values = parse_mode(body.mode)
                mode = mode_name(
                    values["width"], values["height"], values["fps"], values["infrared"]
                )
                commands.append({"cmd": "mode", **values})
            setting = body.exposure
            if isinstance(setting, bus.ExposureAuto):
                commands.append({"cmd": "exposure", "auto": True})
            elif isinstance(setting, bus.ExposureLock):
                commands.append({"cmd": "exposure", "lock": True})
            elif isinstance(setting, bus.ExposureFixed):
                command: dict[str, Any] = {
                    "cmd": "exposure",
                    "exposure_us": setting.exposure_us,
                    "gain": setting.gain,
                }
                if setting.white_balance is not None:
                    command["white_balance"] = setting.white_balance
                commands.append(command)
        except ValueError as error:
            reply = self._reply(bus.ReplyCode.bad_value, str(error))
        else:
            reply = self._run_control(commands, body.exposure, mode)
        self._answer(query, "camera_control", request, reply)
        query.drop()
        self._record("camera_control", request, reply=reply)

    def _run_control(
        self, commands: list[dict[str, Any]], exposure: Any, mode: str | None
    ) -> bus.CameraReply:
        if not commands:
            return self._reply(bus.ReplyCode.bad_value, "바꿀 것(노출, 모드)이 없다")
        with self._lock:
            wait = ControlWait(first=self._number, exposure=exposure, mode=mode)
            self._controls.append(wait)
        try:
            for command in commands:
                try:
                    answer = self.source.control(command)
                except (OSError, TimeoutError, ValueError) as error:
                    return self._reply(bus.ReplyCode.failed, f"원천이 답하지 않았다: {error}")
                if not answer.get("ok"):
                    return self._reply(bus.ReplyCode.failed, str(answer.get("error", answer)))
            if not wait.done.wait(CONTROL_TIMEOUT_S):
                return self._reply(
                    bus.ReplyCode.failed,
                    f"{CONTROL_TIMEOUT_S:g} s 안에 새 값이 실린 장이 오지 않았다",
                )
            entry = wait.found
            assert entry is not None
            frame = entry.frame
            return self._reply(
                bus.ReplyCode.ok,
                first_frame=entry.number,
                exposure=None if frame.exposure is None else bus.CameraExposure(**_exposure(frame)),
                mode=frame.mode,
            )
        finally:
            with self._lock:
                self._controls.remove(wait)

    # 미리보기

    def _on_preview(self, query: zenoh.Query) -> None:
        try:
            message = _MESSAGE.validate_json(
                bytes(query.payload.to_bytes()) if query.payload else b""
            )
        except ValidationError as error:
            query.reply_err(f"미리보기를 읽지 못했다: {error}")
            query.drop()
            return
        if not isinstance(message, bus.PreviewMsg):
            query.reply_err(f"이 키는 preview만 받는다: {message.type}")
            query.drop()
            return
        body = message.body
        self.source.wants(None, 0)  # 셀 카메라는 바라는 동안만 붙는다
        wait_ms = body.timeout_ms if body.timeout_ms is not None else DEFAULT_WAIT_MS
        item = PendingPreview(query, message, body.after, time.perf_counter() + wait_ms / 1000)
        with self._lock:
            last = self._last
            if last is None or (body.after is not None and last.number <= body.after):
                self._previews.append(item)
                return
        self._send_preview(item, last)

    def _picture(self, entry: Entry) -> tuple[bus.PictureHead, bytes] | None:
        frame = entry.frame
        name = self.preview_stream or next(
            (n for n in ("left", "color") if n in frame.planes), None
        )
        if name is None or name not in frame.planes:
            return None
        plane = frame.planes[name]
        data = jpeg_of(plane)
        head = bus.PictureHead(
            frame=entry.number,
            stream=name,
            captured_ms=entry.captured_ms,
            width=plane.width,
            height=plane.height,
            bytes=len(data),
            quality=None if plane.format == "jpeg" else JPEG_QUALITY,
        )
        return head, data

    def _send_preview(self, item: PendingPreview, entry: Entry) -> None:
        key = self.keys["camera_preview"]
        picture = self._picture(entry)
        if picture is None:
            reply = self._reply(bus.ReplyCode.bad_state, "미리보기로 낼 영상 흐름이 없다")
            self._answer(item.query, "camera_preview", item.request, reply)
            item.query.drop()
            self._record("camera_preview", item.request, reply=reply)
            return
        head, data = picture
        item.query.reply(key, pack(self._envelope(key, "picture", head, id=item.request.id), data))
        item.query.drop()
        self._record("camera_preview", item.request, picture=head)

    # 영상 흘림

    def _stream_video(self, entry: Entry) -> None:
        if not self._video_rate.due(entry.captured_ms):
            return
        picture = self._picture(entry)
        if picture is None:
            return
        self._video_rate.took(entry.captured_ms)
        head, data = picture
        key = self.keys["camera_video"]
        self._session.put(key, pack(self._envelope(key, "picture", head), data))
        self._video_sent += 1

    # 정보와 건강

    def _on_info(self, query: zenoh.Query) -> None:
        key = self.keys["camera_info"]
        with self._lock:
            info = self._info
        if info is not None:
            query.reply(key, self._envelope(key, "camera_module_info", info))
        query.drop()

    def _publish_info(self, *, force: bool = False) -> None:
        with self._lock:
            last = self._last
        frame = None if last is None else last.frame
        mode = None if frame is None else frame.mode
        if not force and layout(frame) == self._info_layout:
            return
        self._info_layout = layout(frame)
        streams: list[bus.StreamInfo] = []
        extrinsics: list[bus.StreamExtrinsic] = []
        if frame is not None:
            for name, plane in frame.planes.items():
                lens = (frame.intrinsics or {}).get(name)
                streams.append(
                    bus.StreamInfo(
                        name=name,
                        format=bus.PixelFormat(plane.format),
                        width=plane.width,
                        height=plane.height,
                        lens=None
                        if lens is None
                        else bus.LensValues(
                            fx=lens["fx"],
                            fy=lens["fy"],
                            cx=lens["cx"],
                            cy=lens["cy"],
                            model=str(lens.get("model", "")),
                            coeffs=list(lens.get("coeffs", [])),
                        ),
                    )
                )
            for pair, value in (frame.extrinsics or {}).items():
                a, _, b = pair.partition("->")
                extrinsics.append(
                    bus.StreamExtrinsic.model_validate(
                        {
                            "from": a,
                            "to": b,
                            "rotation": value["rotation"],
                            "translation_m": value["translation_m"],
                        }
                    )
                )
        info = bus.CameraModuleInfo(
            camera=self.camera,
            model=self.source.model,
            source=bus.CameraSource(self.source.kind),
            source_detail=self.source.detail,
            mode=mode,
            streams=streams,
            extrinsics=extrinsics,
            depth_scale_m=None if frame is None else frame.depth_scale_m,
            exposure=None
            if frame is None or frame.exposure is None
            else bus.CameraExposure(**_exposure(frame)),
            buffer_ms=bus.CAMERA_BUFFER_MS,
            record=bus.RecordSetting(
                lossless=self.lossless,
                video=self.video,
                folder=None if self.record is None else str(self.record),
                pause_when_idle=self.pause_when_idle,
            ),
            api_version=bus.API_VERSION,
            schema_hash=bus.SCHEMA_HASH,
            module=self._label,
        )
        with self._lock:
            self._info = info
        self._put("camera_info", "camera_module_info", info)

    def health(self) -> bus.CameraHealth:
        with self._lock:
            last, last_pc = self._last, self._last_pc
            received, buffered = self._received, len(self._buffer)
        reason = self.pause_reason()
        recording = self.writer is not None or self.video
        writer = self.writer
        return bus.CameraHealth(
            receiving=last_pc is not None
            and time.perf_counter() - last_pc < bus.CAMERA_BUFFER_MS / 1000,
            received=received,
            missed=self.source.missed(),
            latency_ms=None
            if last is None
            else (last.frame.received_pc - last.frame.captured_pc) * 1000,
            clock_bound_ms=None if last is None else last.frame.clock_bound_ms,
            buffered=buffered,
            record=bus.RecordState(
                writing=recording and reason is None,
                paused=reason if recording else None,
                saved=0 if writer is None else writer.saved,
                dropped=0 if writer is None else writer.dropped,
                video=self._video_sent,
            ),
        )

    def _tick_loop(self) -> None:
        next_health = time.perf_counter()
        while not self._stop.wait(TICK_S):
            now = time.perf_counter()
            with self._lock:
                expired = [p for p in self._pending if now >= p.deadline]
                self._pending = [p for p in self._pending if p not in expired]
                late = [p for p in self._previews if now >= p.deadline]
                self._previews = [p for p in self._previews if p not in late]
            for item in expired:
                got = len(item.sent)
                reply = self._reply(
                    bus.ReplyCode.failed,
                    f"기다림 상한 안에 맞는 장이 {got}장뿐이다 ({item.count}장을 물었다)",
                )
                self._finish_frames(item, reply)
            for item in late:
                reply = self._reply(bus.ReplyCode.failed, "기다림 상한 안에 새 장이 오지 않았다")
                self._answer(item.query, "camera_preview", item.request, reply)
                item.query.drop()
                self._record("camera_preview", item.request, reply=reply)
            if self.video and self.pause_reason() is None:
                self.source.wants(None, 0)  # 영상을 남기는 동안은 셀 카메라에 붙어 있는다
            if now >= next_health:
                next_health = now + bus.CAMERA_HEALTH_PERIOD_MS / 1000
                self._put("camera_health", "camera_health", self.health())


def _exposure(frame: SourceFrame) -> dict[str, Any]:
    e = frame.exposure or {}
    return {
        k: e[k]
        for k in ("exposure_us", "gain", "auto_exposure", "white_balance")
        if e.get(k) is not None
    }
