"""원천: 카메라 모듈이 장을 받는 곳 (docs/decisions/0053-camera-module.md). 묻는 응용은 원천을 모른다.

- 파이 원본 (`PiSource`): 카메라 파이의 ZMQ 원본(0039)을 받는다. 찍은 때(파이 시계, 노출 가운데)를 왕복 시계
  맞추기(`ClockFit`, 오차 한도 0.5 ms 안)로 PC 시계로 바꾼다. 받은 zmq 버퍼를 그대로 든다 (복사하지 않는다).
- 가짜 (`FakeSource`): 시험용. 번호가 든 장을 정한 장 수로 낸다. 노출과 모드를 바꾸면 다음 장부터 실린다.
- 기록 재생 (`ReplaySource`): 기록 폴더(frames.csv와 PNG, `lossless.py`의 꼴)의 장을 물음마다 낸다. 물음의
  이름표가 기록에 있으면 그 이름표의 장을, 없으면 아직 내지 않은 다음 장을 차례로 낸다. PNG를 풀어 내므로 왼쪽 눈
  영상과 컬러는 `bgr8`이다 (카메라 꼴이 아니다).

시각은 모두 PC의 `time.perf_counter()` [s]로 낸다. 버스 시각으로 바꾸는 것은 모듈이 한다 (실물은 PC 벽시계,
시뮬레이션은 셀 시계).
"""

from __future__ import annotations

import csv
import json
import queue
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol

import cv2
import numpy as np

from horibot_camera.control import mode_name, parse_mode, request
from horibot_camera.message import Header
from horibot_camera.receiver import PORT, Receiver

# 카메라 파이의 흐름 이름(라이브러리 이름) → 버스의 흐름 이름. 왼쪽 눈 영상은 라이브러리가 infrared라 부른다 (0039)
STREAM_NAMES = {"depth": "depth", "infrared": "left", "color": "color"}


@dataclass(frozen=True)
class SourcePlane:
    """흐름 하나: 카메라가 낸 꼴 그대로의 바이트."""

    name: str  # depth | left | color
    format: str  # z16 | uyvy | yuyv | bgr8 | jpeg (bus.PixelFormat의 값)
    width: int
    height: int
    data: memoryview

    def array(self) -> np.ndarray:
        """화소 배열 (복사하지 않는다): z16 (h, w) uint16, uyvy·yuyv (h, w, 2) uint8, bgr8 (h, w, 3) uint8."""
        if self.format == "z16":
            return np.frombuffer(self.data, dtype="<u2").reshape(self.height, self.width)
        if self.format in ("uyvy", "yuyv"):
            return np.frombuffer(self.data, dtype=np.uint8).reshape(self.height, self.width, 2)
        if self.format == "bgr8":
            return np.frombuffer(self.data, dtype=np.uint8).reshape(self.height, self.width, 3)
        raise ValueError(f"{self.name}: {self.format}는 화소 배열이 아니다")


@dataclass
class SourceFrame:
    """원천이 낸 장 하나."""

    planes: dict[str, SourcePlane]
    captured_pc: float  # 찍은 때 (PC perf_counter [s])
    received_pc: float  # 원천이 받은 때 (PC perf_counter [s])
    captured_source_s: float | None = None  # 찍은 때 (원천의 시계: 카메라 파이의 유닉스 시각)
    clock_bound_ms: float | None = None  # 원천 시계를 PC 시계로 바꾼 오차 한도
    exposure: dict[str, Any] | None = None  # exposure_us, gain, auto_exposure, white_balance
    mode: str | None = None
    depth_scale_m: float | None = None
    intrinsics: dict[str, Any] | None = None  # 흐름(버스 이름)마다 fx, fy, cx, cy, model, coeffs
    extrinsics: dict[str, Any] | None = (
        None  # "color->depth"(버스 이름)마다 rotation, translation_m
    )
    tag: str | None = None  # 기록 재생: 그 장의 이름표
    header: Header | None = None  # 파이 원본의 머리 (기록의 frames.csv 칸)
    extra: dict[str, Any] = field(default_factory=dict)


class Source(Protocol):
    """원천의 꼴."""

    kind: str  # bus.CameraSource의 값
    detail: str
    model: str

    def read(self, timeout_s: float) -> SourceFrame | None:
        """다음 장. 시간 안에 오지 않으면 None."""
        ...

    def control(self, command: dict[str, Any]) -> dict[str, Any]:
        """카메라 파이 조작 통로와 같은 명령(horibot_camera.control)을 보내고 답을 받는다."""
        ...

    def wants(self, tag: str | None, count: int) -> None:
        """장 묻기가 왔다 (기록 재생만 장을 낸다)."""
        ...

    def missed(self) -> int:
        """빠진 장 (원천 → 모듈, 카메라 → 원천)."""
        ...

    def close(self) -> None: ...


def _bus_streams(per_stream: dict[str, Any] | None) -> dict[str, Any] | None:
    if per_stream is None:
        return None
    return {STREAM_NAMES.get(name, name): value for name, value in per_stream.items()}


def _bus_extrinsics(pairs: dict[str, Any] | None) -> dict[str, Any] | None:
    if pairs is None:
        return None
    out: dict[str, Any] = {}
    for key, value in pairs.items():
        a, _, b = key.partition("->")
        out[f"{STREAM_NAMES.get(a, a)}->{STREAM_NAMES.get(b, b)}"] = value
    return out


class PiSource:
    """카메라 파이의 원본 (0039)."""

    kind = "pi"

    def __init__(self, host: str, port: int = PORT, *, model: str = "D405") -> None:
        self.host = host
        self.port = port
        self.model = model
        self.detail = f"{host}:{port}"
        self.receiver = Receiver(host, port)

    def read(self, timeout_s: float) -> SourceFrame | None:
        got = self.receiver.receive(timeout_s)
        if got is None:
            return None
        frame, received = got.frame, got.pc_time
        h = frame.header
        captured_pi = h.captured if h.captured is not None else h.received
        pi_now = self.receiver.pi_time(received)
        bound = self.receiver.clock_bound(received)
        # 파이 시각 − PC 시각의 차이로 찍은 때를 PC 시계에 놓는다. 시계를 아직 못 쟀으면 받은 때로 둔다
        captured_pc = received if pi_now is None else captured_pi - (pi_now - received)
        planes = {
            "depth": SourcePlane(
                "depth", "z16", h.width, h.height, memoryview(frame.depth).cast("B")
            ),
            "color": SourcePlane(
                "color", "yuyv", h.width, h.height, memoryview(frame.color_yuyv).cast("B")
            ),
        }
        if frame.infrared_uyvy is not None:
            planes["left"] = SourcePlane(
                "left", "uyvy", h.width, h.height, memoryview(frame.infrared_uyvy).cast("B")
            )
        return SourceFrame(
            planes=planes,
            captured_pc=captured_pc,
            received_pc=received,
            captured_source_s=captured_pi,
            clock_bound_ms=None if bound is None else bound * 1000,
            exposure=h.exposure,
            mode=mode_name(h.width, h.height, h.fps, frame.infrared_uyvy is not None),
            depth_scale_m=h.depth_scale,
            intrinsics=_bus_streams(h.intrinsics),
            extrinsics=_bus_extrinsics(h.extrinsics),
            header=h,
        )

    def control(self, command: dict[str, Any]) -> dict[str, Any]:
        return request(self.host, command, port=self.port)

    def wants(self, tag: str | None, count: int) -> None:
        return None

    def missed(self) -> int:
        c = self.receiver.tracker.counts
        return c.sent_gaps + c.depth_gaps + c.color_gaps

    def close(self) -> None:
        self.receiver.close()


class FakeSource:
    """시험용 가짜: 번호가 든 장 (깊이는 장 번호, 영상은 번호의 아래 8비트).

    노출은 자동이면 조작 뒤 `settle`장 동안 바뀌다가 멈춘다 (가라앉기를 흉내 낸다). 조작은 파이처럼 바로 답하고 다음
    장부터 새 값이 실린다.
    """

    kind = "fake"
    model = "가짜"

    def __init__(
        self,
        *,
        fps: float = 5.0,
        width: int = 64,
        height: int = 48,
        left: bool = True,
        settle: int = 4,
    ) -> None:
        self.detail = f"가짜 {width}x{height}@{fps:g}"
        self.fps = fps
        self.width = width
        self.height = height
        self.left = left
        self.settle = settle
        self.disparity_shift = 0
        self._lock = threading.Lock()
        self._count = 0
        self._next = time.perf_counter()
        self._exposure: dict[str, Any] = {
            "exposure_us": 20000.0,
            "gain": 16.0,
            "auto_exposure": True,
        }
        self._settling = settle

    def read(self, timeout_s: float) -> SourceFrame | None:
        wait = self._next - time.perf_counter()
        if wait > timeout_s:
            time.sleep(timeout_s)
            return None
        if wait > 0:
            time.sleep(wait)
        now = time.perf_counter()
        self._next = max(self._next + 1 / self.fps, now)
        with self._lock:
            number = self._count
            self._count += 1
            if self._exposure["auto_exposure"] and self._settling > 0:
                self._settling -= 1
                self._exposure["exposure_us"] *= 1.2
            exposure = dict(self._exposure)
            width, height, left = self.width, self.height, self.left
        depth = np.full((height, width), number % 65536, dtype="<u2")
        video = np.full((height, width, 2), number % 256, dtype=np.uint8)
        planes = {
            "depth": SourcePlane("depth", "z16", width, height, memoryview(depth).cast("B")),
            "color": SourcePlane("color", "yuyv", width, height, memoryview(video).cast("B")),
        }
        if left:
            planes["left"] = SourcePlane(
                "left", "uyvy", width, height, memoryview(video.copy()).cast("B")
            )
        return SourceFrame(
            planes=planes,
            captured_pc=now - 0.5 / self.fps,
            received_pc=now,
            exposure=exposure,
            mode=mode_name(width, height, round(self.fps), left),
            depth_scale_m=1e-4,
            extra={"number": number},
        )

    def control(self, command: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            match command.get("cmd"):
                case "state":
                    pass
                case "exposure" if command.get("auto"):
                    self._exposure["auto_exposure"] = True
                    self._settling = self.settle
                case "exposure" if command.get("lock"):
                    self._exposure["auto_exposure"] = False
                case "exposure":
                    self._exposure.update(
                        exposure_us=float(command["exposure_us"]),
                        gain=float(command["gain"]),
                        auto_exposure=False,
                    )
                case "disparity":
                    self.disparity_shift = int(command["shift"])
                case "mode":
                    self.width, self.height = int(command["width"]), int(command["height"])
                    self.fps = float(command["fps"])
                    self.left = bool(command.get("infrared"))
                case other:
                    return {"ok": False, "error": f"모르는 명령이다: {other}"}
            return {
                "ok": True,
                "exposure": dict(self._exposure),
                "disparity_shift": self.disparity_shift,
            }

    def wants(self, tag: str | None, count: int) -> None:
        return None

    def missed(self) -> int:
        return 0

    def close(self) -> None:
        return None


class ReplaySource:
    """기록 폴더의 장을 물음마다 낸다 (리허설). 찍은 때는 내는 때다 (기록의 시각이 아니다)."""

    kind = "replay"
    model = "기록 재생"

    def __init__(self, folder: Path, *, period_s: float = 0.2) -> None:
        self.folder = folder
        self.detail = str(folder)
        self.period_s = period_s
        with (folder / "frames.csv").open(encoding="utf-8", newline="") as f:
            self.rows = list(csv.DictReader(f))
        meta_path = folder / "meta.json"
        self.meta: dict[str, Any] = (
            json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
        )
        self._cursor = 0
        self._served: set[int] = set()
        self._queue: queue.Queue[int] = queue.Queue()
        self._next = time.perf_counter()

    def tags(self) -> set[str]:
        return {row.get("tag") or "" for row in self.rows} - {""}

    def wants(self, tag: str | None, count: int) -> None:
        if tag and any(row.get("tag") == tag for row in self.rows):
            chosen = [i for i, row in enumerate(self.rows) if row.get("tag") == tag][:count]
        else:
            chosen = []
            while len(chosen) < count and self._cursor < len(self.rows):
                if self._cursor not in self._served:
                    chosen.append(self._cursor)
                self._cursor += 1
        for index in chosen:
            self._served.add(index)
            self._queue.put(index)

    def read(self, timeout_s: float) -> SourceFrame | None:
        try:
            index = self._queue.get(timeout=timeout_s)
        except queue.Empty:
            return None
        # 기록의 장 간격처럼 낸다: 한꺼번에 내면 찍은 때가 같아진다
        wait = self._next - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        now = time.perf_counter()
        self._next = now + self.period_s
        return self._frame(self.rows[index], now)

    def _frame(self, row: dict[str, str], now: float) -> SourceFrame:
        planes: dict[str, SourcePlane] = {}
        depth = cv2.imread(str(self.folder / row["depth"]), cv2.IMREAD_UNCHANGED)
        if depth is None or depth.dtype != np.uint16:
            raise ValueError(f"{row['depth']}: 16비트 깊이 PNG가 아니다")
        height, width = depth.shape
        planes["depth"] = SourcePlane("depth", "z16", width, height, memoryview(depth).cast("B"))
        for column, name in (("infrared", "left"), ("color", "color")):
            if not row.get(column):
                continue
            image = cv2.imread(str(self.folder / row[column]), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"{row[column]}: 읽지 못했다")
            planes[name] = SourcePlane(name, "bgr8", width, height, memoryview(image).cast("B"))
        exposure: dict[str, Any] = {}
        for key, cast in (("exposure_us", float), ("gain", float), ("white_balance", float)):
            if row.get(key):
                exposure[key] = cast(row[key])
        if row.get("auto_exposure"):
            exposure["auto_exposure"] = row["auto_exposure"] == "True"
        mode = row.get("mode") or None
        if mode is not None:
            parse_mode(mode)  # 틀린 꼴이면 여기서 안다
        return SourceFrame(
            planes=planes,
            captured_pc=now,
            received_pc=now,
            exposure=exposure or None,
            mode=mode,
            depth_scale_m=self.meta.get("depth_scale"),
            intrinsics=_bus_streams(self.meta.get("intrinsics")),
            extrinsics=_bus_extrinsics(self.meta.get("extrinsics")),
            tag=row.get("tag") or None,
            extra={"row": row},
        )

    def control(self, command: dict[str, Any]) -> dict[str, Any]:
        return {"ok": False, "error": "기록 재생은 노출과 모드를 바꾸지 않는다"}

    def missed(self) -> int:
        return 0

    def close(self) -> None:
        return None
