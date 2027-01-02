"""무손실 장 기록 (docs/decisions/0053-camera-module.md): 판 폴더의 `camera/<카메라>/`에 지금 꼴 그대로 쓴다.

- 장마다 `<찍은 때 ms>_depth.png`(16비트, 한 칸이 depth_scale m), `_infrared.png`(왼쪽 눈 영상), `_color.png`. PNG
  1단계로 누른다 (tools/d405_view.py의 `--lossless`와 같은 셈). 찍은 때는 원천의 시계(카메라 파이의 유닉스 시각)다.
- `frames.csv`는 쓴 차례로 한 줄씩 바로 남긴다 (도중에 끊겨도 쓴 장까지 남는다). 칸은 d405_view와 같고, 뒤에 장
  번호(`frame`), 물음의 이름표(`tag`), 버스 시각(`captured_ms`)이 붙는다.
- `meta.json`은 끝에 쓴다: 원천, 모드마다 렌즈 값과 흐름 사이 외부 값, 쓴 장과 버린 장, 파일 쓰기가 가장 오래 걸린
  장의 시간과 쓰기를 기다린 PNG의 가장 큰 양.
- 뒤 스레드 둘이 나눠 한다: 하나는 PNG로 누르고(CPU), 하나는 파일로 쓴다(디스크). 디스크가 멈추는 동안에도 누르기는
  이어 가고, 누른 장을 `pending_bytes`까지 들고 기다린다. 2026-12-08 손목 재기에서 누르기는 장당 127 ms(코어 0.65개)로
  5장/s를 따라갔지만, D: 하드디스크의 파일 쓰기가 가끔 0.4 ~ 4.0 s 멈춰 한 줄로 쓸 때는 2초치 줄이 차서 장을 버렸다.
- 누르기를 기다리는 장이 `queue`(기본 2초치)를 넘으면 버리고 센다.
"""

from __future__ import annotations

import csv
import json
import queue
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from horibot_camera_module.source import SourceFrame

PNG_LEVEL = 1
# 쓰기를 기다리는 누른 장의 한도: 5장/s 세 흐름이면 10초치 (장당 PNG 3.05 MB, 2026-12-08 손목 재기). 그 재기의 가장
# 긴 디스크 멈춤(4.0 s)의 두 배를 넘게 덮고, 모듈 메모리가 기준(500 MB, 0053의 7) 안에 남는다 (바탕 205 MB + 150 MB)
PENDING_BYTES = 150_000_000
FRAME_COLUMNS = [
    "captured",
    "received",
    "depth_no",
    "color_no",
    "seq",
    "color",
    "depth",
    "mode",
    "exposure_us",
    "gain",
    "auto_exposure",
    "white_balance",
    "infrared",
    "disparity_shift",
    "frame",
    "tag",
    "captured_ms",
]
# 버스 흐름 이름 → 파일 이름의 꼬리 (왼쪽 눈 영상은 라이브러리 이름 infrared를 그대로 쓴다, 0039)
FILE_KINDS = {"left": "infrared", "color": "color"}


def to_bgr(name: str, frame: SourceFrame) -> np.ndarray | None:
    """흐름 하나를 BGR 그림으로 (없으면 None)."""
    plane = frame.planes.get(name)
    if plane is None:
        return None
    if plane.format == "yuyv":
        return cv2.cvtColor(plane.array(), cv2.COLOR_YUV2BGR_YUYV)
    if plane.format == "uyvy":
        return cv2.cvtColor(plane.array(), cv2.COLOR_YUV2BGR_UYVY)
    if plane.format == "bgr8":
        return plane.array()
    raise ValueError(f"{name}: {plane.format}는 그림으로 쓰지 않는다")


def stem(frame: SourceFrame, captured_ms: float) -> str:
    """파일 이름의 앞: 찍은 때 [ms] (원천의 시계를 알면 그것, 모르면 버스 시각)."""
    when = frame.captured_source_s * 1000 if frame.captured_source_s is not None else captured_ms
    return f"{round(when)}"


def png(image: np.ndarray) -> np.ndarray:
    """PNG 1단계로 누른 바이트 (`cv2.imwrite`와 같은 셈)."""
    ok, data = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, PNG_LEVEL])
    if not ok:
        raise ValueError("PNG로 누르지 못했다")
    return data


@dataclass
class _Encoded:
    """누른 장 하나: 파일(이름, 바이트)과 frames.csv의 줄. 원천의 장(버퍼)은 들지 않는다."""

    files: list[tuple[str, np.ndarray]]
    row: list[Any]
    size: int


class LosslessWriter:
    """판 폴더에 무손실 장을 쓴다."""

    def __init__(
        self,
        folder: Path,
        *,
        source: str,
        queue_frames: int = 10,
        pending_bytes: int = PENDING_BYTES,
    ) -> None:
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.started = datetime.now()
        self.source = source
        self._csv = (folder / "frames.csv").open("w", newline="", encoding="utf-8")
        self._rows = csv.writer(self._csv)
        self._rows.writerow(FRAME_COLUMNS)
        self._csv.flush()
        self.saved = 0
        self.dropped = 0
        self.modes: dict[str, dict[str, Any]] = {}
        self.depth_scale: float | None = None
        self.size: tuple[int, int] | None = None
        self.pending_bytes = pending_bytes
        self.write_max_s = 0.0  # 장 하나의 파일 쓰기가 가장 오래 걸린 시간
        self.pending_max = 0  # 쓰기를 기다린 PNG의 가장 큰 양 [바이트]
        self._lock = threading.Lock()
        self._room = threading.Condition(self._lock)
        self._pending = 0
        self._written: set[int] = set()
        self._queue: queue.Queue[tuple[SourceFrame, int, float, str | None] | None] = queue.Queue(
            queue_frames
        )
        self._encoded: queue.Queue[_Encoded | None] = queue.Queue()
        self._encoder = threading.Thread(
            target=self._encode_loop, name="lossless-encode", daemon=True
        )
        self._writer = threading.Thread(target=self._write_loop, name="lossless-write", daemon=True)
        self._encoder.start()
        self._writer.start()

    def write(self, frame: SourceFrame, number: int, captured_ms: float, tag: str | None) -> bool:
        """장을 쓰기 줄에 넣는다 (한 장 번호는 한 번만). 줄이 차면 버리고 센다."""
        with self._lock:
            if number in self._written:
                return True
            self._written.add(number)
            mode = frame.mode or "?"
            if mode not in self.modes:
                self.modes[mode] = {
                    "first_captured": frame.captured_source_s,
                    "intrinsics": frame.intrinsics,
                    "extrinsics": frame.extrinsics,
                }
            depth = frame.planes.get("depth")
            if depth is not None:
                self.size = (depth.width, depth.height)
            if frame.depth_scale_m is not None:
                self.depth_scale = frame.depth_scale_m
        try:
            self._queue.put_nowait((frame, number, captured_ms, tag))
            return True
        except queue.Full:
            with self._lock:
                self.dropped += 1
            return False

    def _encode_loop(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                self._encoded.put(None)
                return
            encoded = self._encode(*item)
            with self._room:
                # 디스크가 멈춰 누른 장이 한도에 닿으면 자리가 날 때까지 기다린다 (그동안 들어온 장은 줄에 쌓인다)
                while self._pending > 0 and self._pending + encoded.size > self.pending_bytes:
                    self._room.wait()
                self._pending += encoded.size
                self.pending_max = max(self.pending_max, self._pending)
            self._encoded.put(encoded)

    def _encode(
        self, frame: SourceFrame, number: int, captured_ms: float, tag: str | None
    ) -> _Encoded:
        name = stem(frame, captured_ms)
        files: dict[str, tuple[str, np.ndarray]] = {}
        depth = frame.planes.get("depth")
        if depth is not None:
            files["depth"] = (f"{name}_depth.png", png(depth.array()))
        for stream, kind in FILE_KINDS.items():
            image = to_bgr(stream, frame)
            if image is not None:
                files[kind] = (f"{name}_{kind}.png", png(image))
        h = frame.header
        e = frame.exposure or {}
        row = [
            frame.captured_source_s,
            None if h is None else h.received,
            None if h is None else h.depth_no,
            None if h is None else h.color_no,
            None if h is None else h.seq,
            files["color"][0] if "color" in files else "",
            files["depth"][0] if "depth" in files else "",
            frame.mode,
            e.get("exposure_us"),
            e.get("gain"),
            e.get("auto_exposure"),
            e.get("white_balance"),
            files["infrared"][0] if "infrared" in files else "",
            None if h is None else h.disparity_shift,
            number,
            tag or "",
            captured_ms,
        ]
        listed = list(files.values())
        return _Encoded(listed, row, sum(data.nbytes for _, data in listed))

    def _store(self, path: Path, data: np.ndarray) -> None:
        """파일 하나를 쓴다 (시험이 디스크 멈춤을 흉내 내는 자리)."""
        with path.open("wb") as f:
            f.write(data.data)

    def _write_loop(self) -> None:
        while True:
            item = self._encoded.get()
            if item is None:
                return
            started = time.perf_counter()
            for filename, data in item.files:
                self._store(self.folder / filename, data)
            self._rows.writerow(item.row)
            self._csv.flush()
            took = time.perf_counter() - started
            with self._room:
                self._pending -= item.size
                self.saved += 1
                self.write_max_s = max(self.write_max_s, took)
                self._room.notify_all()

    def close(self, extra: dict[str, Any] | None = None) -> None:
        """남은 장을 다 쓰고 meta.json을 쓴다."""
        self._queue.put(None)
        self._encoder.join()
        self._writer.join()
        self._csv.close()
        width, height = self.size or (None, None)
        meta = {
            "source": self.source,
            "started": f"{self.started:%Y-%m-%dT%H:%M:%S}",
            "width": width,
            "height": height,
            "depth_scale": self.depth_scale,
            "modes": self.modes,
            "saved": self.saved,
            "dropped_writes": self.dropped,
            "write_max_s": round(self.write_max_s, 3),
            "pending_max_mb": round(self.pending_max / 1e6, 1),
            **(extra or {}),
        }
        # 렌즈 값은 처음 모드의 것을 위에도 둔다 (d405_view의 meta.json처럼 읽는 도구가 있다)
        if self.modes:
            first = next(iter(self.modes.values()))
            meta.setdefault("intrinsics", _library_names(first.get("intrinsics")))
            meta.setdefault("extrinsics", _library_names(first.get("extrinsics")))
        (self.folder / "meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8"
        )


def _library_names(per_stream: dict[str, Any] | None) -> dict[str, Any] | None:
    """버스 흐름 이름 → 카메라 파이(라이브러리)의 이름 (d405_view의 meta.json과 같게)."""
    if per_stream is None:
        return None
    rename = {"left": "infrared"}
    out: dict[str, Any] = {}
    for key, value in per_stream.items():
        a, arrow, b = key.partition("->")
        out[f"{rename.get(a, a)}{arrow}{rename.get(b, b)}" if arrow else rename.get(a, a)] = value
    return out
