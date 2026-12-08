"""무손실 장 기록 (docs/decisions/0053-camera-module.md): 판 폴더의 `camera/<카메라>/`에 지금 꼴 그대로 쓴다.

- 장마다 `<찍은 때 ms>_depth.png`(16비트, 한 칸이 depth_scale m), `_infrared.png`(왼쪽 눈 영상), `_color.png`. PNG
  1단계로 누른다 (tools/d405_view.py의 `--lossless`와 같은 셈). 찍은 때는 원천의 시계(카메라 파이의 유닉스 시각)다.
- `frames.csv`는 쓴 차례로 한 줄씩 바로 남긴다 (도중에 끊겨도 쓴 장까지 남는다). 칸은 d405_view와 같고, 뒤에 장
  번호(`frame`), 물음의 이름표(`tag`), 버스 시각(`captured_ms`)이 붙는다.
- `meta.json`은 끝에 쓴다: 원천, 모드마다 렌즈 값과 흐름 사이 외부 값, 쓴 장과 버린 장.
- 파일은 뒤 스레드가 쓴다. 쌓인 장이 `queue`(기본 2초치)를 넘으면 버리고 센다.
"""

from __future__ import annotations

import csv
import json
import queue
import threading
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from horibot_camera_module.source import SourceFrame

PNG_LEVEL = 1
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


class LosslessWriter:
    """판 폴더에 무손실 장을 쓴다."""

    def __init__(self, folder: Path, *, source: str, queue_frames: int = 10) -> None:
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
        self._lock = threading.Lock()
        self._written: set[int] = set()
        self._queue: queue.Queue[tuple[SourceFrame, int, float, str | None] | None] = queue.Queue(
            queue_frames
        )
        self._writer = threading.Thread(target=self._loop, name="lossless", daemon=True)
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

    def _loop(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                return
            frame, number, captured_ms, tag = item
            name = stem(frame, captured_ms)
            files: dict[str, str] = {}
            depth = frame.planes.get("depth")
            if depth is not None:
                files["depth"] = f"{name}_depth.png"
                cv2.imwrite(
                    str(self.folder / files["depth"]),
                    depth.array(),
                    [cv2.IMWRITE_PNG_COMPRESSION, PNG_LEVEL],
                )
            for stream, kind in FILE_KINDS.items():
                image = to_bgr(stream, frame)
                if image is None:
                    continue
                files[kind] = f"{name}_{kind}.png"
                cv2.imwrite(
                    str(self.folder / files[kind]), image, [cv2.IMWRITE_PNG_COMPRESSION, PNG_LEVEL]
                )
            h = frame.header
            e = frame.exposure or {}
            self._rows.writerow(
                [
                    frame.captured_source_s,
                    None if h is None else h.received,
                    None if h is None else h.depth_no,
                    None if h is None else h.color_no,
                    None if h is None else h.seq,
                    files.get("color", ""),
                    files.get("depth", ""),
                    frame.mode,
                    e.get("exposure_us"),
                    e.get("gain"),
                    e.get("auto_exposure"),
                    e.get("white_balance"),
                    files.get("infrared", ""),
                    number,
                    tag or "",
                    captured_ms,
                ]
            )
            self._csv.flush()
            with self._lock:
                self.saved += 1

    def close(self, extra: dict[str, Any] | None = None) -> None:
        """남은 장을 다 쓰고 meta.json을 쓴다."""
        self._queue.put(None)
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
