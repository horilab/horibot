"""영상 메시지 형식 (docs/decisions/0039-camera-stream.md).

zmq 메시지 하나가 [머리 JSON, 뎁스 바이트, 컬러 바이트]이고, 왼쪽 눈 영상을 같이 받으면 넷째로 그 바이트가 붙는다.
카메라가 USB로 내는 형식 그대로 압축 없이 담는다: 뎁스는 Z16(화소마다 uint16, 한 칸이 depth_scale m), 컬러는
YUYV(화소 둘이 4바이트), 왼쪽 눈 영상은 UYVY다. 왼쪽 눈 영상은 깊이를 만든 왼쪽 눈의 펴진 컬러 영상이다: 라이브러리가
infrared라 부르는 흐름(인덱스 0)이지만 D405는 투사기가 없어 적외선 사진이 아니고, 렌즈 값이 깊이와 같고 깊이와의
외부 값이 항등이다. 머리 칸(infrared_no)과 기록의 이름(+ir, _infrared.png)은 라이브러리 이름을 따른다.
시각은 모두 파이 시계의 유닉스 시각 [s]다. 보내는 쪽이 멈출 때는 머리만 있는 끝 메시지({"end": true, ...})를
보낸다. 받는 쪽은 모르는 머리 칸을 버린다: 새 칸을 싣는 파이와 옛 PC가 같이 돈다.
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import asdict, dataclass, fields
from typing import Any

import numpy as np

Part = bytes | bytearray | memoryview


@dataclass(frozen=True)
class Header:
    """장 하나의 머리."""

    seq: int  # 보낸 번호 (보내는 쪽이 켤 때마다 0부터 센다)
    depth_no: int  # 카메라의 장 번호 (모드를 바꿔 카메라를 다시 열면 다시 센다)
    color_no: int
    width: int
    height: int
    depth_scale: float  # 뎁스 한 칸 [m]
    captured: float | None  # 찍은 때: 뎁스 장 노출 가운데 (메타데이터가 없으면 None)
    received: float  # 파이가 장을 받은 때
    sent: float  # 보낸 때
    # 카메라가 낸 렌즈 값 (공장 캘리브레이션, 이 모드의 것): {"color": …, "depth": …, "infrared": …}마다 fx, fy, cx,
    # cy [화소], model(왜곡 모형 이름), coeffs. 렌즈 값을 싣기 전의 파이가 보낸 장은 None이다
    intrinsics: dict[str, Any] | None = None
    fps: int | None = None  # 이 모드의 초당 장 수
    # 이 장의 노출 (컬러 장의 메타데이터): exposure_us, gain, auto_exposure, white_balance. 메타데이터가 없으면 None
    exposure: dict[str, Any] | None = None
    # 흐름 사이 외부 값 (공장 값): {"color->depth": {"rotation": 9개(열 차례, librealsense), "translation_m": 3개}, …}
    extrinsics: dict[str, Any] | None = None
    infrared_no: int | None = None  # 왼쪽 눈 영상의 장 번호 (같이 받을 때만)
    # 이 장을 찍을 때의 시차 옮기기 (control의 disparity). 0이 아니면 먼 것의 깊이를 믿지 않는다. 이 칸을 싣기 전의 파이는
    # None이다
    disparity_shift: int | None = None


@dataclass(frozen=True)
class Frame:
    """받은 장: 뎁스 (h, w) uint16, 컬러 YUYV (h, w, 2) uint8, 왼쪽 눈 영상 UYVY (h, w, 2) uint8 또는 None."""

    header: Header
    depth: np.ndarray
    color_yuyv: np.ndarray
    infrared_uyvy: np.ndarray | None = None


@dataclass(frozen=True)
class End:
    """보내는 쪽이 멈추며 보낸 끝 메시지 (보낸 장, 빠진 장 같은 요약)."""

    summary: dict[str, Any]


_HEADER_FIELDS = frozenset(f.name for f in fields(Header))


def exposure_middle(
    timestamp_ms: float, frame_timestamp_us: float | None, sensor_timestamp_us: float | None
) -> float | None:
    """찍은 때 [s]: librealsense 전역 시각(get_timestamp(), 파이 시계 ms)은 읽기를 시작한 때라서, 메타데이터
    frame_timestamp − sensor_timestamp(노출의 반, µs)를 뺀다 (docs/software.md). 메타데이터가 없으면 None."""
    if frame_timestamp_us is None or sensor_timestamp_us is None:
        return None
    return (timestamp_ms - (frame_timestamp_us - sensor_timestamp_us) / 1000.0) / 1000.0


def frame_bytes(width: int, height: int) -> int:
    """뎁스, 컬러, 왼쪽 눈 영상 한 장의 바이트 수 (Z16도 YUYV, UYVY도 화소마다 2바이트)."""
    return width * height * 2


def encode(header: Header, depth: Part, color: Part, infrared: Part | None = None) -> list[Part]:
    size = frame_bytes(header.width, header.height)
    named = [("뎁스", depth), ("컬러", color)] + (
        [("왼쪽 눈 영상", infrared)] if infrared is not None else []
    )
    for name, part in named:
        if memoryview(part).nbytes != size:
            raise ValueError(
                f"{name} {memoryview(part).nbytes}바이트: {header.width}×{header.height}면 {size}바이트다"
            )
    if (infrared is None) != (header.infrared_no is None):
        raise ValueError("왼쪽 눈 영상 바이트와 머리의 infrared_no는 같이 있거나 같이 없다")
    return [json.dumps(asdict(header)).encode(), *(part for _, part in named)]


def end_message(summary: dict[str, Any]) -> list[Part]:
    return [json.dumps({"end": True, **summary}).encode()]


def decode(parts: Sequence[Part]) -> Frame | End:
    head = json.loads(bytes(parts[0]))
    if head.get("end"):
        return End({k: v for k, v in head.items() if k != "end"})
    if len(parts) not in (3, 4):
        raise ValueError(f"장 메시지는 세 부분이나 네 부분이다: {len(parts)}")
    header = Header(**{k: v for k, v in head.items() if k in _HEADER_FIELDS})
    size = frame_bytes(header.width, header.height)
    views = [memoryview(p) for p in parts[1:]]
    if any(v.nbytes != size for v in views):
        raise ValueError(
            "장 크기가 머리와 다르다: "
            + ", ".join(f"{v.nbytes}" for v in views)
            + f"바이트, 바랐던 {size}바이트"
        )
    depth = np.frombuffer(views[0], dtype="<u2").reshape(header.height, header.width)
    color = np.frombuffer(views[1], dtype=np.uint8).reshape(header.height, header.width, 2)
    infrared = (
        np.frombuffer(views[2], dtype=np.uint8).reshape(header.height, header.width, 2)
        if len(views) == 3
        else None
    )
    return Frame(header, depth, color, infrared)
