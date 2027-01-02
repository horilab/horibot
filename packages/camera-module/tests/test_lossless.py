"""무손실 기록과 기록 재생 (0053): 지금 꼴(tools/d405_view.py --lossless)로 쓰고, 기록 재생이 이름표로 되돌려 낸다."""

import csv
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from horibot_camera.message import Header
from horibot_camera_module.lossless import FRAME_COLUMNS, LosslessWriter
from horibot_camera_module.source import ReplaySource, SourceFrame, SourcePlane

W, H = 32, 24
D405_COLUMNS = [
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
]


def frame(number: int) -> SourceFrame:
    rng = np.random.default_rng(number)
    depth = rng.integers(0, 65535, (H, W), dtype=np.uint16)
    uyvy = rng.integers(0, 255, (H, W, 2), dtype=np.uint8)
    yuyv = rng.integers(0, 255, (H, W, 2), dtype=np.uint8)
    captured = 1796649828.5 + number * 0.2
    header = Header(
        seq=100 + number,
        depth_no=number,
        color_no=number,
        width=W,
        height=H,
        depth_scale=1e-4,
        captured=captured,
        received=captured + 0.19,
        sent=captured + 0.2,
        fps=5,
        infrared_no=number,
        disparity_shift=60,
    )
    return SourceFrame(
        planes={
            "depth": SourcePlane("depth", "z16", W, H, memoryview(depth).cast("B")),
            "left": SourcePlane("left", "uyvy", W, H, memoryview(uyvy).cast("B")),
            "color": SourcePlane("color", "yuyv", W, H, memoryview(yuyv).cast("B")),
        },
        captured_pc=10.0 + number * 0.2,
        received_pc=10.19 + number * 0.2,
        captured_source_s=captured,
        exposure={"exposure_us": 20000.0, "gain": 16.0, "auto_exposure": False},
        mode=f"{W}x{H}@5+ir",
        depth_scale_m=1e-4,
        intrinsics={
            "left": {"fx": 1.0, "fy": 1.0, "cx": 16.0, "cy": 12.0, "model": "m", "coeffs": []}
        },
        extrinsics={
            "color->depth": {"rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1], "translation_m": [0, 0, 0]}
        },
        header=header,
    )


def test_lossless_frames_keep_the_present_format_and_replay_by_tag(tmp_path: Path) -> None:
    folder = tmp_path / "camera" / "wrist"
    writer = LosslessWriter(folder, source="pi: hori2.local:5555")
    frames = [frame(n) for n in range(3)]
    for number, f in enumerate(frames):
        tag = "s1-hold-01" if number < 2 else None
        assert writer.write(f, number, 1796649828500.0 + number * 200, tag)
    assert writer.write(frames[0], 0, 1796649828500.0, "s1-hold-01"), "같은 장은 한 번만 쓴다"
    writer.close({"camera": "wrist"})
    assert (writer.saved, writer.dropped) == (3, 0)

    with (folder / "frames.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0]) == FRAME_COLUMNS
    assert FRAME_COLUMNS[: len(D405_COLUMNS)] == D405_COLUMNS, "앞 칸은 d405_view와 같다"
    first = rows[0]
    captured = frames[0].captured_source_s
    assert captured is not None
    stem = f"{round(captured * 1000)}"
    assert (first["depth"], first["infrared"], first["color"]) == (
        f"{stem}_depth.png",
        f"{stem}_infrared.png",
        f"{stem}_color.png",
    )
    assert (first["seq"], first["mode"], first["frame"], first["tag"]) == (
        "100",
        f"{W}x{H}@5+ir",
        "0",
        "s1-hold-01",
    )
    assert first["disparity_shift"] == "60", "가까이 재기로 찍은 장은 먼 것의 깊이를 믿지 않는다"
    depth = cv2.imread(str(folder / first["depth"]), cv2.IMREAD_UNCHANGED)
    assert depth is not None and np.array_equal(depth, frames[0].planes["depth"].array())
    left = cv2.imread(str(folder / first["infrared"]), cv2.IMREAD_COLOR)
    assert left is not None
    expected = cv2.cvtColor(frames[0].planes["left"].array(), cv2.COLOR_YUV2BGR_UYVY)
    assert np.array_equal(left, expected), "왼쪽 눈 영상은 d405_view처럼 BGR로 바꿔 쓴다"
    meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    assert (meta["width"], meta["height"], meta["depth_scale"], meta["saved"]) == (W, H, 1e-4, 3)
    assert "infrared" in meta["intrinsics"], "렌즈 값은 라이브러리 이름(infrared)으로도 남는다"

    replay = ReplaySource(folder, period_s=0.0)
    assert replay.tags() == {"s1-hold-01"}
    replay.wants("s1-hold-01", 3)
    got = [replay.read(1.0) for _ in range(2)]
    assert replay.read(0.05) is None, "그 이름표의 장은 둘이다"
    for number, item in enumerate(got):
        assert item is not None and item.tag == "s1-hold-01"
        assert item.planes["depth"].format == "z16"
        assert np.array_equal(item.planes["depth"].array(), frames[number].planes["depth"].array())
        assert item.planes["left"].format == "bgr8"
        assert item.exposure == {"exposure_us": 20000.0, "gain": 16.0, "auto_exposure": False}
    # 이름표가 없는 물음은 아직 내지 않은 장을 차례로 낸다
    replay.wants(None, 1)
    third = replay.read(1.0)
    assert third is not None and np.array_equal(
        third.planes["depth"].array(), frames[2].planes["depth"].array()
    )


class StalledDisk(LosslessWriter):
    """파일 쓰기가 `gate`가 열릴 때까지 멈추는 디스크 (2026-12-08 D: 하드디스크의 0.4 ~ 4 s 멈춤)."""

    gate = threading.Event()

    def _store(self, path: Path, data: np.ndarray) -> None:
        assert self.gate.wait(10)
        super()._store(path, data)


def write_slowly(writer: LosslessWriter, count: int) -> list[bool]:
    """장을 5장/s 꼴로 넣는다: 장 사이에 누르기 스레드가 줄을 비울 틈을 둔다."""
    accepted = []
    for number in range(count):
        accepted.append(writer.write(frame(number), number, 1796649828500.0 + number * 200, None))
        time.sleep(0.05)
    return accepted


def test_a_stalled_disk_keeps_the_pressed_frames_instead_of_dropping(tmp_path: Path) -> None:
    StalledDisk.gate = threading.Event()
    writer = StalledDisk(tmp_path, source="가짜", queue_frames=2)
    assert all(write_slowly(writer, 8)), "디스크가 멈춰도 누르기는 이어 가서 줄이 차지 않는다"
    assert writer.saved == 0
    StalledDisk.gate.set()
    writer.close()
    assert (writer.saved, writer.dropped) == (8, 0)
    assert writer.pending_max > 0, "멈춘 동안 누른 장을 들고 있었다"
    meta = json.loads((tmp_path / "meta.json").read_text(encoding="utf-8"))
    assert meta["write_max_s"] > 0.1 and "pending_max_mb" in meta


def test_frames_beyond_the_pending_limit_are_dropped_and_counted(tmp_path: Path) -> None:
    StalledDisk.gate = threading.Event()
    # 누른 장을 하나만 들 수 있다: 하나는 쓰기를 기다리고, 하나는 자리를 기다리고, 둘은 줄에 있다
    writer = StalledDisk(tmp_path, source="가짜", queue_frames=2, pending_bytes=1)
    accepted = write_slowly(writer, 8)
    assert accepted == [True] * 4 + [False] * 4
    StalledDisk.gate.set()
    writer.close()
    assert (writer.saved, writer.dropped) == (4, 4)
    with (tmp_path / "frames.csv").open(encoding="utf-8", newline="") as f:
        assert [row["frame"] for row in csv.DictReader(f)] == ["0", "1", "2", "3"]
