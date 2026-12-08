"""무손실 기록과 기록 재생 (0053): 지금 꼴(tools/d405_view.py --lossless)로 쓰고, 기록 재생이 이름표로 되돌려 낸다."""

import csv
import json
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
