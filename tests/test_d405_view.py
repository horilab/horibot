"""D405 화면 보기의 색 바꾸기와 저장 (tools/d405_view.py)."""

import csv
import json
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from horibot_camera.message import Frame, Header
from tools import d405_view


def _frame(captured: float | None) -> Frame:
    header = Header(3, 30, 31, 4, 2, 0.0001, captured, 1_764_300_000.5, 1_764_300_000.51)
    depth = np.array([[0, 1000, 2500, 5000], [6000, 40000, 0, 1]], dtype=np.uint16)
    color = np.full((2, 4, 2), 128, dtype=np.uint8)
    return Frame(header, depth, color)


def test_depth_colors_near_red_far_blue_and_empty_black() -> None:
    frame = _frame(1.0)
    image = d405_view.colorize_depth(frame.depth, frame.header.depth_scale)
    assert image.shape == (2, 4, 3) and image.dtype == np.uint8
    assert (image[0, 0] == 0).all() and (image[1, 2] == 0).all()  # 값이 없는 곳
    near_b, _, near_r = (int(v) for v in image[1, 3])  # 0.1 mm: 가장 가깝다
    far_b, _, far_r = (int(v) for v in image[1, 1])  # 4 m: 끝(0.5 m)을 넘는다
    assert near_r > near_b and far_b > far_r
    assert int(image[1, 1].max()) > 150  # 먼 곳도 값이 없는 곳(검정)과 헷갈리지 않게 밝다
    assert (
        image[1, 1] == d405_view.colorize_depth(np.array([[5000]], np.uint16), 0.0001)[0, 0]
    ).all()


def test_the_folder_is_named_after_the_pi() -> None:
    started = datetime(2026, 11, 30, 19, 45, 0)
    named = d405_view.view_folder(started, "hori2.local")  # 파이가 집 랜에 알리는 이름
    assert named.name == "2026-11-30_194500_d405-view-hori2"
    by_address = d405_view.view_folder(started, "192.168.0.102")
    assert by_address.name == "2026-11-30_194500_d405-view-192.168.0.102"


def test_gray_yuyv_becomes_gray() -> None:
    bgr = d405_view.to_bgr(_frame(1.0).color_yuyv)
    assert bgr.shape == (2, 4, 3)
    assert np.abs(bgr.astype(int) - 128).max() <= 2


def test_snapshots_write_images_rows_and_meta(tmp_path: Path) -> None:
    snapshots = d405_view.Snapshots(tmp_path / "view")
    with_time = _frame(1_764_300_000.4567)
    snapshots.save(with_time, d405_view.to_bgr(with_time.color_yuyv))
    without_time = _frame(None)  # 메타데이터가 없으면 파이가 받은 때로 이름을 짓는다
    snapshots.save(without_time, d405_view.to_bgr(without_time.color_yuyv))
    snapshots.close({"saved": snapshots.saved})
    folder = tmp_path / "view"
    assert d405_view.snapshot_stem(with_time) == "1764300000457"
    assert d405_view.snapshot_stem(without_time) == "1764300000500"
    depth = cv2.imread(str(folder / "1764300000457_depth.png"), cv2.IMREAD_UNCHANGED)
    assert depth is not None
    assert depth.dtype == np.uint16 and np.array_equal(depth, with_time.depth)
    assert (folder / "1764300000500_color.jpg").exists()
    with (folder / "frames.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert [r["depth"] for r in rows] == ["1764300000457_depth.png", "1764300000500_depth.png"]
    # 파일은 뒤 스레드가 쓰고, close가 다 쓴 뒤 센 수를 남긴다
    meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    assert meta == {"saved": 2, "dropped_writes": 0}


def test_lossless_snapshots_keep_color_and_exposure_per_frame(tmp_path: Path) -> None:
    """버티기마다 잇단 장을 무손실로 (jenga 사진 판): 컬러도 PNG, 장마다 모드와 노출을 frames.csv에, 왼쪽 눈 영상도 쓴다."""
    exposure = {
        "exposure_us": 8000.0,
        "gain": 16.0,
        "auto_exposure": False,
        "white_balance": 4600.0,
    }
    base = _frame(1_764_300_000.4567)
    header = replace(base.header, fps=5, exposure=exposure, infrared_no=31, disparity_shift=60)
    frame = Frame(header, base.depth, base.color_yuyv, np.full((2, 4, 2), 128, dtype=np.uint8))
    snapshots = d405_view.Snapshots(tmp_path / "view", lossless=True)
    color = d405_view.to_bgr(frame.color_yuyv)
    snapshots.save(frame, color)
    snapshots.close({})
    folder = tmp_path / "view"
    saved = cv2.imread(str(folder / "1764300000457_color.png"), cv2.IMREAD_UNCHANGED)
    assert saved is not None and np.array_equal(saved, color)
    assert (folder / "1764300000457_infrared.png").exists()
    with (folder / "frames.csv").open(encoding="utf-8") as f:
        (row,) = list(csv.DictReader(f))
    assert row["mode"] == "4x2@5+ir"
    assert float(row["exposure_us"]) == 8000.0 and row["auto_exposure"] == "False"
    assert row["disparity_shift"] == "60"  # 가까이 재기로 찍은 장은 먼 것의 깊이를 믿지 않는다
    assert snapshots.modes["4x2@5+ir"]["first_captured"] == header.captured
