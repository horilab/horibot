"""재는 날의 기록 읽기 (horibot_camera_calibration.wrist): 순서 파일의 사진 단계, 실행 기록의 시각과 관절 각, 팔이
서 있던 장 고르기, 장마다 찾은 칸 모서리 평균."""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

from horibot_camera_calibration import wrist
from horibot_camera_calibration.board import Board

SCRIPT = """name = "t"
joints = ["j1", "j2", "j3", "j4", "j5", "j6"]
[[steps]]
cool_c = 40 # 식기를 기다린다
[[steps]]
move = "home"
[[steps]]
hold_s = 3 # 사진: 홈 처음
[[steps]]
move = { j1 = 10.0 }
[[steps]]
hold_s = 3 # 사진: 보드 01 d25 올려본 각90 방위0
[[steps]]
hold_s = 1
"""

ROBOT = """
[joints.j1]
pin_deg = 0
zero_raw = 2048
direction = -1
[joints.j2]
pin_deg = 0
zero_raw = 2048
direction = 1
[joints.j3]
pin_deg = 0
zero_raw = 2048
direction = 1
[joints.j4]
pin_deg = 90
zero_raw = 3073
direction = -1
[joints.j5]
pin_deg = 90
zero_raw = 1023
direction = -1
[joints.j6]
pin_deg = 0
zero_raw = 2048
direction = 1
"""


def test_photo_steps_are_the_commented_holds() -> None:
    assert wrist.photo_steps(SCRIPT) == {3: "홈 처음", 5: "보드 01 d25 올려본 각90 방위0"}


def test_joint_angles_follow_the_controller_calibration() -> None:
    c = {"pin_deg": 90, "zero_raw": 3073, "direction": -1}
    # 핀 자리의 서보 값이 핀 각이고, 서보 값이 한 바퀴의 1/4 줄면 각은 90° 는다 (방향 -1)
    angles = wrist.joint_angle(c, np.array([3073.0, 3073.0 - 1024.0]))
    assert np.allclose(np.degrees(angles), [90.0, 180.0])


def _run(folder: Path, moving_from: float) -> wrist.RunRecord:
    """t 0 ~ 10 s, 0.01 s 박자의 기록: 4 ~ 7 s가 5-hold(보드 사진)이고, moving_from부터 J1 서보 값이 움직인다."""
    folder.mkdir()
    lines = ["t_s,step,j1_position,j2_position,j3_position,j4_position,j5_position,j6_position"]
    for k in range(1001):
        t = k * 0.01
        step = "5-hold" if 4.0 <= t <= 7.0 else "4-move" if t < 4.0 else "6-hold"
        j1 = 2048 + (round((t - moving_from) * 20) if t >= moving_from else 0)
        lines.append(f"{t:.3f},{step},{j1},2048,2048,3073,1023,2048")
    (folder / "samples.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (folder / "meta.json").write_text(
        json.dumps({"t0_unix_s": 1000.0, "script": SCRIPT, "robot_toml": ROBOT}), encoding="utf-8"
    )
    return wrist.RunRecord.load(folder)


def _camera(folder: Path, times: list[float]) -> wrist.CameraRecord:
    folder.mkdir()
    rows = ["captured,received,depth_no,color_no,seq,color,depth"]
    rows += [
        f"{1000.0 + t},{1000.0 + t},{k},{k},{k},{k}_color.jpg,{k}_depth.png"
        for k, t in enumerate(times)
    ]
    (folder / "frames.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    return wrist.CameraRecord.load(folder)


def test_frames_are_picked_while_the_arm_stood_in_the_hold(tmp_path: Path) -> None:
    run = _run(tmp_path / "run", moving_from=6.0)
    assert run.window(5) == (4.0, 7.0)
    assert math.isclose(run.q[0, 3], math.radians(90.0))
    # 4.5 s는 멈춘 뒤 흔들림(SETTLE_S) 안, 6.9 s는 버티기 끝(EDGE_S) 가까이, 5.75 s 넘어서는 앞뒤 0.3 s 안에 J1이 움직인다
    camera = _camera(tmp_path / "camera", [3.5, 4.5, 5.0, 5.4, 5.8, 6.2, 6.9, 7.5])
    found = {h.note: h for h in wrist.holds(run, camera)}
    board = found["보드 01 d25 올려본 각90 방위0"]
    assert board.total == 4  # 4.8 ~ 6.8 s 안의 장: 5.0, 5.4, 5.8, 6.2
    assert [round(t, 1) for t, _ in board.frames] == [5.0, 5.4]
    assert board.q is not None and math.isclose(board.q[0], 0.0, abs_tol=1e-12)
    assert found["홈 처음"].window is None  # 3번째 단계는 기록에 없다


def test_corners_are_averaged_over_the_frames(tmp_path: Path) -> None:
    board = Board()
    picture = cv2.cvtColor(board.image(80, 40), cv2.COLOR_GRAY2BGR)
    paths = []
    for k in range(3):
        path = tmp_path / f"{k}.png"
        cv2.imwrite(str(path), picture)
        paths.append((float(k), path))
    hold = wrist.Hold(5, "보드", frames=paths, q=np.zeros(6), window=(0.0, 3.0))
    view = wrist.board_view(hold, board)
    assert view is not None
    assert view.frames == 3 and view.jitter_px < 1e-9
    assert len(view.view.ids) == (board.cols - 1) * (board.rows - 1)
    # 칸 모서리 i는 그림에서 (테두리 + (열 + 1) × 칸) 화소에 있다
    first = view.view.pixels[0]
    assert np.allclose(first, [40 + 80, 40 + 80], atol=0.5)
