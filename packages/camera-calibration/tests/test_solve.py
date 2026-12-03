"""보드 사진 풀이 (horibot_camera_calibration.solve): 보드가 책상에 누워 있다는 조건이 모형에 빠진 몫을 떠안지 않는다."""

from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.robot import RobotModel
from horibot_camera_calibration.solve import AngleModel, Desk, Intrinsics, View, project, solve

# 팔의 설계 값 (build/robot-model.json, 2026-12-03)
MODEL = RobotModel(
    kinematics_hash="test",
    origins=np.array(
        [[0, 0, 0], [0, 0, 0.16], [0, 0, 0.22], [0, 0, 0.18], [0, 0.07921, 0], [0, 0, 0.07031]],
        dtype=np.float64,
    ),
    axes=np.array(
        [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0]], dtype=np.float64
    ),
    flange=np.eye(4),
    tool=np.zeros(3),
    limits=np.tile([-math.pi, math.pi], (6, 1)),
    poses={},
)
LENS = Intrinsics(649.7, 648.1, 632.7, 359.6, 1280, 720)
BOARD = Board()
# 2026-12-02 둘째 판에서 보드를 본 자세 [°] (J1 ~ J5, J6은 0)
POSES = [
    (3.5, 7.3, 100.7, 150.7, 87.5),
    (-5.1, 19.0, 91.7, 160.6, 82.3),
    (-3.3, -2.0, 87.7, 174.2, 86.1),
    (-11.8, 12.8, 77.2, 183.1, 82.4),
    (-13.6, -5.4, 68.0, 199.4, 84.4),
    (-18.9, 14.2, 52.3, 208.5, 83.0),
    (-1.3, 40.3, 36.8, 204.0, 86.9),
    (-10.2, 49.3, 32.0, 209.7, 83.2),
    (13.4, 58.7, 24.7, 201.4, 93.7),
    (18.4, 36.9, 31.6, 201.4, 97.3),
    (30.2, 13.3, 66.3, 177.5, 99.9),
    (46.1, 7.0, 77.7, 167.5, 110.0),
    (78.6, 14.2, 84.8, 161.7, 136.3),
    (76.1, 20.8, 105.5, 127.6, 140.4),
    (-24.6, -13.0, 130.0, 143.8, 74.0),
    (-58.4, 16.8, 112.1, 176.5, 77.4),
    (-66.3, 31.9, 112.9, 172.8, 79.3),
    (-45.0, 5.6, 77.9, 204.9, 80.0),
]


def _pose(rotvec: list[float], t: list[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


# 그 판의 풀이에 가까운 카메라 자리(링크 5)와 보드 자리(베이스, 책상에 평평히)
CAMERA = _pose([-1.507, -0.252, 0.279], [0.042, 0.016, 0.067])
BOARD_AT = _pose([math.pi, 0.0, 0.0], [0.098, 0.244, 0.005])


def _views(j5_turns: float) -> list[View]:
    """J5가 읽은 각의 j5_turns배만 돈 팔(87°에서 맞는다)로 찍은 가짜 사진. 화면 안의 칸 모서리만."""
    K = LENS.matrix()
    out = []
    for deg in POSES:
        read = np.radians([*deg, 0.0])
        actual = read.copy()
        actual[4] = math.radians(87.0) + (read[4] - math.radians(87.0)) * j5_turns
        pixels, depth = project(MODEL, BOARD, CAMERA, BOARD_AT, np.zeros(6), actual, K)
        inside = (
            (depth > 0)
            & (pixels[:, 0] > 0)
            & (pixels[:, 0] < LENS.width)
            & (pixels[:, 1] > 0)
            & (pixels[:, 1] < LENS.height)
        )
        ids = np.flatnonzero(inside)
        out.append(View(read, ids.astype(np.int64), pixels[ids]))
    return out


def _tilt(sol_board: np.ndarray) -> float:
    return math.hypot(sol_board[0, 2], sol_board[1, 2])


def test_fake_photos_give_back_the_camera_and_the_board() -> None:
    """모형이 맞으면 카메라 자리, 보드 자리, 영점(0)을 그대로 돌려 푼다."""
    views = _views(1.0)
    assert all(len(v.ids) >= 12 for v in views)
    start = (CAMERA @ _pose([0.02, -0.01, 0.01], [0.003, -0.002, 0.002]), BOARD_AT)
    sol = solve(MODEL, BOARD, views, LENS, desk=Desk(top=0.005), start=start)
    error = np.linalg.inv(CAMERA) @ sol.camera_in_link5
    assert np.linalg.norm(error[:3, 3]) < 1e-5
    assert np.linalg.norm(Rotation.from_matrix(error[:3, :3]).as_rotvec()) < 1e-5
    assert _tilt(sol.board_in_base) < 1e-5
    assert np.abs(sol.delta).max() < 1e-5
    assert sol.rms_px < 1e-3


def test_the_desk_condition_is_not_softened_by_the_pixel_loss() -> None:
    """J5가 3% 덜 도는데 모형에 그 항이 없으면 보드가 기울어 그 몫을 떠안으려 한다. 조건을 화소와 같은 soft_l1 손실에
    넣으면 크게 어긋날 때 한 제곱으로 세져 약해진다: 이 가짜 사진에서 0.84° 기울었다 (2026-12-02 둘째 판의 실제
    사진에서는 1.9°, 0049). 두 제곱으로 세면 0.50°다. 모형에 빠진 몫은 화소 어긋남으로 남아야 보인다."""
    views = _views(0.97)
    sol = solve(MODEL, BOARD, views, LENS, desk=Desk(top=0.005), start=(CAMERA, BOARD_AT))
    assert math.degrees(_tilt(sol.board_in_base)) < 0.65


# 로봇 설정의 핀 자리 (data/robot.toml의 pin_deg)
PINS = tuple(math.radians(d) for d in (0, 0, 0, 90, 90, 0))


def test_the_j5_ratio_is_solved_with_the_angle_correction() -> None:
    """J5의 비를 풀면 같은 가짜 사진에서 비(0.97)를 그대로 찾고, 보드는 눕고, 남은 화소가 없다 (0049 결정 2). 비의
    중심(87°)과 핀 자리(90°)의 차이는 J5의 영점 몫이라 카메라 자리가 떠안는다."""
    views = _views(0.97)
    angles = AngleModel(pins=PINS, offset=(1, 2, 3), scale=(4,))
    sol = solve(
        MODEL, BOARD, views, LENS, desk=Desk(top=0.005), start=(CAMERA, BOARD_AT), angles=angles
    )
    assert abs(sol.scale()[4] - 0.97) < 1e-5
    assert np.abs(sol.delta).max() < 1e-5
    assert math.degrees(_tilt(sol.board_in_base)) < 1e-3
    assert sol.rms_px < 1e-3
    assert "J5 비" in sol.std
