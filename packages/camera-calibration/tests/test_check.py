"""확인 판 분석(horibot_camera_calibration.check)의 셈: 맞는 모형이면 어긋남이 0이고, 보드 자리를 다시 풀면 참값이 나온다."""

import math
import tomllib
from pathlib import Path

import numpy as np

from horibot_camera_calibration import check as ch
from horibot_camera_calibration.robot import RobotModel, transform
from horibot_camera_calibration.solve import _params, _pose, project
from horibot_camera_calibration.wrist import BOARD

ROOT = Path(__file__).resolve().parents[3]


def model() -> RobotModel:
    """로봇 설정(data/robot.toml)의 기구학 (축 기울기 없이)."""
    robot = tomllib.loads((ROOT / "data" / "robot.toml").read_text(encoding="utf-8"))
    kinematics = robot["kinematics"]
    limits = [joint["soft_limits_deg"] for _, joint in sorted(robot["joints"].items())]
    return RobotModel(
        kinematics_hash="test",
        origins=np.asarray(kinematics["origins_mm"], dtype=np.float64) * 1e-3,
        axes=np.asarray(kinematics["axes"], dtype=np.float64),
        flange=transform(
            np.asarray(kinematics["flange_rotation"], dtype=np.float64),
            np.asarray(kinematics["flange_position_mm"], dtype=np.float64) * 1e-3,
        ),
        tool=np.zeros(3),
        limits=np.radians(np.asarray(limits, dtype=np.float64)),
        poses={},
    )


def test_a_right_model_misses_nothing_and_the_refit_finds_the_board() -> None:
    m = model()
    X = np.asarray(ch.json.loads(ch.REFERENCE.read_text(encoding="utf-8"))["camera_in_link5"])
    Z = np.asarray(ch.json.loads(ch.REFERENCE.read_text(encoding="utf-8"))["board_in_base"])
    K = np.array([[650.0, 0.0, 640.0], [0.0, 650.0, 360.0], [0.0, 0.0, 1.0]])
    seen = []
    for q in (
        np.radians([-25.3, 16.2, 75.2, 174.0, 71.4, 0.0]),
        np.radians([-21.3, 20.2, 79.2, 178.0, 75.4, 0.0]),
        np.radians([-30.0, 10.0, 85.0, 170.0, 68.0, 0.0]),
    ):
        pixels, _ = project(m, BOARD, X, Z, np.zeros(6), q, K)
        ids = np.arange(len(pixels), dtype=np.int64)
        seen.append(ch.Seen("보드 시험", ids, pixels, q, 0.0))
    for s in seen:
        px, mm = ch.miss(m, X, Z, s, K)
        assert px < 1e-9 and mm < 1e-9
    # 보드 자리를 2 mm, 0.5° 틀린 데서 다시 풀면 참값으로 돌아온다
    start = _pose(_params(Z) + np.array([0.0, 0.0, math.radians(0.5), 0.002, 0.0, 0.0]))
    found = ch.refit_board(m, X, seen, K, start)
    moved_mm, moved_deg = ch.difference(Z, found)
    assert moved_mm < 1e-3 and moved_deg < 1e-4
    # 화소 어긋남을 깊이와 초점 거리로 mm로 바꾼다: 1화소를 밀면 깊이 ÷ 초점 거리만큼이다
    shifted = ch.Seen(
        "보드 시험", seen[0].ids, seen[0].pixels + np.array([1.0, 0.0]), seen[0].q, 0.0
    )
    _, depth = project(m, BOARD, X, Z, np.zeros(6), shifted.q, K)
    px, mm = ch.miss(m, X, Z, shifted, K)
    assert math.isclose(px, 1.0, rel_tol=1e-9)
    assert math.isclose(mm, float(np.sqrt(np.mean((depth / 650.0) ** 2))) * 1e3, rel_tol=1e-9)
