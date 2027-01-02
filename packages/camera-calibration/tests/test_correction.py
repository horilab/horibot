"""관절 각 보정 (horibot_camera_calibration.correction, 0049의 5): 컨트롤러와 같은 셈인지, 거꾸로 풀리는지, 축 기울기와
원점 비낌."""

from __future__ import annotations

import dataclasses
import json
import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

from horibot_camera_calibration import correction as c
from horibot_camera_calibration.robot import RobotModel, axis_rotation, transform

ROOT = Path(__file__).resolve().parents[3]


def model() -> RobotModel:
    """로봇 설정(data/robot.toml)의 기구학과 보정 결과의 축 기울기, 원점 비낌 (컨트롤러가 로봇 모델 파일에 쓰는 값)."""
    robot = tomllib.loads((ROOT / "data" / "robot.toml").read_text(encoding="utf-8"))
    kinematics = robot["kinematics"]
    calibration = tomllib.loads((ROOT / "data" / "calibration.toml").read_text(encoding="utf-8"))
    axes = np.asarray(kinematics["axes"], dtype=np.float64)
    tilts, shifts = np.zeros((6, 3)), np.zeros((6, 3))
    for name, axis in calibration.get("axes", {}).items():
        k = int(name[1:]) - 1
        tilts[k] = np.radians(c.beside_axis(axes[k], axis.get("tilt_deg", [0.0, 0.0])))
        shifts[k] = np.asarray(axis.get("shift_mm", [0.0] * 3), dtype=np.float64) * 1e-3
    limits = [joint["soft_limits_deg"] for _, joint in sorted(robot["joints"].items())]
    return RobotModel(
        kinematics_hash="test",
        origins=np.asarray(kinematics["origins_mm"], dtype=np.float64) * 1e-3,
        axes=axes,
        flange=transform(
            np.asarray(kinematics["flange_rotation"], dtype=np.float64),
            np.asarray(kinematics["flange_position_mm"], dtype=np.float64) * 1e-3,
        ),
        tool=np.zeros(3),
        limits=np.radians(np.asarray(limits, dtype=np.float64)),
        poses={},
        tilts=tilts,
        shifts=shifts,
    )


def correction() -> c.Correction:
    return c.Correction.load(c.CALIBRATION, c.Masses.load(), model())


def test_matches_the_check_samples() -> None:
    """data/calibration-check.json의 자세에서 버팀 토크는 1e-9 N·m, 실제 각은 표로 옮긴 어긋남 안이다. 컨트롤러의
    시험(crates/controller의 correction)도 같은 자세 묶음을 본다."""
    check = json.loads(c.CHECK.read_text(encoding="utf-8"))
    corr, m = correction(), model()
    assert len(check["samples"]) > 20
    for sample in check["samples"]:
        q = np.asarray(sample["q_read_rad"])
        tau = c.holding_torques(m, corr.masses, q)
        assert np.max(np.abs(tau - np.asarray(sample["tau_nm"]))) < 1e-9
        gap = np.degrees(np.abs(corr.actual(q) - np.asarray(sample["q_actual_rad"])))
        assert float(gap.max()) <= check["tolerance_deg"] + 1e-9


def test_waves_and_side_loads_add_to_the_read_angle() -> None:
    """주기와 옆 무게는 읽은 각의 사인·코사인과, 관절 축이 아닌 두 축으로 버티는 모멘트를 더한다. 컨트롤러의
    시험(crates/controller의 correction)과 같은 값이고, 로봇 모델 파일에서 읽어도 같다."""
    m = model()
    masses = c.Masses.load()
    data = {
        "joints": {
            "j2": {"wave_deg": [0.6, -0.3, 0.1, 0.2], "side_deg_per_nm": [0.5, -0.4]},
            "j5": {"side_deg_per_nm": [1.0, 2.0]},
        }
    }
    corr = c.Correction.from_toml(data, masses, m)
    q = np.array([0.4, 0.7, 1.1, 2.6, 0.9, 0.3])
    moments = c.holding_moments(m, masses, q)
    want = np.zeros(6)
    want[1] = 0.6 * math.sin(0.7) - 0.3 * math.cos(0.7) + 0.1 * math.sin(1.4) + 0.2 * math.cos(1.4)
    want[1] += 0.5 * moments[1, 0] - 0.4 * moments[1, 2]
    want[4] = moments[4, 0] + 2.0 * moments[4, 1]
    assert np.allclose(np.degrees(corr.delta(q)), want, atol=1e-12)
    carried = {
        "gravity_m_s2": masses.gravity,
        "mass_kg": masses.mass.tolist(),
        "center_m": masses.center.tolist(),
        "offsets_rad": corr.offsets.tolist(),
        "tables": [None] * 6,
        "waves_rad": [w.tolist() for w in corr.waves],
        "sides_rad_per_nm": corr.sides.tolist(),
    }
    read = c.Correction.from_model(dataclasses.replace(m, correction=carried))
    assert read is not None
    assert np.array_equal(read.delta(q), corr.delta(q))


def test_servo_angles_invert_the_correction() -> None:
    corr = correction()
    rng = np.random.default_rng(3)
    for _ in range(100):
        q = rng.uniform(-2.8, 2.8, 6)
        servo = corr.servo_for(q)
        assert np.max(np.abs(corr.actual(servo) - q)) < 1e-9
        assert np.max(np.abs(servo - q)) < math.radians(6.0)


def test_tables_interpolate_and_hold_the_ends() -> None:
    table = c.Table(np.array([-1.0, 0.0, 2.0]), np.radians([1.0, 0.0, -1.0]))
    assert table(-0.5) == pytest.approx(math.radians(0.5))
    assert table(5.0) == pytest.approx(math.radians(-1.0))
    assert table(-5.0) == pytest.approx(math.radians(1.0))
    with pytest.raises(ValueError):
        c.Table(np.array([0.0, 0.0]), np.zeros(2))


def test_knots_follow_the_form() -> None:
    """마디는 꼴에서 FILL_TOLERANCE_RAD 안이고, 곧은 꼴은 끝 두 마디뿐이다."""
    step = {
        "kind": "step",
        "e_deg": 1.2,
        "gap_deg": 0.3,
        "center_nm": 0.06,
        "width_nm": 0.05,
        "slope_deg_per_nm": 0.7,
    }
    table = c.knots_of(step, -3.0, 3.0)
    grid = np.linspace(-3.0, 3.0, 20001)
    exact = c.form_delta(step, grid)
    fitted = np.interp(grid, table.torque, table.add)
    assert float(np.max(np.abs(fitted - exact))) <= c.FILL_TOLERANCE_RAD * 1.01
    line = c.knots_of({"kind": "lin", "e_deg": 0.5, "slope_deg_per_nm": 2.0}, -1.0, 1.0)
    assert len(line.torque) == 2


def test_filling_the_tables_keeps_the_other_terms(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """표를 다시 채워도 축의 칸, 한결같은 몫, 주기, 옆 무게의 몫은 그대로다."""
    path = tmp_path / "calibration.toml"
    path.write_text(c.CALIBRATION.read_text(encoding="utf-8"), encoding="utf-8")
    before = tomllib.loads(path.read_text(encoding="utf-8"))
    m = model()
    monkeypatch.setattr(c, "CHECK", tmp_path / "calibration-check.json")
    monkeypatch.setattr(c, "torque_ranges", lambda *_: np.array([[-1.0, 1.0]] * 6))
    monkeypatch.setattr(c.RobotModel, "load", classmethod(lambda _cls, _path: m))
    assert c.fill(path, tmp_path / "robot-model.json") == 0
    after = tomllib.loads(path.read_text(encoding="utf-8"))
    assert after["axes"] == before["axes"]
    for name, joint in before["joints"].items():
        for key in ("form", "offset_deg", "wave_deg", "side_deg_per_nm"):
            assert after["joints"][name].get(key) == joint.get(key), (name, key)


def test_tilts_turn_the_links_after_them() -> None:
    """축 기울기는 그 링크부터 끝까지를 돌리고 원점 비낌은 옮긴다 (컨트롤러의 기구학과 같다): 링크 k = 링크 k − 1 ·
    (원점 + 비낌)으로 옮김 · 기울기 · 관절 회전이다. 버팀 토크는 둘 다 보지 않는다."""
    shifts = np.zeros((6, 3))
    shifts[2] = [0.0002, 0.0, -0.0005]
    m = dataclasses.replace(model(), shifts=shifts)
    q = np.array([0.3, 0.4, 1.2, 0.5, 1.1, 0.2])
    tilted, plain = m.links(q), m.links(q, design=True)
    assert np.any(m.tilts != 0.0)  # data/calibration.toml에 축 기울기가 있다
    assert not np.allclose(tilted[5], plain[5], atol=1e-4)
    parent = np.eye(4)
    for k in range(6):
        size = float(np.linalg.norm(m.tilts[k]))
        tilt = axis_rotation(m.tilts[k] / size, size) if size > 0.0 else np.eye(3)
        turn = tilt @ axis_rotation(m.axes[k], q[k])
        expected = parent @ transform(turn, m.origins[k] + m.shifts[k])
        assert np.allclose(tilted[k], expected, atol=1e-12)
        parent = tilted[k]
    masses = c.Masses.load()
    upright = dataclasses.replace(m, tilts=np.zeros((6, 3)), shifts=np.zeros((6, 3)))
    assert np.allclose(c.holding_torques(m, masses, q), c.holding_torques(upright, masses, q))
