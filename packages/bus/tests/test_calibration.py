"""캘리브레이션 도우미 (horibot_bus.calibration, docs/decisions/0054의 5).

- 금 자료(data/camera-fix-gold.json, tools/camera_fix_gold.py): 2026-12-07 판의 버스 상태 링크 5 × 손-눈이 R1 도구의
  카메라 자리와 같고, 2026-12-06 판 1의 보기 100개에서 책상 평면 고침이 R1 도구(camfix.py)와 같다.
- 버스: 값 묶음, 로봇 정보, 로봇 상태를 받아 찍은 때의 카메라 자리를 내고, 짝이 다르면 내지 않는다. 관측을 낸다.
"""

import json
import math
import time
from pathlib import Path

import numpy as np
import pytest
import zenoh

from horibot_bus import bus
from horibot_bus import calibration as cal

GOLD = json.loads(
    (Path(__file__).parent / "data" / "camera-fix-gold.json").read_text(encoding="utf-8")
)
EXAMPLES = Path(__file__).resolve().parents[3] / "schema" / "examples" / "bus"
PAIR = bus.ValuesPair(calibration_hash="72b4e792", kinematics_hash="24275a87")


def values(hand_eye: np.ndarray, residuals: list[bus.Residual] | None = None) -> bus.CameraValues:
    return bus.CameraValues(
        camera="wrist",
        fingerprint="00000000",
        usable=True,
        mount="robot/horibot/link5",
        hand_eye=cal.matrix_pose(hand_eye),
        hand_eye_std_mm=[0.7, 0.7, 0.7],
        hand_eye_std_deg=[0.1, 0.4, 0.1],
        lenses=[],
        residuals=residuals or [],
        pair=PAIR,
        source=bus.ValuesSource(note="시험", date="2026-12-08"),
    )


def rotation_deg(a: np.ndarray, b: np.ndarray) -> float:
    """두 돌림의 차 [°] (돌림 벡터의 크기: 1에 가까운 acos보다 작은 차를 바로 잰다)."""
    R = a[:3, :3].T @ b[:3, :3]
    skew = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return math.degrees(math.atan2(float(np.linalg.norm(skew)), (float(np.trace(R)) - 1) / 2))


def test_pose_and_matrix_round_trip() -> None:
    rng = np.random.default_rng(3)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        pose = bus.Pose(xyz_mm=list(rng.uniform(-500, 500, 3)), quat_xyzw=list(q))
        back = cal.matrix_pose(cal.pose_matrix(pose))
        T, T_back = cal.pose_matrix(pose), cal.pose_matrix(back)
        assert np.abs(T - T_back).max() < 1e-12
        assert back.quat_xyzw[3] >= 0


def test_camera_from_bus_link5_is_the_r1_camera() -> None:
    v = values(np.asarray(GOLD["hand_eye"]))
    other = bus.Pose(xyz_mm=[0.0, 0.0, 0.0], quat_xyzw=[0.0, 0.0, 0.0, 1.0])
    assert len(GOLD["states"]) > 30
    for state in GOLD["states"]:
        links = [other] * 4 + [bus.Pose(**state["link5"])] + [other]
        camera = cal.camera_from_links(links, v)
        expected = np.asarray(state["camera"])
        assert np.abs(camera[:3, 3] - expected[:3, 3]).max() * 1000 < 0.002, state["note"]
        # 버스의 사원수가 소수 일곱째 자리라 1e-4°쯤 어긋난다 (100 mm에서 0.0002 mm)
        assert rotation_deg(camera, expected) < 1e-3, state["note"]


def test_table_fix_is_the_r1_tool() -> None:
    residuals = [bus.Residual(**row) for row in GOLD["residuals"]]
    fixes = GOLD["fixes"]
    assert len(fixes) == 100
    assert 0 < sum(f["pose"] is not None for f in fixes) < len(fixes), (
        "표에 있는 자세와 없는 자세가 다 있다"
    )
    for f in fixes:
        fix = cal.table_fix(
            np.asarray(f["arm"]), f["q_deg"], f["normal"], f["distance_m"], residuals
        )
        assert np.abs(fix.camera - np.asarray(f["camera"])).max() < 1e-9, f["note"]
        assert round(fix.tilt_total_deg, 3) == pytest.approx(f["tilt_deg"], abs=1e-3), f["note"]
        assert round(fix.dz_mm, 2) == pytest.approx(f["dz_mm"], abs=1e-2), f["note"]
        assert (None if fix.residual is None else fix.residual.pose) == f["pose"], f["note"]
        assert fix.too_large == f["too_large"], f["note"]
        assert math.hypot(*fix.tilt_deg) == pytest.approx(fix.tilt_total_deg, abs=1e-9)


def test_tilt_components_turn_the_camera_back() -> None:
    # 아래를 보는 카메라. 팔이 셈한 자리가 셀 x축 둘레로 +1°, y축 둘레로 −0.5° 틀렸다
    true = np.eye(4)
    true[:3, :3] = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    true[:3, 3] = [0.2, -0.1, 0.25]
    ax, ay = math.radians(1.0), math.radians(-0.5)
    Rx = np.array([[1, 0, 0], [0, math.cos(ax), -math.sin(ax)], [0, math.sin(ax), math.cos(ax)]])
    Ry = np.array([[math.cos(ay), 0, math.sin(ay)], [0, 1, 0], [-math.sin(ay), 0, math.cos(ay)]])
    error = Rx @ Ry
    arm = true.copy()
    arm[:3, :3] = error @ true[:3, :3]
    arm[2, 3] = 0.243  # 팔은 7 mm 낮게 본다
    normal = true[:3, :3].T @ np.array([0.0, 0.0, 1.0])  # 카메라 좌표의 책상 법선 (위로)
    fix = cal.table_fix(arm, [0.0] * 6, normal, 0.25)
    assert fix.tilt_deg[0] == pytest.approx(-1.0, abs=0.01)
    assert fix.tilt_deg[1] == pytest.approx(0.5, abs=0.01)
    assert fix.dz_mm == pytest.approx(7.0, abs=1e-9)
    assert rotation_deg(fix.camera, true) < 0.01
    assert not fix.too_large and fix.residual is None


def example(name: str) -> dict:
    return json.loads((EXAMPLES / name).read_text(encoding="utf-8"))


def put(session: zenoh.Session, key: str, message: dict) -> None:
    session.put(key, json.dumps(message, ensure_ascii=False))


def test_calibration_gives_the_camera_at_capture_only_with_the_pair(client: zenoh.Session) -> None:
    hand_eye = np.asarray(GOLD["hand_eye"])
    state0 = GOLD["states"][0]
    info = example("42_info.json")
    info["body"]["controller"].update(calibration_hash="72b4e792", kinematics_hash="24275a87")
    values_msg = example("71_camera_values.json")
    values_msg["body"] = json.loads(values(hand_eye).model_dump_json(exclude_none=True))
    state = example("43_state.json")
    state["body"]["controller"]["q_deg"] = state0["q_deg"]
    state["body"]["controller"]["links"][4] = state0["link5"]
    with cal.Calibration(client, sender="test", ask=False) as calib:
        time.sleep(0.2)
        with pytest.raises(cal.CalibrationError, match="값 묶음을 받지 못했다"):
            calib.values("wrist")
        put(client, "calibration/wrist/values", values_msg)
        put(client, "robot/horibot/info", info)
        now = time.time() * 1000
        for k in range(5):
            state["t"] = int(now) + 10 * k
            put(client, "robot/horibot/state", state)
        time.sleep(0.3)
        pose = calib.pose_at("wrist", now + 20)
        expected = np.asarray(state0["camera"])
        assert np.abs(pose.camera - expected).max() < 2e-6
        assert pose.q_deg == pytest.approx(state0["q_deg"]) and pose.gripper_mm == 22.4
        with pytest.raises(cal.CalibrationError, match="로봇 상태가 없다"):
            calib.pose_at("wrist", now + 5000)
        # 컨트롤러 값이 바뀌면 (보정 지문이 다르면) 자리를 내지 않는다
        info["body"]["controller"]["calibration_hash"] = "deadbeef"
        put(client, "robot/horibot/info", info)
        time.sleep(0.2)
        with pytest.raises(cal.CalibrationError, match="짝"):
            calib.pose_at("wrist", now + 20)
        info["body"]["controller"]["calibration_hash"] = "72b4e792"
        put(client, "robot/horibot/info", info)
        time.sleep(0.2)
        pose = calib.pose_at("wrist", now + 20)
        # 관측을 낸다
        got: list[bus.ObservationMsg] = []
        sub = client.declare_subscriber(
            "calibration/wrist/observe",
            lambda s: got.append(bus.ObservationMsg.model_validate_json(s.payload.to_bytes())),
        )
        time.sleep(0.2)
        fix = calib.fix(pose, [0.0, 0.0, -1.0], 0.25)
        calib.observe(
            pose, cal.plane_seen(fix, [0.0, 0.0, -1.0], 0.25, 1000), captured_ms=now + 20, tag="h1"
        )
        deadline = time.monotonic() + 2
        while not got and time.monotonic() < deadline:
            time.sleep(0.02)
        sub.undeclare()
        assert got and got[0].body.tag == "h1" and got[0].body.values == "00000000"
        assert isinstance(got[0].body.seen, bus.SeenPlane) and got[0].body.seen.distance_mm == 250.0
