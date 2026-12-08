"""캘리브레이션 도우미 (docs/decisions/0054-camera-calibration-in-operation.md의 5): 응용과 캘리브레이션 모듈이
찍은 때의 카메라 자리를 같은 셈으로 낸다.

- 카메라 자리 = 로봇 상태의 링크 자세(셀 좌표) × 손-눈(값 묶음). 컨트롤러가 관절 각 보정과 축 기울기가 든 모델로
  링크 자세를 셈하므로 관절 각 보정을 다시 넣지 않는다 (2026-12-06 S1에서 두 번 넣어 책상이 5.4° 기울어 보였다).
- 사진마다 책상 평면 고침 (`table_fix`): 응용이 깊이에서 찾은 책상 평면(카메라 좌표의 법선과 거리)으로, 법선이 셀
  +z가 되게 가장 작게 돌리고 카메라 높이를 평면까지의 거리로 둔다 (카메라의 x, y는 그대로). 그다음 같은 보기
  자세(관절마다 `bus.SAME_POSE_DEG` 안)의 남은 어긋남을 더한다 (셀 원점 둘레로 돌린 뒤 옮긴다). 고친 기울기나
  높이가 한계(`bus.TABLE_FIX_MAX_TILT_DEG`, `bus.TABLE_FIX_MAX_DZ_MM`)를 넘으면 `too_large`다: 응용은 그 사진으로
  계획을 내지 않는다. 셈은 2026-12-07 판의 R1 도구(camfix.py)와 같다.
- `Calibration`: 값 묶음과 로봇 정보를 구독하고(처음에는 묻는다), 로봇 상태를 2초 들고 있다가 찍은 때에 가장 가까운
  것을 쓴다. 묶음이 없거나 쓸 수 없거나 짝이 로봇 정보와 다르면 `CalibrationError`다. 관측도 낸다 (`observe`).
- 행렬은 numpy 4 × 4이고 길이는 m다. 버스 메시지의 mm는 받고 낼 때 바꾼다.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
import zenoh
from numpy.typing import NDArray
from pydantic import TypeAdapter, ValidationError

from horibot_bus import bus

type Mat = NDArray[np.float64]
type Vector = Sequence[float] | NDArray[np.float64]
"""벡터 (관절 각, 법선): 목록이나 numpy 배열"""
type Seen = (
    bus.SeenPlane
    | bus.SeenLandmark
    | bus.SeenMotion
    | bus.SeenContact
    | bus.SeenTarget
    | bus.SeenTool
)
"""관측의 잰 것 (`kind`로 가른다)"""

STATE_KEEP_MS = 2000.0
"""로봇 상태를 들고 있는 길이 [ms]"""
STATE_NEAR_MS = 100.0
"""찍은 때와 이만큼 [ms] 안의 상태만 쓴다 (상태는 100 Hz, 서서 찍으므로 그 사이의 상태는 같다)"""
ASK_TIMEOUT_S = 2.0
"""처음에 묶음과 로봇 정보를 묻는 기다림 [s]"""

_MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)


# 자세와 행렬


def pose_matrix(pose: bus.Pose) -> Mat:
    """버스의 자세(자리 [mm], 사원수 x, y, z, w) → 4 × 4 [m]."""
    x, y, z, w = (float(v) for v in pose.quat_xyzw)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = np.asarray(pose.xyz_mm, dtype=np.float64) / 1000.0
    return T


def matrix_pose(T: Mat) -> bus.Pose:
    """4 × 4 [m] → 버스의 자세 (w ≥ 0인 사원수)."""
    R = np.asarray(T, dtype=np.float64)[:3, :3]
    trace = float(R[0, 0] + R[1, 1] + R[2, 2])
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s]
    quat = np.asarray(q, dtype=np.float64)
    quat /= np.linalg.norm(quat)
    if quat[3] < 0:
        quat = -quat
    xyz = np.asarray(T, dtype=np.float64)[:3, 3] * 1000.0
    return bus.Pose(xyz_mm=[float(v) for v in xyz], quat_xyzw=[float(v) for v in quat])


def turn_to_z(v: NDArray[np.float64]) -> Mat:
    """단위 벡터 v를 +z로 보내는 가장 작은 돌림 (3 × 3)."""
    v = np.asarray(v, dtype=np.float64)
    v = v / np.linalg.norm(v)
    axis = np.cross(v, [0.0, 0.0, 1.0])
    s, c = float(np.linalg.norm(axis)), float(v[2])
    if s < 1e-12:
        return np.eye(3)
    k = axis / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    angle = math.atan2(s, c)
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


def planar(shift_mm: Sequence[float], turn_deg: float) -> Mat:
    """셀 원점 둘레로 z축 돌림 뒤 책상 위 옮김 (4 × 4 [m])."""
    T = np.eye(4)
    c, s = math.cos(math.radians(turn_deg)), math.sin(math.radians(turn_deg))
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = np.asarray(shift_mm, dtype=np.float64) / 1000.0
    return T


def tilt_of(arm: Mat, normal: Vector) -> tuple[tuple[float, float], float]:
    """팔이 셈한 카메라 자리에서 본 책상 법선의 기울기: (돌림 벡터의 셀 x, y축 성분 [°], 모두 [°])."""
    nr = np.asarray(arm, dtype=np.float64)[:3, :3] @ np.asarray(normal, dtype=np.float64)
    nr = nr / np.linalg.norm(nr)
    total = math.degrees(math.acos(float(np.clip(nr[2], -1.0, 1.0))))
    axis = np.cross(nr, [0.0, 0.0, 1.0])
    s = float(np.linalg.norm(axis))
    if s < 1e-12:
        return (0.0, 0.0), total
    rotation = axis / s * total
    return (float(rotation[0]), float(rotation[1])), total


def nearest_residual(q_deg: Vector, residuals: Sequence[bus.Residual]) -> bus.Residual | None:
    """관절마다 `bus.SAME_POSE_DEG` 안의 줄 가운데 가장 가까운 것."""
    q = np.asarray(q_deg, dtype=np.float64)
    best: tuple[float, bus.Residual] | None = None
    for row in residuals:
        far = float(np.abs(np.asarray(row.q_deg, dtype=np.float64) - q).max())
        if far < bus.SAME_POSE_DEG and (best is None or far < best[0]):
            best = (far, row)
    return None if best is None else best[1]


@dataclass(frozen=True)
class TableFix:
    """사진 하나의 책상 평면 고침."""

    camera: Mat
    """고친 카메라 자리 (셀 좌표, 4 × 4 [m])"""
    arm: Mat
    """팔이 셈한 카메라 자리 (고치기 전)"""
    tilt_deg: tuple[float, float]
    """고친 기울기: 돌림 벡터의 셀 x, y축 성분 [°]"""
    tilt_total_deg: float
    """고친 기울기 모두 [°]"""
    dz_mm: float
    """고친 높이: 책상 평면에서 잰 카메라 높이 − 팔이 셈한 카메라 높이 [mm]"""
    residual: bus.Residual | None
    """더한 남은 어긋남 표의 줄 (같은 보기 자세가 없으면 없다)"""
    too_large: bool
    """한계를 넘었다: 책상 아닌 면을 잡았거나 팔이 다르게 섰다. 이 사진으로 계획을 내지 않는다"""


def table_fix(
    arm: Mat,
    q_deg: Vector,
    normal: Vector,
    distance_m: float,
    residuals: Sequence[bus.Residual] = (),
) -> TableFix:
    """팔이 셈한 카메라 자리를 사진의 책상 평면(카메라 좌표의 법선, 카메라에서 평면까지 [m])과 남은 어긋남 표로 고친다."""
    arm = np.asarray(arm, dtype=np.float64)
    R = arm[:3, :3]
    camera = np.eye(4)
    camera[:3, :3] = turn_to_z(R @ np.asarray(normal, dtype=np.float64)) @ R
    camera[:3, 3] = [arm[0, 3], arm[1, 3], distance_m]
    tilt, total = tilt_of(arm, normal)
    dz_mm = (distance_m - float(arm[2, 3])) * 1000.0
    row = nearest_residual(q_deg, residuals)
    if row is not None:
        camera = planar(row.shift_mm, row.turn_deg) @ camera
    too_large = total > bus.TABLE_FIX_MAX_TILT_DEG or abs(dz_mm) > bus.TABLE_FIX_MAX_DZ_MM
    return TableFix(camera, arm, tilt, total, dz_mm, row, too_large)


def mount_link(mount: str) -> int | None:
    """단 자리(`robot/<로봇>/link5`)의 링크 번호 (1 ~ 6). 셀에 붙은 카메라(`cell`)면 None."""
    if mount == "cell":
        return None
    parts = mount.split("/")
    if len(parts) != 3 or parts[0] != "robot" or not parts[2].startswith("link"):
        raise ValueError(f"모르는 단 자리: {mount}")
    return int(parts[2].removeprefix("link"))


def camera_from_links(links: Sequence[bus.Pose] | None, values: bus.CameraValues) -> Mat:
    """링크 자세들(셀 좌표)과 값 묶음으로 카메라 자리 (4 × 4 [m])."""
    hand_eye = pose_matrix(values.hand_eye)
    link = mount_link(values.mount)
    if link is None:
        return hand_eye
    if links is None or len(links) < link:
        raise CalibrationError("로봇 상태에 링크 자세가 없다 (여섯 관절을 다 읽지 못했다)")
    return pose_matrix(links[link - 1]) @ hand_eye


# 버스


class CalibrationError(RuntimeError):
    """카메라 자리를 낼 수 없다 (까닭)."""


@dataclass(frozen=True)
class CameraPose:
    """찍은 때의 카메라 자리와 그때의 팔."""

    camera: Mat
    """팔이 셈한 카메라 자리 (셀 좌표, 4 × 4 [m])"""
    values: bus.CameraValues
    """쓴 값 묶음"""
    q_deg: list[float]
    """그때의 관절 각 [°] (실제 각)"""
    gripper_mm: float | None
    """그리퍼 열림 폭 [mm]"""
    state_ms: float
    """쓴 로봇 상태의 버스 시각 [ms]"""


class Calibration:
    """값 묶음과 로봇 상태로 카메라 자리를 내고 관측을 낸다. 모듈마다 하나를 쓴다 (`sender`가 보내는 모듈 이름)."""

    def __init__(
        self,
        session: zenoh.Session,
        *,
        sender: str,
        robot: str = "horibot",
        cameras: Sequence[str] = ("wrist",),
        ask: bool = True,
    ) -> None:
        self.sender = sender
        self.robot = robot
        self.cameras = list(cameras)
        self._session = session
        self._lock = threading.Lock()
        self._values: dict[str, bus.CameraValues] = {}
        self._info: bus.RobotInfo | None = None
        self._states: deque[tuple[float, bus.RobotState]] = deque()
        self._seq: dict[str, int] = {}
        self._info_key = bus.KEYS["info"].replace("{robot}", robot)
        state_key = bus.KEYS["state"].replace("{robot}", robot)
        self._declared: list[zenoh.Subscriber[None]] = [
            session.declare_subscriber(self._info_key, self._on_message),
            session.declare_subscriber(state_key, self._on_state),
        ]
        for camera in self.cameras:
            key = values_key(camera)
            self._declared.append(session.declare_subscriber(key, self._on_message))
        if ask:
            self.refresh()

    def close(self) -> None:
        for declared in self._declared:
            declared.undeclare()
        self._declared = []

    def __enter__(self) -> Calibration:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # 받기

    def refresh(self, timeout: float = ASK_TIMEOUT_S) -> None:
        """값 묶음과 로봇 정보를 묻는다 (흘림을 놓친 처음에)."""
        for key in [self._info_key, *(values_key(c) for c in self.cameras)]:
            for reply in self._session.get(key, timeout=timeout):
                if reply.ok is not None:
                    self._take(reply.ok.payload.to_bytes())

    def _on_message(self, sample: zenoh.Sample) -> None:
        self._take(sample.payload.to_bytes())

    def _take(self, raw: bytes) -> None:
        try:
            message = _MESSAGE.validate_json(raw)
        except ValidationError:
            return
        with self._lock:
            if isinstance(message, bus.CameraValuesMsg):
                self._values[message.body.camera] = message.body
            elif isinstance(message, bus.RobotInfoMsg):
                self._info = message.body

    def _on_state(self, sample: zenoh.Sample) -> None:
        try:
            message = _MESSAGE.validate_json(sample.payload.to_bytes())
        except ValidationError:
            return
        if not isinstance(message, bus.RobotStateMsg):
            return
        t = float(message.t)
        with self._lock:
            self._states.append((t, message.body))
            while self._states and t - self._states[0][0] > STATE_KEEP_MS:
                self._states.popleft()

    # 내기

    def values(self, camera: str) -> bus.CameraValues:
        """쓸 수 있는 값 묶음: 묶음이 쓸 수 있다고 하고, 짝이 지금 로봇 정보와 같다. 아니면 `CalibrationError`."""
        with self._lock:
            values = self._values.get(camera)
            info = self._info
        if values is None:
            raise CalibrationError(
                f"{camera}: 값 묶음을 받지 못했다 (캘리브레이션 모듈이 떠 있지 않다)"
            )
        if not values.usable:
            raise CalibrationError(
                f"{camera}: 값 묶음을 쓸 수 없다 ({values.reason or '까닭 없음'})"
            )
        if info is None or info.controller is None:
            raise CalibrationError("로봇 정보를 받지 못했다 (짝을 볼 수 없다)")
        controller = info.controller
        pair = values.pair
        if (pair.calibration_hash, pair.kinematics_hash) != (
            controller.calibration_hash,
            controller.kinematics_hash,
        ):
            raise CalibrationError(
                f"{camera}: 값 묶음의 짝({pair.calibration_hash}, {pair.kinematics_hash})이 컨트롤러"
                f"({controller.calibration_hash}, {controller.kinematics_hash})와 다르다"
            )
        return values

    def state_at(self, captured_ms: float) -> tuple[float, bus.RobotState]:
        """찍은 때에 가장 가까운 로봇 상태 (`STATE_NEAR_MS` 안)."""
        with self._lock:
            states = list(self._states)
        if not states:
            raise CalibrationError("로봇 상태를 받지 못했다")
        t, state = min(states, key=lambda item: abs(item[0] - captured_ms))
        if abs(t - captured_ms) > STATE_NEAR_MS:
            raise CalibrationError(
                f"찍은 때 {abs(t - captured_ms):.0f} ms 안에 로봇 상태가 없다 (들고 있는 것: 최근 {STATE_KEEP_MS:g} ms)"
            )
        return t, state

    def pose_at(self, camera: str, captured_ms: float) -> CameraPose:
        """찍은 때(버스 시각 [ms])의 카메라 자리."""
        values = self.values(camera)
        t, state = self.state_at(captured_ms)
        controller = state.controller
        if controller is None:
            raise CalibrationError("로봇 상태에 컨트롤러 상태가 없다")
        if any(q is None for q in controller.q_deg):
            raise CalibrationError("관절 각을 다 읽지 못했다")
        camera_T = camera_from_links(controller.links, values)
        gripper = None if controller.gripper is None else controller.gripper.width_mm
        q_deg = [float(q) for q in controller.q_deg if q is not None]
        return CameraPose(camera_T, values, q_deg, gripper, t)

    def fix(self, pose: CameraPose, normal: Vector, distance_m: float) -> TableFix:
        """사진의 책상 평면으로 카메라 자리를 고친다 (값 묶음의 남은 어긋남 표를 더한다)."""
        return table_fix(pose.camera, pose.q_deg, normal, distance_m, pose.values.residuals or [])

    def observe(
        self,
        pose: CameraPose,
        seen: Seen,
        *,
        frame: int | None = None,
        captured_ms: float,
        tag: str | None = None,
        span: int | None = None,
    ) -> bus.Observation:
        """관측을 낸다 (`calibration/{camera}/observe`)."""
        observation = bus.Observation(
            camera=pose.values.camera,
            frame=frame,
            captured_ms=captured_ms,
            q_deg=pose.q_deg,
            gripper_mm=pose.gripper_mm,
            values=pose.values.fingerprint,
            tag=tag,
            span=span,
            seen=seen,
        )
        key = observe_key(pose.values.camera)
        with self._lock:
            seq = self._seq.get(key, 0)
            self._seq[key] = seq + 1
        envelope = bus.ObservationMsg(
            sender=self.sender, seq=seq, t=int(time.time() * 1000), body=observation
        )
        self._session.put(key, envelope.model_dump_json(by_alias=True, exclude_none=True))
        return observation


def plane_seen(fix: TableFix, normal: Vector, distance_m: float, points: int) -> bus.SeenPlane:
    """책상 평면 관측 (고친 양을 같이 싣는다)."""
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    return bus.SeenPlane(
        plane="table",
        normal=[float(v) for v in n],
        distance_mm=float(distance_m) * 1000.0,
        points=points,
        tilt_deg=[fix.tilt_deg[0], fix.tilt_deg[1]],
        dz_mm=fix.dz_mm,
    )


def values_key(camera: str) -> str:
    return bus.KEYS["calibration_values"].replace("{camera}", camera)


def observe_key(camera: str) -> str:
    return bus.KEYS["calibration_observe"].replace("{camera}", camera)
