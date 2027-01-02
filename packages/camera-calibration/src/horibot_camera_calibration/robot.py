"""로봇 모델 파일로 링크 자리를 셈한다.

로봇 모델 파일은 컨트롤러가 로봇 설정과 설치 설정에서 쓴다 (`cargo run -p horibot-controller -- model --out <파일>`,
crates/collision의 `RobotFile`). 셈은 컨트롤러의 정기구학과 같다: 영점 자세에서 모든 링크 좌표계가 베이스와 같은
방향이고, 관절마다 부모 좌표계에서 본 원점으로 옮긴 뒤 축으로 돌린다. 길이는 m, 각은 rad다.

영점 어긋남 `delta`는 관절마다 읽은 각에 더하는 값이다: 실제 관절 각 = 읽은 각 + delta.

보정 결과의 원점 비낌(`shifts_m`, 0049의 5)은 관절마다 설계 원점에 더하고, 축 기울기(`tilts_rad`)는 그 원점으로 옮긴
뒤 그 회전 벡터만큼 돌리고 관절 축으로 돈다 (컨트롤러의 기구학과 같다). 관절 각 보정(`correction`)은
`horibot_camera_calibration.correction`이 쓴다.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

Mat = NDArray[np.float64]


def axis_rotation(axis: Mat, angle: float) -> Mat:
    """단위 축 둘레로 angle [rad] 돌리는 회전 행렬."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def transform(rotation: Mat, translation: Mat) -> Mat:
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation
    return T


@dataclass(frozen=True)
class RobotModel:
    """로봇 모델 파일의 값."""

    kinematics_hash: str
    origins: Mat  # (6, 3) 설계 원점 [m]
    axes: Mat  # (6, 3)
    flange: Mat  # J6 좌표계에서 본 플랜지 (4 × 4)
    tool: Mat  # 플랜지 좌표계에서 본 도구 끝점 (3,) [m]
    limits: Mat  # (6, 2) [rad]
    poses: dict[str, Mat]
    tilts: Mat = field(
        default_factory=lambda: np.zeros((6, 3))
    )  # (6, 3) 축 기울기의 회전 벡터 [rad]
    shifts: Mat = field(
        default_factory=lambda: np.zeros((6, 3))
    )  # (6, 3) 원점이 설계에서 비낀 만큼 [m]
    correction: dict[str, Any] | None = None  # 관절 각 보정 (로봇 모델 파일의 그대로)

    @classmethod
    def load(cls, path: Path) -> RobotModel:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(
            kinematics_hash=data["kinematics_hash"],
            origins=np.asarray(data["origins_m"], dtype=np.float64),
            axes=np.asarray(data["axes"], dtype=np.float64),
            flange=transform(
                np.asarray(data["flange_rotation"], dtype=np.float64),
                np.asarray(data["flange_position_m"], dtype=np.float64),
            ),
            tool=np.asarray(data["tool_m"], dtype=np.float64),
            limits=np.asarray(data["limits_rad"], dtype=np.float64),
            poses={k: np.asarray(v, dtype=np.float64) for k, v in data["poses_rad"].items()},
            tilts=np.asarray(data.get("tilts_rad", np.zeros((6, 3))), dtype=np.float64),
            shifts=np.asarray(data.get("shifts_m", np.zeros((6, 3))), dtype=np.float64),
            correction=data.get("correction"),
        )

    def links(self, q: Mat, delta: Mat | None = None, design: bool = False) -> list[Mat]:
        """링크 1 ~ 6의 자리 (베이스에서 본 4 × 4). delta는 관절마다 영점 어긋남 [rad]. design이면 축 기울기와 원점
        비낌 없이 설계 기구학으로 셈한다 (관절 각 보정의 버팀 토크)."""
        angles = np.asarray(q, dtype=np.float64) + (0.0 if delta is None else np.asarray(delta))
        out = []
        T = np.eye(4)
        for k in range(6):
            turn = axis_rotation(self.axes[k], float(angles[k]))
            size = float(np.linalg.norm(self.tilts[k]))
            if not design and size > 0.0:
                turn = axis_rotation(self.tilts[k] / size, size) @ turn
            T = T @ transform(turn, self.origins[k] + (0.0 if design else self.shifts[k]))
            out.append(T)
        return out

    def link5(self, q: Mat, delta: Mat | None = None) -> Mat:
        """링크 5(손목 2 몸통, D405가 붙은 링크)의 자리."""
        return self.links(q, delta)[4]

    def tcp(self, q: Mat, delta: Mat | None = None) -> Mat:
        """도구 끝점의 자리: 회전은 플랜지와 같다."""
        T = self.links(q, delta)[5] @ self.flange
        out = T.copy()
        out[:3, 3] = T[:3, 3] + T[:3, :3] @ self.tool
        return out
