"""손목 카메라 캘리브레이션의 자세 묶음 (docs/decisions/0018-camera-mounts.md, 0012): 책상 위 보드를 여러 방향과
거리에서 보는 관절 각과, 풀이를 미리 시험할 설계 값을 파일로 낸다.

    uv run python -m horibot_design.studies.calibration plan [거리 m …]   # 기본 0.25 0.35 (0018)

build/calibration/plan.json에 쓴다:
- poses: 보드 칸 모서리의 3/4 이상이 시야 안에 들고 가리지 않으며 부딪히지 않는 자세 (그리퍼는 다 벌린다, 0018).
  자세를 고르는 방법은 0018의 검토(studies/cameras.py의 wrist_calibration)와 같고, 고른 관절 각을 남긴다.
- camera_in_link5: 링크 5 좌표에서 본 D405 (설계 자리, OpenCV 축: x 오른쪽, y 아래, z 광축) [m].
- board: 보드 사양과 베이스 좌표에서 본 보드 좌표 (OpenCV ChArUco 보드의 축, 칸 모서리 0번이 (칸, 칸, 0)) [m].
- camera: 렌즈 값의 어림 (가정, 실제 값은 카메라가 낸다).
- check_poses: 젠가에서 미는 자세 몇 개 (풀이의 영점 어긋남이 미는 자세의 높이에 얼마나 남는지 본다).

카메라 캘리브레이션 모듈(horibot_camera_calibration.simulate)이 이 파일로 가짜 사진을 만들어 자세 묶음이
J2·J3·J4의 남은 영점 어긋남을 가르는지 본다. 설계 코드는 그 모듈을 부르지 않고 파일로만 잇는다 (0007의 경계).
"""

from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

from horibot_design.parts import gripper as gp
from horibot_design.studies import cameras as cm
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.studies import ur_arm as ua
from horibot_design.values import REPO_ROOT

PLAN = REPO_ROOT / "build" / "calibration" / "plan.json"
DISTANCES = (0.25, 0.35)  # 보드 가운데에서 렌즈까지 [m] (0018)
# 보드: 7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50, 포맥스 5T에 무광 유포지 (hardware.md)
BOARD = {"cols": 7, "rows": 5, "square_m": 0.025, "marker_m": 0.018, "dictionary": "DICT_4X4_50"}
BOARD_TOP = 0.005  # 책상에서 보드 윗면 [m] (가정: 포맥스 5T, 그날 캘리퍼스로 잰다)
# D405 컬러 1280×720 (0039: 1280×720 5장 모드). 초점 거리는 화각 87° × 58°에서 낸 어림이다 (가정)
IMAGE = (1280, 720)
FOCAL_PX = 645.0
# 풀이를 볼 젠가의 미는 자세 (studies/jenga.py의 대표 동작): (층, 자리, 미는 쪽)
CHECK_PUSHES = ((4, 0, -1), (5, -1, -1), (9, 0, 1), (14, 1, 1))


def views(distances: tuple[float, ...]) -> list[tuple[str, np.ndarray]]:
    """렌즈 자리: 보드 가운데에서 거리마다, 보드 면에서 올려본 각 90·65·50°, 방위 8개 (0018과 같다)."""
    b = np.array([*cm.CAL_BOARD, BOARD_TOP])
    out = []
    for dist in distances:
        for el, az in [(90, 0), *itertools.product((65, 50), range(0, 360, 45))]:
            u = np.array(
                [
                    math.cos(math.radians(el)) * math.cos(math.radians(az)),
                    math.cos(math.radians(el)) * math.sin(math.radians(az)),
                    math.sin(math.radians(el)),
                ]
            )
            out.append((f"d{dist * 100:.0f} 올려본 각{el} 방위{az}", b + u * dist))
    return out


def board_in_base() -> np.ndarray:
    """베이스 좌표에서 본 보드 좌표 (4 × 4, m). ChArUco 보드의 축은 x가 칸 열, y가 칸 행, z가 보드 속이다:
    책상에 누운 보드를 위에서 보면 z가 아래를 본다. 긴 쪽(7칸)을 책상 폭(y)을 따라 둔다."""
    s = BOARD["square_m"]
    x_b = np.array([0.0, 1.0, 0.0])
    y_b = np.array([1.0, 0.0, 0.0])
    z_b = np.cross(x_b, y_b)
    center = np.array([*cm.CAL_BOARD, BOARD_TOP])
    origin = center - x_b * BOARD["cols"] * s / 2 - y_b * BOARD["rows"] * s / 2
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x_b, y_b, z_b])
    T[:3, 3] = origin
    return T


def camera_in_link5(c: ua.Concept) -> np.ndarray:
    """링크 5 좌표에서 본 D405 (OpenCV 축, 4 × 4, m). 설계의 카메라 좌표는 x가 카메라 윗면 쪽이라, 화면 아래(y)는
    그 반대, 화면 오른쪽(x)은 y × z = 설계의 y다."""
    origin, rot = ua.camera_frame(c)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([rot[:, 1], -rot[:, 0], rot[:, 2]])
    T[:3, 3] = origin
    return T


def plan(distances: tuple[float, ...] = DISTANCES) -> dict:
    c = ua.Concept()
    robot, prims = ua.build(c, ua.gripper(gp.OPEN_MAX))
    cam = ua.camera(c)
    scene = pk.build_scene(robot, prims)
    target = np.array([*cm.CAL_BOARD, BOARD_TOP])
    corners = cm.board_corners_on_desk()
    poses, missed = [], []
    for label, eye in views(distances):
        chosen = None
        for q in cm.aim(robot, cam, eye, target, ua.CALIB_SEEDS):
            if pk.collisions(pk.hits(scene, q)):
                continue
            _, axis = cm.camera_pose(robot, cam, q)
            seen = cm.in_cone(eye, axis, corners) & cm.unblocked(scene, q, eye, corners, "link5")
            if seen.mean() >= 0.75:
                chosen = q
                break
        if chosen is None:
            missed.append(label)
        else:
            poses.append({"label": label, "q_rad": [float(v) for v in chosen]})
    sc = jg.Scenes(jg.TOWER)
    checks = []
    for layer, i, sign in CHECK_PUSHES:
        path = jg.push_ok(sc, layer, i, sign)
        if path is not None:
            checks.append(
                {"label": f"밀기 {layer}층 자리 {i:+d}", "q_rad": [float(v) for v in path[-1]]}
            )
    return {
        "board": {**BOARD, "board_in_base": board_in_base().tolist()},
        "camera_in_link5": camera_in_link5(c).tolist(),
        "camera": {
            "width": IMAGE[0],
            "height": IMAGE[1],
            "fx": FOCAL_PX,
            "fy": FOCAL_PX,
            "cx": IMAGE[0] / 2,
            "cy": IMAGE[1] / 2,
            "assumed": True,
        },
        "poses": poses,
        "missed": missed,
        "check_poses": checks,
    }


def main(argv: list[str]) -> int:
    if not argv or argv[0] != "plan":
        print(__doc__)
        return 2
    distances = tuple(float(v) for v in argv[1:]) or DISTANCES
    body = plan(distances)
    PLAN.parent.mkdir(parents=True, exist_ok=True)
    PLAN.write_text(json.dumps(body, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(
        f"{Path(PLAN).relative_to(REPO_ROOT)}: 자세 {len(body['poses'])}개 "
        f"(못 쓴 방향 {len(body['missed'])}개), 미는 자세 {len(body['check_poses'])}개"
    )
    for label in body["missed"]:
        print(f"  - 못 씀: {label}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
