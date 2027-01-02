"""손목 D405 캘리브레이션 넷째 판: 관절이 버티는 무게 토크를 넓게 잰다 (docs/decisions/0049).

셋째 판(calibration.py, wrist-d405.toml)은 홈 자세와 같은 팔 모양에서만 찍어, 관절마다 버티는 토크가 한쪽 부호뿐이었다.
그 판의 분석(2026-12-04, 이 PC의 build/calibration/fable/j5/progress.md): J5는 곧은 용수철이 아니라 무른 구간이 있다가
끝에서 닫히는 꼴로 비틀리고, J2 ~ J4의 영점 어긋남도 토크 부호를 따르는 같은 꼴의 틈으로 보인다. 젠가의 미는·보는
자세는 대부분 어깨를 뒤로 넘긴 팔 모양이라 토크 부호가 반대다. 이 판은 보정의 꼴을 정할 사진을 찍는다 (보드는 셋째 판
자리에 누운 그대로):

1. 토크 0 지나기: J2(홈과 같은 팔 모양), J3(어깨를 뒤로 넘긴 팔 모양), J4(손목을 뒤집은 팔 모양)를 무게 토크가 0을
   지나게 혼자 돌린다. 올리며 찍고 내리며 다시 찍는다 (calibration.sweep_steps).
2. J5 끝까지: J5가 버티는 토크가 가장 큰 쪽(+70 mN·m쯤)과 가장 작은 쪽(−106 mN·m쯤)까지 가게 J5를 혼자 돌린다.
3. J6 세 곳: J5 토크가 다른 세 자리에서 J6을 −90°, 0°, +90°로 돌린다 (그리퍼 무게 중심이 J5에 거는 토크).
4. 어깨를 뒤로 넘긴 보드 자세: 젠가의 미는·보는 자세 둘레(J1 −120 ~ −40°, J2 −125 ~ −30°)에서 팔꿈치(J3)와 손목(J5)
   부호의 네 갈래.
5. 되풀이: 셋째 판의 보드 자세 여섯에, 서로 다른 마지막 움직임으로 세 번, 늘 같은 마지막 움직임으로 세 번 서서 찍는다.

기준 자세와 보드 자세는 2026-12-04에 설계 모형으로 찾은 값이다: 관절 각을 고르게 뽑아 보드 무늬가 트인 창에 들고,
거리 25 ~ 50 cm, 비스듬한 각 65° 안이고, 부딪히지 않고, 설계 형상이 보드를 가리지 않는 자세를 팔 모양과 무게 토크로
나눠 골랐다. 이 모듈은 값마다 같은 검사를 다시 하고, 링크 원점과 카메라가 설치 설정의 벽에서 WALL_CLEAR_MM, 책상에서
DESK_CLEAR_MM 넘게 떨어졌는지도 본다 (자세와, 구간 사이 길의 PATH_STEP_DEG 간격마다): 팔꿈치와 손목 밖으로 늘어진 선은
모형에 없다. 혼자 돌리기의 각은 기준 자세에서 한 걸음씩 늘려 검사를 지나는 데까지다.

순서: 쉬는 자세 → 홈 → 어깨 앞 구간 → 홈 → 어깨 뒤 구간 → 홈 → 쉬는 자세. 구간 안의 차례는 홈에서 가까운 차례다
(calibration.tour). 길은 로봇 모듈의 길 찾기(보드에서 calibration.MARGIN, 손가락은 어느 폭이든)가 찾고 곧은 길만 쓴다.
혼자 돌리기와 되풀이의 움직임은 로봇 모듈의 check로 곧게 가는지 본다. 사람은 시작과 끝에만 누른다.

    uv run python -m horibot_design.studies.calibration_torque paths   # 검사하고 길을 찾아 순서 파일을 쓴다
    uv run python -m horibot_design.studies.calibration_torque script  # 찾은 길로 순서 파일만 다시 쓴다
"""

from __future__ import annotations

import functools
import itertools
import json
import math
import sys
import tomllib
from dataclasses import dataclass
from typing import Any

import numpy as np

from horibot_design.robot import Robot, link_poses
from horibot_design.statics import holding_torques
from horibot_design.studies import calibration as cal
from horibot_design.studies import cameras as cm
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.studies import rest_pose as rp
from horibot_design.studies import ur_arm as ua
from horibot_design.values import REPO_ROOT

SCRIPT_FILE = cal.SCRIPTS / "torque-d405.toml"
PATHS_FILE = cal.SCRIPTS / "torque-paths.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "calibration-torque.json"
MOVES_FILE = REPO_ROOT / "build" / "paths" / "calibration-torque-moves.json"
MOVES_ANSWERS = REPO_ROOT / "build" / "paths" / "calibration-torque-moves-answers.json"
THIRD_PATHS = cal.PATHS_FILE  # 셋째 판의 찾은 길: 되풀이할 보드 자세를 여기서 읽는다
# 팔과 벽·책상 사이 [mm]: 링크 원점(J2 ~ J6)과 카메라. 팔꿈치와 손목 밖의 선 고리가 5 cm쯤 늘어진다 (셀 카메라 사진,
# 2026-12-04). 쉬는 자세 둘레의 정해진 길(쉬는 자세 → 홈)은 책상 여유를 보지 않는다 (아래팔이 선반에 앉는다)
WALL_CLEAR_MM = 100.0
DESK_CLEAR_MM = 40.0
PATH_STEP_DEG = 1.0  # 길에서 벽·책상 여유를 볼 간격 (가장 많이 도는 관절의 각) [°]
REPEAT_OFFSET_DEG = 4.0  # 되풀이에서 마지막 움직임을 시작하는 자리: 기준에서 J1 ~ J5를 이만큼 [°]
# 되풀이의 마지막 움직임 (기준에 더할 각의 부호, J1 ~ J5): 다른 길 둘(앞 자리에서 온 길이 첫째다)과 같은 길 하나
REPEAT_OTHER = ((1, 1, 1, 1, 1), (1, -1, 1, -1, 1))
REPEAT_SAME = (-1, -1, -1, -1, -1)
REPEAT_SAME_COUNT = 3
AHEAD, BACK = "어깨 앞", "어깨 뒤"
HUBS = {
    BACK: "돌리기 J3 토크 0"
}  # 중심이 있는 구간: 자리마다 중심 → 자리 → 중심으로 오간다 (아래 SWEEPS_BACK)
HUB_BACK = " → 중심"  # 자리에서 중심으로 돌아가는 길의 이름 끝
FIRST_PATH = cal.FIRST_PATH
START_PAUSE = (
    "보드가 셋째 판 자리에 그대로 있고 D405 화면 보기를 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
)


@dataclass(frozen=True)
class Stop:
    """구간 안에서 들르는 자리 하나: 보드 자세(사진 한 장), 혼자 돌리기, 되풀이 가운데 하나. 들른 뒤에는 기준 자세로
    돌아와 다음 자리로 간다."""

    label: str
    base_deg: tuple[float, ...]
    joint: int | None = None  # 혼자 돌리기의 관절 (0부터)
    span_deg: tuple[float, float] = (
        0.0,
        0.0,
    )  # 혼자 돌리기: 기준에서 내리고 올릴 수 있는 만큼 (찾을 때 본 범위)
    step_deg: float = cal.SWEEP_STEP
    choices_deg: tuple[
        tuple[float, ...], ...
    ] = ()  # 정한 각의 후보 (J6 세 곳): 앞에서부터 다 지나는 것을 쓴다
    repeat: bool = False


# 2026-12-04에 찾은 기준 자세 [°] (모듈 머리의 찾는 법). 후보는 로봇 모듈의 check(손가락 어느 폭이든, 여유)도 지난
# 것만 골랐다: 처음 고른 J5 끝 자세는 열린 손가락이 위팔이나 쉬는 자세 선반에 5 mm 안으로 왔다. 찾을 때 본 무게 토크:
# J2 기준의 양 끝 +0.83 / −0.85 N·m, J3 −0.41 / +0.39 N·m, J4 −0.07 / +0.05 N·m
J5_PLUS = (88.57, 5.62, 110.73, 130.1, 137.34, 0.0)
J5_MINUS = (-6.97, -8.89, 80.66, 194.83, 68.05, 0.0)
SWEEPS_AHEAD = (
    Stop("돌리기 J2 토크 0", (-12.04, -22.61, 77.61, 200.41, 68.89, 0.0), 1, (-20.0, 20.0)),
    Stop("돌리기 J4 토크 0", (-59.0, 17.54, 99.03, 35.94, -68.29, 0.0), 3, (-15.0, 10.0)),
    Stop("돌리기 J5 토크 큰 끝", J5_PLUS, 4, (-12.5, 5.0)),
    Stop("돌리기 J5 토크 작은 끝", J5_MINUS, 4, (-5.0, 22.5)),
    Stop("돌리기 J6 J5 토크 큰 끝 자리", J5_PLUS, 5, choices_deg=((-90.0, 0.0, 90.0),)),
    Stop("돌리기 J6 J5 토크 작은 끝 자리", J5_MINUS, 5, choices_deg=((-60.0, 0.0, 60.0),)),
    Stop("돌리기 J6 ±5° 판 자리", cal.PM5_BASE, 5, choices_deg=((-90.0, 0.0, 90.0),)),
)
# 어깨 뒤 구간의 중심: J3 토크 0 지나기의 기준 자세. 홈에서 곧게 오고, 보드 자세마다 중심 → 자세 → 중심으로 오간다
SWEEPS_BACK = (
    Stop("돌리기 J3 토크 0", (-81.32, -57.88, 77.97, 251.33, 66.36, 0.0), 2, (-30.0, 12.5)),
)
# 어깨를 뒤로 넘긴 보드 자세 [°]: 젠가의 미는·보는 자세 둘레(J1 −125 ~ −75°, J2 −125 ~ −30°)에서 중심과 곧게 오가는
# 후보를 (J3 부호, J5 부호) 갈래마다 관절 공간에서 서로 먼 셋 (첫째는 J2 토크가 가장 큰 것). J5 − 갈래는 중심과 곧게
# 오가며 벽 여유를 지키는 후보가 없었다
BACK_POSES: dict[str, tuple[tuple[float, ...], ...]] = {
    "J3− J5+": (
        (-102.53, -61.3, -9.88, 313.68, 83.07, 0.0),
        (-85.76, -39.0, -69.88, 339.59, 77.76, 0.0),
        (-81.07, -49.58, -38.78, 309.73, 71.28, 0.0),
    ),
    "J3+ J5+": (
        (-96.09, -86.61, 14.66, 301.38, 85.88, 0.0),
        (-81.39, -91.77, 121.67, 226.51, 71.08, 0.0),
        (-86.41, -47.26, 65.79, 241.68, 92.7, 0.0),
    ),
}
# 되풀이할 셋째 판의 보드 자세 (거리, 올려본 각, 방위가 고르게): 셋째 판의 찾은 길에서 그 자세의 끝 각을 읽는다
REPEAT_LABELS = (
    "d30 올려본 각75 방위225",
    "d45 올려본 각40 방위270",
    "d30 올려본 각40 방위315",
    "d38 올려본 각90 방위0",
    "d30 올려본 각40 방위180",
    "d30 올려본 각65 방위135",
)


@dataclass
class Design:
    """설계 검사의 바탕: 로봇 모델(손가락 닫음), 장면, 카메라 자리, 보드, 무게 모형, 설치 설정의 벽."""

    robot: Robot
    scene: pk.Scene
    X: np.ndarray
    outer: np.ndarray
    lifted: np.ndarray
    masses: Any
    mass_robot: Robot
    wall_normal: np.ndarray
    wall_offset_mm: float


@functools.cache
def design() -> Design:
    c = ua.Concept()
    robot, prims = ua.build(c, ua.gripper(0.0))
    outer, inner = cal.board_points()
    mass_robot, masses = rp.arm_masses(True)
    settings = tomllib.loads((REPO_ROOT / "data" / "installation.toml").read_text(encoding="utf-8"))
    wall = next(p for p in settings["planes"] if p["name"] == "벽")
    return Design(
        robot=robot,
        scene=pk.build_scene(robot, prims),
        X=cal.camera_in_link5(c),
        outer=outer,
        lifted=np.vstack([outer, inner]) + np.array([0.0, 0.0, 0.001]),
        masses=masses,
        mass_robot=mass_robot,
        wall_normal=np.asarray(wall["normal"], dtype=np.float64),
        wall_offset_mm=float(wall["offset_mm"]),
    )


def torques(q: np.ndarray) -> np.ndarray:
    """설계 무게 모형의 버팀 토크 [N·m] (rest_pose.arm_masses, 그리퍼를 단 팔)."""
    d = design()
    return np.asarray(holding_torques(d.mass_robot, q, d.masses), dtype=np.float64)


def clearance_problem(q: np.ndarray, desk: bool = True) -> str | None:
    """링크 원점(J2 ~ J6)과 카메라가 벽에서 WALL_CLEAR_MM, 책상에서 DESK_CLEAR_MM 넘게 떨어지지 않았으면 그 까닭."""
    d = design()
    links = link_poses(d.robot, q)
    points = [T[:3, 3] for T in links[1:]] + [(links[4] @ d.X)[:3, 3]]
    for k, p in enumerate(points):
        name = "카메라" if k == len(points) - 1 else f"J{k + 2} 원점"
        wall = float(d.wall_normal @ p) * 1e3 - d.wall_offset_mm
        if wall < WALL_CLEAR_MM:
            return f"{name}이 벽에서 {wall:.0f} mm"
        if desk and p[2] * 1e3 < DESK_CLEAR_MM:
            return f"{name}이 책상에서 {p[2] * 1e3:.0f} mm"
    return None


def pose_problem(q: np.ndarray, photo: bool) -> str | None:
    """찍거나 지나는 자세의 설계 검사: 벽·책상 여유, 부딪힘, (찍는 자세면) 보드가 트인 창에 들고 설계 형상이 가리지 않는지."""
    d = design()
    why = clearance_problem(q)
    if why:
        return why
    if pk.collisions(pk.hits(d.scene, q)):
        return "부딪힌다"
    if photo:
        px, depth = cal.pixels(d.robot, d.X, q, d.outer)
        if not cal.in_window(px, depth):
            return "보드가 트인 창을 벗어난다"
        camera = link_poses(d.robot, q)[4] @ d.X
        if not cm.unblocked(d.scene, q, camera[:3, 3], d.lifted, "link5").all():
            return "설계 형상이 보드를 가린다"
    return None


def sweep_angles(stop: Stop) -> list[float]:
    """혼자 돌리기의 찍을 각 [rad], 오르는 차례. 정한 각의 후보가 있으면 앞에서부터 다 지나는 것, 아니면 기준에서 한
    걸음씩 양쪽으로 늘려 검사를 지나고 관절 범위와 span 안인 데까지."""
    d = design()
    assert stop.joint is not None
    j = stop.joint
    base = np.radians(np.asarray(stop.base_deg, dtype=np.float64))
    if stop.choices_deg:
        for choice in stop.choices_deg:
            angles = [math.radians(a) for a in choice]
            ok = True
            for a in angles:
                q = base.copy()
                q[j] = a
                if not d.robot.lower[j] <= a <= d.robot.upper[j] or pose_problem(q, True):
                    ok = False
                    break
            if ok:
                return sorted(angles)
        return []
    found = [float(base[j])]
    for sign, most in ((-1.0, -stop.span_deg[0]), (1.0, stop.span_deg[1])):
        k = 1
        while k * stop.step_deg <= most + 1e-9:
            q = base.copy()
            q[j] = base[j] + sign * math.radians(k * stop.step_deg)
            if not d.robot.lower[j] <= q[j] <= d.robot.upper[j] or pose_problem(q, True):
                break
            found.append(float(q[j]))
            k += 1
    return sorted(found)


def repeat_steps(stop: Stop) -> list[tuple[np.ndarray, str | None]]:
    """되풀이 하나의 움직임 (기준 자세에 와 있는 데서 시작해 기준 자세로 끝난다): (관절 각 [rad], 사진 이름표 또는 None).
    처음 온 길이 다른 길 1이고, REPEAT_OTHER로 다른 길 2, 3, REPEAT_SAME으로 같은 길을 REPEAT_SAME_COUNT번 다가온다."""
    base = np.radians(np.asarray(stop.base_deg, dtype=np.float64))

    def before(signs: tuple[int, ...]) -> np.ndarray:
        q = base.copy()
        q[:5] += np.radians(REPEAT_OFFSET_DEG) * np.asarray(signs, dtype=np.float64)
        return q

    out: list[tuple[np.ndarray, str | None]] = []
    for k, signs in enumerate(REPEAT_OTHER, 2):
        out += [(before(signs), None), (base, f"{stop.label} 다른 길 {k}")]
    for k in range(1, REPEAT_SAME_COUNT + 1):
        out += [(before(REPEAT_SAME), None), (base, f"{stop.label} 같은 길 {k}")]
    return out


def stop_steps(stop: Stop, angles: list[float]) -> list[tuple[np.ndarray, str | None]]:
    """자리 하나의 움직임 (기준 자세에 와 있는 데서 시작해 기준 자세로 끝난다). 보드 자세는 움직임이 없다."""
    if stop.repeat:
        return repeat_steps(stop)
    if stop.joint is None:
        return []
    return cal.sweep_steps(
        {
            "label": stop.label,
            "joint": stop.joint,
            "base_rad": np.radians(np.asarray(stop.base_deg, dtype=np.float64)).tolist(),
            "angles_rad": angles,
        }
    )


def repeat_stops() -> list[Stop]:
    """셋째 판의 찾은 길에서 되풀이할 보드 자세의 끝 각을 읽는다."""
    data = json.loads(THIRD_PATHS.read_text(encoding="utf-8"))
    ends = {
        a["name"].split(" ", 2)[2]: a["waypoints_deg"][-1]
        for a in data["answers"]
        if a["name"].startswith("보드 ")
    }
    out = []
    for label in REPEAT_LABELS:
        if label not in ends:
            raise RuntimeError(f"셋째 판의 찾은 길에 없는 보드 자세다: {label}")
        out.append(
            Stop(f"되풀이 {label}", tuple(round(float(v), 4) for v in ends[label]), repeat=True)
        )
    return out


def stops() -> dict[str, list[Stop]]:
    """구간마다 들를 자리 (검사 전)."""
    back = [
        Stop(f"{shape} {k}", pose)
        for shape, poses in BACK_POSES.items()
        for k, pose in enumerate(poses, 1)
    ]
    return {AHEAD: [*SWEEPS_AHEAD, *repeat_stops()], BACK: [*SWEEPS_BACK, *back]}


@dataclass
class Node:
    """구간의 길이 들르는 자리 하나: 기준 자세가 같은 자리를 묶는다 (한 번 가서 차례로 한다)."""

    label: str
    base: np.ndarray
    stops: list[Stop]
    angles: dict[str, list[float]]


def checked_nodes() -> tuple[dict[str, list[Node]], list[str]]:
    """설계 검사를 지난 자리를 구간마다 기준 자세로 묶는다. 빠진 자리와 까닭도 준다."""
    dropped: list[str] = []
    out: dict[str, list[Node]] = {}
    for segment, items in stops().items():
        nodes: dict[tuple[float, ...], Node] = {}
        for stop in items:
            base = np.radians(np.asarray(stop.base_deg, dtype=np.float64))
            # 기준 자세에서도 찍는다 (보드 자세, 첫 자리의 기준, 혼자 돌리기의 가운데 각, 되풀이)
            why = pose_problem(base, True)
            angles: list[float] = []
            if why is None and stop.joint is not None:
                angles = sweep_angles(stop)
                if len(angles) < 3:
                    why = f"찍을 각이 {len(angles)}개뿐이다"
            if why is None:
                for q, label in stop_steps(stop, angles):
                    problem = pose_problem(q, label is not None)
                    if problem:
                        why = f"{label or '지나는 자세'}: {problem}"
                        break
            if why is not None:
                dropped.append(f"{segment}: {stop.label} ({why})")
                continue
            key = tuple(float(v) for v in np.round(base, 9))
            node = nodes.setdefault(key, Node(stop.label, base, [], {}))
            if node.stops:
                node.label += cal.SWEEP_JOIN + stop.label
            node.stops.append(stop)
            node.angles[stop.label] = angles
        out[segment] = list(nodes.values())
    return out, dropped


def ordered(segment: str, nodes: list[Node]) -> list[Node]:
    """홈에서 가까운 차례 (calibration.tour). 중심이 있는 구간은 중심이 첫째이고 나머지는 중심에서 가까운 차례다.
    중심이 빠졌으면 그 구간을 돌지 않는다."""
    by_label = {n.label: n for n in nodes}
    start = jg.named_poses()["home"]
    first: list[Node] = []
    if segment in HUBS:
        hub = next((n for n in nodes if any(s.label == HUBS[segment] for s in n.stops)), None)
        if hub is None:
            return []
        first, start = [hub], hub.base
        nodes = [n for n in nodes if n is not hub]
    rest = cal.tour([(n.label, n.base) for n in nodes], start)
    return first + [by_label[label] for label, _ in rest]


def queries(segments: dict[str, list[Node]]) -> list[dict[str, Any]]:
    """길 찾기에 물을 길: 쉬는 자세 → 홈, 구간마다 홈에서 자리를 차례로 들러 홈으로. 중심이 있는 구간은 홈 → 중심,
    자리마다 중심 → 자리 → 중심, 중심 → 홈이다."""
    out: list[dict[str, Any]] = [{"name": FIRST_PATH, "from": "rest", "to": "home"}]
    for segment, nodes in segments.items():
        if not nodes:
            continue
        here: str | list[float] = "home"
        for k, node in enumerate(nodes, 1):
            name = f"{segment} {k:02d} {node.label}"
            out.append({"name": name, "from": here, "to": cal._deg(node.base)})
            if segment in HUBS and k > 1:
                out.append(
                    {
                        "name": name + HUB_BACK,
                        "from": cal._deg(node.base),
                        "to": cal._deg(nodes[0].base),
                    }
                )
            else:
                here = cal._deg(node.base)
        out.append({"name": f"{segment} → 홈", "from": here, "to": "home"})
    return out


def moves_queries(segments: dict[str, list[Node]]) -> list[dict[str, Any]]:
    """자리마다 움직임(혼자 돌리기, 되풀이)의 곧은 길: 로봇 모듈의 check로 본다."""
    out = []
    for segment, nodes in segments.items():
        for node in nodes:
            here = node.base
            for stop in node.stops:
                for k, (q, _) in enumerate(stop_steps(stop, node.angles[stop.label])):
                    if float(np.abs(q - here).max()) > 1e-9:
                        out.append(
                            {
                                "name": f"{segment} {stop.label} {k:03d}",
                                "from": cal._deg(here),
                                "to": cal._deg(q),
                            }
                        )
                    here = q
    return out


def path_clearance(way: list[np.ndarray], desk: bool) -> str | None:
    """곧은 길 조각마다 PATH_STEP_DEG 간격으로 벽·책상 여유를 본다."""
    for a, b in itertools.pairwise(way):
        n = max(1, math.ceil(float(np.degrees(np.abs(b - a)).max()) / PATH_STEP_DEG))
        for t in np.linspace(0.0, 1.0, n + 1):
            why = clearance_problem(a + (b - a) * t, desk)
            if why:
                return why
    return None


@functools.cache
def planned() -> dict[str, Any]:
    """찾은 길 (PATHS_FILE): 물음 이름마다 경유 자세 [rad]. 찾지 못한 길이 있으면 멈춘다."""
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    paths: dict[str, list[np.ndarray]] = {}
    for a in data["answers"]:
        if not a["ok"]:
            raise RuntimeError(f"찾지 못한 길이 있다: {a['name']}: {a['error'] or a['what']}")
        paths[a["name"]] = [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
    return {"scene": data["scene"], "paths": paths, "plan": data.get("plan", {})}


def find(segments: dict[str, list[Node]]) -> tuple[bool, str | None]:
    """길을 찾아 PATHS_FILE에 쓴다. (모두 찾았는지, 곧지 않거나 못 찾았거나 여유가 모자란 첫 자리의 구간과 이름표)."""
    QUERIES_FILE.parent.mkdir(parents=True, exist_ok=True)
    asked = queries(segments)
    QUERIES_FILE.write_text(json.dumps({"queries": asked}, ensure_ascii=False), encoding="utf-8")
    code = cal._robot_module("path", QUERIES_FILE, PATHS_FILE)
    planned.cache_clear()
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    for a in data["answers"]:
        name = a["name"]
        if name == FIRST_PATH:
            continue
        way = (
            [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
            if a["ok"]
            else []
        )
        bad = not a["ok"] or len(way) != 2
        why = None if bad else path_clearance(way, desk=True)
        if bad or why:
            segment = AHEAD if name.startswith(AHEAD) else BACK
            nodes = segments[segment]
            if name.endswith("→ 홈"):
                # 중심이 있는 구간은 중심에서 홈으로 가니 중심이 빠진다 (구간을 돌지 않는다)
                label = nodes[0].label if segment in HUBS else nodes[-1].label
                return False, f"{segment}\t{label}"
            return False, f"{segment}\t{name.split(' ', 3)[3].removesuffix(HUB_BACK)}"
    return code == 0, None


def check_moves(segments: dict[str, list[Node]]) -> dict[str, str]:
    """자리마다 움직임을 로봇 모듈의 check로 본다: 막힌 움직임의 이름 → 까닭."""
    asked = moves_queries(segments)
    MOVES_FILE.parent.mkdir(parents=True, exist_ok=True)
    MOVES_FILE.write_text(json.dumps({"queries": asked}, ensure_ascii=False), encoding="utf-8")
    cal._robot_module("check", MOVES_FILE, MOVES_ANSWERS)
    answers = json.loads(MOVES_ANSWERS.read_text(encoding="utf-8"))["answers"]
    return {a["name"]: a["error"] or a["what"] for a in answers if not a["ok"]}


def paths_command() -> int:
    cal.prepare()
    segments, dropped = checked_nodes()
    segments = {segment: ordered(segment, nodes) for segment, nodes in segments.items()}
    blocked = check_moves(segments)
    if blocked:
        for name, why in blocked.items():
            dropped.append(f"움직임 {name} ({why})")
        labels = {name.split(" ", 2)[2].rsplit(" ", 1)[0] for name in blocked}
        segments = {
            s: ordered(s, [n for n in nodes if not any(st.label in labels for st in n.stops)])
            for s, nodes in segments.items()
        }
    for _ in range(20):
        found_all, drop = find(segments)
        if drop is None:
            break
        segment, label = drop.split("\t")
        dropped.append(f"{segment}: {label} (곧은 길로 못 가거나 길에서 벽·책상 여유가 모자란다)")
        segments[segment] = ordered(segment, [n for n in segments[segment] if n.label != label])
    else:
        print("곧은 길을 다 찾지 못했다")
        return 1
    if not found_all:
        return 1
    first = planned()["paths"][FIRST_PATH]
    named = jg.named_poses()
    if len(first) != 3 or float(np.abs(first[1] - named["rest_above"]).max()) > 1e-4:
        print(f"{FIRST_PATH}: 쉬는 자세 위를 거쳐 홈으로 곧게 가는 길이 아니다")
        return 1
    # 쉬는 자세 → 홈은 모든 판이 쓰는 정해진 길이라 벽 여유를 알리기만 한다
    why = path_clearance(first, desk=False)
    if why:
        print(f"알림: {FIRST_PATH}의 벽 여유: {why}")
    plan = {
        segment: [
            {
                "label": n.label,
                "base_deg": cal._deg(n.base),
                "angles_deg": {
                    k: [round(math.degrees(a), 4) for a in v] for k, v in n.angles.items()
                },
            }
            for n in nodes
        ]
        for segment, nodes in segments.items()
    }
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    data["plan"] = plan
    data["dropped"] = dropped
    PATHS_FILE.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    planned.cache_clear()
    for line in dropped:
        print(f"  - 뺐다: {line}")
    write_script()
    return 0


def stops_by_label() -> dict[str, Stop]:
    return {s.label: s for items in stops().values() for s in items}


def script_text() -> str:
    """넷째 판의 순서 (실행 명령의 순서 파일, crates/controller/src/runner.rs). 자리와 각은 찾은 길 파일의 plan이다."""
    found = planned()
    paths: dict[str, list[np.ndarray]] = found["paths"]
    plan: dict[str, list[dict[str, Any]]] = found["plan"]
    named = jg.named_poses()
    by_label = stops_by_label()
    cx, cy = (v * 1e3 for v in cm.CAL_BOARD)
    count = sum(len(nodes) for nodes in plan.values())
    lines = [
        "# 손목 D405 캘리브레이션 넷째 판 (docs/decisions/0049): 관절이 버티는 무게 토크를 넓게",
        f"# 보드(ChArUco 7 × 5칸)는 셋째 판 자리 그대로다 (가운데가 베이스에서 앞으로 {cx:.0f} mm, 옆으로 {cy:.0f} mm).",
        "# 토크 0 지나기(J2, J3, J4), J5 끝까지, J6 세 곳, 어깨를 뒤로 넘긴 보드 자세, 셋째 판 보드 자세의 되풀이를 찍는다.",
        f"# 쉬는 자세에서 서보가 식었는지 보고 떠나, 어깨 앞 구간과 어깨 뒤 구간을 홈에서 떠나 홈으로 돈다 (자리 {count}개).",
        f"# 사진 버티기는 {cal.HOLD_S:g}초다 (첫 자리는 {cal.FIRST_HOLD_S:g}초). 그리퍼는 켜지 않는다 (손가락은 닫힌 채다).",
        "# D405 화면 보기(tools/d405_view.py, 1280×720 5장)가 내내 저장하고, 풀이(horibot_camera_calibration.wrist)가",
        f"# '{cal.PHOTO.strip()}' 주석을 단 버티기 단계 동안의 사진을 고른다 (실행 기록에 이 파일이 그대로 남는다).",
        "# 사람은 시작과, 끝에 팔이 쉬는 자리에 앉았을 때만 누른다.",
        f"# 길은 로봇 모듈의 길 찾기가 보드를 {cal.MARGIN:g} mm 넘게, 손가락은 어느 폭이든 비켜 찾은 곧은 길이다 "
        f"(torque-paths.json, {found['scene']}). 링크 원점과 카메라는 벽에서 {WALL_CLEAR_MM:g} mm, 책상에서 {DESK_CLEAR_MM:g} mm 넘게 떨어진다.",
        "# 쉬는 자세에서는 J2만 세워 떠나고 앉는다 (0037).",
        "# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.calibration_torque script",
        'name = "손목 D405 캘리브레이션 넷째 판"',
        'joints = ["j1", "j2", "j3", "j4", "j5", "j6"]',
        f"speed_percent = {cal.SPEED:g}",
        'start = "rest"',
        "",
    ]

    def step(body: str) -> None:
        lines.extend(["[[steps]]", body])

    def go(name: str, back: bool = False) -> None:
        way = paths[name][::-1] if back else paths[name]
        for q in way[1:]:
            label = next((k for k, v in named.items() if float(np.abs(v - q).max()) < 1e-5), None)
            step(f'move = "{label}"' if label else f"move = {cal._angles(q)}")

    def photo(seconds: float, what: str) -> None:
        step(f"hold_s = {seconds:g} {cal.PHOTO}{what}")

    step(f'pause = "{START_PAUSE}"')
    step(
        f"cool_c = {cal.COOL_C} # 가장 뜨거운 서보가 {cal.COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
    )
    go(FIRST_PATH)
    photo(cal.HOLD_S, "홈 처음")
    first = True
    for segment, nodes in plan.items():
        if not nodes:
            continue
        lines.append("")
        how = (
            "첫째가 중심이고, 자리마다 중심에서 가서 중심으로 돌아온다"
            if segment in HUBS
            else "홈에서 가까운 차례"
        )
        lines.append(f"# {segment} 구간: 자리 {len(nodes)}개 ({how})")
        for k, node in enumerate(nodes, 1):
            name = f"{segment} {k:02d} {node['label']}"
            go(name)
            if segment in HUBS and k > 1:
                photo(cal.HOLD_S, f"보드 {name}")
                go(name + HUB_BACK)
                continue
            group = [by_label[label] for label in node["label"].split(cal.SWEEP_JOIN)]
            moving = any(s.joint is not None or s.repeat for s in group)
            if first or not moving:
                photo(
                    cal.FIRST_HOLD_S if first else cal.HOLD_S,
                    f"보드 {name}" + (" 기준" if moving else ""),
                )
                first = False
            for stop in group:
                angles = [math.radians(a) for a in node["angles_deg"].get(stop.label, [])]
                if stop.repeat:
                    photo(cal.HOLD_S, f"보드 {stop.label} 다른 길 1")
                for q, what in stop_steps(stop, angles):
                    step(f"move = {cal._angles(q)}")
                    if what is not None:
                        photo(cal.HOLD_S, f"보드 {what}")
        go(f"{segment} → 홈")
        photo(cal.HOLD_S, f"홈 {segment} 뒤")
    lines.append("")
    go(FIRST_PATH, back=True)
    step('pause = "팔이 쉬는 자리에 앉았으면 (다음에 토크를 끈다)"')
    step("release = true")
    return "\n".join(lines) + "\n"


def write_script() -> None:
    SCRIPT_FILE.parent.mkdir(parents=True, exist_ok=True)
    SCRIPT_FILE.write_text(script_text(), encoding="utf-8", newline="\n")
    text = SCRIPT_FILE.read_text(encoding="utf-8")
    holds = text.count(cal.PHOTO)
    print(f"썼다: {SCRIPT_FILE.relative_to(REPO_ROOT).as_posix()} (사진 버티기 {holds}번)")


def main(argv: list[str]) -> int:
    command = argv[0] if argv else ""
    if command == "paths":
        return paths_command()
    if command == "script":
        write_script()
        return 0
    if command == "torques":
        for segment, nodes in planned()["plan"].items():
            for node in nodes:
                q = np.radians(np.asarray(node["base_deg"], dtype=np.float64))
                print(
                    f"{segment} {node['label']}: τ2..5 {np.round(torques(q)[1:5], 3).tolist()} N·m"
                )
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
