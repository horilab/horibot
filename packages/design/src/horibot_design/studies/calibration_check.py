"""손목 D405 캘리브레이션 확인 판 (docs/decisions/0049의 재는 날 3): 관절 각 보정을 넣은 뒤, 풀이에 쓰지 않은 방향에서
보드를 찍어 보정한 모형이 맞히는지 본다.

보드(ChArUco 7 × 5칸)는 셋째·넷째 판 자리에 누운 그대로다. 그 판들의 풀이가 낸 보드 자리를 새 사진들이 다시 맞히는지(같은
보드를 같은 자리로 보는지)가 판정이다. 렌즈 자리는 풀이에 쓴 방향(거리 30·37.5·45 cm, 방위 45°마다) 사이에서 고른다:
거리 DISTANCES, 올려본 각 ELEVATIONS, 방위 AZIMUTHS. 팔 모양 둘로 찍는다: 어깨 앞(홈과 같은 팔 모양)과 어깨 뒤(젠가의
미는·보는 자세 둘레의 팔 모양: 무게 토크의 부호가 반대다).

자세마다 로봇 모듈 길 찾기의 precise 물음으로 선다: J1 ~ J5 −4°에서 곧게 다가가는 같은 마지막 움직임 (0049의 운용 규칙).
J3 헌팅 띠와 J2 틈 띠에 드는 자세는 쓰지 않는다. 설계 검사는 넷째 판과 같다 (calibration_torque.pose_problem: 벽·책상
여유, 부딪힘, 보드가 트인 창에 들고 설계 형상이 가리지 않는지). 다가가기 전 자세도 같은 검사를 지나야 한다.

순서: 쉬는 자세 → 홈(사진) → 어깨 앞 구간 → 홈(사진) → 어깨 뒤 구간 → 홈(사진) → 쉬는 자세. 사람은 시작과 끝에만 누른다.

세운 보드 판 (stand, 2026-12-04): 젠가 탑 자리 둘레에 노트북 받침대로 세운 보드를 젠가의 보는 자세처럼
가까이(jenga.look_all, 15 ~ 23 cm)에서 어깨 앞 팔 모양으로 찍는다. 가까워서 보드가 트인 창에 다 들지 않으니, 칸 모서리가
STAND_MIN_CORNERS개 넘게 트인 창에 들고 설계 형상이 가리지 않는 자세를 쓴다. 보드 자리는 휴대폰 사진으로 풀었으므로 길은
보드와 받침대를 STAND_MARGIN 넘게 비킨다. 끝에 처음 자세 STAND_REPEAT개를 같은 다가가기로 다시 찍어 되풀이 정밀도를 본다.
분석은 이 판의 사진만으로 보드 자리를 풀어 견준다 (horibot_camera_calibration.check --standing).

    uv run python -m horibot_design.studies.calibration_check paths         # 자세를 고르고 길을 찾아 순서 파일을 쓴다
    uv run python -m horibot_design.studies.calibration_check script        # 찾은 길로 순서 파일만 다시 쓴다
    uv run python -m horibot_design.studies.calibration_check stand paths   # 세운 보드 판
    uv run python -m horibot_design.studies.calibration_check stand script
"""

from __future__ import annotations

import functools
import itertools
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from horibot_design.robot import link_poses
from horibot_design.studies import calibration as cal
from horibot_design.studies import calibration_torque as ct
from horibot_design.studies import cameras as cm
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.values import REPO_ROOT

SCRIPT_FILE = cal.SCRIPTS / "check-d405.toml"
PATHS_FILE = cal.SCRIPTS / "check-paths.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "calibration-check.json"
DISTANCES = (0.34, 0.41)  # 렌즈에서 보드 가운데까지 [m]: 풀이에 쓴 30·37.5·45 cm 사이
ELEVATIONS = (70, 55, 45)  # 보드 면에서 올려본 각 [°]: 풀이에 쓴 75·65·50·40° 사이
AZIMUTHS = tuple(22.5 + 45.0 * k for k in range(8))  # 방위 [°]: 풀이에 쓴 45°마다의 사이
PER_SEGMENT = 10  # 구간마다 찍을 자세 수
APPROACH_DEG = 4.0  # 로봇 모듈 precise의 다가가기 전 자리: J1 ~ J5를 이만큼 빼고 곧게 온다
J3_HUNTING_NM = 0.10  # |τ3|가 이 밑이면 J3이 헌팅한다 (0049의 운용 규칙)
J2_GAP_NM = (-0.15, 0.25)  # τ2가 이 사이면 J2의 틈 띠다
AHEAD, BACK = ct.AHEAD, ct.BACK
FIRST_PATH = cal.FIRST_PATH
START_PAUSE = (
    "보드가 셋째·넷째 판 자리에 그대로 있고 D405 화면 보기를 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
)

# ---- 세운 보드 판 ----------------------------------------------------------------------------------
# 보드는 노트북 받침대에 가로(7칸이 옆)로 세웠다. 자리는 2026-12-04 저녁 휴대폰 사진으로 풀었고(위에서 찍은 사진의 책상
# 네 모서리 55 × 34 cm와 보드 칸으로 사진기 자리를 풀었다), 첫 판의 첫 자세에서 D405로 다시 쟀다 (손-눈과 계획 각, 칸
# 모서리 9개). 사진 풀이와 방위·젖힘은 0.3°, 높이는 5 mm, 무늬 면 앞뒤는 1 mm 안으로 맞았고 보드를 따라 37 mm
# 어긋났다. 받침대의 크기는 사진 풀이 그대로라 길은 보드와 받침대를 STAND_MARGIN 넘게 비킨다
STAND_CENTER_MM = (209.0, 244.0, 182.0)  # 무늬 가운데 (D405로 잰 값, 보드 아래 끝이 책상 위 11 cm)
STAND_FACING_DEG = -143.0  # 무늬가 보는 방위 (베이스 쪽은 −131°, D405로 잰 값 −142.7°)
STAND_TILT_DEG = 9.0  # 무늬가 하늘 쪽으로 젖혀진 각 (D405로 잰 값 8.7°)
STAND_MARGIN = 60.0  # 길이 보드와 받침대를 비킬 거리 [mm]: 늘 두는 cal.MARGIN 30에 받침대 크기의 사진 풀이 틀림 30을 더했다
# 받침대 (사진 풀이). 보드에 붙은 것은 보드 좌표의 (x 7칸 쪽, y 보드 아래쪽, z 무늬 면에서 보드 속 쪽) 범위 [mm]이고
# 무늬 가운데가 원점이다. 뒤판은 보드보다 넓고 보드 위로 7 cm 올라온다. 턱은 보드 아래 끝을 받치며 무늬 면 앞으로
# 나온다. 다리는 뒤판 뒤에서 바닥판으로 내려간다
STAND_PLATE_MM = ((-118.0, 138.0), (-153.0, 98.0), (5.0, 13.0))
STAND_LIP_MM = ((-118.0, 138.0), (68.0, 98.0), (-20.0, 5.0))
STAND_LEGS_MM = ((-118.0, 138.0), (-60.0, 200.0), (13.0, 190.0))
# 바닥판: 책상 위 상자의 가운데 xy (베이스 좌표 [mm])와 크기 (보드를 따라, 무늬가 보는 쪽 앞뒤, 높이). 책상 앞 왼쪽
# 모서리 밖으로 걸쳐 있다
STAND_BASE_CENTER_MM = (239.0, 288.0)  # 사진 풀이 (261, 258)를 보드와 같이 옮겼다
STAND_BASE_MM = (253.0, 220.0, 12.0)
STAND_MIN_CORNERS = 8  # 사진마다 트인 창에 들고 가리지 않는 칸 모서리 (24개 가운데)
# 보드 위에서 겨눌 점 (가로, 세로) [mm]: 무늬 가운데와 그 둘레
STAND_TARGETS_MM = tuple(itertools.product((-50.0, 0.0, 50.0), (-30.0, 0.0, 30.0)))
# 손목 선: 카메라는 J6 앞에 있어 J6은 사진과 상관없다. 2026-12-04 첫 판은 자세마다 J6이 −159 ~ 154°로 달라 서보선이
# 손목에 감겼고, J6이 −159°에 감긴 채 J4가 159°에서 26°로 돌 때 선이 J4·J5 틈에 끼어 J4가 섰다. 그래서 J6은 누운 보드
# 판처럼 0°에 두고, 길도 J6이 그 둘레에서만 도는 것을 쓴다. J4는 누운 보드 판들이 지난 범위 안만 쓴다
STAND_J6_DEG = 0.0
STAND_WAY_J6_DEG = 30.0  # 길의 경유 자세에서 J6이 STAND_J6_DEG에서 벗어나도 되는 각 [°]
STAND_J4_DEG = (75.0, 340.0)  # 자세와 길에서 쓸 J4 범위 [°] (누운 보드 판들이 지난 75 ~ 338°)
STAND_PER = 10  # 찍을 자세 수
STAND_REPEAT = 3  # 끝에 같은 다가가기로 다시 찍는 처음 자세 수 (되풀이 정밀도)
REPEAT = "다시"  # 되풀이 구간 이름
STAND_PAUSE = (
    "보드가 받침대에 가로로 서 있고 D405 화면 보기를 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
)


STAND_BACK = "→ 쉬는 자세"  # 세운 보드 판의 마지막 길 이름


@dataclass(frozen=True)
class Job:
    """확인 판 하나: 보드 자리, 순서 파일과 찾은 길 파일, 순서 이름, 머리 주석의 보드 설명, 길이 비킨 것, 다시 쓰는 명령,
    구간마다 들르는 자세(None이면 쉬는 자세에서 찍을 자세로 바로 가고 마지막에 쉬는 자세로 온다: 세운 보드는 홈
    자세의 D405와 가깝다)."""

    placement: cal.Placement
    script_file: Path
    paths_file: Path
    queries_file: Path
    title: str
    start_pause: str
    board_line: str
    avoided: str
    command: str
    hub: str | None = "home"


def _flat_line() -> str:
    cx, cy = (v * 1e3 for v in cm.CAL_BOARD)
    return (
        f"# 보드를 찍는다. 보드(ChArUco 7 × 5칸)는 셋째·넷째 판 자리 그대로다 (가운데가 베이스에서 앞으로 {cx:.0f} mm, "
        f"옆으로 {cy:.0f} mm)."
    )


FLAT_JOB = Job(
    cal.FLAT,
    SCRIPT_FILE,
    PATHS_FILE,
    QUERIES_FILE,
    "손목 D405 캘리브레이션 확인 판",
    START_PAUSE,
    _flat_line(),
    "보드를",
    "script",
)


def _rows(m: np.ndarray) -> tuple[tuple[float, float, float], ...]:
    """3열 행렬의 행들 (Placement.axes의 꼴)."""
    return tuple((float(row[0]), float(row[1]), float(row[2])) for row in m)


def stand_placement() -> cal.Placement:
    """세운 보드의 자리: 무늬 가운데 STAND_CENTER_MM, 무늬가 STAND_FACING_DEG 쪽을 보고 STAND_TILT_DEG만큼 하늘 쪽으로
    젖혀졌다. 긴 쪽(7칸)이 가로다. 받침대는 뒤판·턱·다리(보드 좌표의 상자)와 책상 위 바닥판이다. 길은 STAND_MARGIN
    넘게 비킨다."""
    phi, tilt = math.radians(STAND_FACING_DEG), math.radians(STAND_TILT_DEG)
    up = np.array([0.0, 0.0, 1.0])
    facing = np.array([math.cos(phi), math.sin(phi), 0.0])
    normal = math.cos(tilt) * facing + math.sin(tilt) * up
    across = np.cross(up, facing)
    z_b = -normal
    y_b = np.cross(z_b, across)
    axes = np.column_stack([across, y_b, z_b])
    center = np.asarray(STAND_CENTER_MM, dtype=np.float64)

    def on_board(name: str, extents: tuple[tuple[float, float], ...]) -> tuple[Any, ...]:
        lo = np.array([e[0] for e in extents])
        hi = np.array([e[1] for e in extents])
        c = center + axes @ ((lo + hi) / 2)
        return (name, tuple(float(v) for v in c), tuple(float(v) for v in hi - lo), _rows(axes))

    base_center = (*STAND_BASE_CENTER_MM, STAND_BASE_MM[2] / 2)
    return cal.Placement(
        "손목 D405 캘리브레이션 (세운 보드)",
        (center[0] / 1e3, center[1] / 1e3, center[2] / 1e3),
        _rows(axes),
        "calibration-stand",
        (
            on_board("받침대 뒤판", STAND_PLATE_MM),
            on_board("받침대 턱", STAND_LIP_MM),
            on_board("받침대 다리", STAND_LEGS_MM),
            (
                "받침대 바닥판",
                base_center,
                STAND_BASE_MM,
                _rows(np.column_stack([across, facing, up])),
            ),
        ),
        STAND_MARGIN,
    )


def _stand_line() -> str:
    x, y, z = STAND_CENTER_MM
    return (
        f"# 보드를 찍는다. 보드(ChArUco 7 × 5칸)는 노트북 받침대에 가로로 세웠다 (사진으로 푼 무늬 가운데가 베이스에서 "
        f"앞으로 {x:.0f} mm, 왼쪽으로 {y:.0f} mm, 책상 위 {z:.0f} mm, 방위 {STAND_FACING_DEG:.0f}°, 젖힘 {STAND_TILT_DEG:g}°)."
    )


@functools.cache
def stand_job() -> Job:
    return Job(
        stand_placement(),
        cal.SCRIPTS / "check-stand-d405.toml",
        cal.SCRIPTS / "check-stand-paths.json",
        REPO_ROOT / "build" / "paths" / "calibration-check-stand.json",
        "손목 D405 캘리브레이션 세운 보드 확인 판",
        STAND_PAUSE,
        _stand_line(),
        "보드와 받침대를",
        "stand script",
        None,
    )


def views() -> list[tuple[str, np.ndarray]]:
    """렌즈 자리: 보드 가운데에서 거리마다, 올려본 각과 방위마다 (cal.views와 같은 뜻의 방위)."""
    b = np.array([*cm.CAL_BOARD, cal.BOARD_TOP])
    out = []
    for dist, el, az in itertools.product(DISTANCES, ELEVATIONS, AZIMUTHS):
        u = np.array(
            [
                math.cos(math.radians(el)) * math.cos(math.radians(az)),
                math.cos(math.radians(el)) * math.sin(math.radians(az)),
                math.sin(math.radians(el)),
            ]
        )
        out.append((f"d{dist * 100:.0f} 올려본 각{el} 방위{az:g}", b + u * dist))
    return out


def band_problem(q: np.ndarray) -> str | None:
    """정밀하게 서면 안 되는 띠 (0049의 운용 규칙, 설계 무게 모형의 버팀 토크)."""
    tau = ct.torques(q)
    if abs(float(tau[2])) < J3_HUNTING_NM:
        return f"J3 버팀 토크 {tau[2] * 1e3:+.0f} mN·m가 헌팅 띠 안이다"
    if J2_GAP_NM[0] < float(tau[1]) < J2_GAP_NM[1]:
        return f"J2 버팀 토크 {tau[1] * 1e3:+.0f} mN·m가 틈 띠 안이다"
    return None


def approach(q: np.ndarray) -> np.ndarray:
    """precise의 다가가기 전 자리."""
    pre = q.copy()
    pre[:5] -= math.radians(APPROACH_DEG)
    return pre


def usable(q: np.ndarray) -> str | None:
    """찍을 자세로 쓸 수 없는 까닭 (없으면 None): 설계 검사, 띠, 다가가기 전 자리의 관절 범위와 검사."""
    d = ct.design()
    why = ct.pose_problem(q, True) or band_problem(q)
    if why:
        return why
    pre = approach(q)
    if not ((pre >= d.robot.lower) & (pre <= d.robot.upper)).all():
        return "다가가기 전 자리가 관절 범위 밖이다"
    why = ct.pose_problem(pre, False)
    return f"다가가기 전 자리: {why}" if why else None


def is_back(q: np.ndarray) -> bool:
    """어깨를 뒤로 넘긴 팔 모양 (손목이 J1이 보는 쪽 뒤에 있다)."""
    return not cal.arm_shape(ct.design().robot, q)[0]


@functools.cache
def candidates() -> dict[str, list[tuple[str, np.ndarray]]]:
    """구간마다 렌즈 자리 하나에 자세 하나: 쓸 수 있는 해 가운데 구간의 기준(어깨 앞은 홈, 어깨 뒤는 넷째 판의 중심)에
    가장 가까운 것."""
    d = ct.design()
    home = jg.named_poses()["home"]
    home_shape = cal.arm_shape(d.robot, home)
    hub = np.radians(np.asarray(ct.SWEEPS_BACK[0].base_deg, dtype=np.float64))
    back_seeds = [hub] + [
        np.radians(np.asarray(p, dtype=np.float64)) for ps in ct.BACK_POSES.values() for p in ps
    ]
    grid = [np.radians(np.array([*s, 0.0], float)) for s in cal.AIM_SEEDS]
    K = cal.lens_matrix()
    rays = [
        np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0]) for u, v in cal.AIM_PX
    ]
    target = np.array([*cm.CAL_BOARD, cal.BOARD_TOP])
    out: dict[str, list[tuple[str, np.ndarray]]] = {AHEAD: [], BACK: []}
    found: dict[str, list[np.ndarray]] = {AHEAD: [], BACK: []}
    for label, eye in views():
        sols: list[np.ndarray] = []
        seeds = [home, *found[AHEAD][::-1], *back_seeds, *found[BACK][::-1], *grid]
        for ray in rays:
            sols += cm.aim_ray(d.robot, d.X, eye, target, ray, seeds)
        for segment, reference in ((AHEAD, home), (BACK, hub)):
            if segment == AHEAD:
                pool = [q for q in sols if cal.arm_shape(d.robot, q) == home_shape]
            else:
                pool = [q for q in sols if is_back(q)]
            for q in sorted(pool, key=lambda q: float(np.abs(q - reference).max())):
                if usable(q) is None:
                    out[segment].append((label, q))
                    found[segment].append(q)
                    break
    return out


def stand_prims(placement: cal.Placement) -> list[pk.Prim]:
    """세운 보드와 받침대, 책상 여유와 벽의 검토 형상 (jenga.look_all이 부딪힘을 본다)."""
    b = pk.Builder()
    R = placement.rotation()
    hx, hy = (v / 2 * 1e-3 for v in cal.BOARD_OUTER)
    b.box(
        0,
        "stand_board",
        (-hx, -hy, 0.0),
        (hx, hy, cal.BOARD_TOP),
        material="tool",
        mass=0.0,
        group="탑",
        frame=(np.asarray(placement.center, dtype=np.float64), R),
    )
    for name, center, size, axes in placement.stands:
        half = np.asarray(size, dtype=np.float64) / 2 * 1e-3
        b.box(
            0,
            f"stand_{name}",
            tuple(-half),
            tuple(half),
            material="tool",
            mass=0.0,
            group="탑",
            frame=(np.asarray(center) * 1e-3, np.asarray(axes, dtype=np.float64)),
        )
    jg.room(b)
    return b.prims


def stand_corners(q: np.ndarray, placement: cal.Placement) -> int:
    """자세 q에서 트인 창에 들고 설계 형상이 가리지 않는 칸 모서리 수."""
    d = ct.design()
    _, inner = cal.board_points(placement)
    px, depth = cal.pixels(d.robot, d.X, q, inner)
    camera = link_poses(d.robot, q)[4] @ d.X
    lifted = inner + placement.outward() * 0.001
    clear = cm.unblocked(d.scene, q, camera[:3, 3], lifted, "link5")
    return sum(
        1
        for k in range(len(inner))
        if bool(clear[k]) and cal.in_window(px[k : k + 1], depth[k : k + 1])
    )


def stand_usable(q: np.ndarray, placement: cal.Placement) -> str | None:
    """세운 보드를 찍을 자세로 쓸 수 없는 까닭: 벽·책상 여유와 부딪힘(보드는 jenga.look_all이 봤다), 띠, 다가가기 전
    자리, 보이는 칸 모서리 수."""
    d = ct.design()
    why = ct.pose_problem(q, False) or band_problem(q)
    if why:
        return why
    pre = approach(q)
    if not ((pre >= d.robot.lower) & (pre <= d.robot.upper)).all():
        return "다가가기 전 자리가 관절 범위 밖이다"
    why = ct.pose_problem(pre, False)
    if why:
        return f"다가가기 전 자리: {why}"
    seen = stand_corners(q, placement)
    if seen < STAND_MIN_CORNERS:
        return f"칸 모서리가 {seen}개만 보인다"
    return None


@functools.cache
def stand_candidates() -> dict[str, list[tuple[str, np.ndarray]]]:
    """세운 보드를 젠가의 보는 자세처럼 찍을 자세들 (어깨 앞, 홈과 같은 팔 모양): 겨눌 점마다 jenga.look_all의 후보 가운데
    쓸 수 있는 것 모두."""
    placement = stand_job().placement
    d = ct.design()
    home_shape = cal.arm_shape(d.robot, jg.named_poses()["home"])
    h = jg.arm(0.0, 0.0)
    scene = jg.scene_of(h, stand_prims(placement))
    R = placement.rotation()
    normal = placement.outward()
    center = np.asarray(placement.center, dtype=np.float64) * 1e3
    pool: list[tuple[str, np.ndarray]] = []
    for dx, dy in STAND_TARGETS_MM:
        point = center + R[:, 0] * dx + R[:, 1] * dy
        for group in jg.look_all(h, scene, point, normal):
            for q, dist, inc in group:
                q = q.copy()
                q[5] = math.radians(STAND_J6_DEG)
                if not STAND_J4_DEG[0] <= math.degrees(q[3]) <= STAND_J4_DEG[1]:
                    continue
                if cal.arm_shape(d.robot, q) != home_shape:
                    continue
                if stand_usable(q, placement) is None:
                    label = (
                        f"겨눔 {dx:+.0f},{dy:+.0f} d{dist * 100:.0f} 기움{math.degrees(inc):.0f} "
                        f"후보{len(pool) + 1}"
                    )
                    pool.append((label, q))
    return {AHEAD: pool}


def stand_clear(job: Job, pool: list[tuple[str, np.ndarray]]) -> list[tuple[str, np.ndarray]]:
    """로봇 모듈의 검사(컨트롤러와 같은 형상)로 자세와 다가가기 전 자리가 둘 다 장면(보드와 받침대)을 장면 여유 넘게
    비키는 후보만 남긴다. 길 찾기에서 하나씩 빼는 것보다 빠르다."""
    asked = job.queries_file.with_name(job.queries_file.stem + "-poses.json")
    answered = job.queries_file.with_name(job.queries_file.stem + "-poses-answers.json")
    queries_list = [
        {"name": f"{k} {tag}", "from": cal._deg(p), "to": cal._deg(p)}
        for k, (_label, q) in enumerate(pool)
        for tag, p in (("자세", q), ("다가가기", approach(q)))
    ]
    asked.parent.mkdir(parents=True, exist_ok=True)
    asked.write_text(json.dumps({"queries": queries_list}, ensure_ascii=False), encoding="utf-8")
    cal._robot_module("check", asked, answered, job.placement.scene_file())
    ok = {
        a["name"]: bool(a["ok"])
        for a in json.loads(answered.read_text(encoding="utf-8"))["answers"]
    }
    return [item for k, item in enumerate(pool) if ok[f"{k} 자세"] and ok[f"{k} 다가가기"]]


def spread(
    items: list[tuple[str, np.ndarray]], start: np.ndarray, n: int
) -> list[tuple[str, np.ndarray]]:
    """관절 공간에서 서로 먼 n개: start에 가장 가까운 것부터, 고른 것들과 가장 먼 것을 하나씩 더한다."""
    left = list(items)
    if not left:
        return []
    k = min(range(len(left)), key=lambda i: float(np.abs(left[i][1] - start).max()))
    chosen = [left.pop(k)]
    while left and len(chosen) < n:
        k = max(
            range(len(left)),
            key=lambda i: min(float(np.abs(left[i][1] - c[1]).max()) for c in chosen),
        )
        chosen.append(left.pop(k))
    return chosen


def model_poses() -> dict[str, np.ndarray]:
    """로봇 모델 파일(관절 각 보정을 단 실제 관절 각)의 이름 붙은 자세. 길 찾기의 경유 자세를 이름으로 적을 때 쓴다."""
    data = json.loads(cal.MODEL_FILE.read_text(encoding="utf-8"))
    return {k: np.asarray(v, dtype=np.float64) for k, v in data["poses_rad"].items()}


def queries(
    segments: dict[str, list[tuple[str, np.ndarray]]], hub: str | None = "home"
) -> list[dict[str, Any]]:
    """쉬는 자세 → 홈, 구간마다 홈에서 자세를 차례로 (precise) 들러 홈으로. hub가 None이면 쉬는 자세에서 자세를 차례로
    들러 쉬는 자세로 (로봇 모듈이 쉬는 자세 위를 거친다, 0037)."""
    out: list[dict[str, Any]] = []
    here: str | list[float] = "rest"
    if hub is not None:
        out.append({"name": FIRST_PATH, "from": "rest", "to": hub})
    for segment, poses in segments.items():
        if not poses:
            continue
        if hub is not None:
            here = hub
        for k, (label, q) in enumerate(poses, 1):
            out.append(
                {
                    "name": f"{segment} {k:02d} {label}",
                    "from": here,
                    "to": cal._deg(q),
                    "precise": True,
                }
            )
            here = cal._deg(q)
        if hub is not None:
            out.append({"name": f"{segment} → 홈", "from": here, "to": hub})
    if hub is None:
        out.append({"name": STAND_BACK, "from": here, "to": "rest"})
    return out


@functools.cache
def planned(job: Job = FLAT_JOB) -> dict[str, Any]:
    """찾은 길 (job.paths_file): 물음 이름마다 경유 자세 [rad]와 고른 자세. 찾지 못한 길이 있으면 멈춘다."""
    data = json.loads(job.paths_file.read_text(encoding="utf-8"))
    paths: dict[str, list[np.ndarray]] = {}
    for a in data["answers"]:
        if not a["ok"]:
            raise RuntimeError(f"찾지 못한 길이 있다: {a['name']}: {a['error'] or a['what']}")
        paths[a["name"]] = [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
    return {"scene": data["scene"], "paths": paths, "plan": data.get("plan", {})}


def answer_problem(answer: dict[str, Any]) -> str | None:
    """찾은 길 하나가 쓸 수 없는 까닭: 못 찾았다, precise 알림(띠)이 났다, 길에서 벽·책상 여유가 모자란다."""
    if not answer["ok"]:
        return str(answer["error"] or answer["what"])
    if answer.get("notes"):
        return "; ".join(answer["notes"])
    way = [np.radians(np.asarray(w, dtype=np.float64)) for w in answer["waypoints_deg"]]
    return ct.path_clearance(way, desk=True)


def wrist_problem(answer: dict[str, Any]) -> str | None:
    """세운 보드 판의 길이 손목 선을 감는 까닭: 경유 자세의 J6이 STAND_J6_DEG에서 STAND_WAY_J6_DEG 넘게 벗어나거나 J4가
    STAND_J4_DEG 밖으로 간다."""
    for w in answer["waypoints_deg"]:
        if abs(w[5] - STAND_J6_DEG) > STAND_WAY_J6_DEG:
            return f"길에서 J6이 {w[5]:.0f}°까지 돈다"
        if not STAND_J4_DEG[0] <= w[3] <= STAND_J4_DEG[1]:
            return f"길에서 J4가 {w[3]:.0f}°까지 돈다"
    return None


def home_problem(job: Job) -> str | None:
    """홈 자세가 장면(보드와 받침대)에 막히는 까닭: 펜던트의 쉬러 보내기와 일어나기는 홈 둘레를 지나는 길이 있어, 막히면
    그 판 동안 쓰지 않는다 (로봇 모듈의 검사, 컨트롤러와 같은 형상과 장면의 여유)."""
    asked = job.queries_file.with_name(job.queries_file.stem + "-home.json")
    answered = job.queries_file.with_name(job.queries_file.stem + "-home-answers.json")
    asked.parent.mkdir(parents=True, exist_ok=True)
    asked.write_text(
        json.dumps({"queries": [{"name": "홈", "from": "home", "to": "home"}]}, ensure_ascii=False),
        encoding="utf-8",
    )
    cal._robot_module("check", asked, answered, job.placement.scene_file())
    answer = json.loads(answered.read_text(encoding="utf-8"))["answers"][0]
    return None if answer["ok"] else str(answer["error"] or answer["what"])


def paths_command(job: Job = FLAT_JOB) -> int:
    cal.prepare(job.placement)
    home = jg.named_poses()["home"]
    if job is FLAT_JOB:
        found = candidates()
        hub = np.radians(np.asarray(ct.SWEEPS_BACK[0].base_deg, dtype=np.float64))
        segments = {
            AHEAD: cal.tour(spread(found[AHEAD], home, PER_SEGMENT), home),
            BACK: cal.tour(spread(found[BACK], hub, PER_SEGMENT), home),
        }
        tried = len(views())
        start = home
    else:
        blocked_home = home_problem(job)
        if blocked_home:
            print(
                f"홈 자세가 막힌다: {blocked_home}. 이 판 동안 펜던트의 쉬러 보내기를 쓰지 않는다"
            )
        else:
            print(f"홈 자세는 보드와 받침대에서 {job.placement.scene_margin():g} mm 넘게 떨어진다")
        found = stand_candidates()
        start = jg.named_poses()["rest_above"]
        clear = stand_clear(job, found[AHEAD])
        print(
            f"장면을 {job.placement.scene_margin():g} mm 넘게 비키는 후보 {len(clear)}개 "
            f"(설계 검사를 지난 {len(found[AHEAD])}개 가운데)"
        )
        tour = cal.tour(spread(clear, start, STAND_PER), start)
        segments = {AHEAD: tour, REPEAT: tour[:STAND_REPEAT]}
        tried = len(STAND_TARGETS_MM)
    dropped: list[str] = []
    for _ in range(30):
        job.queries_file.parent.mkdir(parents=True, exist_ok=True)
        job.queries_file.write_text(
            json.dumps({"queries": queries(segments, job.hub)}, ensure_ascii=False),
            encoding="utf-8",
        )
        cal._robot_module("path", job.queries_file, job.paths_file, job.placement.scene_file())
        planned.cache_clear()
        answers = json.loads(job.paths_file.read_text(encoding="utf-8"))["answers"]
        bad = None
        for a in answers:
            if a["name"] == FIRST_PATH:
                continue
            why = answer_problem(a)
            if why is None and job is not FLAT_JOB:
                why = wrist_problem(a)
            if why:
                bad = (a["name"], why)
                break
        if bad is None:
            break
        name, why = bad
        if name == STAND_BACK:
            segment = next(s for s in reversed(list(segments)) if segments[s])
        else:
            segment = next(s for s in segments if name.startswith(f"{s} "))
        poses = segments[segment]
        if name.endswith("→ 홈") or name == STAND_BACK:
            label = poses[-1][0]
        else:
            label = name[len(segment) + 1 :].split(" ", 1)[1]
        dropped.append(f"{segment}: {label} ({why})")
        segments[segment] = cal.tour([p for p in poses if p[0] != label], start)
        if REPEAT in segments and segment == AHEAD:
            segments[REPEAT] = segments[AHEAD][:STAND_REPEAT]
    else:
        print("길을 다 찾지 못했다")
        return 1
    data = json.loads(job.paths_file.read_text(encoding="utf-8"))
    data["plan"] = {
        segment: [{"label": label, "deg": cal._deg(q)} for label, q in poses]
        for segment, poses in segments.items()
    }
    data["dropped"] = dropped
    job.paths_file.write_text(
        json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    planned.cache_clear()
    for line in dropped:
        print(f"  - 뺐다: {line}")
    chosen = ", ".join(f"{segment} {len(poses)}" for segment, poses in segments.items())
    usable_text = ", ".join(f"{segment} {len(poses)}" for segment, poses in found.items())
    what = "렌즈 자리" if job is FLAT_JOB else "겨눌 점"
    print(f"고른 자세: {chosen} ({what} 후보 {tried}개에서 쓸 수 있던 것 {usable_text})")
    write_script(job)
    return 0


def script_text(job: Job = FLAT_JOB) -> str:
    """확인 판의 순서 (실행 명령의 순서 파일, crates/controller/src/runner.rs)."""
    found = planned(job)
    paths: dict[str, list[np.ndarray]] = found["paths"]
    plan: dict[str, list[dict[str, Any]]] = found["plan"]
    named = model_poses()
    count = sum(len(v) for k, v in plan.items() if k != REPEAT)
    repeats = len(plan.get(REPEAT, []))
    shapes = "과 ".join(segment for segment, poses in plan.items() if poses and segment != REPEAT)
    tour = "홈에서 떠나 홈으로" if job.hub else "쉬는 자세에서 떠나 쉬는 자세로 (홈을 거치지 않고)"
    lines = [
        f"# {job.title} (docs/decisions/0049의 재는 날 3): 관절 각 보정을 넣은 뒤 풀이에 쓰지 않은 방향에서",
        job.board_line,
        f"# {shapes} 팔 모양으로 자세 {count}개를 {tour} 돈다. 자세마다 J1 ~ J5 −{APPROACH_DEG:g}°에서 곧게 다가간다",
        "# (로봇 모듈 길 찾기의 precise, 0049의 운용 규칙). J3 헌팅 띠와 J2 틈 띠의 자세는 쓰지 않았다.",
        *(
            []
            if job is FLAT_JOB
            else [
                f"# 손목 선이 감기지 않게 J6은 {STAND_J6_DEG:g}°에 두고 길에서도 ±{STAND_WAY_J6_DEG:g}° 안, "
                f"J4는 {STAND_J4_DEG[0]:g} ~ {STAND_J4_DEG[1]:g}° 안만 쓴다 (카메라는 J6 앞에 있다)."
            ]
        ),
        *(
            [f"# 끝에 처음 자세 {repeats}개를 같은 다가가기로 다시 찍는다 (되풀이 정밀도)."]
            if repeats
            else []
        ),
        f"# 사진 버티기는 {cal.HOLD_S:g}초다 (첫 자세는 {cal.FIRST_HOLD_S:g}초). 그리퍼는 켜지 않는다 (손가락은 닫힌 채다).",
        "# D405 화면 보기(tools/d405_view.py)가 내내 저장하고, 분석이 "
        f"'{cal.PHOTO.strip()}' 주석을 단 버티기 단계 동안의 사진을 고른다.",
        "# 사람은 시작과, 끝에 팔이 쉬는 자리에 앉았을 때만 누른다.",
        f"# 길은 로봇 모듈의 길 찾기가 {job.avoided} {job.placement.scene_margin():g} mm 넘게, 손가락은 어느 폭이든 비켜 찾았다 "
        f"({job.paths_file.name}, {found['scene']}). 링크 원점과 카메라는 벽에서 {ct.WALL_CLEAR_MM:g} mm, "
        f"책상에서 {ct.DESK_CLEAR_MM:g} mm 넘게 떨어진다.",
        f"# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.calibration_check {job.command}",
        f'name = "{job.title}"',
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

    step(f'pause = "{job.start_pause}"')
    step(
        f"cool_c = {cal.COOL_C} # 가장 뜨거운 서보가 {cal.COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
    )
    if job.hub is None:
        first = True
        for segment, poses in plan.items():
            if not poses:
                continue
            lines += [
                "",
                f"# {segment}: 처음 자세 {len(poses)}개를 같은 다가가기로 다시 (되풀이 정밀도)"
                if segment == REPEAT
                else f"# {segment} 구간: 자세 {len(poses)}개 (쉬는 자세 위에서 가까운 차례)",
            ]
            for k, pose in enumerate(poses, 1):
                name = f"{segment} {k:02d} {pose['label']}"
                go(name)
                photo(cal.FIRST_HOLD_S if first else cal.HOLD_S, f"보드 확인 {name}")
                first = False
        lines.append("")
        go(STAND_BACK)
    else:
        go(FIRST_PATH)
        photo(cal.FIRST_HOLD_S, "홈 처음")
        for segment, poses in plan.items():
            if not poses:
                continue
            lines += ["", f"# {segment} 구간: 자세 {len(poses)}개 (홈에서 가까운 차례)"]
            for k, pose in enumerate(poses, 1):
                name = f"{segment} {k:02d} {pose['label']}"
                go(name)
                photo(cal.HOLD_S, f"보드 확인 {name}")
            go(f"{segment} → 홈")
            photo(cal.HOLD_S, f"홈 {segment} 뒤")
        lines.append("")
        go(FIRST_PATH, back=True)
    step('pause = "팔이 쉬는 자리에 앉았으면 (다음에 토크를 끈다)"')
    step("release = true")
    return "\n".join(lines) + "\n"


def write_script(job: Job = FLAT_JOB) -> None:
    job.script_file.parent.mkdir(parents=True, exist_ok=True)
    job.script_file.write_text(script_text(job), encoding="utf-8", newline="\n")
    holds = job.script_file.read_text(encoding="utf-8").count(cal.PHOTO)
    print(f"썼다: {job.script_file.relative_to(REPO_ROOT).as_posix()} (사진 버티기 {holds}번)")


def main(argv: list[str]) -> int:
    job = FLAT_JOB
    if argv and argv[0] == "stand":
        job, argv = stand_job(), argv[1:]
    command = argv[0] if argv else ""
    if command == "paths":
        return paths_command(job)
    if command == "script":
        write_script(job)
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
