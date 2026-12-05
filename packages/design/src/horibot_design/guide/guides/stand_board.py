"""세운 보드 자리 (2026-12-04): 손목 D405 캘리브레이션의 세운 보드 확인 판(studies/calibration_check의 stand)에서 보드를
세울 자리와 방향, 찍는 자세의 예, 홈 자세를 3D로 보인다.

보드는 calibration_check의 STAND_* 그대로 그린다 (아래 끝 높이와 젖힘은 가정이다). 받침대는 모양을 모르니 그리지 않고,
받침대가 들어갈 자리(무늬 면 뒤의 책상)를 칠한다. 받침대에 세운 보드의 사진과 잰 값으로 STAND_*를 바꾸면 이 그림도
따라 바뀐다. 찍는 자세의 예는 찾은 길(check-stand-paths.json)에서 홈과 팔 모양이 가장 닮은 자세다.

높이, 젖힘, 자리를 바꿔도 되는지는 길 찾기 없이 쓸 수 있는 자세 수로 셌다 (2026-12-04, 받침대 상자는 가정 그대로, 순서에
쓰는 것은 10개): 가정(아래 끝 40 mm, 곧게) 244개, 아래 끝 20 mm 206개, 뒤로 젖힘 15° 590개, 30° 1034개, 45° 1194개,
60° 1126개, 베이스 쪽으로 3 cm 124개.

장면 좌표는 J1의 서보 좌표다 (arm_common: x 로봇 앞, y 위, z 로봇 오른쪽). 자세마다 J2 ~ J6로 놓은 팔을 단계의 첫째
관절(J1)로 돌린다. 쉬는 자세 말고는 겉 몸통만 그린다 (작업 안내 한 판의 파일 수 한도).
"""

from __future__ import annotations

import functools
import json
import math
import re
from collections.abc import Sequence
from dataclasses import replace

import numpy as np
from build123d import Compound, Polyline, extrude, make_face

from horibot_design import placement as pl
from horibot_design.guide.guides import arm_common as ac
from horibot_design.guide.guides import d405_mount as dm
from horibot_design.guide.guides import d405_tie as dt
from horibot_design.guide.guides import upper_arm as ua
from horibot_design.guide.model import Guide, Item, Label, ScenePart, Step, Tag, Use, View
from horibot_design.parts.shapes import box, rod, solid
from horibot_design.robot import Mat
from horibot_design.studies import calibration as cal
from horibot_design.studies import calibration_check as cc
from horibot_design.studies import jenga as jg

NO_AXIS2 = 99  # 둘째 관절을 쓰지 않는다
SCENE_FROM_BASE: Mat = np.linalg.inv(pl.T_BASE_J1)
# 칸 무늬 (25 mm 칸 7 × 5): 보드 가운데에 있다고 본다 (calibration.BOARD_OUTER의 가정)
PATTERN_MM = (175.0, 125.0)
REST_P, LOOK_P, HOME_P = dm.REST_PREFIX, "찍는 자세/", "홈 자세/"
BOARD, PATTERN, OLD, ZONE, SIGHT = (
    "세운 보드",
    "보드 무늬",
    "누운 보드 자리",
    "받침대 자리",
    "D405가 보는 선",
)
# 쉬는 자세 말고는 겉 몸통만 그린다: 묶음 → 부품 이름 (placement의 "묶음/부품"의 뒤). 어깨는 J2 출력 원판만 (J1 몸통은
# 있는 것에 있다)
SHELL = {
    "shoulder": ("출력 원판",),
    "upper_arm": ("위팔", "출력 원판", "뒷덮개"),
    "forearm": ("아래팔", "출력 원판", "뒷덮개"),
    "wrist1": ("손목 몸통", "출력 원판", "뒷덮개"),
    "wrist2": ("손목 몸통", "뒷덮개", "플랜지 원판"),
    "wrist_end": (
        "D405 받침",
        "D405",
        "그리퍼 몸통",
        "바닥판",
        "랙 집",
        "그리퍼 서보",
        "손가락 1",
        "손가락 2",
        "손가락 받침 1",
        "손가락 받침 2",
    ),
}

DESK_ITEM = Item("work_desk", "작업 책상", "tool", "그림에만 쓴다")
BOARD_ITEM = Item(
    "cal_board",
    "캘리브레이션 보드",
    "bought",
    "ChArUco 7 × 5칸, 200 × 150 mm, 셋째·넷째 판에 쓴 것",
)
STAND_ITEM = Item("laptop_stand", "노트북 받침대", "tool", "보드를 세운다")
OTHER: dict[str, Item] = {
    it.key: it for it in (dt.DONE, DESK_ITEM, BOARD_ITEM, STAND_ITEM, dm.OTHER["phone"])
}


def to_scene(shape: Compound) -> Compound:
    """베이스 좌표(mm, z가 위, 책상 윗면이 z = 0)의 형상을 장면 좌표로."""
    return solid(shape.moved(pl.location_of(SCENE_FROM_BASE)))


def scene_pt(p: Sequence[float] | np.ndarray) -> tuple[float, float, float]:
    v = SCENE_FROM_BASE @ np.array([*p, 1.0])
    return (round(float(v[0]), 3), round(float(v[1]), 3), round(float(v[2]), 3))


def scene_dir(d: Sequence[float] | np.ndarray) -> tuple[float, float, float]:
    v = SCENE_FROM_BASE[:3, :3] @ np.asarray(d, dtype=np.float64)
    return (round(float(v[0]), 4), round(float(v[1]), 4), round(float(v[2]), 4))


def prism(points: Sequence[tuple[float, float]], z0: float, z1: float) -> Compound:
    """xy 다각형(베이스 좌표 [mm])을 z0에서 z1까지 세운 기둥."""
    outline = Polyline(*((x, y, z0) for x, y in points), close=True)
    return solid(extrude(make_face(outline), amount=z1 - z0, dir=(0.0, 0.0, 1.0)))


@functools.cache
def placement() -> cal.Placement:
    return cc.stand_job().placement


def stand_zone() -> list[tuple[float, float]]:
    """받침대가 들어갈 자리: 책상 가운데 무늬 면 뒤(로봇 반대쪽)의 다각형 (베이스 좌표 [mm], 반시계 방향)."""
    c = np.asarray(placement().center, dtype=np.float64)[:2] * 1e3
    facing = np.asarray(placement().outward(), dtype=np.float64)[:2]
    facing /= np.linalg.norm(facing)
    (x0, x1), (y0, y1) = jg.DESK_X, jg.DESK_Y
    desk = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def side(p: tuple[float, float]) -> float:
        return float(np.dot(np.asarray(p) - c, facing))  # 무늬 면 앞(로봇 쪽)이 +

    out: list[tuple[float, float]] = []
    for a, b in zip(desk, desk[1:] + desk[:1], strict=True):
        sa, sb = side(a), side(b)
        if sa <= 0:
            out.append(a)
        if sa * sb < 0:
            t = sa / (sa - sb)
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def zone_legs() -> tuple[float, float]:
    """받침대 자리가 책상 앞 끝(x 최대)과 왼쪽 끝(y 최대)을 따라 가는 길이 [mm]."""
    pts = stand_zone()
    (_x0, x1), (_y0, y1) = jg.DESK_X, jg.DESK_Y
    front = [p[1] for p in pts if abs(p[0] - x1) < 1e-6]
    left = [p[0] for p in pts if abs(p[1] - y1) < 1e-6]
    return (max(front) - min(front) if front else 0.0, max(left) - min(left) if left else 0.0)


def _board_pieces() -> list[ac.Piece]:
    """세운 보드와 무늬, 누운 보드 자리의 테두리, 받침대 자리 (베이스에 서 있다: 틀 j1)."""
    pc = placement()
    R = pc.rotation()
    center = np.asarray(pc.center, dtype=np.float64) * 1e3
    board = to_scene(cal.board_shape(pc))
    # 무늬: 무늬 면 앞(-z_b)으로 0.6 mm 나온 검은 판
    face = cal.oriented_box(center - R[:, 2] * 0.3, (*PATTERN_MM, 0.6), R)
    out = [
        ac.Piece(BOARD, board, BOARD_ITEM.key, "body", "j1", False),
        ac.Piece(PATTERN, to_scene(face), BOARD_ITEM.key, "cap", "j1", False),
    ]
    # 누운 보드 자리 (셋째·넷째 판): 책상 위의 3 mm 폭 테두리
    cx, cy = (v * 1e3 for v in cal.FLAT.center[:2])
    hx, hy = cal.BOARD_OUTER[0] / 2, cal.BOARD_OUTER[1] / 2
    w = 3.0
    rim = solid(
        box(cx - hx, cx + hx, cy - hy, cy - hy + w, 0.0, 1.0)
        + box(cx - hx, cx + hx, cy + hy - w, cy + hy, 0.0, 1.0)
        + box(cx - hx, cx - hx + w, cy - hy, cy + hy, 0.0, 1.0)
        + box(cx + hx - w, cx + hx, cy - hy, cy + hy, 0.0, 1.0)
    )
    out.append(ac.Piece(OLD, to_scene(rim), BOARD_ITEM.key, "frame", "j1", False))
    out.append(
        ac.Piece(ZONE, to_scene(prism(stand_zone(), 0.0, 1.5)), STAND_ITEM.key, "pin", "j1", False)
    )
    return out


def _desk_pieces() -> list[ac.Piece]:
    out = []
    for p in pl.desk_parts():
        color = "metal" if p.name.endswith("책상") else p.color
        out.append(ac.Piece(p.name, ac.put(p.shape, p.frame), DESK_ITEM.key, color, p.frame, False))
    return out


def shell_pieces(q_deg: Sequence[float], prefix: str) -> list[ac.Piece]:
    """관절 각 q_deg [°]의 팔 겉 몸통 (J1은 0으로 놓고 단계의 첫째 관절로 돌린다)."""
    q = (0.0, *(float(v) for v in q_deg[1:]))
    out = []
    for group, names in SHELL.items():
        for p in pl.group(group):
            rest = p.name.split("/", 1)[1]
            if rest in names and (group != "shoulder" or p.frame == "j2_out"):
                shape = ac.put(p.shape, p.frame, q)
                out.append(
                    ac.Piece(f"{prefix}{p.name}", shape, dt.DONE.key, p.color, p.frame, False)
                )
    return out


@functools.cache
def plan_poses() -> tuple[tuple[str, tuple[float, ...]], ...]:
    """찾은 길의 찍는 자세 (이름표, 관절 각 [°]), 순서 파일의 차례대로."""
    data = json.loads(cc.stand_job().paths_file.read_text(encoding="utf-8"))
    return tuple((p["label"], tuple(p["deg"])) for ps in data["plan"].values() for p in ps)


def look_pose() -> tuple[str, tuple[float, ...]]:
    """찍는 자세의 예: J2, J3이 홈과 가장 닮은 것 (이름표, 관절 각 [°])."""
    home = np.degrees(jg.named_poses()["home"])
    return min(plan_poses(), key=lambda lp: float(np.abs(np.subtract(lp[1][1:3], home[1:3])).max()))


@functools.cache
def sight() -> tuple[Compound, float]:
    """찍는 자세의 예에서 D405 렌즈 가운데부터 겨눈 점까지의 선 (장면 좌표)과 그 길이 [mm]."""
    label, q = look_pose()
    m = re.search(r"겨눔 ([+-]?\d+),([+-]?\d+)", label)
    if m is None:
        raise ValueError(f"겨눈 점을 모른다: {label}")
    pc = placement()
    R = pc.rotation()
    target = (
        np.asarray(pc.center, dtype=np.float64) * 1e3
        + R[:, 0] * float(m[1])
        + R[:, 1] * float(m[2])
    )
    lens, _axes = jg.camera_pose(jg.arm(0.0, 0.0), np.radians(q))
    lens_mm = np.asarray(lens, dtype=np.float64) * 1e3
    a, b = scene_pt(lens_mm), scene_pt(target)
    return rod(a, b, 1.5), float(np.linalg.norm(target - lens_mm))


@functools.cache
def scene() -> list[ScenePart]:
    have = [replace(p, key=dt.DONE.key, moving2=False, count=False) for p in ua._have()]
    _label, q_look = look_pose()
    home = tuple(float(v) for v in np.degrees(jg.named_poses()["home"]))
    line, _length = sight()
    pieces = (
        _desk_pieces()
        + _board_pieces()
        + dm._rest_pieces()
        + shell_pieces(q_look, LOOK_P)
        + [ac.Piece(SIGHT, line, dt.DONE.key, "wire", "j1", False)]
        + shell_pieces(home, HOME_P)
    )
    return have + ac.scene_of(pieces, NO_AXIS2)


# ------------------------------------------------------------------------------------------------
# 단계


def _j1(q_deg: Sequence[float]) -> float:
    """운동학 J1 [°]을 장면의 첫째 관절 각(설계 각)으로."""
    return pl.DESIGN_SIGN[0] * float(q_deg[0])


X, Y, Z = (float(v) for v in cc.STAND_CENTER_MM)
HALF_H = cal.BOARD_OUTER[1] / 2
BOTTOM = Z - HALF_H * math.cos(math.radians(cc.STAND_TILT_DEG))
TOP = Z + HALF_H * math.cos(math.radians(cc.STAND_TILT_DEG))
TOP_CLEAR = 170.0  # 이 밑이면 홈 자세가 보드에서 길 여유만큼 떨어진다 (calibration_check.home_problem, 2026-12-04)
FRONT_LEG, LEFT_LEG = zone_legs()
LOOK_LABEL, LOOK_Q = look_pose()
SIGHT_MM = sight()[1]
NORMAL = scene_dir(placement().outward())
PATTERN_VIEW = View((0, 1, 0), (NORMAL[0], 0.0, NORMAL[2]), 55, 0)  # 무늬 면 쪽(베이스 뒤) 위에서
SIDE_VIEW = View((0, 1, 0), (0.55, 0.0, 0.85), 30, 0)  # 로봇 앞 오른쪽에서
FRONT_VIEW = View((0, 1, 0), (1.0, 0.0, -0.45), 15, 0)  # 사람 쪽(앞)에서
ARMS = (REST_P, LOOK_P, HOME_P, SIGHT)
TAGS = (
    Tag(scene_pt((jg.DESK_X[1] + 40.0, 0.0, 0.0)), "앞 (사람 쪽)"),
    Tag(scene_pt((jg.DESK_X[0] - 30.0, 0.0, 0.0)), "뒤 (벽 쪽)"),
)

SPOT = Step(
    "spot",
    "자리",
    "보드를 젠가 탑 자리에 세우기",
    do=(
        f"보드 가운데를 셋째·넷째 판 때 누운 보드의 가운데(그림의 테두리)에 둡니다: J1 축에서 앞으로 {X / 10:.0f} cm, "
        f"왼쪽으로 {Y / 10:.0f} cm입니다.",
        "무늬 면이 로봇 베이스(J1 축)를 똑바로 보게 세웁니다. 긴 쪽(7칸)이 가로입니다.",
        f"그림은 곧게 세우고 아래 끝이 책상 위 {BOTTOM / 10:.0f} cm인 가정입니다. 받침대에 따라 뒤로 젖혀지거나(60°까지 "
        "계산해 봤습니다) 낮아도 찍을 자세는 충분히 나옵니다. 젠가 탑 옆면과 닮으려면 곧게 설수록 좋습니다.",
        f"위 끝이 책상 위 {TOP_CLEAR / 10:.0f} cm 밑이면 홈 자세가 보드에서 떨어집니다. 넘으면 이 판 동안 펜던트의 "
        "쉬러 보내기만 쓰지 않습니다 (홈을 거쳐 간다).",
        f"받침대는 무늬 면 뒤(로봇 반대쪽)에만 둡니다. 책상 모서리라 자리가 좁습니다: 그림의 노란 칸(책상 앞 끝을 따라 "
        f"{FRONT_LEG / 10:.0f} cm, 왼쪽 끝을 따라 {LEFT_LEG / 10:.0f} cm인 세모) 안입니다.",
        "무늬 면 앞(로봇 쪽)에는 아무것도 두지 않습니다.",
    ),
    check=("받침대가 노란 칸 안에 들고, 보드가 이 방향으로 선다 (안 되면 사진으로).",),
    stuck="받침대가 칸에 들지 않거나 보드가 이 방향으로 서지 않으면, 놓아 본 모습을 사진으로 보내 주세요.",
    adds=("책상/", ua.HAVE, REST_P, OLD, ZONE, BOARD, PATTERN),
    still=("책상/", ua.HAVE, REST_P, OLD),
    uses=(Use(BOARD_ITEM.key), Use(STAND_ITEM.key)),
    hide=(LOOK_P, HOME_P, SIGHT),
    joint=ac.REST_J1,
    view=PATTERN_VIEW,
    labels=(
        Label(PATTERN, "무늬 면 (베이스를 본다)"),
        Label(OLD, "누운 보드 자리 (셋째·넷째 판)"),
        Label(ZONE, "받침대 자리 (무늬 면 뒤)"),
    ),
    tags=TAGS,
)

LOOK = Step(
    "look",
    "찍는 자세",
    f"찍는 자세의 예: D405가 {SIGHT_MM / 10:.0f} cm에서 본다",
    do=(
        f"Claude가 고른 자세 {len(plan_poses())}개를 돌며 자세마다 {cal.HOLD_S:g}초씩 섭니다. 그림은 그 가운데 "
        "하나입니다.",
        "D405는 무늬에서 15 ~ 23 cm까지 다가옵니다. 젠가 탑을 볼 때와 같은 거리입니다.",
        "팔은 쉬는 자세에서 떠나 이 자세들을 돌고 쉬는 자세로 돌아옵니다 (홈을 거치지 않습니다).",
    ),
    check=("팔과 D405가 다가오는 쪽(무늬 면 앞)에 받침대나 다른 물건이 없다.",),
    adds=(LOOK_P, SIGHT),
    hide=(REST_P, HOME_P),
    joint=_j1(LOOK_Q),
    view=SIDE_VIEW,
    labels=(
        Label(f"{LOOK_P}D405/D405$", "D405"),
        Label(SIGHT, f"보는 선 {SIGHT_MM / 10:.0f} cm"),
    ),
)

HOME = Step(
    "home",
    "홈 자세",
    "홈 자세와 보드 위 끝",
    do=(
        "홈 자세에서 D405는 젠가 탑 자리 바로 위에 옵니다.",
        f"보드 위 끝이 책상 위 {TOP_CLEAR / 10:.0f} cm 밑이면 홈 자세가 보드에서 떨어집니다. 그림의 가정(위 끝 "
        f"{TOP / 10:.0f} cm)은 넘어서, 이 판의 순서는 홈을 거치지 않게 짰습니다.",
    ),
    check=("보드 위 끝이 책상에서 몇 cm인지 봤다.",),
    adds=(HOME_P,),
    hide=(REST_P, LOOK_P, SIGHT),
    joint=0.0,
    view=FRONT_VIEW,
    labels=(Label(f"{HOME_P}D405/D405$", "홈 자세의 D405"),),
)

DONE_STEP = Step(
    "done",
    "끝",
    "사진 보내기",
    kind="end",
    do=(
        "받침대에 보드를 세워 이 자리에 두고, 옆과 위에서 사진 두 장을 대화창으로 보내 주세요.",
        "Claude가 사진을 보고 잴 곳(보드 아래 끝 높이, 젖힘, 자리)을 알려 드립니다. 잰 값으로 찍는 자세를 다시 고릅니다.",
    ),
    uses=(Use("phone", note="옆과 위에서", count=False),),
    hide=(LOOK_P, HOME_P, SIGHT),
    joint=ac.REST_J1,
    view=PATTERN_VIEW,
)

GUIDE = Guide(
    id="stand-board",
    kind="measure",
    title="세운 보드 자리",
    sub="손목 D405 캘리브레이션 확인 · 젠가 탑 자리에 보드를 세워 15 ~ 23 cm에서 찍는다 · 무늬가 베이스를 본다",
    scene=scene,
    steps=(SPOT, LOOK, HOME, DONE_STEP),
    items=OTHER,
)
