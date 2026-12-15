"""젠가 도구 (jenga 갈래 007, 2026-12-15 Fable 검토의 꼴. 처음 그림이고 치수는 확인 전이다).

그리퍼가 집어 쓰는 출력 도구다 (사용자 생각: 도구를 집고 놓고, 때에 맞게 골라 쓴다).

- 휘는 손끝 (`flex_tip`): 블록을 짧게 자른 머리, 얇은 판 두 장이 잇는 휘는 곳, 가는 끝.
  - 머리 윗면에 블록과 같은 홈(parts/jenga.slot)을 내서, 블록 집기처럼 오므린 손가락 끝을 넣고 벌려 쥔다.
  - 휘는 곳은 고정 틀(머리 밑의 판과 −x 쪽 기둥)과 움직이는 덩이(+x 쪽 기둥과 발)를 판 두 장이 나란히 잇는다.
    끝을 밀면 덩이가 도구 축을 따라 머리 쪽으로 곧게 움직이고, 3 mm 가면 덩이 위 끝이 틀 판(멈춤턱)에 닿는다.
  - 단단함 (셈, PLA E 3 GPa 가정): 2 × E × 판 폭 × 판 두께³ ÷ 판 길이³. 판 0.8 × 6 mm에 길이 40이면 약 0.29 N/mm,
    32면 약 0.56 N/mm.
  - 표식 셋 (−y 면, 카메라 쪽): 틀 기둥에 둘(20 mm 떨어뜨림), 덩이 기둥에 하나. 홈을 파서 펜으로 칠한다.
- 거치대 (`holder`): 머리가 얹히는 포크 꼴 선반 (칸 둘). 칸 둘레의 45° 비탈이 머리를 제자리로 미끄러뜨린다.
- 눈금 접시 (`dish`): 끝의 가로 구멍에 M3 볼트로 거는 걸이와, 블록을 0 ~ 5개 얹는 접시.

좌표 (도구): x가 손가락이 벌어지는 쪽(머리 길이), y가 머리 폭(−y가 D405 쪽), z가 플랜지 쪽이고 머리 윗면이 z = 0이다.
거치대와 접시는 책상 좌표처럼 z가 위다.

    uv run python -m horibot_design.parts.jenga_tools
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from build123d import Box, Compound, Pos, Rot, chamfer

from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.parts.shapes import box, cyl_x, cyl_y, solid

# ---- 휘는 손끝 ----
HEAD = (40.0, 25.0, 18.0)  # 머리: 길이(x), 폭(y), 높이(z)
BAR_HW = 4.0  # 틀과 덩이의 반두께 (y): 8 mm
BAR_W = 6.0  # 기둥의 폭 (x)
PLATE_T = 3.0  # 머리 밑의 틀 판 두께
STOP = 3.0  # 덩이 위 끝과 틀 판 사이 = 멈춤턱까지 휠 수 있는 길이
LEAF_T = 0.8  # 판 두께 (노즐 두 줄)
LEAF_W = 6.0  # 판 폭 (y)
LEAF_GAP = 32.0  # 두 판 사이 (z)
FOOT_T = 3.0  # 덩이 발의 두께 (z)
FOOT_GAP = 3.0  # 발과 위 판 사이
TIP = (
    8.0,
    12.0,
    45.0,
)  # 가는 끝: x(손가락이 벌어지는 쪽), y, 길이(z). 밀 때는 손가락이 위아래로 벌어져 x가 세로다
# (D405가 J6 몸통에 달려, 수평으로 미는 자세에서는 늘 도구 옆에 온다. 표식 면(−y)을 정면으로 보는 J6 = 0이 그 자세다)
TIP_ROUND = 2.0  # 끝면 모서리
HANG_HOLE = (3.4, 7.0)  # 접시를 거는 가로 구멍 (지름, 끝에서)
MARK = (1.2, 0.4)  # 표식 홈 폭과 깊이
MARK_GAP = 20.0  # 틀 표식 둘 사이
E_PLA = 3000.0  # N/mm² (확인 필요)
SOFT, STIFF = 40.0, 32.0  # 판 길이 두 가지


def layout(leaf: float) -> dict[str, float]:
    """휘는 손끝의 높이(z)와 폭(x) 자리."""
    plate_bot = -HEAD[2] - PLATE_T
    leaf1 = plate_bot - STOP - 3.0  # 위 판 (덩이 위 끝에서 3 mm 밑)
    leaf2 = leaf1 - LEAF_GAP
    foot_top = leaf2 - LEAF_T - FOOT_GAP
    foot_bot = foot_top - FOOT_T
    return {
        "plate_bot": plate_bot,
        "mover_top": plate_bot - STOP,
        "leaf1": leaf1,
        "leaf2": leaf2,
        "rail_bot": leaf2 - LEAF_T - 1.0,
        "foot_top": foot_top,
        "foot_bot": foot_bot,
        "tip_end": foot_bot - TIP[2],
        "x_in": leaf / 2,  # 기둥 안쪽 면
        "x_out": leaf / 2 + BAR_W,
    }


def stiffness(leaf: float) -> float:
    """판 두 장의 단단함 [N/mm] (셈)."""
    return 2 * E_PLA * LEAF_W * LEAF_T**3 / leaf**3


def flex_tip(leaf: float = SOFT) -> Compound:
    """휘는 손끝 한 덩어리 (머리 윗면이 z = 0)."""
    p = layout(leaf)
    hx, hy, hz = HEAD[0] / 2, HEAD[1] / 2, HEAD[2]
    head = solid(chamfer(box(-hx, hx, -hy, hy, -hz, 0.0).edges(), jb.EDGE))
    head = solid(head - jb.slot(0.0))
    xi, xo = p["x_in"], p["x_out"]
    frame = box(-xo, xo, -BAR_HW, BAR_HW, p["plate_bot"], -hz)  # 머리 밑 틀 판 (멈춤턱)
    frame += box(-xo, -xi, -BAR_HW, BAR_HW, p["rail_bot"], p["plate_bot"])  # −x 기둥
    mover = box(xi, xo, -BAR_HW, BAR_HW, p["foot_bot"], p["mover_top"])  # +x 기둥
    mover += box(-TIP[0] / 2, xo, -BAR_HW, BAR_HW, p["foot_bot"], p["foot_top"])  # 발
    leaves = Compound([])
    for z in (p["leaf1"], p["leaf2"]):
        leaves += box(-xi - 0.5, xi + 0.5, -LEAF_W / 2, LEAF_W / 2, z - LEAF_T, z)
    tx, ty = TIP[0] / 2, TIP[1] / 2
    tip = box(-tx, tx, -ty, ty, p["tip_end"], p["foot_bot"] + 0.5)
    tip = solid(chamfer(tip.edges().group_by()[0], TIP_ROUND))  # 끝면 둘레
    body = solid(head + frame + mover + leaves + tip)
    d, at = HANG_HOLE
    body = solid(body - cyl_y(d / 2, -ty - 1, ty + 1, 0.0, p["tip_end"] + at))
    for x, z in marks(leaf):
        w, depth = MARK
        body = solid(
            body
            - box(
                x - BAR_W / 2 - 0.1,
                x + BAR_W / 2 + 0.1,
                -BAR_HW - 1,
                -BAR_HW + depth,
                z - w / 2,
                z + w / 2,
            )
        )
    return body


def marks(leaf: float) -> list[tuple[float, float]]:
    """표식 셋의 (x, z): 틀 기둥에 둘, 덩이 기둥에 하나 (−y 면)."""
    p = layout(leaf)
    mid = (p["leaf1"] + p["leaf2"]) / 2
    rail_x, mover_x = -(p["x_in"] + BAR_W / 2), p["x_in"] + BAR_W / 2
    return [(rail_x, mid + MARK_GAP / 2), (rail_x, mid - MARK_GAP / 2), (mover_x, mid)]


VARIANTS = (SOFT, STIFF)  # 뽑아 견줄 휘는 손끝 (판 길이). studies/jenga_tool_view가 하나하나 본다


@dataclass(frozen=True)
class Mark:
    """D405가 읽는 표식 하나 (도구 좌표 mm).

    at은 표식 가운데(면 위), normal은 면의 바깥 법선, half는 가운데에서 표식 한쪽 끝까지(표식 줄 방향), part는 붙은
    곳("frame" 틀 / "mover" 덩이), face는 벌의 이름이다. 휨은 한 벌(같은 face의 틀 표식과 덩이 표식)이 다 보여야 읽는다."""

    at: tuple[float, float, float]
    normal: tuple[float, float, float]
    half: tuple[float, float, float]
    part: str
    face: str


def mark_set(leaf: float = SOFT) -> list[Mark]:
    """표식 전부 (studies/jenga_tool_view가 J6마다 가운데와 양 끝이 보이는지 본다). 지금은 −y 면 한 벌: 틀 기둥에
    둘, 덩이 기둥에 하나. 표식은 기둥 폭을 가로지르는 줄이다."""
    parts = ("frame", "frame", "mover")
    return [
        Mark((x, -BAR_HW, z), (0.0, -1.0, 0.0), (BAR_W / 2, 0.0, 0.0), part, "-y")
        for (x, z), part in zip(marks(leaf), parts, strict=True)
    ]


def flange_t_tool() -> np.ndarray:
    """도구 좌표 → 플랜지 좌표 [mm]. 도구 x = 플랜지 x, 도구 y = 그리퍼 z(−y가 D405 쪽) = 플랜지 −y, 도구 z(플랜지
    쪽) = 플랜지 −z. 머리 윗면(도구 z = 0)이 손가락 어깨(플랜지에서 gp.H_SHOULDER)에 온다."""
    return np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0, gp.H_SHOULDER],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def ink(leaf: float = SOFT) -> Compound:
    """표식 홈에 칠한 펜 (그림용 얇은 판)."""
    out = Compound([])
    w, depth = MARK
    for x, z in marks(leaf):
        out += box(
            x - BAR_W / 2, x + BAR_W / 2, -BAR_HW - 0.15, -BAR_HW + depth, z - w / 2, z + w / 2
        )
    return solid(out)


def length(leaf: float = SOFT) -> float:
    """머리 윗면에서 끝까지 [mm]."""
    return -layout(leaf)["tip_end"]


# ---- 거치대 ----
SHELF_Z = 110.0  # 선반 윗면: 도구 끝이 책상에서 13 mm 뜬다
SHELF_T = 5.0
SLOT_W = 12.0  # 칸 폭 (휘는 곳과 끝 8 mm가 지나간다)
SLOT_X = (-27.0, 27.0)  # 칸 둘의 가운데
SEAT = (HEAD[1] + 1.0, HEAD[0] + 1.0)  # 머리 자리: x 폭(머리 폭 25 + 1), y 길이(머리 길이 40 + 1)
GUIDE_H = 3.0  # 머리 자리 둘레 비탈 높이 (45°)
DEPTH_Y = (-36.0, 36.0)  # 선반 앞뒤 (−y가 열린 앞)
BASE = (110.0, 72.0, 4.0)


SIDE_T = 4.0  # 옆판 두께


def holder() -> Compound:
    """거치대 (책상 위, z가 위, 칸은 −y 쪽으로 열림): 바닥, 창을 낸 옆판 둘, 칸 둘이 있는 선반, 머리 자리 둘레의 45° 비탈."""
    bx, bt = BASE[0] / 2, BASE[2]
    y0, y1 = DEPTH_Y
    out = solid(chamfer(box(-bx, bx, y0, y1, 0.0, bt).edges().group_by()[-1], 1.0))
    for s in (1, -1):  # 옆판 (창을 내어 가볍게)
        x0, x1 = (bx - SIDE_T, bx) if s > 0 else (-bx, -bx + SIDE_T)
        side = box(x0, x1, y0, y1, bt - 0.01, SHELF_Z)
        side -= box(x0 - 1, x1 + 1, y0 + 10.0, y1 - 10.0, bt + 14.0, SHELF_Z - SHELF_T - 12.0)
        out += side
    out += box(-bx, bx, y1 - SIDE_T, y1, bt - 0.01, bt + 14.0)  # 뒤 아래 띠 (옆판을 잇는다)
    out += box(-bx, bx, y0, y1, SHELF_Z - SHELF_T, SHELF_Z)  # 선반
    out = solid(out)
    sx, sy = SEAT[0] / 2, SEAT[1]
    seat_y1 = y0 + sy + 2.0
    for cx in SLOT_X:
        for s in (1, -1):  # 머리 자리 양옆의 비탈 (안쪽 면 45°)
            xa, xb = cx + s * sx, cx + s * (sx + 4.0)
            rail = box(
                min(xa, xb), max(xa, xb), y0, seat_y1 + 3.0, SHELF_Z - 0.01, SHELF_Z + GUIDE_H
            )
            cut = (
                Pos(cx + s * sx, (y0 + seat_y1 + 3.0) / 2, SHELF_Z + GUIDE_H)
                * Rot(0, 45, 0)
                * Box(GUIDE_H * 1.414, 200, GUIDE_H * 1.414)
            )
            out += solid(rail - cut)
        out += box(
            cx - sx - 4.0, cx + sx + 4.0, seat_y1, seat_y1 + 3.0, SHELF_Z - 0.01, SHELF_Z + GUIDE_H
        )  # 뒤 멈춤
        out = solid(
            out
            - box(
                cx - SLOT_W / 2,
                cx + SLOT_W / 2,
                y0 - 1,
                seat_y1 - 4.0,
                SHELF_Z - SHELF_T - 1,
                SHELF_Z + 1,
            )
        )
    return solid(out)


def tool_on_holder(slot: int, leaf: float = SOFT) -> tuple[float, float, float]:
    """칸 slot(0, 1)에 얹힌 도구의 머리 윗면 가운데 (거치대 좌표). 도구의 x는 거치대의 y다."""
    return (SLOT_X[slot], DEPTH_Y[0] + SEAT[1] / 2 + 1.0, SHELF_Z + HEAD[2])


# ---- 눈금 접시 ----
DISH = (82.0, 30.0, 2.0)  # 바닥: 길이(x), 폭(y), 두께
DISH_WALL = (1.6, 6.0)  # 벽 두께, 높이
HANGER = (
    3.0,
    5.0,
    98.0,
)  # 걸이 팔: 굵기(x), 폭(y), 걸이 구멍에서 접시 바닥 윗면까지(z): 블록 다섯(90 mm)이 든다


def dish() -> Compound:
    """눈금 접시 (걸이 구멍이 z = 0이고 구멍 축이 x, 접시가 밑). 블록을 길이로 눕혀 얹는다. 걸이 팔은 끝의 양옆에서
    밖으로 나가 접시 양 끝벽으로 내려와, 얹은 블록에 닿지 않는다."""
    lx, ly, t = DISH[0] / 2, DISH[1] / 2, DISH[2]
    wt, wh = DISH_WALL
    top = -HANGER[2]
    out = box(-lx, lx, -ly, ly, top - t, top)
    out += box(-lx, lx, -ly, ly, top, top + wh) - box(
        -lx + wt, lx - wt, -ly + wt, ly - wt, top - 1, top + wh + 1
    )
    g, hw = HANGER[0], HANGER[1] / 2
    tab = TIP[1] / 2 + 0.5  # 끝 양옆 (구멍 축 = 도구 y)
    for s in (1, -1):
        out += box(
            min(s * tab, s * (tab + g)), max(s * tab, s * (tab + g)), -hw, hw, -4.0, 4.0
        )  # 구멍 판
        out += box(
            min(s * tab, s * (lx + g)), max(s * tab, s * (lx + g)), -hw, hw, 1.0, 4.0
        )  # 밖으로
        out += box(
            min(s * lx, s * (lx + g)), max(s * lx, s * (lx + g)), -hw, hw, top - t, 4.0
        )  # 끝벽으로
    out = solid(out - cyl_x(HANG_HOLE[0] / 2, -tab - g - 1, tab + g + 1, 0.0, 0.0))
    return out


def report() -> None:
    for name, leaf in (("무른 것", SOFT), ("단단한 것", STIFF)):
        print(
            f"휘는 손끝 {name}: 판 길이 {leaf:g} mm, 단단함 {stiffness(leaf):.2f} N/mm (셈), "
            f"멈춤턱까지 {STOP:g} mm = {stiffness(leaf) * STOP:.2f} N, 길이 {length(leaf):.1f} mm, "
            f"폭 {2 * layout(leaf)['x_out']:.0f} mm"
        )


if __name__ == "__main__":
    report()
