"""젠가 돌림판 "길 1" 처음 그림 (jenga 갈래 006 다시 그리기의 꼴, 2026-12-15 Fable 검토. 3D로 보이려는 것이고
출력 형상은 아니다: 맞춤, 나사, 출력 방향은 그리지 않았다).

사용자가 12-14에 고른 A(서보는 판 가운데 밑에 혼으로 바로, 보드는 따로, 톱니 없음)를 넓고 낮게 다듬는다.

- 받침: 바닥 지름 140 mm, 높이 30 mm의 낮은 통. 판(지름 120)보다 넓어 보기에도 단단하다 (사용자 12-15 "사람이 보기에
  딱봐도 불안정해 보여서").
- 굴림대 625ZZ 넷: 반지름 45 mm (12-13 설계는 27). 탑 모서리(53 mm) 가까이를 받친다.
- 서보 XL330-M288: 판 가운데 밑에 세워 혼을 위로 (치수는 parts/turntable.py와 같은 OMX 모형 값, 확인 필요).
- 도는 판(흰색) 위에 젠가 상판(검정)을 얹는다: 네모 턱 3 mm가 1층을 감싼다 (사용자 생각 "1층은 살짝 잡아줘야").
  상판은 바꿔 끼운다 (사용자 12-13).
- 보드 OpenRB-150은 작은 상자에 따로 넣어 사용자가 놓고 싶은 곳에 둔다. XL330에 딸려 온 18 cm 선으로 잇는다.

좌표는 돌림판 좌표다: 판 축이 원점, z가 위, 책상이 z = 0.

    uv run python -m horibot_design.parts.turntable_wide
"""

from __future__ import annotations

import itertools
import math

from build123d import Compound, Pos, chamfer

from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import box, cyl_z, rod, solid

# ---- 받침 ----
BASE_R = 70.0
FLOOR_T = 3.0
WALL = (64.0, 67.5)  # 받침 벽 안·바깥 반지름
WALL_TOP = 30.0
# ---- 굴림대 ----
BRG_OD, BRG_W, BRG_ID = 16.0, 5.0, 5.0
ROLLER_R = 45.0
ROLLER_AZ = (45.0, 135.0, 225.0, 315.0)
TRACK_Z = 33.0  # 굴림대 꼭대기 = 도는 판 밑면
ROLLER_Z = TRACK_Z - BRG_OD / 2
# ---- 서보 (OMX 모형 값, parts/turntable.py와 같음) ----
X330_HW = 10.0
X330_NEAR, X330_FAR = 9.5, 24.5
X330_BODY = 23.0
X330_HORN_TOP = 26.0
X330_HORN_R = 8.0
SERVO_SEAT = FLOOR_T + 2.0  # 서보 뒷면이 앉는 높이
HORN_TOP = SERVO_SEAT + X330_HORN_TOP  # 31
# ---- 도는 판과 상판 ----
PLATE_R = 60.0
PLATE_T = 4.0
SKIRT = (58.0, 60.0, 24.0)  # 치마 안·바깥 반지름, 아래 끝 높이
HUB_R = 11.0
TOP_R = 58.0
TOP_T = 4.0
TOWER_Z = TRACK_Z + PLATE_T + TOP_T  # 탑 밑면 (상판 윗면) 41
TRAY_IN = 76.0  # 쟁반 안쪽 (블록 셋 + 1 mm. 실제 너비를 재서 정한다)
TRAY_WALL = 2.5
TRAY_H = 3.0
# ---- 보드 상자 ----
BOX = (78.0, 44.0, 24.0)  # OpenRB-150(약 65 × 32)에 여유
BOX_AT = (-72.0, 62.0)  # 돌림판 좌표의 상자 가운데 (로봇 일하는 면 −y의 반대쪽)


def _ring(r0: float, r1: float, z0: float, z1: float) -> Compound:
    return solid(cyl_z(r1, z0, z1) - cyl_z(r0, z0 - 1, z1 + 1))


def base() -> Compound:
    """받침: 바닥, 벽, 서보 자리, 굴림대 기둥 (흰색)."""
    out = solid(chamfer(cyl_z(BASE_R, 0.0, FLOOR_T).edges().group_by()[-1], 1.2))
    out += _ring(WALL[0], WALL[1], FLOOR_T - 0.5, WALL_TOP)
    out += _ring(WALL[1] - 0.01, BASE_R, FLOOR_T - 0.5, FLOOR_T + 4.0)  # 바닥과 벽 사이 턱
    sx = X330_HW + 2.5
    seat = box(-sx, sx, -X330_NEAR - 2.5, X330_FAR + 2.5, FLOOR_T - 0.5, SERVO_SEAT + 12.0)
    seat -= box(
        -X330_HW - 0.3, X330_HW + 0.3, -X330_NEAR - 0.3, X330_FAR + 0.3, SERVO_SEAT, SERVO_SEAT + 20
    )
    out += seat
    for az in ROLLER_AZ:
        a = math.radians(az)
        c, s = math.cos(a), math.sin(a)
        for side in (-1, 1):  # 굴림대 양옆 기둥 (축이 판 축 쪽을 본다)
            r = ROLLER_R + side * (BRG_W / 2 + 2.0)
            out += solid(rod((r * c, r * s, FLOOR_T - 0.5), (r * c, r * s, ROLLER_Z + 4.0), 3.2))
    # 선이 나가는 홈 (보드 상자 쪽)
    a = math.atan2(BOX_AT[1], BOX_AT[0])
    out = solid(
        out
        - rod(
            (WALL[0] * math.cos(a), WALL[0] * math.sin(a), FLOOR_T + 3.5),
            ((BASE_R + 2) * math.cos(a), (BASE_R + 2) * math.sin(a), FLOOR_T + 3.5),
            2.5,
        )
    )
    return out


def rollers() -> Compound:
    """625ZZ 넷과 축 (쇠)."""
    out = Compound([])
    for az in ROLLER_AZ:
        a = math.radians(az)
        c, s = math.cos(a), math.sin(a)
        r0, r1 = ROLLER_R - BRG_W / 2, ROLLER_R + BRG_W / 2
        out += solid(rod((r0 * c, r0 * s, ROLLER_Z), (r1 * c, r1 * s, ROLLER_Z), BRG_OD / 2))
        a0, a1 = ROLLER_R - BRG_W / 2 - 4.5, ROLLER_R + BRG_W / 2 + 4.5
        out += solid(rod((a0 * c, a0 * s, ROLLER_Z), (a1 * c, a1 * s, ROLLER_Z), 1.5))
    return solid(out)


def servo() -> Compound:
    """XL330-M288 (뒷면이 밑, 혼이 위). 출력축이 판 축이다."""
    body = box(-X330_HW, X330_HW, -X330_NEAR, X330_FAR, SERVO_SEAT, SERVO_SEAT + X330_BODY)
    body = solid(chamfer(body.edges().group_by()[-1], 1.0))
    horn = cyl_z(X330_HORN_R, SERVO_SEAT + X330_BODY, HORN_TOP)
    return solid(body + horn)


def plate() -> Compound:
    """도는 판 (흰색): 굴림대에 얹히는 판, 치마, 혼에 무는 통."""
    out = cyl_z(PLATE_R, TRACK_Z, TRACK_Z + PLATE_T)
    out += _ring(SKIRT[0], SKIRT[1], SKIRT[2], TRACK_Z + 0.01)
    out += cyl_z(HUB_R, HORN_TOP, TRACK_Z + 0.01)
    out -= _ring(
        ROLLER_R - BRG_W / 2 - 0.3, ROLLER_R + BRG_W / 2 + 0.3, TRACK_Z - 1, TRACK_Z + 0.6
    )  # 굴림대 길 홈
    return solid(out)


def top() -> Compound:
    """젠가 상판 (검정, 바꿔 끼움): 둥근 판과 1층을 감싸는 네모 턱."""
    z0 = TRACK_Z + PLATE_T
    out = solid(chamfer(cyl_z(TOP_R, z0, z0 + TOP_T).edges().group_by()[-1], 0.8))
    o, i = TRAY_IN / 2 + TRAY_WALL, TRAY_IN / 2
    wall = box(-o, o, -o, o, TOWER_Z - 0.01, TOWER_Z + TRAY_H) - box(
        -i, i, -i, i, TOWER_Z - 1, TOWER_Z + TRAY_H + 1
    )
    wall = solid(chamfer(solid(wall).edges().group_by()[-1], 0.8))
    return solid(out + wall)


BOX_WALL = 2.0
BOARD_Z = 6.0  # 보드 밑면 (상자 바닥 2 + 기둥 4)


def board_box() -> Compound:
    """보드 상자 (흰색, 책상에 놓음, 위가 트임): 바닥, 벽, 보드 기둥 넷, USB-C 창."""
    x, y = BOX_AT
    hx, hy, h = BOX[0] / 2, BOX[1] / 2, BOX[2]
    out = solid(chamfer(box(x - hx, x + hx, y - hy, y + hy, 0.0, h).edges().group_by()[0], 1.0))
    w = BOX_WALL
    out -= box(x - hx + w, x + hx - w, y - hy + w, y + hy - w, w, h + 1)
    hx2, hy2 = tt.ORB_HOLES[1] / 2, tt.ORB_HOLES[0] / 2
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            out += cyl_z(2.2, w - 0.01, BOARD_Z, x + sx * hx2, y + sy * hy2)
    out -= box(x - hx - 1, x - hx + w + 1, y - 6, y + 6, BOARD_Z - 1.0, BOARD_Z + 8.0)  # USB-C 창
    return solid(out)


def board() -> Compound:
    """OpenRB-150 (parts/turntable.openrb의 OMX STEP 치수 모형)을 상자 기둥 위로 옮긴 것."""
    return solid(
        Pos(BOX_AT[0] - tt.ORB_AT[0], BOX_AT[1] - tt.ORB_AT[1], BOARD_Z - tt.ORB_BOARD_Z)
        * tt.openrb()
    )


def board_lid_ink() -> Compound:
    """상자 위 이름 띠 (그림용)."""
    x, y = BOX_AT
    return box(x - 20, x + 20, y - 4, y + 4, BOX[2], BOX[2] + 0.2)


def cable() -> Compound:
    """서보 선 (18 cm 안): 서보 뒤 → 받침 홈 → 보드 상자."""
    a = math.atan2(BOX_AT[1], BOX_AT[0])
    out_pt = ((BASE_R + 3) * math.cos(a), (BASE_R + 3) * math.sin(a), FLOOR_T + 3.5)
    in_pt = (WALL[0] * math.cos(a), WALL[0] * math.sin(a), FLOOR_T + 3.5)
    pts = [
        (0.0, X330_FAR - 3.0, SERVO_SEAT + 1.0),
        (0.0, X330_FAR + 6.0, FLOOR_T + 3.5),
        in_pt,
        out_pt,
        (BOX_AT[0] + BOX[0] / 2 * 0.3, BOX_AT[1] - BOX[1] / 2 + 2.0, 8.0),
    ]
    out = Compound([])
    for p, q in itertools.pairwise(pts):
        out += solid(rod(p, q, 1.6))
    return solid(out)


def placed() -> list[tuple[str, Compound, str]]:
    """이름, 형상(돌림판 좌표), 색."""
    return [
        ("받침", base(), "white"),
        ("굴림대", rollers(), "steel"),
        ("서보", servo(), "servo"),
        ("도는 판", plate(), "white"),
        ("젠가 상판", top(), "cap"),
        ("보드 상자", board_box(), "white"),
        ("OpenRB-150", board(), "camera"),
        ("서보 선", cable(), "servo"),
    ]


def report() -> None:
    print(
        f"판 윗면(탑 밑면) {TOWER_Z:g} mm, 판 지름 {2 * PLATE_R:g}, 받침 지름 {2 * BASE_R:g}, 굴림대 반지름 {ROLLER_R:g}"
    )
    print(
        f"가로 : 높이 = {2 * BASE_R:g} : {TOWER_Z + TRAY_H:g} = {2 * BASE_R / (TOWER_Z + TRAY_H):.1f} : 1"
    )
    print(
        f"쟁반 대각선 {math.sqrt(2) * (TRAY_IN + 2 * TRAY_WALL):.1f} mm (판 지름 {2 * PLATE_R:g} 안)"
    )
    for name, shape, _ in placed():
        print(f"  {name}: valid {shape.is_valid}, solids {len(shape.solids())}")


if __name__ == "__main__":
    report()
