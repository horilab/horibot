"""셀 카메라 받침: 컴퓨터 책상 모니터의 윗변에 얹어 끼우고, USB 카메라(U20CAM-720P)를 위아래·좌우로 돌려 맞춘다 (0018).

모니터에 얹는 인형처럼 앞 턱과 뒤 다리로 끼우고, 벽에 붙이지 않는다. 기둥 없이 윗변 높이에 둔다 (사용자, 2026-12-02).
부품은 넷이다.

- 집게(seat): 윗변에 얹히는 판, 앞 테두리에 걸치는 턱, 뒤 다리의 경첩 귀 둘. 판 위가 좌우로 도는 자리다.
- 뒤 다리(back_leg): 경첩으로 내려 모니터 뒷면에 대고 M3 × 20 볼트를 조여 잠근다. 뒷면 기울기를 몰라도 맞는다.
- U자 받침(yoke): 밑판이 집게 위에서 M3 × 8 볼트 하나를 축으로 좌우로 돌고, 두 팔이 카메라 판의 양옆을
  M3 × 8 볼트로 잡아 위아래로 돈다 (공식 알루미늄 케이스의 받침과 같은 꼴). 볼트를 풀고 맞춘 뒤 조이면 그 자리에 선다.
- 카메라 판(frame): 이전 프로젝트 OMX 손목 부품의 틀처럼 가운데가 뚫린 네모에 M2 구멍 28 × 28 mm. 아래가 트여 기판
  뒷면의 선 단자와 선이 걸리지 않는다.

좌표는 모니터 기준이다: x는 윗변을 따라 오른쪽 끝(로봇 쪽)이 +, y는 모니터 뒤쪽(앞면이 y = 0), z는 위(윗변이 z = 0).
나사와 너트는 가진 것만 쓴다 (docs/hardware.md: M2 × 10, M2 너트 넷, M3 × 8과 × 20, M3 너트). 볼트가 플라스틱에 조여
들어가는 구멍은 없다: M3 너트 홈은 흰색 시험편과 뽑는 방향이 같은 모양(누워 옆에서 밀어 넣는 홈, 서서 위에서
떨어뜨리는 홈)이고, M2는 시험편이 없어 판 뒷면 너트에 조인다.

    uv run python -m horibot_design.parts.cell_camera
"""

from __future__ import annotations

import functools
from dataclasses import dataclass

from build123d import Compound, Location, Polygon, Pos, RegularPolygon, Rot, extrude

from horibot_design.parts import joint as j
from horibot_design.parts.shapes import (
    box,
    cyl_x,
    cyl_z,
    far_apart,
    nut_trap,
    solid,
    teardrop,
)
from horibot_design.printcheck import (
    LAYER,
    air_wall_lines,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)
from horibot_design.values import load_measured

# ---- 모니터 (잰 값, 2026-12-02 캘리퍼스, 오른쪽 끝 가까이) ----
MON_TOP_T = 20.34  # 맨 위의 앞뒤 두께
MON_BEZEL = 12.92  # 윗변에서 화면이 밝게 시작하는 곳까지 (앞 턱이 이보다 위에 있어야 한다)
# 뒷면은 아래로 갈수록 두꺼워진다: 조금 아래에서 24.51 ~ 24.79를 쟀는데 그 높이는 재지 않았다. 30 mm 아래로 가정해
# 모형을 그린다. 뒤 다리는 경첩이라 실제 기울기가 달라도 맞는다 (back_leg_contact가 닿는 각을 본다)
MON_LOW_T, MON_LOW_Z = 24.65, -30.0
# ---- 카메라 (사용 설명서, 확인함: https://github.com/INNO-MAKER/U20CAM-720P) ----
PCB = 32.0  # 기판 가로 = 세로
PCB_T = 1.6  # 기판 두께 (가정: 흔한 값, OMX 부품의 카메라 모형도 1.6이다)
HOLE_PITCH = (
    28.0  # 나사 구멍 넷의 네모 (OMX 손목 부품 follower_06_pan_Revised.stl의 카메라 모형에서 읽었다)
)
# 렌즈 받침과 렌즈 통 (가정: 사진의 어림. 기판 가운데에 있다고 본다)
LENS_SEAT, LENS_SEAT_H = 14.0, 6.0
LENS_D, LENS_L = 14.0, 16.0
# 선 단자: 기판 뒷면 아래 가장자리에서 뒤에서 볼 때 오른쪽 아래 구멍 옆에 있고, 선이 기판을 따라 아래로 나온다
# (뒷면 사진, 2026-12-02). 크기와 자리는 OMX 부품의 카메라 모형 값이다 (뒤에서 볼 때 가운데에서 오른쪽으로 2.2 ~ 10.7,
# 높이 5.0). 사진의 자리와 맞는다. 판 좌표에서 뒤에서 본 오른쪽은 -x다
CONN_X0, CONN_X1 = -10.7, -2.2
CONN_Y0, CONN_Y1 = -14.5, -10.9
CONN_H = 5.0

# ---- 공차: 젠가 블록과 같은 흰색으로 뽑는다 (사용자, 2026-12-02). 흰색 시험편 값 (data/measured.toml) ----
COLOR = "white"
_FIT = load_measured().fit["pla_basic_white"]


def _need(value: float | None, key: str) -> float:
    if value is None:
        raise ValueError(f"흰색 시험편 값이 없다: {key} (data/measured.toml)")
    return value


M3_FREE = _need(_FIT.m3_hole_mm, "m3_hole_mm") + j.HOLE_SLACK  # 세로 구멍 (3.4)
M3_FREE_H = _need(_FIT.m3_hole_horizontal_mm, "m3_hole_horizontal_mm") + j.HOLE_SLACK  # 가로 (3.4)
# 누워 옆에서 밀려 들어가는 너트 홈 (fit1_nut_slots, 5.6 × 2.8): 좌우 축
NUT_LYING_W = _need(_FIT.m3_nut_slot_width_mm, "m3_nut_slot_width_mm")
NUT_LYING_H = _need(_FIT.m3_nut_slot_height_mm, "m3_nut_slot_height_mm")
# 서서 위에서 떨어뜨리는 너트 홈 (fit1_nut_drops, 5.6 × 2.8: 저절로 내려가고 조여도 안 돈다): 위아래 축, 경첩
NUT_DROP_W = _need(_FIT.m3_nut_drop_width_mm, "m3_nut_drop_width_mm")
NUT_DROP_T = _need(_FIT.m3_nut_drop_thickness_mm, "m3_nut_drop_thickness_mm")
NUT_T = j.NUT_T
GAP = 0.4  # 모니터와 집게 사이
TURN_GAP = 0.3  # 돌아가는 두 부품 사이

# ---- 기판 나사: M2 × 10을 앞에서 기판, 기둥, 판에 넣어 판 뒷면 육각 자리의 M2 너트에 조인다 ----
# 흰색 M2 시험편이 없어 맞춤에 기대지 않는다. 구멍은 밀어 지나가는 크기(M3 세로 시험편에서 나사 지름 + 0.3이 밀어
# 지나갔다, 여기에 HOLE_SLACK)이고, 너트 자리는 손으로 넣는 헐거운 육각이라 너트 모서리(4.62)가 걸려 돌지 않기만 하면 된다
M2_FREE = 2.0 + 0.3 + j.HOLE_SLACK
M2_NUT_AF, M2_NUT_T = 4.0, 1.6  # M2 육각 너트 (ISO 4032의 맞변 거리, 두께)
M2_NUT_SEAT = 4.3  # 판 뒷면 너트 자리의 맞변 거리
M2_NUT_DEPTH = 2.2  # 그 깊이 (층 경계). 위의 살 0.8은 너트와 기둥 사이에 눌리기만 한다
M2_BOLT = 10.0

# ---- 집게 ----
SEAT_W = 30.0  # 윗변을 따라
PLATE_T = 6.0  # 윗변 위 판 두께
LIP_T, LIP_DOWN = (
    2.5,
    9.0,
)  # 앞 턱: 두께, 윗변에서 내려오는 길이 (화면까지 MON_BEZEL - LIP_DOWN 남는다)
EAR_W, EAR_R = 4.0, 4.0  # 경첩 머리 쪽(-x) 귀: 두께, 축 둘레 반지름
# 경첩 너트 쪽(+x) 귀: 안쪽 벽(볼트가 너트를 머리 쪽으로 끌어당겨 붙는다), 떨어뜨리는 홈, 바깥 벽
EAR_IN, EAR_OUT = 1.6, 1.0
EAR_W_NUT = EAR_IN + NUT_DROP_T + EAR_OUT
KNUCKLE_W = 8.0  # 뒤 다리의 폭 (경첩 귀 사이)
AX_Y = MON_TOP_T + GAP + 6.0  # 뒤 다리 경첩 축 (모니터 뒷면 뒤)
AX_Z = -4.5
Y_FRONT = -(GAP + LIP_T)
Y_BACK = AX_Y + EAR_R
PAN_Y = MON_TOP_T / 2  # 좌우로 도는 축 (모니터 두께 가운데)
YOKE_T = 4.0  # U자 받침 밑판 두께
# 좌우 축 볼트(M3 × 8)는 U자 받침 밑판(4 mm)을 지나 판 윗면에서 4 mm 내려간다. 조이면 너트가 지붕(1.6) 밑에
# 붙어 판 윗면에서 1.6 ~ 4.0에 있어 볼트가 너트를 다 지나고, 끝은 너트 홈 바닥(4.4)에서 0.4 위에 선다
PAN_BOLT = 8.0
NUT_ROOF = 1.6
HINGE_BOLT = 20.0

# ---- 뒤 다리 ----
LEG_T, LEG_L = 3.5, 34.0  # 두께, 축에서 끝까지
LEG_FACE = EAR_R  # 축에서 모니터 쪽 면까지 (경첩 원통과 같은 면)

# ---- 카메라 판 (판 좌표: x 가로, y 카메라 위, z 광축 앞) ----
FRAME = PCB + 4.0  # 바깥 네모
FRAME_T = 3.0
WINDOW = 22.0  # 가운데 구멍 (아래로 트였다)
# 기판을 띄우는 기둥: OMX 부품의 기둥(4 × 4 네모)과 같은 폭이라 선 단자 끝과 1.3 mm 떨어진다. 높이는 선 단자(5.0)가
# 판보다 0.8 위에 뜨고, M2 × 10 끝이 너트를 다 지나는 값이다
BOSS_R, BOSS_H = 2.0, 5.8
PCB_Z = FRAME_T + BOSS_H  # 기판 뒷면
# 옆 돋움: 안쪽 벽, 위아래 볼트의 너트가 서서 위(판 앞쪽, 뽑을 때 위)에서 떨어지는 홈, 볼트가 지나는 바깥 벽
# (볼트가 너트를 바깥으로 끌어당겨 붙는다)
LUG_IN, LUG_OUT = 1.0, 1.6
LUG_X0 = PCB / 2 + 0.5  # 기판 밖에서 시작한다
LUG_X1 = LUG_X0 + LUG_IN + NUT_DROP_T + LUG_OUT
LUG_HALF, LUG_H = 4.0, 8.0
TILT_ZF = LUG_H / 2  # 위아래 축 (판 좌표 z)
TILT_BOLT = 8.0

# ---- U자 받침 (받침 좌표: 좌우 축이 z축, 위아래 축이 x축, 위아래 0°에서 카메라가 -y를 본다) ----
ARM_T, ARM_D = 3.5, 10.0
ARM_X0 = LUG_X1 + TURN_GAP
# 카메라(팔)를 좌우 축에서 앞(-y)으로 비킨 거리. 좌우 볼트 머리 위가 비어 L자 렌치(짧은 쪽 20 mm)가 세로로 들어간다:
# 위아래 0°에서 카메라 판 뒷면이 볼트 축에서 CAM_OFF - TILT_ZF = 10 mm 앞이다
CAM_OFF = 14.0
PAN_R = 7.0  # 좌우 축 둘레의 밑판 (집게 윗면에 앉는 곳)
TILT_Z = YOKE_T + FRAME / 2 + 12.0  # 위아래 축 높이: 기판 아래 가장자리 밑에 선이 꺾일 자리 12 mm

# ---- 게이지 기둥: 정밀도 재기 날(0012)에 받침을 모니터에서 들어 이 기둥 위에 끼우고, 다이얼 게이지 눈금판을 옆에서
# 찍는다. 기둥 좌표는 모니터와 같다 (윗면 z = 0, 집게의 턱이 걸리는 앞면 y = 0, 두께 MON_TOP_T). 책상 위의 자리와
# 높이는 studies/precision.py가 정하고 본다 ----
TOWER_W = 30.0  # 윗부분의 집게 폭 방향 (x)
TOWER_TOP_H = 50.0  # 윗부분 높이: 집게 턱(9 mm)과 뒤 다리 끝(윗면에서 40 mm)이 닿는 곳
TOWER_NECK_W = 16.0  # 그 밑 기둥의 폭 (x). 두께(y)는 윗부분과 같다. 넓어지는 곳은 45° 비탈이라 받침 없이 뽑힌다
# 책상에서 윗면까지: 카메라 광축(윗면 + PLATE_T + TILT_Z, 위아래 0°)이 눈금판 가운데 높이에 온다 (studies/precision.py가
# 본다). 층 두께(0.2)의 배수라 윗면이 층 경계에 온다
TOWER_H = 179.6
TOWER_FOOT_T = 6.0  # 발 두께
TOWER_EDGE = (
    40.0  # 기둥 가운데에서 책상 앞 가장자리까지 (-x 쪽). 발이 가장자리까지 와서 클램프가 문다
)
# 발: 가장자리(-x)에서 기둥 뒤까지, 뒷면 쪽(+y)으로 넓게. 클램프는 기둥 뒷면에서 떨어진 발을 문다
# (클램프 턱이 가장자리에서 35 mm 안쪽까지 오고 폭이 30 mm쯤이라 기둥과 15 mm 뜬다)
TOWER_FOOT_X = (-TOWER_EDGE, 18.0)
TOWER_FOOT_Y = (-5.0, MON_TOP_T + 45.0)
TOWER_CLAMP_PAD = (
    -TOWER_EDGE + 20.0,
    MON_TOP_T + 30.0,
)  # 클램프 패드 자리 (x, y): 가장자리에서 20 mm

PROVISIONAL = (
    "MON_LOW_T",
    "MON_LOW_Z",
    "PCB_T",
    "LENS_SEAT",
    "LENS_SEAT_H",
    "LENS_D",
    "LENS_L",
)

LABELS = {
    "cell_cam_seat": "셀 카메라 모니터 집게",
    "cell_cam_leg": "셀 카메라 집게 뒤 다리",
    "cell_cam_yoke": "셀 카메라 U자 받침",
    "cell_cam_frame": "셀 카메라 판",
    "cell_cam_tower": "셀 카메라 게이지 기둥",
}


def pan_socket(top: tuple[float, float, float]) -> Compound:
    """좌우로 도는 볼트(M3 × 8)가 들어갈 구멍과 누워 옆(-x)에서 밀려 들어가는 너트 홈. top은 판 윗면의 축 자리.

    구멍은 지붕에만 낸다 (홈 너머로 내면 홈 위 다리 층에 구멍 벽이 공중에 뜬다). 집게는 판 윗면을 바닥에 두고 뽑아
    지붕이 바닥 쪽이다.
    """
    x, y, z = top
    roof = z - NUT_ROOF
    nut_bottom = roof - NUT_LYING_H
    cut = cyl_z(M3_FREE / 2, roof - 0.01, z + 0.01, x=x, y=y)
    cut += nut_trap(
        (x, y, nut_bottom + NUT_LYING_H / 2),
        (0.0, 0.0, 1.0),
        (-1.0, 0.0, 0.0),
        20.0,
        NUT_LYING_W,
        NUT_LYING_H,
    )
    return solid(cut)


def m2_nut_seat(x: float, y: float) -> Compound:
    """카메라 판 뒷면(z = 0, 뽑을 때 바닥)의 M2 너트 자리와 그 위로 기둥 끝까지 가는 구멍 (판 좌표).

    맞변이 ±x를 보게 둬 창 가장자리까지 살이 남는다. 자리의 천장은 허공에 뽑히므로 천장 첫 층은 구멍 폭의 긴 구멍이
    맞변을 0.6씩 넘어 살 위에서 돌고, 둘째 층은 구멍 폭의 네모다 (shapes.slot_ceiling과 같은 수). 둥근 구멍은 그 위부터다.
    """
    hexagon = extrude(
        RegularPolygon(M2_NUT_SEAT / 2, 6, major_radius=False, rotation=30),
        amount=M2_NUT_DEPTH + 0.01,
    )
    cut = Pos(x, y, -0.01) * hexagon
    hw, half, roof = M2_FREE / 2, M2_NUT_SEAT / 2 + 0.6, M2_NUT_DEPTH
    cut += box(x - half, x + half, y - hw, y + hw, roof - 0.01, roof + LAYER)
    cut += box(x - hw, x + hw, y - hw, y + hw, roof + LAYER - 0.01, roof + 2 * LAYER)
    cut += cyl_z(M2_FREE / 2, roof + 2 * LAYER - 0.01, PCB_Z + 0.01, x=x, y=y)
    return solid(cut)


@functools.cache
def seat() -> Compound:
    """집게 (모니터 좌표, 가운데가 x = 0)."""
    w = SEAT_W / 2
    body = box(-w, w, Y_FRONT, Y_BACK, 0.0, PLATE_T)
    body += box(-w, w, Y_FRONT, -GAP, -LIP_DOWN, 0.0)
    head_in, nut_in = -(KNUCKLE_W / 2 + TURN_GAP), KNUCKLE_W / 2 + TURN_GAP  # 두 귀의 안쪽 면
    left, right = head_in - EAR_W, nut_in + EAR_W_NUT
    for x0, x1 in ((left, head_in), (nut_in, right)):
        body += box(x0, x1, AX_Y - EAR_R, Y_BACK, AX_Z, 0.0)
        body += cyl_x(EAR_R, x0, x1, y=AX_Y, z=AX_Z)
    # 경첩 볼트는 -x 귀 바깥에서 넣는다. 거꾸로 뽑아서(판 윗면이 바닥) 지붕이 -z 쪽이다
    body -= teardrop(
        (left - 1.0, AX_Y, AX_Z), (1.0, 0.0, 0.0), right - left + 2.0, M3_FREE_H, (0.0, 0.0, -1.0)
    )
    # 너트는 +x 귀의 홈에 서서 귀 아래 끝(뽑을 때 위)에서 떨어뜨려 넣는다
    body -= nut_trap(
        (nut_in + EAR_IN + NUT_DROP_T / 2, AX_Y, AX_Z),
        (1.0, 0.0, 0.0),
        (0.0, 0.0, -1.0),
        EAR_R + 1.0,
        NUT_DROP_W,
        NUT_DROP_T,
    )
    body -= pan_socket((0.0, PAN_Y, PLATE_T))
    return solid(body)


@functools.cache
def back_leg(angle: float = 0.0) -> Compound:
    """뒤 다리 (모니터 좌표). angle은 경첩 각 [°]: 0이면 곧게 내려오고, +면 끝이 모니터에서 멀어진다."""
    kw = KNUCKLE_W / 2
    leg = cyl_x(EAR_R, -kw, kw)
    leg += box(-kw, kw, -LEG_FACE, -LEG_FACE + LEG_T, -LEG_L, 0.0)
    leg += cyl_x(LEG_T / 2, -kw, kw, y=-LEG_FACE + LEG_T / 2, z=-LEG_L)  # 둥근 끝 (뒷면에 닿는 곳)
    leg -= cyl_x(M3_FREE / 2, -kw - 1.0, kw + 1.0)
    return solid(Pos(0.0, AX_Y, AX_Z) * (Rot(angle, 0, 0) * leg))


@functools.cache
def yoke() -> Compound:
    """U자 받침 (받침 좌표: 좌우 축이 z축, 밑판 바닥이 z = 0, 팔은 축에서 앞(-y)으로 CAM_OFF)."""
    xo = ARM_X0 + ARM_T
    yc = -CAM_OFF
    body = box(-xo, xo, yc - ARM_D / 2, yc + ARM_D / 2, 0.0, YOKE_T)
    body += box(-PAN_R, PAN_R, yc, 0.0, 0.0, YOKE_T)
    body += cyl_z(PAN_R, 0.0, YOKE_T)
    for x0 in (-xo, ARM_X0):
        body += box(x0, x0 + ARM_T, yc - ARM_D / 2, yc + ARM_D / 2, 0.0, TILT_Z)
        body += cyl_x(ARM_D / 2, x0, x0 + ARM_T, y=yc, z=TILT_Z)
        # 위아래 볼트(M3 × 8)가 팔을 지나 카메라 판 돋움 속 너트로 간다. 바로 세워 뽑아 지붕이 +z다
        body -= teardrop(
            (x0 - 0.5, yc, TILT_Z), (1.0, 0.0, 0.0), ARM_T + 1.0, M3_FREE_H, (0.0, 0.0, 1.0)
        )
    body -= cyl_z(M3_FREE / 2, -0.01, YOKE_T + 0.01)
    return solid(body)


@functools.cache
def frame() -> Compound:
    """카메라 판 (판 좌표: 판 뒷면이 z = 0, 광축이 +z, 카메라 위가 +y)."""
    h = FRAME / 2
    win = WINDOW / 2
    plate = box(-h, h, -h, h, 0.0, FRAME_T) - box(-win, win, -h - 1.0, win, -1.0, FRAME_T + 1.0)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            plate += cyl_z(
                BOSS_R, FRAME_T - 0.01, PCB_Z, x=sx * HOLE_PITCH / 2, y=sy * HOLE_PITCH / 2
            )
        x0, x1 = (LUG_X0, LUG_X1) if sx > 0 else (-LUG_X1, -LUG_X0)
        plate += box(x0, x1, -LUG_HALF, LUG_HALF, 0.0, LUG_H)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            plate -= m2_nut_seat(sx * HOLE_PITCH / 2, sy * HOLE_PITCH / 2)
        # 위아래 볼트는 바깥 벽을 지나 홈 속 너트로 간다. 너트는 판 앞쪽(+z, 뽑을 때 위)에서 떨어뜨린다
        plate -= nut_trap(
            (sx * (LUG_X0 + LUG_IN + NUT_DROP_T / 2), 0.0, TILT_ZF),
            (sx, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            LUG_H - TILT_ZF + 1.0,
            NUT_DROP_W,
            NUT_DROP_T,
        )
        plate -= teardrop(
            (sx * (LUG_X1 + 0.01), 0.0, TILT_ZF),
            (-sx, 0.0, 0.0),
            LUG_OUT + 0.5,
            M3_FREE_H,
            (0.0, 0.0, 1.0),
        )
    return solid(plate)


@functools.cache
def gauge_tower() -> Compound:
    """게이지 기둥 (기둥 좌표). 기둥 전체가 모니터 윗변과 같은 두께라 집게가 그대로 끼고, 뒤 다리가 뒷면에 닿는다.
    윗부분만 집게 폭이고 그 밑은 가는 기둥이다 (무게와 출력 시간을 줄인다)."""
    w, n = TOWER_W / 2, TOWER_NECK_W / 2
    z_foot, z_top = -TOWER_H + TOWER_FOOT_T, -TOWER_TOP_H
    z_neck = z_top - (w - n)  # 45° 비탈이 시작하는 곳
    # (x, z) 윤곽을 y로 민다
    outline = [
        (-n, z_foot),
        (n, z_foot),
        (n, z_neck),
        (w, z_top),
        (w, 0.0),
        (-w, 0.0),
        (-w, z_top),
        (-n, z_neck),
    ]
    column = extrude(Polygon(*outline, align=None), amount=MON_TOP_T)
    body = Pos(0.0, MON_TOP_T, 0.0) * (Rot(90, 0, 0) * column)
    body += box(*TOWER_FOOT_X, *TOWER_FOOT_Y, -TOWER_H, z_foot)
    return solid(body)


@functools.cache
def connector() -> Compound:
    """기판 뒷면의 선 단자 (판 좌표)."""
    return box(CONN_X0, CONN_X1, CONN_Y0, CONN_Y1, PCB_Z - CONN_H, PCB_Z)


@functools.cache
def camera() -> Compound:
    """카메라 모형 (판 좌표). 기판, 렌즈 받침과 통, 뒷면 선 단자."""
    p = PCB / 2
    cam = box(-p, p, -p, p, PCB_Z, PCB_Z + PCB_T)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cam -= cyl_z(
                1.1,
                PCB_Z - 0.01,
                PCB_Z + PCB_T + 0.01,
                x=sx * HOLE_PITCH / 2,
                y=sy * HOLE_PITCH / 2,
            )
    top = PCB_Z + PCB_T
    s = LENS_SEAT / 2
    cam += box(-s, s, -s, s, top, top + LENS_SEAT_H)
    cam += cyl_z(LENS_D / 2, top + LENS_SEAT_H, top + LENS_SEAT_H + LENS_L)
    cam += connector()
    return solid(cam)


def hex_nut(af: float, t: float, hole: float, rotation: float = 0.0) -> Compound:
    """육각 너트 모형 (가운데가 원점, 축이 z). rotation 0이면 모서리가 ±x를 본다."""
    body = extrude(
        RegularPolygon(af / 2, 6, major_radius=False, rotation=rotation), amount=t / 2, both=True
    )
    return solid(body - cyl_z(hole / 2, -t, t))


@functools.cache
def nuts() -> dict[str, Compound]:
    """조인 자리의 너트 모형 (그림용, 볼트가 머리 쪽으로 끌어당겨 홈 벽에 붙은 자리).

    pan(좌우 축)과 hinge(경첩)는 집게 좌표, tilt(위아래 축 둘)와 m2(기판 넷)는 판 좌표다.
    """
    m3 = hex_nut(5.5, NUT_T, 3.0)
    standing = Rot(0, 90, 0) * m3  # 축이 x, 모서리가 ±z (떨어뜨리는 홈)
    nut_in = KNUCKLE_W / 2 + TURN_GAP + EAR_IN
    tilt_x = LUG_X1 - LUG_OUT - NUT_T / 2
    m2 = hex_nut(M2_NUT_AF, M2_NUT_T, 2.0, rotation=30)
    p = HOLE_PITCH / 2
    return {
        "pan": solid(Pos(0.0, PAN_Y, PLATE_T - NUT_ROOF - NUT_T / 2) * m3),
        "hinge": solid(Pos(nut_in + NUT_T / 2, AX_Y, AX_Z) * standing),
        "tilt": solid(Pos(tilt_x, 0.0, TILT_ZF) * standing + Pos(-tilt_x, 0.0, TILT_ZF) * standing),
        "m2": solid(
            Compound(
                [
                    Pos(sx * p, sy * p, M2_NUT_DEPTH - M2_NUT_T / 2) * m2
                    for sx in (-1.0, 1.0)
                    for sy in (-1.0, 1.0)
                ]
            )
        ),
    }


@functools.cache
def monitor(length: float = 200.0) -> Compound:
    """모니터 윗부분 모형 (오른쪽 끝이 x = 0, 왼쪽으로 length). 뒷면 기울기는 가정이다."""
    slope = (MON_LOW_T - MON_TOP_T) / -MON_LOW_Z
    depth = 80.0
    # (y, z) 단면을 반시계 방향으로 준다
    pts = [(0.0, -depth), (MON_TOP_T + slope * depth, -depth), (MON_TOP_T, 0.0), (0.0, 0.0)]
    prism = extrude(Polygon(*pts, align=None), amount=length)
    # 단면의 (x, y)가 (y, z)로, 민 방향 z가 x로 가게 돌린다
    return solid(Pos(-length, 0.0, 0.0) * (Rot(0, 0, 90) * (Rot(90, 0, 0) * prism)))


@dataclass(frozen=True)
class Pose:
    """어떻게 놓였나: 좌우 [°] (0이면 카메라가 모니터 앞(-y)을 본다), 위아래 [°] (+면 숙인다), 뒤 다리 [°]."""

    pan: float = 70.0
    tilt: float = 10.0
    leg: float = 0.0
    x: float = -25.0  # 집게 가운데 (모니터 오른쪽 끝에서 왼쪽으로 25 mm)


def head_location(p: Pose) -> Location:
    """받침 좌표 → 모니터 좌표."""
    return Location(Pos(p.x, PAN_Y, PLATE_T) * Rot(0, 0, p.pan))


def frame_location(p: Pose) -> Location:
    """판 좌표 → 받침 좌표: 위아래 축이 판의 (0, 0, TILT_ZF)에서 받침의 (0, -CAM_OFF, TILT_Z)로, 광축이 -y."""
    return Location(Pos(0.0, -CAM_OFF, TILT_Z) * Rot(90 + p.tilt, 0, 0) * Pos(0.0, 0.0, -TILT_ZF))


@dataclass(frozen=True)
class Placed:
    name: str
    shape: Compound
    printed: bool


def assembly(p: Pose | None = None) -> list[Placed]:
    p = p or Pose()
    head = head_location(p)
    fl = frame_location(p)
    n = nuts()
    return [
        Placed("모니터", Pos(p.x + 25.0, 0.0, 0.0) * monitor(), False),
        Placed("집게", Pos(p.x, 0.0, 0.0) * seat(), True),
        Placed("집게 너트", Pos(p.x, 0.0, 0.0) * solid(n["pan"] + n["hinge"]), False),
        Placed("뒤 다리", Pos(p.x, 0.0, 0.0) * back_leg(p.leg), True),
        Placed("U자 받침", head * yoke(), True),
        Placed("카메라 판", head * (fl * frame()), True),
        Placed("판 너트", head * (fl * solid(n["tilt"] + n["m2"])), False),
        Placed("카메라", head * (fl * camera()), False),
    ]


MOVES_WITH_TILT = ("카메라 판", "판 너트", "카메라")


def _touch(a: Compound, b: Compound) -> bool:
    return not far_apart(a, b, 0.0) and a.distance_to(b) < 1e-6


def overlaps(parts: list[Placed], tol: float = 0.05) -> dict[tuple[str, str], float]:
    """겹친 부피 [mm³] (tol 넘는 것만)."""
    out: dict[tuple[str, str], float] = {}
    for i, a in enumerate(parts):
        for b in parts[i + 1 :]:
            if not _touch(a.shape, b.shape):
                continue
            v = solid(a.shape & b.shape).volume
            if v > tol:
                out[(a.name, b.name)] = v
    return out


def back_leg_contact(step: float = 0.5, against: Compound | None = None) -> tuple[float, float]:
    """뒤 다리를 뒤(+)에서 모니터(against를 주면 그것, 예: 게이지 기둥) 쪽으로 내릴 때 처음 닿기 바로 전의 각 [°]과
    그때 다리 끝 높이 (윗변에서, mm)."""
    target = against if against is not None else Pos(100.0, 0.0, 0.0) * monitor()
    angle = 40.0
    while angle > -40.0:
        if back_leg(angle - step).distance_to(target) < 1e-3:
            return angle, back_leg(angle).bounding_box().min.Z
        angle -= step
    raise ValueError("뒤 다리가 뒷면에 닿지 않는다")


def tilt_range(p: Pose, step: float = 5.0) -> tuple[float, float]:
    """카메라 판과 함께 도는 것이 다른 것에 닿지 않는 위아래 각의 범위 [°] (-90 ~ 90에서, step 간격)."""

    def free(t: float) -> bool:
        parts = assembly(Pose(p.pan, t, p.leg, p.x))
        moved = [q for q in parts if q.name in MOVES_WITH_TILT]
        fixed = [q for q in parts if q.name not in MOVES_WITH_TILT]
        return not any(_touch(a.shape, b.shape) for a in moved for b in fixed)

    lo = 0.0
    while lo - step >= -90.0 and free(lo - step):
        lo -= step
    hi = 0.0
    while hi + step <= 90.0 and free(hi + step):
        hi += step
    return lo, hi


def bolt_past_nut() -> dict[str, float]:
    """볼트 끝이 너트의 먼 면을 지나는 길이 [mm] (조여서 너트가 볼트 머리 쪽 홈 벽에 붙었을 때). 0 이상이어야 한다."""
    return {
        "기판 M2 × 10": (M2_NUT_DEPTH - M2_NUT_T) - (PCB_Z + PCB_T - M2_BOLT),
        "좌우 M3 × 8": PAN_BOLT - (YOKE_T + NUT_ROOF + NUT_T),
        "위아래 M3 × 8": TILT_BOLT - (ARM_T + TURN_GAP + LUG_OUT + NUT_T),
        "경첩 M3 × 20": HINGE_BOLT - (EAR_W + 2 * TURN_GAP + KNUCKLE_W + EAR_IN + NUT_T),
    }


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str]]:
    return {
        # 판 윗면(U자 받침이 도는 면)을 바닥에: 턱과 귀가 위로 선다
        "cell_cam_seat": (seat(), (0.0, 0.0, -1.0), COLOR, "strength"),
        # 옆면을 바닥에: 경첩 구멍이 세로라 둥글고, 층이 다리를 따라 놓여 굽힘에 강하다
        "cell_cam_leg": (back_leg(), (1.0, 0.0, 0.0), COLOR, "strength"),
        # 밑판을 바닥에: 밑판 바닥이 좌우로 도는 면이다
        "cell_cam_yoke": (yoke(), (0.0, 0.0, 1.0), COLOR, "strength"),
        # 판 뒷면을 바닥에
        "cell_cam_frame": (frame(), (0.0, 0.0, 1.0), COLOR, "strength"),
        # 발을 바닥에 세워서: 윗면이 마지막 층이라 평평하다
        "cell_cam_tower": (gauge_tower(), (0.0, 0.0, 1.0), COLOR, "strength"),
    }


def report() -> None:
    print(
        f"모니터: 맨 위 두께 {MON_TOP_T}, 앞 테두리 {MON_BEZEL} (잰 값). 앞 턱 아래 끝에서 화면까지 "
        f"{MON_BEZEL - LIP_DOWN:.2f} mm"
    )
    print(f"임시 값: {', '.join(PROVISIONAL)}")
    angle, low = back_leg_contact()
    print(
        f"뒤 다리: {angle:.1f}°에서 모니터 뒷면에 닿는다 (가정한 기울기에서, 다리 끝 높이 {low:.1f} mm)"
    )
    t_angle, _ = back_leg_contact(against=gauge_tower())
    t_hits = overlaps(
        [
            Placed("게이지 기둥", gauge_tower(), True),
            Placed("집게", seat(), True),
            Placed("뒤 다리", back_leg(t_angle), True),
        ]
    )
    print(
        f"게이지 기둥: 뒤 다리가 {t_angle:.1f}°에서 기둥 뒷면에 닿는다, 집게·다리와 겹침 "
        + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in t_hits.items()) or "없음")
    )
    p = Pose(leg=angle)
    parts = assembly(p)
    hits = overlaps(parts)
    cam = next(q for q in parts if q.name == "카메라").shape.bounding_box()
    lo, hi = tilt_range(p)
    print(
        f"렌즈 높이 윗변에서 약 {cam.center().Z:.0f} mm, 위아래로 돌 수 있는 범위 {lo:.0f} ~ {hi:.0f}° "
        "(5° 간격, +가 숙임)"
    )
    print(
        "겹침 [mm³]: " + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
    print(f"선 단자와 카메라 판 사이: {connector().distance_to(frame()):.2f} mm")
    print(
        "볼트 끝이 너트를 지나는 길이 [mm]: "
        + ", ".join(f"{k} {v:.1f}" for k, v in bolt_past_nut().items())
    )
    print("\n뽑는 부품")
    for name, (shape, up, color, preset) in printed().items():
        size = shape.bounding_box().size
        over = overhangs(shape, up)
        print(
            f"  {name:15s} {color:5s} {size.X:6.1f} × {size.Y:6.1f} × {size.Z:6.1f} mm  "
            f"{printed_mass_g(shape, up, preset):5.1f} g  걸침 {over.total:5.0f} mm² (거의 수평 {over.flat:.0f})"
        )
    print("\n".join(air_wall_lines(printed())))
    mid = {n: mid_layer_levels(s, up) for n, (s, up, _c, _p) in printed().items()}
    print(
        "층 가운데에 걸친 수평면 [mm]: "
        + (", ".join(f"{n} {v}" for n, v in mid.items() if v) or "없음")
    )


if __name__ == "__main__":
    report()
