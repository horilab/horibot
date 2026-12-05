"""어깨 관절(J2, ST-3120, 서보 ID 2)의 부품 (0029의 "어깨 관절").

STS 관절(parts/joint.py)과 같은 짜임이고, 다른 점은 이렇다:
- 베어링은 6808이고, 혼 볼트는 여덟이다 (혼 FT110M의 M3 나사 구멍, 지름 24 원).
- 혼은 얇은 테(두께 2.5)의 가운데가 솟아 있고 그 위로 가운데 나사 머리가 더 나온다. 허브 판은 테에만 앉고
  가운데가 뚫려 있어 돋움이 그 속에 든다. 나사 머리는 출력 원판 저널 끝의 자리에 든다.
- 누름 틀의 다리와 벽 나사는 서보 앞면과 베어링 사이에 있다. 서보 옆을 지나지 않는다.
- 서보 받침은 뒷면 M2.5 여섯에 달고 벽 나사 셋으로 잠근다. 커넥터가 옆면에 있어 뒷면에는 선이 없다.
  뒷면 가운데에는 보스 대신 베어링(헛도는 뒷면 혼을 받치던 것)이 꽉 끼어 남아 있어, 받침 판이 그 둘레를 비킨다.
- 집의 목은 J1 몸통이다. 옆면 커넥터의 플러그와 선이 들어가게 목이 원통만큼 넓고, 서보 먼 끝은 목 속의
  받침 턱 둘이 옆에서 잡는다 (서보가 미는 토크의 뒷받침). 돌림판에 앉는 바닥판까지 더한 J1 몸통은
  parts/base.py가 그린다.

좌표(mm): x는 출력축에서 서보의 가까운 끝 쪽(+15.9), y는 출력축 방향(혼 쪽이 +), z = x × y.
원점은 출력축 위, 몸체 두께(실측 48.07)의 가운데다. 서보 먼 끝(-x)이 아래(J1 쪽)를 본다.
방위각은 x-z 평면에서 +x가 0°, +z가 90°다.

서보 치수: 두께, 혼의 높이 셋, 뒷면 베어링, 꽂은 플러그의 자리는 잰 값이다 (2026-11-15, data/measured.toml).
몸체 단면(65 × 30), 축 자리, 뒷면 구멍 자리는 공식 도면 값이다 (2026-11-20에 재서 0.3 mm 안에서 맞는 것을 봤다).
재지 않은 값은 가정이고 ASSUMED에 모은다.
뽑기 전에 재서 숫자를 바꾼다 (형상은 그 숫자를 따라간다).

조립 순서: 베어링(열린 뒤 끝에서 64 mm 안이라 미는 도구로) → 누름 틀(옆 홈에 너트 셋을 먼저 넣는다)과 앞줄 벽 나사 셋 → 출력 원판(귀의 머리 자리 막을
뚫고 밑면의 너트 여섯과 멈춤 기둥을 먼저 단다, 앞에서)과 허브 판(뒤에서) → 선을 꽂고 받침을 단 서보(옆 홈에 너트
셋을 먼저 넣는다) → 혼 볼트 여덟 → 뒷줄 벽 나사 셋(서보 잠금) → 뒷덮개 → 위팔.
옆면 커넥터는 집 속에서 꽂을 수 없다 (옆 틈 9.5 mm, 플러그 9.6 mm). 서보를 넣기 전에 꽂는다.

    uv run python -m horibot_design.parts.shoulder
"""

from __future__ import annotations

import math

from build123d import Compound, Cone, Location, Pos, Rot

from horibot_design.parts import joint as j
from horibot_design.parts.shapes import (
    Point,
    box,
    comb_ceiling,
    cyl_x,
    cyl_y,
    cyl_z,
    far_apart,
    nut_trap,
    slot_ceiling,
    solid,
)
from horibot_design.printcheck import (
    LAYER,
    air_wall_lines,
    layer_snap,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)
from horibot_design.values import load_measured

_MEASURED = load_measured()
_BODY = _MEASURED.servo_body["ST-3120"]
_WHITE = _MEASURED.fit["pla_basic_white"]
_BLACK = _MEASURED.fit["pla_basic_black"]


def _need(value: float | None) -> float:
    if value is None:
        raise ValueError("어깨에 쓸 실측 값이 없다 (data/measured.toml)")
    return value


assert _MEASURED.servo_plug is not None
_PLUG = _MEASURED.servo_plug

# ---- 서보 ST-3120 (단면과 축 자리는 공식 도면, 높이는 실측) ----
NEAR, FAR = 15.9, 49.1
HW = 15.0  # 반폭(z)
HT = _BODY.far_thickness_mm / 2  # 반두께(y): 잰 두께 48.07의 반
COLLAR_R, COLLAR_TOP = 8.5, HT + 0.9  # 출력축 둘레 턱
HORN_R, HORN_T, HUB_R = 14.95, 2.5, 7.0  # 혼 FT110M: 얇은 테와 그 밑의 허브
HORN_TOP = _BODY.horn_to_back_mm - HT  # 혼 테의 윗면 (앞면에서 8.42. 도면의 9.9보다 1.5 낮다)
# 테의 윗면 위로: 가운데 돋움 2.12, 가운데 나사 머리 3.84 (뒷면 보스 끝에서 잰 값에서 보스 높이를 뺀다)
HORN_BOSS_H = _need(_BODY.horn_boss_to_back_mm) - _BODY.horn_to_back_mm
HORN_HEAD_H = (
    _need(_BODY.horn_screw_to_back_boss_mm) - _need(_BODY.back_boss_mm) - _BODY.horn_to_back_mm
)
HORN_BOSS_R = _need(_BODY.horn_boss_diameter_mm) / 2  # 가운데 돋움의 반지름 (지름 13.94)
HORN_HEAD_R = _need(_BODY.horn_screw_head_diameter_mm) / 2  # 가운데 나사 머리의 반지름 (지름 5.36)
# 뒷면 가운데: 보스에 꽉 끼어 남은 베어링 (바깥 지름 11.17, 면이 뒷면에서 4.24)
BOSS_R = _need(_BODY.back_bearing_diameter_mm) / 2
BOSS_TIP = -HT - _need(_BODY.back_boss_mm)
BACK_HOLES = (
    (12.9, 12.0),
    (12.9, -12.0),
    (-22.1, 12.0),
    (-22.1, -12.0),
    (-46.1, 12.0),
    (-46.1, -12.0),
)  # 뒷면 M2.5 (x, z) (도면)
# 옆면(z = ±15) 커넥터에 꽂은 플러그 (5264 3핀: 폭 9.01이 x, 두께 4.75가 y다). 먼 쪽 면이 축에서 17.69,
# 앞쪽 면이 뒷면에서 8.94다
_PLUG_X0 = NEAR - _need(_BODY.side_plug_far_mm)
_PLUG_Y1 = -HT + _need(_BODY.side_plug_front_mm)
CONN_X = (_PLUG_X0, _PLUG_X0 + _PLUG.width_mm)
CONN_Y = (_PLUG_Y1 - _PLUG.thickness_mm, _PLUG_Y1)
PLUG_OUT = _need(_BODY.side_plug_out_mm)  # 꽂은 플러그가 옆면에서 나온 길이 (2.74)
WIRE_OUT = _need(
    _BODY.side_wire_out_mm
)  # 플러그 끝에서 꺾여 몸체를 따라 눕힌 선의 바깥, 옆면에서 (8.68)

# ---- 공차 (공차 시험편 값: data/measured.toml. 집은 흰색, 속 부품은 검정이다) ----
BEARING_BORE = _need(
    _WHITE.bearing_6808_bore_mm
)  # 흰색, 6808 바깥 링 자리 (52.3: 손끝 둘로 가볍게)
# 베어링이 자리까지 지나가는 구멍과 속 부품이 드나드는 구멍: STS 관절처럼 자리보다 0.2 넓다
BEARING_ENTRY = BEARING_BORE + 0.2
JOURNAL_D = _need(_BLACK.bearing_6808_shaft_mm)  # 검정, 안쪽 링 속 저널 (40.1)
# M2.5 볼트가 지나가는 구멍 (검정 세로 구멍). 줄어듦 0.3에 자리 오차 몫 0.3을 더했다: 뒷면 구멍 여섯의 자리가
# 도면 값이라 M3 구멍(0.1)보다 넉넉히 둔다. 머리(지름 4.5쯤)는 구멍 둘레에 0.7 폭으로 앉는다
M25_FREE = 3.1
M25_HEAD = 2.0  # M2.5 둥근머리의 높이
# 재지 않아 가정으로 둔 값. 뽑기 전에 재서 바꾼다 (docs/status.md의 사용자 순서). 2026-11-20에 모두 쟀다:
# BACK_HOLES와 몸체 단면은 도면 값과 0.3 mm 안에서 맞아 도면 값을 그대로 쓴다 (data/measured.toml)
ASSUMED: tuple[str, ...] = (
    "6808 바깥 링의 안쪽 지름 (PUSH_LAND 49.05: 잰 6806의 39.05와 단면이 같다고 보고 옮긴 값. 베어링 미는 도구가 쓴다)",
)
PROVISIONAL = ASSUMED  # 다른 부품 모듈과 같은 이름

# ---- 베어링과 축 방향 쌓임 ----
BRG_D, BRG_OD, BRG_B = 40.0, 52.0, 7.0
SEAT = HORN_TOP  # 허브 판이 혼 테의 윗면에 앉는 높이
# 허브 판 돋움이 혼 테에 닿는 고리. 안쪽은 혼 가운데 돋움을 0.5 비키고(검정 세로 구멍은 지름이 0.3쯤 준다),
# 판도 그 반지름까지 뚫려 있다
SEAT_R0, SEAT_R1 = HORN_BOSS_R + 0.5, 14.4
RELIEF = 1.4  # 돋움의 높이. 테(휘는 살)가 돋움 가장자리에서 시작하게 한다
# 허브 판의 테: 두께 1.4, 틈 0.2면 누르는 힘 140 ~ 190 N, 휨 응력 27 ~ 37 MPa다 (studies/clamp_plate.py)
FLANGE_T = 1.4
B0 = SEAT + RELIEF + FLANGE_T  # 베어링 뒷면
FRONT = B0 + BRG_B + j.LIP_T  # 원통 앞 끝 (집을 뽑을 때 바닥)
SEAM = FRONT + j.GAP  # 출력 원판 테의 밑면
ATOP = SEAM + j.BRIM_T  # 출력 원판 윗면 = 위팔이 앉는 면
# 위팔의 납작한 면(출력 원판 윗면)이 J1 축에서 떨어진 거리. 쌓임이 길어진 만큼 서보를 출력 반대쪽으로 물려서
# 이 값을 지킨다 (0029: 골격과 손목 오프셋이 그대로다). J1 축은 이 좌표에서 y = J1_AXIS_Y를 지난다
J1_PLANE = 41.5
J1_AXIS_Y = ATOP - J1_PLANE
R_BORE = BEARING_BORE / 2
R_ENTRY = BEARING_ENTRY / 2
# 원통 바깥 반지름 (지름 57.2). 벽은 베어링 자리에서 2.45, 그 뒤에서 2.35 mm다. 시험편 값(52.3)으로 구멍이
# 0.2 넓어진 몫은 벽에서 뺐다: 바깥 지름을 키우면 위팔의 발과 멈춤 기둥, 영점 핀 자리가 같이 옮겨진다
R_DRUM = 28.6
# 베어링 자리(좁은 구멍)가 시작하는 곳: 누름 틀의 고리가 좁은 구멍에 들지 않게 0.4 앞이다 (집을 뽑을 때
# 바닥에서 8.4라 층 경계다)
SEAT_Y = B0 + 0.4
R_SLIDE = R_ENTRY - 0.3  # 원통 속에서 드나드는 부품(누름 틀, 서보 받침)의 바깥 반지름 (25.95)
R_LIP = 24.5
R_STEP = 21.5  # 허브 판의 테와 출력 원판의 단: 안쪽 링 앞뒤 면만 누른다
R_JOURNAL = JOURNAL_D / 2
BOLT_R = 12.0  # 혼 볼트 여덟
# 혼 가운데 나사 머리의 자리: 출력 원판 저널 끝을 판다 (원판을 뽑을 때 맨 위라 걸치는 면이 없다). 조이면 저널 끝이
# 허브 판 윗면(B0)에 닿고, 머리는 그 위로 1.04 올라온다. 깊이 2.0이면 머리 위로 0.96이 남는다
HEAD_HOLE_R = HORN_HEAD_R + 1.0
HEAD_POCKET = 2.0
# 서보 받침 판의 두께. M2.5 머리는 판 뒷면에 바로 앉는다 (STS 관절의 받침은 2.2다, parts/joint.py)
PLATE_T = 3.0
COVER_T = 2.0
# 뒷덮개 안쪽 면: 뒷면 베어링의 면과 받침 나사 머리 중 더 나온 것에서 COVER_GAP
BACK_IN = min(BOSS_TIP, -HT - PLATE_T - M25_HEAD) - j.COVER_GAP
BACK_OUT = BACK_IN - COVER_T  # 뒷덮개 바깥 면
# 원통 뒤 끝 (집을 뽑을 때 맨 위). 덮개는 서보 받침을 따라 앉으므로 덮개 안쪽 면과 0.8 넘게 띄우고, 뽑을 때의
# 층 경계에 맞춘다
BACK_END = FRONT - layer_snap(FRONT - BACK_IN - 0.8)
COVER_SKIRT = 2.5
COVER_R = R_DRUM + 0.4 + 1.6

# ---- 원통 속 부품 ----
SPOT_R = R_DRUM - 0.6  # 벽 나사 머리가 앉는 면
# 벽 나사의 너트가 드는 옆 홈의 가운데 (축에서). STS 관절과 같은 짜임이다: 나사 끝(SPOT_R - 8 = 20.0)에서 살 0.9,
# 홈 20.9 ~ 23.7 (조이면 너트가 바깥 면에 붙는다), 나사 끝이 너트를 1.3 지나간다
NUT_Z = SPOT_R - j.SCREW_LEN + 0.9 + j.K_NUT_SLOT[1] / 2
# 누름 틀: 고리(RING_T)와 다리. 뽑을 때(고리 앞면 B0이 바닥) 다리 밑의 원뿔 3.4, 살 0.4, 너트 홈 5.8, 살 2.0이
# 차례로 쌓여서 홈의 위아래와 다리 끝이 층 경계에 온다
RING_T = 4.0
RET_Y = (
    B0 - RING_T - 11.6,
    B0 - RING_T,
)  # 누름 틀 다리의 범위 (다리는 서보 옆면보다 5 mm 바깥이다)
RET_SCREW_Y = B0 - RING_T - 3.8 - j.K_NUT_SLOT[0] / 2  # 벽 나사와 너트 홈의 가운데
# 서보 받침: 판 뒷면(뽑을 때 바닥)에서 벽 나사까지 17.1이다. 너트 홈(세로 5.8)이 14.2 ~ 20.0, 돋움이
# 12.4 ~ 21.8, 날개 끝이 22.4로 모두 층 경계다
CAR_SCREW_Y = -HT - PLATE_T + 17.1
CAR_Y1 = -HT - PLATE_T + 22.4  # 서보 받침 날개의 끝
# 받침 벽 나사 구멍의 반 길이 (STS 관절과 같다): 서보는 혼이 정한 자리에 앉고, 벽 나사는 그 자리에서 잠근다
CAR_SLOT = 1.0
LEAF_X = (-4.6, 12.0)  # 옆 날개의 x 범위 (옆면 커넥터의 플러그를 비킨다)
NUT_GATE = (
    4.6  # 날개를 따내기 시작하는 자리: 돋움의 옆면 (너트가 곧게 들어간다, joint.py의 NUT_GATE_X)
)
COVER_BOSS = ((0.0, 19.0), (0.0, -19.0))  # 뒷덮개 나사 자리 (x, z)
COVER_PILLAR = (
    5.6  # 뒷덮개 나사가 물리는 받침 기둥의 높이 (판 위로. 받침을 뽑을 때 윗면이 층 경계다)
)

# ---- 목 (J1 몸통의 윗부분) ----
NECK_TOP_X = -8.0  # 목 상자가 원통 속에서 시작하는 x
# 목 안쪽 반폭 23.98: 옆면 15 + 꺾인 선의 바깥 8.68 + 틈 0.3. 선이 더 나오면 목이 그만큼 넓어진다
# (10.7을 넘으면 목이 원통보다 넓어져 배치를 다시 본다)
NECK_IN = HW + WIRE_OUT + 0.3
NECK_HW = NECK_IN + 2.6  # 목 바깥 반폭 27.1
NECK_FRONT_IN = FRONT - 2.4  # 목 앞벽의 안쪽 면
# 목의 아래 끝. 어깨만 따로 볼 때의 값이다. 뽑는 부품은 목이 돌림판까지 내려오고 바닥판이 달린 J1 몸통이고,
# 그 길이는 J1 관절의 쌓임에서 나온다 (parts/base.py의 NECK_X와 j1_body)
NECK_X = -58.0
PAD_X = (-FAR, -36.0)  # 서보 먼 끝을 옆에서 잡는 턱
PAD_Y = (-8.0, HT)
PAD_GAP = 0.35

# ---- 기계 멈춤, 영점 핀, 위팔 나사 ----
R_POST = R_DRUM + 4.4  # 멈춤 기둥 중심 33.0
EAR_HW = 4.6  # 멈춤 기둥 귀의 반폭 (원판이 커서 STS 관절보다 넓게 둬도 선과 1.6 mm 뜬다)
POST_TIP = SEAM - 4.6  # 기둥 돋움의 끝 (원판을 뽑을 때 바닥에서 8.4). 그 아래 너트 2.4
WEB_HALF = 180.0 - j.STOP_DEG - math.degrees(math.asin(j.BOSS_R / R_POST))  # 살의 반각 11.4°
CH_R1 = R_POST + 4.8  # 홈 바깥 반지름
CH_Y = FRONT - 7.0  # 홈 바닥. 멈춤 나사 끝과 1.0 띄운다
CH_SPAN = 80.0  # 홈이 살에서 양쪽으로 가는 각 (목 폭 전체를 지난다)
TUB_Y = CH_Y - 1.6  # 홈 밑을 막는 살의 밑면
TUB_X = -(CH_R1 + 1.8)  # 그 살이 끝나는 x
R_PIN = R_DRUM + 5.4  # 영점 핀 34.0 (위팔 발의 끝벽에서 0.7 바깥. STS 관절과 같은 관계다)
# 위팔 나사 M3 × 10 여섯 (x, z): 마찰로 버티는 토크가 서보가 끝까지 미는 토크의 2배가 넘게.
# 축에서 24.4 mm: 출력 원판 밑면의 너트 홈(맞변 5.5가 반지름 쪽을 본다, 21.65 ~ 27.15)이 안쪽 링을 누르는
# 단(R_STEP 21.5)과 테 밑의 테두리(R_DRUM - LIP_W = 27.4) 사이에 든다
RIM_R = 24.4
RIM = (
    (0.0, RIM_R),
    (0.0, -RIM_R),
    *(
        (sx * RIM_R * math.sin(math.radians(26.0)), sz * RIM_R * math.cos(math.radians(26.0)))
        for sx in (1, -1)
        for sz in (1, -1)
    ),
)
WIN_X = (-51.0, -41.4)  # 목 앞면의 선 창
WIN_Z = 3.0


def bolt_xz() -> list[tuple[float, float]]:
    """혼 볼트 여덟 (혼의 M3 나사 구멍). 원기둥 면의 이음선(0°)을 피해 22.5°부터 둔다."""
    return [j.polar(BOLT_R, 22.5 + 45.0 * k) for k in range(8)]


# ------------------------------------------------------------------------------------------------
# 검사용 서보 외형 (출력하지 않는다)


def servo() -> dict[str, Compound]:
    """서보 몸통(뒷면에 남은 베어링 포함), 혼, 옆면(+z)에 꽂은 플러그와 아래로 꺾인 선이 차지하는 자리."""
    body = box(-FAR, NEAR, -HT, HT, -HW, HW)
    body += cyl_y(COLLAR_R, HT - 0.01, COLLAR_TOP)
    body += cyl_y(BOSS_R, BOSS_TIP, -HT + 0.01)
    horn = cyl_y(HUB_R, COLLAR_TOP + 0.3, HORN_TOP - HORN_T + 0.01)
    horn += cyl_y(HORN_R, HORN_TOP - HORN_T, HORN_TOP)
    horn += cyl_y(HORN_BOSS_R, HORN_TOP - 0.01, HORN_TOP + HORN_BOSS_H)
    horn += cyl_y(HORN_HEAD_R, HORN_TOP, HORN_TOP + HORN_HEAD_H)
    plug = box(CONN_X[0], CONN_X[1], CONN_Y[0], CONN_Y[1], HW - 0.5, HW + PLUG_OUT)
    wire = box(CONN_X[0] - 14.0, CONN_X[1], CONN_Y[0], CONN_Y[1], HW + PLUG_OUT, HW + WIRE_OUT)
    return {"body": solid(body), "horn": solid(horn), "plug": solid(plug), "wire": solid(wire)}


# ------------------------------------------------------------------------------------------------
# 집 (J1 몸통의 윗부분: 원통과 목)


def house_shell(neck_x: float = NECK_X) -> Compound:
    return solid(
        cyl_y(R_DRUM, BACK_END, FRONT) + box(neck_x, NECK_TOP_X, BACK_END, FRONT, -NECK_HW, NECK_HW)
    )


def house_cavity(neck_x: float = NECK_X) -> Compound:
    """원통과 목의 속. 서보 앞면 위(TUB_Y부터)는 멈춤 홈 밑을 막는 살로 채우고 x < TUB_X만 비운다.

    베어링 자리(R_BORE)는 앞 끝의 턱 바로 뒤 6.6 mm뿐이고, 그 뒤는 0.2 넓다 (R_ENTRY): 베어링이 자리까지
    걸리지 않고 내려가고, 누름 틀과 서보 받침이 드나든다.
    """
    c = cyl_y(R_ENTRY, BACK_END - 1, SEAT_Y) + cyl_y(R_BORE, SEAT_Y - 0.01, B0 + BRG_B)
    c += cyl_y(R_LIP, B0, FRONT + 1)
    c += box(neck_x - 1, NECK_TOP_X, BACK_END - 1, TUB_Y, -NECK_IN, NECK_IN)
    c += box(neck_x - 1, TUB_X, TUB_Y - 0.5, NECK_FRONT_IN, -NECK_IN, NECK_IN)
    return solid(c)


def _pads() -> Compound:
    """서보 먼 끝을 옆에서 잡는 턱 둘. 앞쪽(+y, 뽑을 때 아래)은 벽에서 45°로 선다."""
    z_in, z_wall = HW + PAD_GAP, NECK_IN + 0.01
    out = None
    for sg in (1, -1):
        pts = [
            (PAD_Y[0], sg * z_wall),
            (PAD_Y[0], sg * z_in),
            (PAD_Y[1], sg * z_in),
            (PAD_Y[1] + (z_wall - z_in), sg * z_wall),
        ]
        p = j.prism_x(pts, PAD_X[0], PAD_X[1])
        out = p if out is None else solid(out + p)
    assert out is not None
    return out


def cut_features(h: Compound) -> Compound:
    """집에 멈춤 홈과 살, 영점 핀 구멍, 선 창, 벽 나사 구멍을 낸다. 불 연산은 하나씩 한다 (joint.py와 같다)."""
    h = solid(h - j.sector(R_DRUM + 0.4, CH_R1, 180 + WEB_HALF, 180 + CH_SPAN, CH_Y, FRONT + 1))
    h = solid(h - j.sector(R_DRUM + 0.4, CH_R1, 180 - CH_SPAN, 180 - WEB_HALF, CH_Y, FRONT + 1))
    h = solid(h - cyl_y(j.PIN_HOLE / 2, TUB_Y - 1, FRONT + 1, -R_PIN, 0.0))
    h = solid(h - box(WIN_X[0], WIN_X[1], NECK_FRONT_IN - 1, FRONT + 1, -WIN_Z, WIN_Z))
    r = j.M3_FREE_H / 2
    lo, hi = 18.0, R_DRUM + 1
    spot = CAR_SLOT + 4.2
    for s in (1, -1):
        z0, z1 = (lo, hi) if s > 0 else (-hi, -lo)
        zs0, zs1 = (SPOT_R, hi) if s > 0 else (-hi, -SPOT_R)
        h = solid(h - cyl_z(r, z0, z1, 0.0, RET_SCREW_Y))
        # 머리 자리의 위아래는 ±3.5다 (±3.4면 집을 뽑을 때 층의 한가운데에 온다. joint.py와 같다)
        h = solid(h - box(-3.4, 3.4, RET_SCREW_Y - 3.5, RET_SCREW_Y + 3.5, zs0, zs1))
        # 서보 받침 나사 구멍은 축 방향으로 길다 (서보가 찾은 자리 그대로 잠근다)
        slot = cyl_z(r, z0, z1, 0.0, CAR_SCREW_Y - CAR_SLOT)
        slot += cyl_z(r, z0, z1, 0.0, CAR_SCREW_Y + CAR_SLOT)
        slot += box(-r, r, CAR_SCREW_Y - CAR_SLOT, CAR_SCREW_Y + CAR_SLOT, z0, z1)
        h = solid(h - solid(slot))
        h = solid(h - box(-4.2, 4.2, CAR_SCREW_Y - spot, CAR_SCREW_Y + spot, zs0, zs1))
    h = solid(h - cyl_x(r, lo, hi, RET_SCREW_Y, 0.0))
    h = solid(h - box(SPOT_R, hi, RET_SCREW_Y - 3.5, RET_SCREW_Y + 3.5, -3.4, 3.4))
    slot = cyl_x(r, lo, hi, CAR_SCREW_Y - CAR_SLOT, 0.0) + cyl_x(
        r, lo, hi, CAR_SCREW_Y + CAR_SLOT, 0.0
    )
    slot += box(lo, hi, CAR_SCREW_Y - CAR_SLOT, CAR_SCREW_Y + CAR_SLOT, -r, r)
    h = solid(h - solid(slot))
    h = solid(h - box(SPOT_R, hi, CAR_SCREW_Y - spot, CAR_SCREW_Y + spot, -4.2, 4.2))
    if not h.is_valid or h.volume < 1000:
        raise RuntimeError(f"집 형상이 깨졌다: 부피 {h.volume:.1f}")
    return h


def house(neck_x: float = NECK_X) -> Compound:
    """어깨 집 (흰색, J1 몸통의 윗부분). 원통 앞 끝(y = FRONT)을 바닥에 두고 뽑는다."""
    h = solid(house_shell(neck_x) - house_cavity(neck_x))
    h = solid(h + _pads())
    return cut_features(h)


# ------------------------------------------------------------------------------------------------
# 원통 속 부품 (검정)


def bearing() -> Compound:
    """검사용 베어링. 저널은 시험편으로 고른 지름이라 그린 값이 안지름 40보다 크다. 그린 값끼리 겹치지 않게
    안쪽을 저널에 맞춘다."""
    return j.ring(BRG_OD / 2, max(BRG_D / 2, R_JOURNAL), B0, B0 + BRG_B)


def hub_plate() -> Compound:
    """허브 판: 돋움이 혼 테의 윗면에 앉고, 넓은 테가 안쪽 링 뒤를 받친다. 테 윗면을 바닥에 두고 뽑는다.

    가운데는 혼 가운데 돋움보다 반지름으로 0.5 넓게 뚫려 있다. 돋움(테 위로 2.12)은 판 두께(2.8) 속에 든다.
    """
    h = j.ring(SEAT_R1, SEAT_R0, SEAT, SEAT + RELIEF + 0.01)
    h += j.ring(R_STEP, SEAT_R0, SEAT + RELIEF, B0)
    for x, z in bolt_xz():
        h -= cyl_y(j.K_M3_FREE / 2, SEAT - 1, B0 + 1, x, z)
    return solid(h)


def out_disc() -> Compound:
    """출력 원판: 저널(안쪽 링 속) + 단(안쪽 링 앞면) + 테(원통 앞 끝 위) + 멈춤 기둥 귀.

    테 윗면을 바닥에 두고 뽑는다. 혼 볼트 머리는 그 면에 앉는다. 저널 끝 가운데에는 혼 가운데 나사 머리의 자리가 있다.
    """
    a = cyl_y(R_JOURNAL, B0 + j.CLAMP_GAP, B0 + BRG_B + 0.01)
    a += cyl_y(R_STEP, B0 + BRG_B, SEAM + 0.01)
    a += cyl_y(R_DRUM, SEAM, ATOP)
    # 선이 틈으로 빠지지 않게 막는 테두리 (joint.py의 출력 원판과 같다)
    a += j.ring(R_DRUM, R_DRUM - j.LIP_W, FRONT + j.LIP_GAP, SEAM + 0.01)
    a += box(R_DRUM - 3.6, R_POST, SEAM, ATOP, -EAR_HW, EAR_HW)
    a += cyl_y(EAR_HW, SEAM, ATOP, R_POST, 0.0)
    a += cyl_y(j.BOSS_R, POST_TIP, SEAM + 0.01, R_POST, 0.0)  # 멈춤 기둥 (속에 M3 나사)
    # 기둥 나사 머리 자리: 천장 첫 층이 구멍까지 덮는 막이고, 반지름 쪽 틈 셋으로 갈라 선이 귀의 뿌리에서 끝까지
    # 곧게 건넌다 (joint.py의 출력 원판과 같다). 멈춤 나사를 꽂기 전에 구멍 자리의 막을 뚫는다
    seat = ATOP - j.POST_HEAD_SINK
    a -= cyl_y(j.K_M3_FREE / 2, POST_TIP - 1, seat - LAYER, R_POST, 0.0)
    a -= cyl_y(j.HEAD_POCKET_R, seat, ATOP + 1, R_POST, 0.0)
    a -= comb_ceiling(
        (R_POST, seat, 0.0),
        (0.0, -1.0, 0.0),
        (1.0, 0.0, 0.0),
        2 * j.HEAD_POCKET_R,
        back=j.HEAD_POCKET_R + 0.6,
        front=EAR_HW + 1.0,
    )
    a -= cyl_y(HEAD_HOLE_R, B0, B0 + j.CLAMP_GAP + HEAD_POCKET)  # 혼 가운데 나사 머리
    for x, z in bolt_xz():
        a -= cyl_y(j.K_M3_FREE / 2, B0, ATOP + 1, x, z)
    a = solid(a)
    for x, z in RIM:
        a = solid(a - cyl_y(j.K_M3_FREE / 2, SEAM - 1, ATOP + 1, x, z))
        # 밑면에서 눌러 끼우는 너트 홈 (검정 값 5.5, 깊이 2.6). 테 밑면에서만 판다 (테두리와 단은 건드리지 않는다)
        a = solid(a - j.hex_y_radial(x, z, SEAM, SEAM + j.NUT_POCKET, j.K_NUT_AF))
    return a


def retainer() -> Compound:
    """누름 틀: 바깥 링 뒷면을 받치는 고리와 다리 셋 (벽 나사의 너트를 품는다). 고리를 바닥에 두고 뽑는다.

    너트는 다리의 옆면에서 세워 밀어 넣는다 (검정 fit1_nut_slots_upright 값). 홈이 다리 속에 있어 너트가 안쪽으로
    빠지지 않고, 벽 나사가 밀어도 뒤가 받친다 (joint.py의 누름 틀과 같다).
    """
    r_out = R_SLIDE
    r_ring = R_STEP + 1.3
    leg_in = SPOT_R - j.SCREW_LEN  # 나사 끝이 닿는 면 = 다리 안쪽 면 (20.0)
    y_end = RET_Y[0]
    part = solid(Rot(0, 45, 0) * j.ring(r_out, r_ring, RET_Y[1], B0))
    seg = solid(Rot(0, 45, 0) * cyl_y(r_out, y_end, RET_Y[1] + 0.01))
    legs = box(-8.0, 8.0, y_end, RET_Y[1] + 0.01, leg_in, 40)
    legs += box(-8.0, 8.0, y_end, RET_Y[1] + 0.01, -40, -leg_in)
    legs += box(leg_in, 40, y_end, RET_Y[1] + 0.01, -7.0, 7.0)
    part += seg & legs
    r = j.K_M3_FREE_H / 2
    w, t = j.K_NUT_SLOT
    for s in (1, -1):
        part -= nut_trap(
            (0.0, RET_SCREW_Y, s * NUT_Z), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), 8.02, w, t
        )
        part -= (
            cyl_z(r, 15, 32, 0.0, RET_SCREW_Y) if s > 0 else cyl_z(r, -32, -15, 0.0, RET_SCREW_Y)
        )
    part -= nut_trap((NUT_Z, RET_SCREW_Y, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 7.02, w, t)
    part -= cyl_x(r, 15, 32, RET_SCREW_Y, 0.0)
    # 다리가 고리 안쪽으로 걸치지 않게, 다리 밑을 원뿔로 깎는다. 45°보다 조금 세운다 (joint.py의 누름 틀은 45°다)
    y_hi = RET_Y[1] + 0.05
    y_lo = y_hi - 1.1 * (r_ring - leg_in + 0.35)
    cone = Cone(leg_in - 0.3, r_ring + 0.05, y_hi - y_lo)
    cut = Pos(0, (y_lo + y_hi) / 2, 0) * (Rot(-90, 0, 0) * cone)
    return solid(solid(part) - cut)


def carrier() -> Compound:
    """서보 받침: 서보 뒷면 M2.5 여섯에 다는 판과 벽을 따라 선 날개 셋. 판 뒷면을 바닥에 두고 뽑는다.

    날개 안쪽 돋움의 너트는 돋움의 옆면에서 세워 밀어 넣는다 (누름 틀과 같은 값). 서보를 원통에 넣은 뒤에는 너트에
    손이 닿지 않으므로, 홈을 돋움 속에 두어 벽 나사가 밀어도 빠지지 않게 했다. 홈 앞의 날개는 따내서 너트가 곧게
    들어간다 (joint.py의 서보 받침과 같다).
    """
    y0, y1 = -HT - PLATE_T, -HT
    r_out = R_SLIDE
    # 원기둥 면의 이음선(0°)을 날개와 나사 구멍 자리에서 45° 돌려 둔다 (이음선 위에서 자르면 형상이 깨진다)
    arc = solid(Rot(0, 45, 0) * cyl_y(r_out - 0.4, y0, y1))
    plate = box(-FAR + 0.6, NEAR - 0.6, y0, y1, -HW + 0.4, HW - 0.4)
    for sg in (1, -1):  # 옆 날개까지 가는 귀
        ear = box(
            LEAF_X[0] - 0.4,
            LEAF_X[1] + 0.4,
            y0,
            y1,
            min(sg * (HW - 1), sg * 40),
            max(sg * (HW - 1), sg * 40),
        )
        plate += ear & arc
    plate += box(NEAR - 1.0, 40, y0, y1, -8.0, 8.0) & arc  # 가까운 끝 쪽 날개까지 가는 귀
    part = plate
    leaf_in = r_out - j.LEAF_T
    w, t = j.K_NUT_SLOT
    gate = NUT_Z - t / 2  # 홈의 안쪽 면: 그 바깥의 날개를 입구 앞에서 따낸다
    boss_in = (
        gate - 1.0
    )  # 돋움의 안쪽 면: 너트 홈 안쪽에 살 1.0이 남는다. 서보 옆면과는 4.9 mm 뜬다
    y_lo, y_hi = CAR_SCREW_Y - 4.7, CAR_SCREW_Y + 4.7  # 돋움의 위아래: 너트 홈 위아래에 살 1.8
    dz = leaf_in - boss_in
    r = j.K_M3_FREE_H / 2
    leaf = solid(Rot(0, 45, 0) * j.ring(r_out, leaf_in, y1 - 0.01, CAR_Y1))
    boss = solid(Rot(0, 45, 0) * cyl_y(r_out, y_lo, y_hi))
    for sg in (1, -1):
        zs = (min(sg * 10, sg * 40), max(sg * 10, sg * 40))
        part += leaf & box(LEAF_X[0], LEAF_X[1], y1 - 0.01, CAR_Y1, *zs)
        zb = (min(sg * boss_in, sg * 40), max(sg * boss_in, sg * 40))
        part += boss & box(-4.6, 4.6, y_lo, y_hi, *zb)
        # 판 뒷면을 바닥에 두고 뽑을 때 돋움 밑이 걸치지 않게 45°로 받친다
        under = [
            (y_lo - dz, sg * leaf_in),
            (y_lo + 0.01, sg * leaf_in),
            (y_lo + 0.01, sg * boss_in),
        ]
        part += j.prism_x(under, -4.6, 4.6)
        # 너트 홈: 돋움의 +x 옆면에서 너트를 세워 밀어 넣는다. 입구 앞(+x)의 날개는 홈 바닥 높이부터 따낸다
        part -= nut_trap(
            (0.0, CAR_SCREW_Y, sg * NUT_Z), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), 4.62, w, t
        )
        part -= box(
            NUT_GATE,
            LEAF_X[1] + 0.1,
            CAR_SCREW_Y - w / 2,
            CAR_Y1 + 1,
            min(sg * gate, sg * 40),
            max(sg * gate, sg * 40),
        )
        part -= (
            cyl_z(r, 15, 32, 0.0, CAR_SCREW_Y) if sg > 0 else cyl_z(r, -32, -15, 0.0, CAR_SCREW_Y)
        )
    # 가까운 끝(+x) 쪽 날개. 너트는 돋움의 +z 옆면에서 넣는다
    part += leaf & box(10, 40, y1 - 0.01, CAR_Y1, -8.0, 8.0)
    part += boss & box(boss_in, 40, y_lo, y_hi, -4.6, 4.6)
    under = [(y_lo - dz, leaf_in), (y_lo + 0.01, leaf_in), (y_lo + 0.01, boss_in)]
    part += solid(Rot(0, 90, 0) * j.prism_x(under, -4.6, 4.6))  # (y, z) 단면을 (y, x)로 돌린다
    part -= nut_trap((NUT_Z, CAR_SCREW_Y, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 4.62, w, t)
    part -= box(gate, 40, CAR_SCREW_Y - w / 2, CAR_Y1 + 1, NUT_GATE, 8.1)
    part -= cyl_x(r, 15, 32, CAR_SCREW_Y, 0.0)
    for x, z in COVER_BOSS:  # 뒷덮개 나사가 물리는 기둥
        part += cyl_y(3.2, y1 - 0.01, y1 + COVER_PILLAR, x, z)
        part -= cyl_y(j.M3_TAP / 2, y0 - 1, y1 + COVER_PILLAR + 1, x, z)
    part -= cyl_y(BOSS_R + 0.6, y0 - 1, y1 + 1)  # 뒷면 보스에 남은 베어링
    for x, z in BACK_HOLES:
        part -= cyl_y(M25_FREE / 2, y0 - 1, y1 + 1, x, z)
    return solid(part)


def back_cover(neck_x: float = NECK_X) -> Compound:
    """뒷덮개: 판 + 원통과 목의 뒤 끝을 겹쳐 가리는 테 + 서보 받침에 닿는 나사 기둥 둘. 바깥 면을 바닥에 두고 뽑는다.

    나사 머리 자리의 천장은 긴 구멍 한 층과 네모 한 층으로 따낸다 (joint.py의 뒷덮개와 같다. 뚫을 것이 없다).
    """
    # 테의 끝: 원통 뒤 끝을 COVER_SKIRT쯤 겹치고, 덮개를 뽑을 때의 층 경계에 온다
    y_skirt = BACK_OUT + layer_snap(BACK_END + COVER_SKIRT - BACK_OUT)
    outline = cyl_y(COVER_R, BACK_OUT, y_skirt)
    outline += box(neck_x, NECK_TOP_X, BACK_OUT, y_skirt, -NECK_HW - 2.0, NECK_HW + 2.0)
    inner = cyl_y(R_DRUM + 0.4, BACK_IN, y_skirt + 1)
    inner += box(neck_x - 1, NECK_TOP_X, BACK_IN, y_skirt + 1, -NECK_HW - 0.4, NECK_HW + 0.4)
    c = solid(outline - inner)
    seat = BACK_OUT + j.COVER_HEAD_SINK
    for x, z in COVER_BOSS:
        c = solid(c + cyl_y(j.COVER_BOSS_R, BACK_IN - 0.01, -HT - PLATE_T, x, z))
        c = solid(c - cyl_y(j.HEAD_POCKET_R, BACK_OUT - 0.01, seat, x, z))
        c = solid(
            c
            - slot_ceiling(
                (x, seat, z), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), j.K_M3_FREE, 2 * j.HEAD_POCKET_R
            )
        )
        c = solid(c - cyl_y(j.K_M3_FREE / 2, seat + 2 * LAYER - 0.01, -HT - PLATE_T + 1, x, z))
    # 바람이 통하는 판 (0029): 통 속 빈자리 전체를 연다. 서보 뒷면은 서보 받침 판이 덮지만, 그 판도 데워져 있어
    # 바람을 맞히면 열이 빠진다. 창의 아래 끝은 어깨 집의 목 끝(NECK_X)이다 (J1 덮개로 내린 목 아래는 막아 둔다)
    r = R_ENTRY - j.VENT_RIM
    half = NECK_IN - j.VENT_RIM
    cavity = cyl_y(r, BACK_OUT - 1, BACK_IN + 1)
    cavity += box(NECK_X + 4.0, NECK_TOP_X, BACK_OUT - 1, BACK_IN + 1, -half, half)
    cross = (-46.0, -34.0, -22.0, -10.0, 10.0, 20.5)
    c = j.vent(
        c, solid(cavity), (BACK_OUT, BACK_IN), (NECK_X, r + 1), NECK_IN + 2, cross, COVER_BOSS
    )
    # 가름벽: 한쪽 창으로 든 바람이 받침 판 뒷면 위(틈 3 mm)로 질러 반대쪽 창으로 나가지 않고, 서보 옆 주머니를
    # 돌아 나가게 한다. 안쪽 면에서 받침 판 뒷면 0.4 ~ 0.6 앞까지(덮개를 뽑을 때의 층 경계)이고, 뒷면 가운데의
    # 베어링 자리와 받침 나사 머리는 비킨다
    wall_top = BACK_OUT + math.floor((-HT - PLATE_T - 0.4 - BACK_OUT) / LAYER + 1e-6) * LAYER
    gap = BOSS_R + 2.0
    heads = [x for x, z in BACK_HOLES if abs(z) < 3.5]
    for a, b in ((-FAR + 1.0, -gap), (gap, NEAR - 1.0)):
        seg = box(a, b, BACK_IN - 0.01, wall_top, -0.6, 0.6)
        for hx in heads:
            seg = solid(seg - box(hx - 3.6, hx + 3.6, BACK_IN, wall_top + 1, -2, 2))
        c = solid(c + seg)
    return c


# ------------------------------------------------------------------------------------------------
# 조립 검사에 쓰는 부품 목록


def _wall_screw(axis: str, s: int, y: float) -> Compound:
    """벽 나사 M3 × 8: 머리가 SPOT_R 면에 앉고 축 쪽으로 들어간다."""
    a, b = SPOT_R - j.SCREW_LEN, SPOT_R
    if axis == "x":
        return solid(cyl_x(1.5, a, b, y, 0.0) + cyl_x(2.85, b, b + 1.65, y, 0.0))
    if s > 0:
        return solid(cyl_z(1.5, a, b, 0.0, y) + cyl_z(2.85, b, b + 1.65, 0.0, y))
    return solid(cyl_z(1.5, -b, -a, 0.0, y) + cyl_z(2.85, -b - 1.65, -b, 0.0, y))


def hardware() -> list[j.Part]:
    """벽 나사, 혼 볼트, 멈춤 나사, 너트, 서보 뒷면 나사, 덮개 나사 (검사와 3D 페이지용)."""
    out: list[j.Part] = []
    for y, name in ((RET_SCREW_Y, "누름 틀"), (CAR_SCREW_Y, "서보 받침")):
        for k, (axis, s) in enumerate((("z", 1), ("z", -1), ("x", 1)), start=1):
            shape = _wall_screw(axis, s, y)
            out.append(j.Part(f"벽 나사 ({name}) {k}", shape, j.STEEL, color="metal"))
    for k, (x, z) in enumerate(bolt_xz()):
        shape = solid(cyl_y(1.5, ATOP - 20.0, ATOP, x, z) + cyl_y(2.85, ATOP, ATOP + 1.65, x, z))
        out.append(j.Part(f"혼 볼트 M3x20 {k + 1}", shape, j.STEEL, True, "metal"))
    seat = ATOP - j.POST_HEAD_SINK
    stop = solid(
        cyl_y(1.5, seat - 10.0, seat, R_POST, 0.0) + cyl_y(2.85, seat, seat + 1.65, R_POST, 0.0)
    )
    out.append(j.Part("멈춤 나사 M3x10", stop, j.STEEL, True, "metal"))
    nut = j.hex_y(R_POST, 0.0, POST_TIP - j.NUT_T, POST_TIP, 5.4) - cyl_y(
        1.5, POST_TIP - 3, POST_TIP + 1, R_POST, 0.0
    )
    out.append(j.Part("너트 (멈춤 기둥)", solid(nut), j.STEEL, True, "metal"))
    for k, (x, z) in enumerate(RIM):
        nut = j.hex_y_radial(x, z, SEAM, SEAM + j.NUT_T, 5.4) - cyl_y(
            1.5, SEAM - 1, SEAM + j.NUT_T + 1, x, z
        )
        out.append(j.Part(f"너트 (출력 원판) {k + 1}", solid(nut), j.STEEL, True, "metal"))
    y = -HT - PLATE_T
    for k, (x, z) in enumerate(BACK_HOLES):
        shape = cyl_y(1.25, y, y + 6.0, x, z) + cyl_y(2.25, y - M25_HEAD, y, x, z)
        out.append(j.Part(f"M2.5x6 {k + 1}", solid(shape), j.STEEL, False, "metal"))
    y = BACK_OUT + j.COVER_HEAD_SINK
    for k, (x, z) in enumerate(COVER_BOSS):
        shape = cyl_y(1.5, y, y + 12.0, x, z) + cyl_y(2.85, y - 1.65, y, x, z)
        out.append(j.Part(f"덮개 나사 M3x12 {k + 1}", solid(shape), j.STEEL, False, "metal"))
    seat = NUT_Z + j.K_NUT_SLOT[1] / 2  # 조인 너트가 붙는 홈의 바깥 면
    for name, y in (("누름 틀", RET_SCREW_Y), ("서보 받침", CAR_SCREW_Y)):
        for sg in (1, -1):
            z0, z1 = (seat - j.NUT_T, seat) if sg > 0 else (-seat, -seat + j.NUT_T)
            out.append(
                j.Part(
                    f"너트 ({name})", j.hex_z(0.0, y, z0, z1, 5.4), j.STEEL * 0.72, False, "metal"
                )
            )
        nut_x = j.hex_x(y, 0.0, seat - j.NUT_T, seat, 5.4)
        out.append(j.Part(f"너트 ({name})", nut_x, j.STEEL * 0.72, False, "metal"))
    return out


def inner_parts(neck_x: float = NECK_X) -> list[j.Part]:
    """집 속 부품과 서보, 출력 원판 (집과 위팔은 빼고)."""
    sv = servo()
    return [
        j.Part("베어링 6808", bearing(), color="metal"),
        j.Part("허브 판", hub_plate(), moving=True, color="cap"),
        j.Part("출력 원판", out_disc(), moving=True, color="cap"),
        j.Part("누름 틀", retainer(), color="frame"),
        j.Part("서보 받침", carrier(), color="frame"),
        j.Part("뒷덮개", back_cover(neck_x), color="cap"),
        j.Part("서보 몸통", sv["body"], color="servo"),
        j.Part("혼", sv["horn"], moving=True, color="metal"),
        j.Part("플러그", sv["plug"], color="plug"),
        j.Part("선 자리", sv["wire"], color="wire"),
    ]


def side_nut_slots() -> list[tuple[str, Point, Point, Point]]:
    """옆 홈에 세워 넣는 너트 여섯: (이름, 너트 가운데, 볼트 방향, 입구 쪽 방향)."""
    x_dir, z_dir = (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)
    out: list[tuple[str, Point, Point, Point]] = []
    for name, y in (("누름 틀", RET_SCREW_Y), ("서보 받침", CAR_SCREW_Y)):
        out.append((f"{name} +z", (0.0, y, NUT_Z), z_dir, x_dir))
        out.append((f"{name} -z", (0.0, y, -NUT_Z), z_dir, x_dir))
        out.append((f"{name} +x", (NUT_Z, y, 0.0), x_dir, z_dir))
    return out


def side_nuts() -> list[tuple[str, Compound, Point, Point, Point]]:
    """옆 홈에 세워 넣는 너트 여섯: (이름, 홈이 있는 부품, 너트 가운데, 볼트 방향, 입구 쪽 방향)."""
    ret, car = retainer(), carrier()
    return [
        (name, ret if name.startswith("누름 틀") else car, c, a, s)
        for name, c, a, s in side_nut_slots()
    ]


def rim_nut_overlap(disc: Compound) -> float:
    """출력 원판 밑면의 너트 홈 여섯을 원통 쪽으로 곧게 늘인 길이 원판과 겹치는 부피 [mm³].

    0이면 너트가 안쪽 링을 누르는 단과 테 밑의 테두리 사이로 걸리지 않고 홈 입구까지 온다.
    """
    worst = 0.0
    for x, z in RIM:
        path = j.hex_y_radial(x, z, B0, SEAM - 0.01, j.K_NUT_AF)
        worst = max(worst, solid(disc & path).volume)
    return worst


def child_at(length: float) -> Location:
    """위팔(링크 좌표: 끝 관절의 서보 좌표, 앞 관절 축이 x = -length)을 어깨의 서보 좌표로 옮기는 자리 (관절 각 0).

    링크의 납작한 면(y = joint.FRONT)이 출력 원판 윗면(ATOP)에 앉고, 위팔이 +x(위)를 본다. 링크의 y는 어깨의
    -y다 (x축 둘레 180°).
    """
    return Pos(length, ATOP + j.FRONT, 0) * Rot(180, 0, 0)


def as_child(link_shape: Compound, length: float, q_deg: float = 0.0) -> Compound:
    """위팔을 어깨의 서보 좌표로 옮긴다 (child_at). q_deg는 설계 각이다 (joint.turned)."""
    return j.turned(solid(child_at(length) * link_shape), q_deg)


def child_hardware(length: float) -> list[j.Part]:
    """위팔 나사 M3 × 10 여섯과 영점 핀 (핀은 관절 각 0에 꽂는다)."""
    out: list[j.Part] = []
    top = ATOP + j.EAR_T
    for k, (x, z) in enumerate(RIM):
        s = cyl_y(1.5, top - j.BODY_SCREW, top, x, z) + cyl_y(2.85, top, top + 1.65, x, z)
        out.append(j.Part(f"위팔 나사 M3x10 {k + 1}", solid(s), j.STEEL, True, "metal"))
    pin = cyl_y(1.5, top + 3.0 - 20.0, top + 3.0, -R_PIN, 0.0)
    out.append(j.Part("영점 핀 MSH3-20", solid(pin), j.STEEL, False, "pin"))
    return out


def assembly(child: Compound, length: float, neck_x: float = NECK_X) -> list[j.Part]:
    """어깨 조립: 집과 속 부품, 출력 원판, 위팔, 나사와 핀."""
    parts = [j.Part("어깨 집", house(neck_x), color="body")]
    parts += inner_parts(neck_x)
    parts.append(j.Part("위팔", as_child(child, length), moving=True, color="body"))
    return parts + hardware() + child_hardware(length)


def clearances(
    parts: list[j.Part], q_deg: float, limit: float = 2.5
) -> dict[tuple[str, str], float]:
    """관절 각 q에서 도는 부품과 서 있는 부품 사이 틈 [mm] (limit 아래만). 영점 핀과 벽 나사는 뺀다."""
    static = [
        p
        for p in parts
        if not p.moving
        and "베어링" not in p.name
        and "핀" not in p.name
        and "벽 나사" not in p.name
    ]
    out: dict[tuple[str, str], float] = {}
    for a in (p for p in parts if p.moving):
        name = a.name.rstrip("0123456789 ").strip()
        shape = j.turned(a.shape, q_deg)
        for b in static:
            if b.name == "서보 몸통" and name.startswith("혼"):
                continue  # 혼과 서보는 한 몸이다
            if far_apart(shape, b.shape, limit):
                continue
            d = shape.distance_to(b.shape)
            if d < limit:
                out[(name, b.name)] = min(d, out.get((name, b.name), limit))
    return out


# ---- 베어링을 미는 도구 ----
# 6808은 집의 열린 뒤 끝에서 B0 - BACK_END(64.4 mm) 안의 자리까지 들어가고, 마지막 6.6 mm(자리)는 눌러야 들어간다.
# 손목 몸통(42 mm)과 달리 손가락이 닿지 않아, 베이스의 6806을 미는 도구(base.bearing_pusher)와 같은 통으로 바깥 링만
# 민다. 통의 끝이 턱에 앉은 베어링에 닿았을 때 손잡이 테가 원통 뒤 끝에서 PUSH_STOP만큼 뜬다 (테는 멈춤이 아니라
# 눈금이다. 베어링은 원통 앞 끝의 턱이 세운다). J1 몸통을 원통 앞 끝이 바닥에 닿게 세우고 위에서 누른다.
PUSH_R = R_BORE - 0.3  # 통의 바깥 반지름 25.85: 좁은 자리(반지름 26.15)를 0.3 틈으로 지난다
# 6808 바깥 링의 안쪽 지름 (가정, ASSUMED). 6806은 바깥 지름 42, 안쪽 지름 39.05로 재서(2026-11-22) 링 두께가
# 1.475 mm였고, 6808은 같은 68 계열로 단면 높이(6 mm)와 폭(7 mm)이 같다
PUSH_LAND = BRG_OD - (42.0 - 39.05)
# 통의 안 반지름: 링 가장자리에서 6806 도구와 같은 0.275 mm를 띄워 옆 덮개(ZZ)에는 닿지 않는다 (벽 1.05 mm)
PUSH_BORE = PUSH_LAND / 2 + 0.275
PUSH_STOP = 0.4
# 손잡이 테의 반지름과 두께: 원통 뒤 끝(반지름 26.25 ~ 28.6)에 겹쳐 눈금이 된다
PUSH_GRIP = (31.0, 3.0)


def bearing_pusher() -> Compound:
    """6808을 미는 도구. 손잡이 테를 바닥에 두고 세워 뽑는다 (미는 끝이 맨 위 층이다).

    좌표는 도구의 것이다: 축이 y, 미는 끝이 y = 0, 손잡이 테의 안쪽 면이 y = -(깊이)다.
    """
    reach = (B0 - BACK_END) + PUSH_STOP  # 원통 뒤 끝에서 턱에 앉은 베어링의 뒷면까지 64.8
    grip_r, grip_t = PUSH_GRIP
    tool = j.ring(PUSH_R, PUSH_BORE, -reach - 0.01, 0.0) + cyl_y(grip_r, -reach - grip_t, -reach)
    tool = solid(tool - cyl_y(4.0, -reach - grip_t - 1, -reach + 1))  # 공기가 빠지는 구멍
    if not tool.is_valid:
        raise RuntimeError("어깨 베어링을 미는 도구 형상이 깨졌다")
    return solid(tool)


# 뽑는 부품: 이름 → (형상, 뽑을 때 위를 보는 방향, 색, 프리셋).
# 집과 뒷덮개는 여기 없다. 뽑는 것은 목이 돌림판까지 내려오고 바닥판이 달린 J1 몸통과 그 뒷덮개다
# (parts/base.py의 printed: j1_body, j1_cover)
LABELS = {  # 뽑는 부품의 한글 이름 (출력 안내에 쓴다, horibot_design.slicing)
    "shoulder_out_disc": "어깨 출력 원판",
    "shoulder_hub_plate": "어깨 허브 판",
    "shoulder_retainer": "어깨 누름 틀",
    "shoulder_carrier": "어깨 서보 받침",
    "shoulder_bearing_pusher": "어깨 베어링을 미는 도구",
}


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str]]:
    return {
        "shoulder_out_disc": (out_disc(), (0.0, -1.0, 0.0), "black", "strength"),
        "shoulder_hub_plate": (hub_plate(), (0.0, -1.0, 0.0), "black", "strength"),
        "shoulder_retainer": (retainer(), (0.0, -1.0, 0.0), "black", "strength"),
        "shoulder_carrier": (carrier(), (0.0, 1.0, 0.0), "black", "strength"),
        # 팔에 달리지 않는 조립 도구다 (색은 상관없다)
        "shoulder_bearing_pusher": (bearing_pusher(), (0.0, 1.0, 0.0), "black", "strength"),
    }


def report() -> None:
    from horibot_design.parts import links  # 링크가 이 모듈의 발 치수를 쓰므로 여기서 부른다

    length = links.LINKS["upper_arm"][0]
    parts = assembly(links.body("upper_arm"), length)
    print(
        f"어깨 관절 (ST-3120, 6808): 원통 지름 {2 * R_DRUM:.1f}, 뒷덮개 {BACK_OUT:.2f} ~ 원통 앞 끝 {FRONT:.2f} ~ "
        f"출력 원판 {SEAM:.2f} ~ {ATOP:.2f}, 베어링 {B0:.2f} ~ {B0 + BRG_B:.2f}, 길이 {ATOP - BACK_OUT:.1f}, "
        f"J1 축에서 {BACK_OUT - J1_AXIS_Y:.1f} ~ {ATOP - J1_AXIS_Y:.1f}"
    )
    print("가정한 값 (뽑기 전에 잰다): " + ("; ".join(ASSUMED) or "없음"))
    print("\n뽑는 부품 (무게는 뽑아서 잰 부품에 맞춘 어림, 걸침은 바닥에 닿지 않고 아래를 보는 면)")
    made = printed()
    for name, (shape, up, color, preset) in made.items():
        bb = shape.bounding_box()
        over = overhangs(shape, up)
        print(
            f"  {name:19s} {color:5s} {bb.size.X:5.1f} × {bb.size.Y:5.1f} × {bb.size.Z:5.1f} mm  "
            f"{printed_mass_g(shape, up, preset):5.1f} g  걸침 {over.total:5.0f} mm² (거의 수평 {over.flat:.0f}, "
            f"가장 넓은 한 자리 {over.largest:.0f})"
        )
    mid = {n: mid_layer_levels(s, up) for n, (s, up, _c, _p) in made.items()}
    print(
        "층 가운데에 걸친 수평면 (한 층이 더 뽑힐지가 정해지지 않는다): "
        + (", ".join(f"{n} {z}" for n, z in mid.items() if z) or "없음")
    )
    print("\n".join(air_wall_lines(made)))
    paths = {name: j.nut_entry_overlap(part, c, a, s) for name, part, c, a, s in side_nuts()}
    print(
        "옆 홈에 너트를 곧게 밀어 넣을 때 겹침 [mm³]: "
        + (", ".join(f"{n} {v:.2f}" for n, v in paths.items() if v > 0.01) or "없음")
    )
    print(
        f"출력 원판 밑면의 너트가 들어가는 길과 원판의 겹침 [mm³]: {rim_nut_overlap(made['shoulder_out_disc'][0]):.2f}"
    )
    metal = sum(p.mass_g for p in parts if p.density > 0 and "핀" not in p.name)
    print(f"나사와 너트 {metal:.1f} g")
    hits = j.overlaps([p for p in parts if "핀" not in p.name])
    print(
        "\n겹침 [mm³]: " + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
    print("도는 부품과 서 있는 부품 사이 틈 [mm] (2.5 아래만)")
    for q in (0.0, 90.0, j.SOFT_DEG, j.STOP_DEG, -90.0, -j.SOFT_DEG, -j.STOP_DEG):
        gaps = sorted((d, a, b) for (a, b), d in clearances(parts, q).items())
        print(f"  {q:7.1f}°: " + ", ".join(f"{a}↔{b} {d:.2f}" for d, a, b in gaps[:5]))
    body = next(p for p in parts if p.name == "어깨 집")
    arm = next(p for p in parts if p.name == "위팔")
    pin = next(p for p in parts if "핀" in p.name)
    print(
        f"영점 핀 (관절 각 0°): 집과 틈 {pin.shape.distance_to(body.shape):.2f}, "
        f"위팔과 틈 {pin.shape.distance_to(arm.shape):.2f} (구멍 틈 0.15 ~ 0.18)"
    )


if __name__ == "__main__":
    report()
