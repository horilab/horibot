"""젠가 돌림판 한 벌 (jenga 갈래 rnd/006-turntable): 탑을 얹어 돌리는 판, 책상 뒤 가장자리에 무는 받침과 띠, 서보(XL330-M288)와
OpenRB-150 자리. 카메라 기둥과 책상 위 배치는 studies/turntable.py가 본다.

좌표(mm)는 돌림판 좌표다: 원점은 판의 축이 책상 면과 만나는 점, x는 로봇 베이스 좌표의 x(앞, 사람 쪽), y는 왼쪽, z는 위다.
로봇은 -y 면에서 일하고(밀기, 180° 돌린 뒤 나온 끝 물기), 받침 띠는 -x로 책상 뒤 가장자리까지 간다.

정한 것과 까닭
- 판은 지름 70 mm 둥근 판이다 (탑 75 × 75보다 작다). 그리퍼가 나온 끝을 옆에서 물 때 랙 집이 탑 면에서 5.7 mm 떨어져
  위아래로 45.9 mm씩 선다. 판이 탑 면 밖으로 나오면 그 몸통이 판에 걸려 아래 세 층을 못 문다 (책상 위와 같다). 판이 탑 면
  안쪽에 있으면 몸통이 판 옆으로 내려간다. 둥글어서 사람이 탑을 아무 각도로 놓아도 같다.
  - 놓는 틀림: 탑이 가운데에서 e만큼 벗어나면 판이 탑 면 밖으로 35 + e - 37.5 나온다. 몸통과 3 mm를 남기려면 e ≤ 5.2 mm다
    (1층만은 판 아래 테두리 턱 때문에 3.0 mm). 1층 바깥 블록의 무게 가운데(탑 가운데에서 25 mm)는 판 가장자리에서
    10 - e 안쪽이라, e 5 mm에서도 5 mm 안쪽이다.
- 판 윗면 높이 42 mm: 서보를 세워 넣는 쌓임(뒷면에 꽂는 선 자리 7 + 서보와 혼 26 + 통 4 + 틈 0.6 + 판 4.4)이 42다.
  블록 두 층 높이(36 mm)에는 들지 않는다. 42 mm면 1층을 물 때도 그리퍼 몸통 아래 끝이 책상에서 42 + 9 - 45.9 = 5.1 mm
  뜬다 (기준 3 mm. 36 mm면 -0.9 mm).
  - 팔 자세로 본 것 (studies/turntable.py의 reach, 탑 자리 (170, 180), 로봇 면 -y): 나온 끝 물기는 1 ~ 12층이 다 되고,
    밀기는 옆 블록 3층부터, 가운데 블록 4층부터다 (더 낮은 층은 팔이 그 높이로 눕지 못한다. 판과 상관없다). 판을 돌려
    빼는 블록은 1 ~ 12층 36개 가운데 29개다 (책상 위에서는 4 ~ 12층 26개).
- 로봇 면(-y) 쪽에는 판 둘레(반지름 35) 밖에 아무것도 없다. 받침의 귀(누름쇠 셋, 잠금)는 +x, +y, -x 쪽에만 있고 판 윗면보다 낮다.
- 무게는 625ZZ 굴림대 넷이 받는다 (축은 M3 × 12와 출력한 통, 반지름 27 mm). 판 밑면의 둥근 홈이 굴림대 폭을 물어 판의
  가운데를 잡는다 (옆 틈 0.2 mm). 굴림대가 판 안쪽에 있어 판이 기우는 팔이 19 mm로 짧다 (책상 위의 탑은 37.5 mm).
  그래서 판 아래 테두리의 턱 위에 누름쇠 셋을 얹어, 판이 0.4 mm 넘게 들리지 못하게 한다.
- 서보는 판 밑 가운데에 세운다. 혼에 통(drum)을 M2 넷으로 달고, 통과 판을 테이퍼 핀 하나로 잇는다. 핀을 빼면 판이 손으로
  돌고 통은 서보와 함께 가만있다. 핀 구멍은 판에 하나(탑 밑, 반지름 19 mm), 통에 30°마다 열둘이다. 핀은 탑이 없을 때 바꾼다.
- 잠금: +x·+y 쪽 기둥의 M3 × 20에 손잡이를 씌워 판 치마를 옆에서 민다 (너트 홈).
- 받침은 두 부품이다 (출력 범위): 돌림판 받침과 띠(base), 책상 뒤 가장자리에 무는 뒤 판(rear). 겹친 자리를 M3 × 8 넷과
  너트로 묶는다. 뒤 판의 턱이 책상 가장자리에 걸려, 다시 물어도 같은 자리와 방향에 온다.
- OpenRB-150은 띠 위의 통에 눕히고(OMX와 같은 구멍 간격, M2 × 6 넷), 뚜껑 판을 홈에 밀어 덮는다. USB는 뒤(-x)로 나간다.

    uv run python -m horibot_design.parts.turntable
"""

from __future__ import annotations

import functools
import math
from dataclasses import dataclass

from build123d import Align, Compound, Cone, Pos, Rot

from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.parts import joint as j
from horibot_design.parts.shapes import (
    box,
    cyl_x,
    cyl_y,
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

# ---- 탑과 그리퍼 (판 크기와 높이를 정하는 값) ----
BLOCK_T = jb.THICK
TOWER_HALF = jb.LENGTH / 2  # 탑 면까지 37.5
SIDE_BLOCK = jb.WIDTH  # 바깥 블록의 무게 가운데가 탑 가운데에서 떨어진 거리 25
GRIP_FROM_FACE = (
    24.0  # 옆에서 물 때 탑 면에서 무는 가운데까지 (studies/jenga.py의 GRIP_FROM_FACE와 같아야 한다)
)
BODY_GAP = GRIP_FROM_FACE - gp.HOUSE_HW  # 랙 집과 탑 면 사이 5.69
BODY_REACH = gp.END_OUT  # 도구 축에서 몸통 끝(귀)까지 45.9: 옆에서 물면 위아래로 선다
ROBOT_MARGIN = 3.0  # 팔과 둘레 사이에 남길 틈 (컨트롤러의 부딪힘 검사 여유)

# ---- 판 ----
PLATE_R = 35.0
PLATE_TOP = 42.0  # 판 윗면 (책상에서). 탑 밑 높이로 응용에 넘기는 값이다
PLATE_T = 4.0
PLATE_UNDER = PLATE_TOP - PLATE_T
TRACK_DEPTH = 1.0  # 굴림대가 드는 홈의 깊이
TRACK_Z = PLATE_UNDER + TRACK_DEPTH  # 굴림대 꼭대기 39.0
SKIRT_T = 1.6
SKIRT_RI = PLATE_R - SKIRT_T
SKIRT_BOTTOM = 3.6
BEAD_R = PLATE_R + 2.2  # 치마 아래 테두리의 턱 (누름쇠가 그 위에 온다)
BEAD_FLAT_TOP = SKIRT_BOTTOM + 1.6
BEAD_TOP = BEAD_FLAT_TOP + (
    BEAD_R - PLATE_R
)  # 45° 비탈의 꼭대기 7.4 (뒤집어 뽑을 때 받침 없이 선다)
TICK = (1.0, 0.4)  # 눈금 홈의 폭과 깊이 (15°마다, 홈만 펜으로 칠한다)
TICK_TOP = PLATE_TOP - 1.6
TICK_Z = {
    0: 20.0,
    90: 27.0,
    180: 27.0,
    270: 27.0,
}  # 눈금 홈의 아래 끝: 0°는 길고 90°마다 가운데 길이
TICK_Z_SHORT = 32.0

# ---- 굴림대 (625ZZ: 5 × 16 × 5) ----
BRG_ID, BRG_OD, BRG_W = 5.0, 16.0, 5.0
ROLLER_R = 27.0  # 굴림대 폭의 가운데가 판 축에서 떨어진 거리
ROLLER_Z = TRACK_Z - BRG_OD / 2  # 축 높이 31.0
ROLLER_AZ = (45.0, 135.0, 225.0, 315.0)
TRACK_SIDE = 0.2  # 홈과 굴림대 옆면 사이 (한쪽)
SLEEVE_FLANGE = (7.0, 0.6)  # 통의 턱: 지름, 두께 (안쪽 링을 기둥에서 띄운다)
SLEEVE_OD = 5.0  # 통의 바깥지름 (확인 필요: 검정 PLA로 5 mm 구멍에 끼워 본 값이 없다)
ROLLER_BOLT = 12.0  # M3 × 12: 머리 | 굴림대 5 | 턱 0.6 | 기둥 6.4
POST_R = (ROLLER_R - BRG_W / 2 - SLEEVE_FLANGE[1] - 7.0, ROLLER_R - BRG_W / 2 - SLEEVE_FLANGE[1])
POST_HW = 4.5
POST_TOP = ROLLER_Z + 2.4
BOLT_HEAD = (2.75, 3.0)  # 유두 렌치볼트 M3의 머리 반지름과 높이

# ---- 서보 XL330-M288 (확인 필요: ROBOTIS OMX 조립 STEP의 모형 DUMMY_X330_ASM에서 읽은 값이다. 실물을 재지 않았다) ----
X330_HW = 10.0  # 몸통 반폭
X330_NEAR, X330_FAR = 9.5, 24.5  # 출력축에서 가까운 끝, 먼 끝까지
X330_BODY = 23.0  # 뒷면에서 앞면까지
X330_HORN_TOP = 26.0  # 뒷면에서 혼 윗면까지
X330_HORN_R = 8.0
X330_HORN_PCD = 6.0  # 혼의 나사 구멍 넷 (지름 1.6)이 놓인 반지름
X330_PLUG = (
    (6.1, 9.9),
    (4.0, 14.0),
)  # 뒷면 커넥터 자리: |x| 범위, 먼 끝 쪽으로 y 범위 (선은 뒷면에서 꽂는다)
SERVO_CLEAR = 0.3  # 서보 둘레 여유 (확인 필요: 시험편 없이 잡은 값)
SERVO_SEAT = 7.0  # 서보 뒷면이 앉는 높이. 그 밑은 뒷면에 꽂은 플러그와 선이 드는 자리다 (확인 필요: 플러그가 나오는 길이)
HORN_TOP = SERVO_SEAT + X330_HORN_TOP  # 33.0
WALL_TOP = 19.0  # 서보 자리 벽의 높이
BLOCK_HX = X330_HW + SERVO_CLEAR + 2.2
BLOCK_Y = (-(X330_NEAR + SERVO_CLEAR + 2.2), X330_FAR + SERVO_CLEAR + 2.2)
SET_SCREW_Z = 16.0  # 서보를 먼 끝 벽 쪽으로 살짝 누르는 나사 (M3 × 8, 가까운 끝에서)
SET_BOSS_Y = -16.4
CABLE_Y = (1.0, 7.0)  # 서보 선이 -x로 나가는 홈 (135° 굴림대 기둥의 밑을 비킨다)

# ---- 통 (서보 혼에 다는 원판)과 테이퍼 핀 ----
HUB_R = 10.0
HORN_LIP = (X330_HORN_R + 0.2, 1.4)  # 혼 둘레를 감싸는 테: 안쪽 반지름, 내려온 길이
DRUM_TOP = HORN_TOP + 4.0  # 37.0
DISC_R = 23.5
DISC_Z0 = DRUM_TOP - 2.4  # 34.6 (굴림대 기둥 꼭대기 33.4 위)
CENTER_HOLE = 6.4  # 혼 가운데 나사 위
M2_FREE = 2.0 + 0.3 + j.HOLE_SLACK  # 확인 필요: M2 시험편이 없다 (cell_camera와 같은 값)
M2_TAP = 1.7  # 확인 필요: M2를 조여 넣는 구멍 (parts/base.py와 같은 임시 값)
HORN_SCREW = 8.0  # M2 × 8: 통 4.0 + 혼 4.0 (확인 필요: 혼 구멍 깊이, 가진 M2 볼트가 혼의 1.6 mm 구멍에 물리는지)
CENTER_UNDER = PLATE_UNDER - 0.4  # 판 가운데 밑면 37.6 (통과 0.6 띄운다)
BOSS_R = DISC_R
HEAD_POCKET = (9.5, PLATE_TOP - 2.0)  # 판 밑면의 M2 머리 자리: 반지름, 천장
PIN_R = 19.0  # 핀이 놓인 반지름
PIN_COUNT = 12
PIN_D0 = 5.5  # 핀 지름 (통 밑면 높이에서)
PIN_TAPER = 0.25  # 높이 1 mm에 지름이 느는 양 (1 : 4, 반각 7.1°)
PIN_TOP = (
    PLATE_TOP - 1.6
)  # 핀 윗면 (판 윗면보다 1.6 낮다: 구멍이 0.15 작게 뽑혀도 판 위로 나오지 않는다)
PIN_SLACK = 0.15  # 구멍 지름에 더하는 값 (확인 필요: 검정 세로 구멍이 줄어드는 양만큼)

# ---- 받침 ----
FLOOR_T = 1.2
FLOOR_R = 32.6
RIM = (31.4, 6.0)  # 치마 안쪽의 낮은 테: 안쪽 반지름, 높이 (먼지가 옆으로 곧게 못 든다)
NECK_T = 3.0  # 치마 밑을 지나는 곳의 두께
THICK_R = BEAD_R + 1.2  # 이 반지름 안은 NECK_T까지만 올라온다
STRAP_T = 5.0
STRAP_HW = 30.0
CLIP_AZ = (0.0, 90.0, 205.0)  # 누름쇠 셋 (띠 위의 것은 서보 선 홈을 비켜 205°에 둔다)
CLIP_Z = BEAD_TOP  # 누름쇠 밑면 7.4
CLIP_T = 2.4
CLIP_HW = 5.8
CLIP_POST = (THICK_R, THICK_R + 10.0)
CLIP_POST_HW = 8.0
CLIP_BOLT_R = THICK_R + 5.0
CLIP_IN = PLATE_R + 0.4  # 누름쇠 안쪽 끝
CLIP_BOLT = 8.0
LOCK_AZ = 45.0
LOCK_POST = (THICK_R, THICK_R + 9.0)
LOCK_HW = 6.0
LOCK_TOP = 20.0
LOCK_Z = 14.1  # 너트 홈(세로 폭 5.8)의 위아래 면이 층 경계에 온다
LOCK_NUT_R = THICK_R + 4.6
LOCK_BOLT = 20.0  # M3 × 20
KNOB = (8.0, 7.0)  # 잠금 손잡이: 반지름, 높이
TIE_SLOT = (
    (-58.0, -46.0),
    (-4.0, -1.0),
    (9.0, 12.0),
)  # 찍찍이 타이 구멍 둘: x 범위, y 범위 둘 (서보 선을 눕혀 잡는다)

# ---- OpenRB-150 (ROBOTIS OMX 조립 STEP의 보드 모형에서 읽었다) ----
ORB = (25.0, 66.0, 1.6)  # 보드 폭, 길이, 두께
ORB_HOLES = (20.5, 61.5)  # 나사 구멍 넷의 간격 (지름 2.5)
ORB_X = -96.0  # 보드 가운데. 긴 쪽이 x이고 USB-C 쪽 끝이 -x다
ORB_STANDOFF = (
    3.0  # 보드 밑면을 띠 윗면에서 띄운 높이 (OMX는 2 mm. 확인 필요: 보드 밑으로 나온 핀 길이)
)
ORB_TALL = 10.2  # 보드 밑면에서 가장 높은 부품(MKR 소켓)까지
ORB_OVER = 0.9  # 전원 단자가 +x 끝 밖으로 나온 길이
ORB_USB = (9.0, 4.3)  # USB-C 단자의 폭, 높이 (보드 윗면 위)
ORB_DXL = (13.75, 7.5)  # 옆으로 꽂는 다이나믹셀 단자: USB 쪽으로 보드 가운데에서, 플러그 폭
ORB_SCREW = 6.0  # M2 × 6
TRAY_WALL = 2.0
TRAY_GAP = 0.5
LID_T = 2.0
LID_SIDE = 1.5  # 뚜껑이 옆벽의 홈으로 들어간 길이 (한쪽)
LID_SLACK = 0.2
LID_RUN = 1.9  # 뚜껑 옆 비탈이 안으로 들어간 길이 (높이 2.0에 1.9: 45°보다 서 있다)
ORB_BOARD_Z = STRAP_T + ORB_STANDOFF  # 보드 밑면 8.0
LID_Z = math.ceil((ORB_BOARD_Z + ORB_TALL + 0.6) / LAYER - 1e-6) * LAYER  # 뚜껑 밑면 19.0
TRAY_TOP = LID_Z + LID_T + 0.4

# ---- 띠와 뒤 판 ----
EDGE = 230.0  # 판 축에서 책상 뒤 가장자리까지 (탑 가운데 x 170, 책상 뒤 끝 x -60)
REAR_DEPTH = 65.0  # 뒤 판이 가장자리에서 들어온 길이
LAP = 28.0  # 띠와 뒤 판이 겹치는 길이
TONGUE_T = 3.8  # 띠 끝(아래 겹)의 두께
LAP_GAP = 0.2
REAR_T = 8.2
LAP_BOLT = 8.0
LAP_BOLTS = ((7.0, 20.0), (7.0, -20.0), (21.0, 20.0), (21.0, -20.0))  # 겹침 시작에서 x, y
NUT_DEPTH = 2.6  # 밑면에서 눌러 끼우는 너트 자리의 깊이
REAR_Y = (-48.0, 92.0)  # 뒤 판의 y 범위 (로봇 왼쪽 날개 끝 y -57.65와 책상 왼쪽 끝 y +95 사이)
HOOK = (3.0, 10.0)  # 책상 가장자리에 거는 턱: 두께, 내려온 길이
HOOK_Y = (-12.0, 44.0)  # 턱은 클램프 둘 사이에만 둔다
CLAMP_Y = (-30.0, 60.0)  # 클램프 둘이 무는 자리 (y)
CLAMP_IN = 25.0  # 가장자리에서 무는 가운데까지
# 확인 필요: 두꺼운 플라스틱 클램프는 재지 않았다 (hardware.md의 사진 어림: 다 벌린 틈 약 60, 위 턱이 약 50 들어간다)
CLAMP_OPEN, CLAMP_REACH, CLAMP_JAW_W = 60.0, 50.0, 30.0
DESK_T = 40.0
PILLAR_NUTS = tuple(
    (x, y) for x in (13.0, 28.0, 43.0, 58.0) for y in (-14.0, 14.0)
)  # 가장자리에서 x, y
# 왼쪽 끝의 너트 둘: 나오는 끝면을 비스듬히 보는 카메라(studies/turntable.py의 cam_exit)의 기둥 발 (클램프 2의 바깥)
SIDE_NUTS = ((20.0, 84.0), (50.0, 84.0))
DIMPLE = (0.8, 0.4)  # 점무늬 홈의 반지름과 깊이 (D405가 깊이를 읽게 펜으로 칠한다)

PROVISIONAL = (
    "XL330 치수와 혼 구멍 (OMX STEP 모형 값, 실물 사진으로 맞춘다)",
    "XL330 뒷면에 꽂은 플러그가 나오는 길이 (자리 7 mm)",
    "가진 M2 볼트가 혼의 1.6 mm 구멍에 물리는지, 혼 구멍 깊이",
    "플라스틱 클램프: 다 벌린 틈, 위 턱이 들어가는 깊이와 폭, 패드 지름",
    "OpenRB-150 밑면으로 나온 핀 길이 (띄운 높이 3 mm), USB 플러그 크기",
    "M3 × 12 일곱 개(굴림대 넷, 그 밖 예비), M3 × 20 하나, M2 × 8 넷, M2 × 6 넷이 남아 있는지",
    "굴림대 통(지름 5.0)과 테이퍼 핀 구멍(+0.15)의 맞춤: 검정 PLA 시험편 값이 없다",
)

LABELS = {
    "turntable_base": "돌림판 받침과 띠",
    "turntable_rear": "돌림판 뒤 판 (클램프 자리)",
    "turntable_plate": "돌림판 판",
    "turntable_drum": "돌림판 통 (서보 혼)",
    "turntable_pin": "돌림판 테이퍼 핀",
    "turntable_plug": "돌림판 핀 구멍 마개",
    "turntable_sleeve": "굴림대 통",
    "turntable_clip": "돌림판 누름쇠",
    "turntable_knob": "잠금 손잡이",
    "turntable_openrb_lid": "OpenRB 뚜껑",
}


def _turn(shape: Compound, az: float) -> Compound:
    """z축 둘레로 돌린다. 반지름 쪽이 +x, 접선 쪽이 +y인 형상을 방위각 az [°]에 놓는다."""
    return solid(Rot(0, 0, az) * shape)


def _ring(r_in: float, r_out: float, z0: float, z1: float) -> Compound:
    return solid(cyl_z(r_out, z0, z1) - cyl_z(r_in, z0 - 0.01, z1 + 0.01))


def _cone(r0: float, r1: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> Compound:
    return solid(
        Pos(x, y, z0) * Cone(r0, r1, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )


def _check(shape: Compound, name: str) -> Compound:
    if not shape.is_valid or len(shape.solids()) != 1:
        raise RuntimeError(f"{name} 형상이 깨졌다 (입체 {len(shape.solids())}개)")
    return shape


def pin_d(z: float) -> float:
    """높이 z에서의 테이퍼 핀 지름."""
    return PIN_D0 + (z - DISC_Z0) * PIN_TAPER


def _pin_hole(x: float, y: float, z0: float, z1: float) -> Compound:
    """테이퍼 핀 구멍 (z0 ~ z1을 조금 넘게)."""
    a, b = z0 - 0.5, z1 + 0.5
    return _cone((pin_d(a) + PIN_SLACK) / 2, (pin_d(b) + PIN_SLACK) / 2, a, b, x, y)


def _dimples(zones: list[tuple[float, float, float, float]], top: float, count: int) -> Compound:
    """점무늬 홈: zones(x0, x1, y0, y1) 안에 고르게 흩은 얕은 둥근 홈 count개 (윗면이 z = top)."""
    r, depth = DIMPLE
    cut: Compound | None = None
    area = sum((x1 - x0) * (y1 - y0) for x0, x1, y0, y1 in zones)
    k = 0
    for x0, x1, y0, y1 in zones:
        n = max(1, round(count * (x1 - x0) * (y1 - y0) / area))
        for _ in range(n):
            k += 1
            # 황금비 수열: 줄이 서지 않고 고르게 흩어진다
            u, v = (k * 0.6180339887) % 1.0, (k * 0.7548776662) % 1.0
            x = x0 + r + 0.6 + u * (x1 - x0 - 2 * r - 1.2)
            y = y0 + r + 0.6 + v * (y1 - y0 - 2 * r - 1.2)
            one = cyl_z(r, top - depth, top + 0.1, x, y)
            cut = solid(one) if cut is None else solid(cut + one)
    assert cut is not None
    return cut


def _nut_seat_below(x: float, y: float, top: float) -> Compound:
    """밑면(z = 0, 뽑을 때 바닥)에서 눌러 끼우는 M3 너트 자리와 그 위 볼트 구멍 (top까지).

    자리의 천장은 허공에 뽑힌다: 천장 첫 층은 구멍 폭의 긴 구멍이 맞변을 0.6씩 넘어 살 위에서 돌고, 둘째 층은 구멍 폭의
    네모다 (shapes.slot_ceiling과 같은 수). 둥근 구멍은 그 위부터다.
    """
    af, hole = j.K_NUT_AF, j.K_M3_FREE
    cut = j.hex_z(x, y, -0.01, NUT_DEPTH, af)
    hw, half = hole / 2, af / 2 + 0.6
    cut += box(x - hw, x + hw, y - half, y + half, NUT_DEPTH - 0.01, NUT_DEPTH + LAYER)
    cut += box(x - hw, x + hw, y - hw, y + hw, NUT_DEPTH + LAYER - 0.01, NUT_DEPTH + 2 * LAYER)
    cut += cyl_z(hole / 2, NUT_DEPTH + 2 * LAYER - 0.01, top + 0.01, x, y)
    return solid(cut)


# ------------------------------------------------------------------------------------------------
# 도는 것: 판, 통, 핀


@functools.cache
def plate() -> Compound:
    """판 (핀 구멍이 방위각 0°). 윗면을 바닥에 두고 뒤집어 뽑는다: 치마와 턱이 위로 서고 걸치는 면이 없다."""
    p = cyl_z(PLATE_R, PLATE_UNDER, PLATE_TOP)
    p += cyl_z(BOSS_R, CENTER_UNDER, PLATE_UNDER + 0.01)
    p += _ring(SKIRT_RI, PLATE_R, SKIRT_BOTTOM, PLATE_UNDER + 0.01)
    bead = cyl_z(BEAD_R, SKIRT_BOTTOM, BEAD_FLAT_TOP) + _cone(
        BEAD_R, PLATE_R, BEAD_FLAT_TOP - 0.01, BEAD_TOP
    )
    p += solid(bead - cyl_z(SKIRT_RI, SKIRT_BOTTOM - 1.0, BEAD_TOP + 1.0))
    half = BRG_W / 2 + TRACK_SIDE
    p -= _ring(ROLLER_R - half, ROLLER_R + half, PLATE_UNDER - 0.01, TRACK_Z)
    p -= cyl_z(HEAD_POCKET[0], CENTER_UNDER - 0.01, HEAD_POCKET[1])
    p -= _pin_hole(PIN_R, 0.0, CENTER_UNDER, PLATE_TOP)
    w, d = TICK
    for k in range(24):
        az = 15 * k
        z0 = TICK_Z.get(az, TICK_Z_SHORT)
        p -= _turn(box(PLATE_R - d, PLATE_R + 1.0, -w / 2, w / 2, z0, TICK_TOP), az)
    return _check(solid(p), "판")


@functools.cache
def drum() -> Compound:
    """통: 서보 혼 위에 앉아 M2 넷으로 묶이고, 원판의 테이퍼 구멍 열둘 가운데 하나에 핀이 든다. 윗면을 바닥에 두고
    뒤집어 뽑는다."""
    d = cyl_z(DISC_R, DISC_Z0, DRUM_TOP) + cyl_z(HUB_R, HORN_TOP, DRUM_TOP)
    d += _ring(HORN_LIP[0], HUB_R, HORN_TOP - HORN_LIP[1], HORN_TOP + 0.01)
    d -= cyl_z(CENTER_HOLE / 2, HORN_TOP - 1.0, DRUM_TOP + 1.0)
    for az in (0.0, 90.0, 180.0, 270.0):
        x, y = j.polar(X330_HORN_PCD, az)
        d -= cyl_z(M2_FREE / 2, HORN_TOP - 1.0, DRUM_TOP + 1.0, x, y)
    for k in range(PIN_COUNT):
        x, y = j.polar(PIN_R, 15.0 + 360.0 / PIN_COUNT * k)
        d -= _pin_hole(x, y, DISC_Z0, DRUM_TOP)
    return _check(solid(d), "통")


def _taper(z0: float, z1: float) -> Compound:
    """테이퍼 핀의 몸통. 가운데를 M3 볼트를 돌려 넣는 구멍으로 뚫는다 (볼트를 물려 잡아 뽑는다)."""
    p = _cone(pin_d(z0) / 2, pin_d(z1) / 2, z0, z1, PIN_R, 0.0)
    return solid(p - cyl_z(j.M3_TAP / 2, z0 - 0.1, z1 + 0.1, PIN_R, 0.0))


@functools.cache
def pin() -> Compound:
    """테이퍼 핀 (판의 핀 구멍 자리). 넓은 쪽을 바닥에 두고 뽑는다. 윗면의 구멍에 M3 볼트를 돌려 넣어 뽑는다."""
    return _check(_taper(DISC_Z0, PIN_TOP), "핀")


@functools.cache
def plug() -> Compound:
    """핀 구멍 마개: 손으로 돌릴 때(핀을 뺐을 때) 판의 구멍만 메운다. 통에 닿지 않는다."""
    return _check(_taper(CENTER_UNDER + 0.2, PIN_TOP), "마개")


# ------------------------------------------------------------------------------------------------
# 받침


def _orb_xy(xb: float, yb: float) -> tuple[float, float]:
    """보드 좌표(xb 폭 쪽, yb 길이 쪽으로 USB 끝이 +) → 돌림판 좌표."""
    return ORB_X - yb, xb


def _tray_x() -> tuple[float, float]:
    """보드 통 안쪽의 x 범위 (USB 쪽 끝, 전원 단자 쪽 끝)."""
    return ORB_X - ORB[1] / 2 - TRAY_GAP, ORB_X + ORB[1] / 2 + ORB_OVER + TRAY_GAP


def _lid_profile(slack: float) -> list[tuple[float, float]]:
    """뚜껑의 단면 (y, z): 밑이 넓고 옆이 비탈이다. slack은 옆과 위에 더하는 틈이다 (밑은 옆벽의 턱에 얹힌다)."""
    wide = ORB[0] / 2 + TRAY_GAP + LID_SIDE + slack
    narrow = wide - LID_RUN
    z0, z1 = LID_Z, LID_Z + LID_T + slack
    return [
        (-wide, z0),
        (wide, z0),
        (wide, z0 + LAYER),
        (narrow, z1),
        (-narrow, z1),
        (-wide, z0 + LAYER),
    ]


def _tray() -> tuple[Compound, Compound]:
    """OpenRB 통에서 더할 것과 뺄 것."""
    x0, x1 = _tray_x()
    hw = ORB[0] / 2 + TRAY_GAP
    out_hw = hw + LID_SIDE + LID_SLACK + 1.8
    add = box(x0 - TRAY_WALL, x1 + TRAY_WALL, -out_hw, out_hw, STRAP_T - 0.01, TRAY_TOP)
    cut = box(x0, x1, -hw, hw, STRAP_T, TRAY_TOP + 1.0)
    # 뚜껑이 -x 끝에서 밀려 들어와 +x 끝 벽에 닿는다
    cut += j.prism_x(_lid_profile(LID_SLACK), x0 - TRAY_WALL - 1.0, x1)
    cut += box(x0 - TRAY_WALL - 1.0, x0 + 0.01, -hw, hw, LID_Z - 0.01, TRAY_TOP + 1.0)
    # USB 플러그가 드는 틈 (-x 끝 벽)
    usb = ORB_USB[0] / 2 + 2.5
    cut += box(x0 - TRAY_WALL - 1.0, x0 + 0.01, -usb, usb, ORB_BOARD_Z + ORB[2] - 1.0, LID_Z + 0.01)
    # 다이나믹셀 플러그가 옆(+y)에서 드는 창
    xd, _ = _orb_xy(0.0, ORB_DXL[0])
    half = ORB_DXL[1] / 2 + 0.75
    cut += box(xd - half, xd + half, hw - 0.01, out_hw + 1.0, ORB_BOARD_Z, LID_Z)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            x, y = _orb_xy(sx * ORB_HOLES[0] / 2, sy * ORB_HOLES[1] / 2)
            cut -= cyl_z(2.5, STRAP_T - 0.02, ORB_BOARD_Z, x, y)  # 보드를 받치는 기둥은 남긴다
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            x, y = _orb_xy(sx * ORB_HOLES[0] / 2, sy * ORB_HOLES[1] / 2)
            cut += cyl_z(M2_TAP / 2, 1.0, ORB_BOARD_Z + 1.0, x, y)
    return solid(add), solid(cut)


@functools.cache
def base(edge: float = EDGE) -> Compound:
    """돌림판 받침과 띠. 바닥을 판에 두고 그대로 뽑는다. edge는 판 축에서 책상 뒤 가장자리까지다."""
    x_lap0 = -edge + REAR_DEPTH  # 겹침 시작 (뒤 판 몸통의 앞 끝)
    x_lap1 = x_lap0 + LAP
    b = cyl_z(FLOOR_R, 0.0, FLOOR_T) + _ring(RIM[0], FLOOR_R, 0.0, RIM[1])
    # 띠: 치마 밑은 얇게, 그 밖은 STRAP_T, 뒤 판과 겹치는 끝은 TONGUE_T
    b += box(x_lap0, -24.0, -STRAP_HW, STRAP_HW, 0.0, NECK_T)
    b += box(x_lap0, x_lap1, -STRAP_HW, STRAP_HW, 0.0, TONGUE_T)
    thick = box(x_lap1, -20.0, -STRAP_HW, STRAP_HW, 0.0, STRAP_T)
    b += solid(thick - cyl_z(THICK_R, NECK_T, STRAP_T + 1.0))
    # 서보 자리: 선 자리 위의 벽
    hx = BLOCK_HX
    b += box(-hx, hx, BLOCK_Y[0], BLOCK_Y[1], 0.0, WALL_TOP)
    b += box(-4.5, 4.5, SET_BOSS_Y, BLOCK_Y[0] + 0.01, 0.0, SET_SCREW_Z + 5.0)
    # 굴림대 기둥
    for az in ROLLER_AZ:
        b += _turn(box(POST_R[0], POST_R[1], -POST_HW, POST_HW, 0.0, POST_TOP), az)
    # 누름쇠 기둥 셋과 잠금 기둥: 치마 밑은 얇은 귀로 잇는다
    for az in CLIP_AZ:
        ear = box(FLOOR_R - 4.0, CLIP_POST[1], -CLIP_POST_HW, CLIP_POST_HW, 0.0, NECK_T)
        ear += box(CLIP_POST[0], CLIP_POST[1], -CLIP_POST_HW, CLIP_POST_HW, 0.0, CLIP_Z)
        for s in (1.0, -1.0):  # 누름쇠가 돌지 않게 양옆에서 잡는 턱
            y0, y1 = sorted((s * (CLIP_HW + 0.2), s * CLIP_POST_HW))
            ear += box(CLIP_POST[0], CLIP_POST[1], y0, y1, CLIP_Z - 0.01, CLIP_Z + 1.0)
        b += _turn(solid(ear), az)
    ear = box(FLOOR_R - 4.0, LOCK_POST[1], -LOCK_HW, LOCK_HW, 0.0, NECK_T)
    ear += box(LOCK_POST[0], LOCK_POST[1], -LOCK_HW, LOCK_HW, 0.0, LOCK_TOP)
    b += _turn(solid(ear), LOCK_AZ)
    tray_add, tray_cut = _tray()
    b += tray_add

    # ---- 따내기 ----
    c = SERVO_CLEAR
    cut = box(-(X330_HW + c), X330_HW + c, -(X330_NEAR + c), X330_FAR + c, SERVO_SEAT, 60.0)
    # 뒷면 커넥터 밑의 빈자리(-x 쪽 것)와 선이 -x로 나가는 홈: 위가 트여, 선을 꽂은 서보를 내리면 선이 홈으로 든다
    (px0, px1), (_, py1) = X330_PLUG
    cut += box(-px1 - 1.6, -px0 + 1.1, CABLE_Y[0] - 0.5, py1 + 1.5, -1.0, SERVO_SEAT + 0.01)
    cut += box(-hx - 1.0, -px0, CABLE_Y[0], CABLE_Y[1], -1.0, WALL_TOP + 1.0)
    cut += box(-(THICK_R + 5.6), -hx - 0.5, CABLE_Y[0], CABLE_Y[1], -1.0, RIM[1] + 0.1)
    cut += cyl_y(j.M3_TAP / 2, SET_BOSS_Y - 1.0, -(X330_NEAR + c) + 1.0, 0.0, SET_SCREW_Z)
    for az in ROLLER_AZ:
        cut += _turn(cyl_x(j.M3_TAP / 2, POST_R[0] - 1.0, POST_R[1] + 1.0, 0.0, ROLLER_Z), az)
    for az in CLIP_AZ:
        cut += _turn(cyl_z(j.M3_TAP / 2, 0.4, CLIP_Z + 2.0, CLIP_BOLT_R, 0.0), az)
    lock = teardrop(
        (LOCK_POST[0] - 1.0, 0.0, LOCK_Z),
        (1.0, 0.0, 0.0),
        LOCK_POST[1] - LOCK_POST[0] + 2.0,
        j.K_M3_FREE_H,
        (0.0, 0.0, 1.0),
    )
    lock += nut_trap(
        (LOCK_NUT_R, 0.0, LOCK_Z), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), LOCK_HW + 1.0, *j.K_NUT_SLOT
    )
    cut += _turn(solid(lock), LOCK_AZ)
    (tx0, tx1), *tie_y = TIE_SLOT
    for y0, y1 in tie_y:
        cut += box(tx0, tx1, y0, y1, -1.0, STRAP_T + 1.0)
    for dx, y in LAP_BOLTS:
        cut += _nut_seat_below(x_lap0 + dx, y, TONGUE_T)
    b = solid(b - cut)
    b = solid(b - tray_cut)
    return _check(b, "받침")


@functools.cache
def rear(edge: float = EDGE) -> Compound:
    """뒤 판: 책상 뒤 가장자리에 턱을 걸고 클램프 둘로 문다. 윗면을 바닥에 두고 뒤집어 뽑는다 (턱과 겹침 혀가 받침 없이
    선다). 카메라 기둥의 발은 밑면에서 눌러 끼운 너트에 문다: 가운데 두 줄 여덟(15 mm 간격)과 왼쪽 끝의 둘."""
    x_e = -edge
    x0 = x_e + REAR_DEPTH
    r = box(x_e, x0, REAR_Y[0], REAR_Y[1], 0.0, REAR_T)
    r += box(x0 - 0.01, x0 + LAP - 0.4, -STRAP_HW, STRAP_HW, TONGUE_T + LAP_GAP, REAR_T)
    r += box(x_e - HOOK[0], x_e + 0.01, HOOK_Y[0], HOOK_Y[1], -HOOK[1], REAR_T)
    for dx, y in LAP_BOLTS:
        r -= cyl_z(j.K_M3_FREE / 2, TONGUE_T - 1.0, REAR_T + 1.0, x0 + dx, y)
    for dx, y in (*PILLAR_NUTS, *SIDE_NUTS):
        r -= j.hex_z(x_e + dx, y, -0.01, NUT_DEPTH, j.K_NUT_AF)
        r -= cyl_z(j.K_M3_FREE / 2, NUT_DEPTH - 0.01, REAR_T + 1.0, x_e + dx, y)
    zones = [
        (x_e + 2.0, x0 - 2.0, 20.0, 46.0),
        (x_e + 2.0, x0 - 2.0, -24.0, -19.0),
    ]
    r -= _dimples(zones, REAR_T, 28)
    return _check(solid(r), "뒤 판")


# ------------------------------------------------------------------------------------------------
# 작은 부품


@functools.cache
def sleeve() -> Compound:
    """굴림대 통 (부품 좌표: 축이 z, 턱이 밑). 625ZZ의 5 mm 구멍에 끼워 M3 볼트로 기둥에 조인다."""
    d, t = SLEEVE_FLANGE
    s = cyl_z(d / 2, 0.0, t) + cyl_z(SLEEVE_OD / 2, 0.0, t + BRG_W)
    return _check(solid(s - cyl_z(j.K_M3_FREE / 2, -1.0, t + BRG_W + 1.0)), "굴림대 통")


def clip(az: float = 0.0) -> Compound:
    """누름쇠: 기둥 위에 M3 × 8로 얹어, 안쪽 끝이 판 치마의 턱 위에 온다."""
    c = box(CLIP_IN, CLIP_POST[1] - 0.4, -CLIP_HW, CLIP_HW, CLIP_Z, CLIP_Z + CLIP_T)
    c -= cyl_z(j.K_M3_FREE / 2, CLIP_Z - 1.0, CLIP_Z + CLIP_T + 1.0, CLIP_BOLT_R, 0.0)
    return _check(_turn(solid(c), az), "누름쇠")


@functools.cache
def knob() -> Compound:
    """잠금 손잡이 (부품 좌표: 축이 z). 볼트 머리를 위에서 자리에 넣고 볼트가 밑으로 나온다."""
    r, h = KNOB
    k = cyl_z(r, 0.0, h)
    for n in range(8):
        x, y = j.polar(r + 0.6, 45.0 * n)
        k -= cyl_z(1.6, -1.0, h + 1.0, x, y)
    k -= cyl_z(j.K_M3_FREE / 2, -1.0, h + 1.0)
    k -= cyl_z(BOLT_HEAD[0] + 0.15, h - BOLT_HEAD[1] - 0.2, h + 1.0)
    return _check(solid(k), "손잡이")


@functools.cache
def lid() -> Compound:
    """OpenRB 뚜껑: 옆벽의 비탈 홈에 -x 끝에서 밀어 넣는 판. 넓은 밑면을 바닥에 두고 뽑는다."""
    x0, x1 = _tray_x()
    plate_ = j.prism_x(_lid_profile(0.0), x0 - TRAY_WALL, x1 - LID_SLACK)
    hw = ORB[0] / 2 + TRAY_GAP - 2.5
    plate_ -= _dimples([(x0 + 2.0, x1 - 4.0, -hw, hw)], LID_Z + LID_T, 24)
    return _check(solid(plate_), "뚜껑")


# ------------------------------------------------------------------------------------------------
# 산 부품의 모형과 조립


def servo() -> Compound:
    """XL330 모형: 몸통과 혼 (서보 자리에 앉은 자리, 먼 끝이 +y)."""
    s = box(-X330_HW, X330_HW, -X330_NEAR, X330_FAR, SERVO_SEAT, SERVO_SEAT + X330_BODY)
    return solid(s + cyl_z(X330_HORN_R, SERVO_SEAT + X330_BODY - 0.01, HORN_TOP))


def roller(az: float) -> Compound:
    """굴림대 625ZZ 하나 (방위각 az)."""
    r0, r1 = ROLLER_R - BRG_W / 2, ROLLER_R + BRG_W / 2
    ring = cyl_x(BRG_OD / 2, r0, r1, 0.0, ROLLER_Z) - cyl_x(
        BRG_ID / 2, r0 - 0.1, r1 + 0.1, 0.0, ROLLER_Z
    )
    return _turn(solid(ring), az)


def roller_sleeve(az: float) -> Compound:
    """굴림대 통을 끼운 자리 (턱이 기둥 쪽)."""
    turned = Pos(POST_R[1], 0.0, ROLLER_Z) * (Rot(0, 90, 0) * sleeve())
    return _turn(solid(turned), az)


def roller_bolt(az: float) -> Compound:
    """굴림대 볼트 M3 × 12 (머리가 바깥)."""
    head0 = ROLLER_R + BRG_W / 2
    bolt = cyl_x(j.M3_TAP / 2 - 0.01, head0 - ROLLER_BOLT, head0 + 0.01, 0.0, ROLLER_Z)  # 나사산 골
    bolt += cyl_x(BOLT_HEAD[0], head0, head0 + BOLT_HEAD[1], 0.0, ROLLER_Z)
    return _turn(solid(bolt), az)


def openrb() -> Compound:
    """OpenRB-150 모형: 보드와 가장 높은 부품까지의 덩어리 (가운데 띠), USB 단자."""
    x0, y0 = _orb_xy(-ORB[0] / 2, ORB[1] / 2)
    x1, y1 = _orb_xy(ORB[0] / 2, -ORB[1] / 2)
    z = ORB_BOARD_Z
    b = box(x0, x1, y0, y1, z, z + ORB[2])
    b += box(x0 + 5.0, x1 + ORB_OVER, y0 + 1.0, y1 - 1.0, z + ORB[2] - 0.01, z + ORB_TALL)
    usb = ORB_USB[0] / 2
    b += box(x0 - 0.1, x0 + 8.0, -usb, usb, z + ORB[2] - 0.01, z + ORB[2] + ORB_USB[1])
    return solid(b)


def clamp(y: float, edge: float = EDGE) -> Compound:
    """플라스틱 C 클램프의 모형 (그림용, 가정 치수: CLAMP_*와 사진 어림). 등을 책상 가장자리에 붙이고, 위 턱이 뒤 판을
    누르고 나사가 책상 밑면을 민다."""
    x_e = -edge
    hw, jaw_t, spine_t = CLAMP_JAW_W / 2, 12.0, 14.0
    low = REAR_T - CLAMP_OPEN - 10.0  # 아래 턱의 윗면 (나사를 다 풀었을 때 패드 두께 10)
    c = box(x_e - spine_t, x_e + CLAMP_REACH, y - hw, y + hw, REAR_T, REAR_T + jaw_t)
    c += box(x_e - spine_t, x_e, y - hw, y + hw, low - jaw_t, REAR_T + jaw_t)
    c += box(x_e - spine_t, x_e + CLAMP_REACH - 15.0, y - hw, y + hw, low - jaw_t, low)
    x_s = x_e + CLAMP_REACH - 30.0  # 나사 축 (C자 안쪽 등에서 약 20)
    c += cyl_z(5.0, low - jaw_t - 35.0, -DESK_T - 6.0, x_s, y)
    c += cyl_z(15.0, -DESK_T - 6.0, -DESK_T, x_s, y)
    c += cyl_z(11.0, low - jaw_t - 47.0, low - jaw_t - 35.0, x_s, y)
    return solid(c)


@dataclass(frozen=True)
class Placed:
    name: str
    shape: Compound
    printed: bool
    spins: bool = False  # 판과 함께 도는가


def assembly(plate_az: float = 0.0, edge: float = EDGE) -> list[Placed]:
    """조립한 자리의 부품들 (돌림판 좌표). plate_az는 판이 돈 각 [°]이고, 통은 핀으로 판에 묶여 같이 돈다."""
    spin = [
        Placed("판", _turn(plate(), plate_az), True, True),
        Placed("통", _turn(drum(), plate_az - 15.0), True, True),
        Placed("핀", _turn(pin(), plate_az), True, True),
    ]
    fixed = [
        Placed("받침", base(edge), True),
        Placed("뒤 판", rear(edge), True),
        Placed("서보", servo(), False),
        Placed("OpenRB", openrb(), False),
        Placed("뚜껑", lid(), True),
        Placed("잠금 손잡이", lock_knob(), True),
    ]
    for az in ROLLER_AZ:
        fixed.append(Placed(f"굴림대 {az:.0f}", roller(az), False))
        fixed.append(Placed(f"굴림대 통 {az:.0f}", roller_sleeve(az), True))
        fixed.append(Placed(f"굴림대 볼트 {az:.0f}", roller_bolt(az), False))
    for az in CLIP_AZ:
        fixed.append(Placed(f"누름쇠 {az:.0f}", clip(az), True))
    return spin + fixed


def lock_knob(back: float = 1.0) -> Compound:
    """잠금 손잡이를 볼트에 씌운 자리. back은 볼트 끝이 치마에서 물러난 거리다."""
    tip = PLATE_R + back
    face = tip + LOCK_BOLT  # 볼트 머리 밑면
    turned = Pos(face - (KNOB[1] - BOLT_HEAD[1] - 0.2), 0.0, LOCK_Z) * (Rot(0, 90, 0) * knob())
    return _turn(solid(turned), LOCK_AZ)


def overlaps(parts: list[Placed], tol: float = 0.05) -> dict[tuple[str, str], float]:
    """겹친 부피 [mm³] (tol 넘는 것만)."""
    out: dict[tuple[str, str], float] = {}
    for i, a in enumerate(parts):
        for b in parts[i + 1 :]:
            if far_apart(a.shape, b.shape, 0.0) or a.shape.distance_to(b.shape) > 1e-6:
                continue
            v = solid(a.shape & b.shape).volume
            if v > tol:
                out[(a.name, b.name)] = v
    return out


def spin_gap(parts: list[Placed]) -> tuple[float, str, str]:
    """도는 것과 안 도는 것 사이의 가장 좁은 틈 [mm]과 그 쌍 (굴림대와 판의 홈 바닥은 닿는 자리라 뺀다)."""
    best = (1e9, "", "")
    for a in parts:
        if not a.spins:
            continue
        for b in parts:
            rests = (
                a.name == "판" and len(b.name.split()) == 2 and b.name.startswith("굴림대 ")
            ) or (a.name == "통" and b.name == "서보")
            if b.spins or rests:
                continue
            if far_apart(a.shape, b.shape, 3.0):
                continue
            d = a.shape.distance_to(b.shape)
            if d < best[0]:
                best = (d, a.name, b.name)
    return best


# ------------------------------------------------------------------------------------------------
# 검사


def grip_access(layer: int, off_center: float = 0.0, top: float = PLATE_TOP) -> dict[str, float]:
    """판 위 layer층 블록의 나온 끝을 옆에서 물 때의 틈 [mm]. off_center는 탑이 판 가운데에서 로봇 반대쪽으로 벗어난 양."""
    axis = top + BLOCK_T * (layer - 0.5)
    body_bottom = axis - BODY_REACH
    body_r = TOWER_HALF + BODY_GAP - off_center  # 몸통의 탑 쪽 면이 판 축에서 떨어진 거리
    edge = PLATE_R if body_bottom > BEAD_TOP else BEAD_R  # 몸통 높이에 있는 판의 가장 바깥
    return {
        "몸통 아래 끝과 책상 사이": body_bottom,
        "몸통과 판 가장자리 사이 (옆으로)": body_r - edge,
    }


def off_center_limit(layer: int, top: float = PLATE_TOP) -> float:
    """layer층을 물 수 있는 탑의 벗어남 한계 [mm] (몸통과 판 사이에 ROBOT_MARGIN을 남긴다). 음수면 그 층은 못 문다."""
    g = grip_access(layer, 0.0, top)
    if g["몸통 아래 끝과 책상 사이"] < ROBOT_MARGIN:
        return -1.0
    return g["몸통과 판 가장자리 사이 (옆으로)"] - ROBOT_MARGIN


def stability() -> dict[str, float]:
    """넘어짐 여유 [mm]."""
    worst = ROLLER_R * math.cos(math.radians(45.0))
    return {
        "책상 위 탑이 기우는 팔 (탑 면까지)": TOWER_HALF,
        "판 위 탑이 기우는 팔 (판 가장자리까지)": PLATE_R,
        "판이 굴림대 위에서 기우는 팔 (굴림대 사이 쪽)": worst,
        "판이 굴림대 위에서 기우는 팔 (굴림대 쪽)": ROLLER_R,
        "누름쇠에 닿기까지 판이 들리는 높이": CLIP_Z - (BEAD_TOP - (CLIP_IN - PLATE_R)),
        "1층 바깥 블록의 무게 가운데가 판 가장자리 안쪽 (가운데에 놓았을 때)": PLATE_R - SIDE_BLOCK,
    }


def checks(edge: float = EDGE) -> dict[str, float]:
    """치수로 셈하는 틈과 물림 [mm]."""
    head_r = ROLLER_R + BRG_W / 2 + BOLT_HEAD[1]
    corner = math.hypot(X330_HW, X330_FAR)
    radial = (X330_HW + X330_FAR) / math.sqrt(2)  # 서보 먼 끝 모서리의 45° 쪽 반지름 좌표
    tangential = (X330_FAR - X330_HW) / math.sqrt(2)
    x0, x1 = _tray_x()
    base_len = CLIP_POST[1] + edge - REAR_DEPTH
    return {
        "굴림대 볼트 머리와 치마 사이": SKIRT_RI - head_r,
        "굴림대 볼트가 기둥에 물린 길이": ROLLER_BOLT - BRG_W - SLEEVE_FLANGE[1],
        "굴림대와 서보 먼 끝 모서리 사이 (접선 쪽)": tangential - BRG_OD / 2,
        "서보 먼 끝 모서리의 반지름 좌표와 굴림대 안쪽 면": (ROLLER_R - BRG_W / 2) - radial,
        "서보 먼 끝 모서리 반지름": corner,
        "통 원판과 굴림대 기둥 사이": DISC_Z0 - POST_TOP,
        "통 원판과 굴림대 사이 (반지름)": (ROLLER_R - BRG_W / 2) - DISC_R,
        "통과 판 가운데 밑면 사이": CENTER_UNDER - DRUM_TOP,
        "통의 테와 서보 앞면 사이": HORN_TOP - HORN_LIP[1] - (SERVO_SEAT + X330_BODY),
        "M2 머리(높이 2.0) 위의 빈자리": HEAD_POCKET[1] - (DRUM_TOP + 2.0),
        "판 가운데의 남은 살": PLATE_TOP - HEAD_POCKET[1],
        "굴림대 홈 위의 남은 살": PLATE_TOP - TRACK_Z,
        "핀이 판에 든 길이": PIN_TOP - CENTER_UNDER,
        "핀이 통에 든 길이": DRUM_TOP - DISC_Z0,
        "핀 밑과 굴림대 기둥 사이 (구멍이 0.15 크게 뽑혔을 때)": DISC_Z0
        - 0.15 / PIN_TAPER
        - POST_TOP,
        "핀 윗면이 판 윗면보다 낮은 깊이 (구멍이 0.15 작게 뽑혔을 때)": PLATE_TOP
        - PIN_TOP
        - 0.15 / PIN_TAPER,
        "치마 밑과 받침 목 사이": SKIRT_BOTTOM - NECK_T,
        "턱과 누름쇠 기둥 사이 (반지름)": CLIP_POST[0] - BEAD_R,
        "누름쇠가 턱 위로 들어온 길이": BEAD_R - CLIP_IN,
        "누름쇠 볼트가 기둥에 물린 길이": CLIP_BOLT - CLIP_T,
        "잠금 볼트가 손잡이 밖으로 나온 길이": LOCK_BOLT - (KNOB[1] - BOLT_HEAD[1] - 0.2),
        "잠갔을 때 손잡이와 잠금 기둥 사이": PLATE_R
        + LOCK_BOLT
        - (KNOB[1] - BOLT_HEAD[1] - 0.2)
        - LOCK_POST[1],
        "보드 위 가장 높은 부품과 뚜껑 사이": LID_Z - (ORB_BOARD_Z + ORB_TALL),
        "보드 나사(M2 × 6)가 기둥에 물린 길이": ORB_SCREW - ORB[2],
        "보드 통과 띠 겹침 사이": (x0 - TRAY_WALL) - (-edge + REAR_DEPTH + LAP),
        "보드 통과 타이 구멍 사이": TIE_SLOT[0][0] - (x1 + TRAY_WALL),
        "겹침 볼트 끝과 책상 사이": TONGUE_T + (REAR_T - TONGUE_T - LAP_GAP) + LAP_GAP - LAP_BOLT,
        "클램프가 벌어지는 틈에서 책상과 뒤 판을 뺀 나머지 (가정)": CLAMP_OPEN - DESK_T - REAR_T,
        "받침의 길이 (출력 범위 250)": base_len,
        "로봇 쪽(-y)으로 가장 멀리 나온 받침 (판 반지름 35)": FLOOR_R,
    }


UP = (0.0, 0.0, 1.0)
DOWN = (0.0, 0.0, -1.0)


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    """뽑는 부품: 형상, 뽑을 때 위, 색, 프리셋, 개수. 모두 검정이다 (흰 블록과 헷갈리지 않게)."""
    return {
        "turntable_base": (base(), UP, "black", "strength", 1),
        "turntable_rear": (rear(), DOWN, "black", "strength", 1),
        "turntable_plate": (plate(), DOWN, "black", "strength", 1),
        "turntable_drum": (drum(), DOWN, "black", "strength", 1),
        "turntable_pin": (pin(), DOWN, "black", "strength", 1),
        "turntable_plug": (plug(), DOWN, "black", "strength", 1),
        "turntable_sleeve": (sleeve(), UP, "black", "strength", 5),  # 넷과 예비 하나
        "turntable_clip": (clip(), UP, "black", "strength", 3),
        "turntable_knob": (knob(), UP, "black", "strength", 1),
        "turntable_openrb_lid": (lid(), UP, "black", "standard", 1),
    }


def report() -> None:
    print(f"돌림판: 판 지름 {2 * PLATE_R:.0f} mm, 판 윗면 높이 {PLATE_TOP:.1f} mm (탑 밑 높이)")
    print(f"확인 필요 (가정으로 그렸다): {len(PROVISIONAL)}가지")
    for line in PROVISIONAL:
        print(f"  - {line}")
    print("아래층 물기 (옆에서 물 때, 탑을 가운데에 놓았을 때)")
    for layer in (1, 2, 3, 4):
        g = grip_access(layer)
        limit = off_center_limit(layer)
        text = f"벗어남 {limit:.1f} mm까지" if limit >= 0 else "못 문다"
        print(
            f"  {layer}층: 몸통 아래 끝 책상에서 {g['몸통 아래 끝과 책상 사이']:.1f}, "
            f"판 가장자리와 {g['몸통과 판 가장자리 사이 (옆으로)']:.1f} → {text}"
        )
    for top in (36.0,):
        print(
            f"  판 윗면이 {top:.0f} mm면 1층 몸통 아래 끝은 책상에서 {grip_access(1, 0.0, top)['몸통 아래 끝과 책상 사이']:.1f}"
        )
    print("넘어짐 여유")
    for name, value in stability().items():
        print(f"  {name}: {value:.1f}")
    print("틈과 물림")
    for name, value in checks().items():
        print(f"  {name}: {value:.2f}")
    parts = assembly()
    hits = overlaps(parts)
    print(
        "겹침 [mm³]: " + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
    d, a, b = spin_gap(parts)
    print(f"도는 것과 안 도는 것 사이의 가장 좁은 틈: {d:.2f} mm ({a} ↔ {b})")
    print("뽑는 부품")
    made = printed()
    total = 0.0
    for name, (shape, up, color, preset, n) in made.items():
        size = shape.bounding_box().size
        over = overhangs(shape, up)
        mass = printed_mass_g(shape, up, preset)
        total += mass * n
        print(
            f"  {name:22s} {color} {preset:8s} × {n}: {size.X:6.1f} × {size.Y:6.1f} × {size.Z:5.1f} mm  "
            f"{mass:5.1f} g  걸침 {over.total:5.0f} mm² (거의 수평 {over.flat:.0f})"
        )
    print(f"  모두 {total:.0f} g (어림)")
    print("\n".join(air_wall_lines({k: v[:4] for k, v in made.items()})))
    mid = {n: mid_layer_levels(v[0], v[1]) for n, v in made.items()}
    print(
        "층 가운데에 걸친 수평면 [mm]: "
        + (", ".join(f"{n} {v}" for n, v in mid.items() if v) or "없음")
    )


if __name__ == "__main__":
    report()
