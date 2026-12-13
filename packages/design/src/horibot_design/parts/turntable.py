"""젠가 돌림판 한 벌 (jenga 갈래 rnd/006-turntable): 탑을 얹어 돌리는 판(테와 바꿔 끼우는 상판)과 그 받침(서보
XL330-M288), 따로 놓는 OpenRB-150 케이스. 책상 위 배치와 고정 카메라 셈은 studies/turntable.py가 본다.

색: 젠가 상판만 검정이고 나머지는 흰색이다 (2026-12-13 사용자: 검정 필라멘트가 모자라 "위에 받침?만 검정").
구멍과 홈은 그 부품 색의 시험편 값을 쓴다.

좌표(mm)는 돌림판 좌표다: 원점은 판의 축이 책상 면과 만나는 점, x는 로봇 베이스 좌표의 x(앞, 사람 쪽), y는 왼쪽, z는 위다.
로봇은 -y 면에서 일한다(밀기, 180° 돌린 뒤 나온 끝 물기). 케이스는 케이스 좌표로 그린다: 원점은 보드 가운데 밑의 바닥
밑면, x는 보드의 긴 쪽(USB-C 쪽이 -x), z는 위다.

정한 것과 까닭
- 판은 둘이다: 굴림대 위에서 도는 테와 그 위에 얹는 상판 (2026-12-13 사용자: "미래를 대비해서 위에 받침을 교체 가능하게").
  테는 누름쇠가 잡아 늘 그 자리에 있다. 상판은 가운데 턱이 테의 구멍에 들어 가운데가 맞고, 혀 하나가 테의 홈에 들어 같이
  돈다. 핀을 빼면 상판을 들어내 바꾼다 (핀은 M3 볼트를 손으로 돌려 넣어 잡아 뺀다). 다른 상판도 같은 자리(`_seat`:
  턱 반지름 20.3, 높이 2.8, 혀, 반지름 15의 핀 구멍과 가운데 M2 머리 자리)만 맞추면 된다. 젠가 상판은 나누기 전 판과
  크기와 윗면 높이가 같다: 테 윗면 40.4 위에 1.6 mm라 쌓임 높이 42를 그대로 둔다. 그 대신 굴림대 홈 위의 테 살이
  1.4 mm다 (그 위에 상판 1.6이 얹힌다. 굴림대 하나에 탑 무게의 4분의 1, 약 2 N).
  - 상판이 기우는 팔은 테 윗면의 바깥 끝(반지름 35)까지라 나누기 전 판 위의 탑과 같다. 상판은 테에 얹혀 있기만 해서,
    탑이 넘어갈 만큼 기울지 않으면 들리지 않는다.
- 젠가 상판은 지름 70 mm 둥근 판이다 (탑 75 × 75보다 작다). 그리퍼가 나온 끝을 옆에서 물 때 랙 집이 탑 면에서 5.7 mm 떨어져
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
- 무게는 625ZZ 굴림대 넷이 받는다 (축은 M3 × 12와 출력한 통, 반지름 27 mm). 테 밑면의 둥근 홈이 굴림대 폭을 물어 판의
  가운데를 잡는다 (옆 틈 0.2 mm). 굴림대가 판 안쪽에 있어 판이 기우는 팔이 19 mm로 짧다 (책상 위의 탑은 37.5 mm).
  그래서 테 아래 테두리의 턱 위에 누름쇠 셋을 얹어, 판이 0.4 mm 넘게 들리지 못하게 한다.
- 서보는 판 밑 가운데에 세운다. 혼에 통(drum)을 M2 넷으로 달고, 통과 상판을 테이퍼 핀 하나로 잇는다. 핀을 빼면 판이 손으로
  돌고 통은 서보와 함께 가만있다. 핀 구멍은 상판 턱에 하나(탑 밑, 반지름 15 mm: 턱 안에 들게 19에서 옮겼다), 통에 30°마다
  열둘이다. 핀은 탑이 없을 때 바꾼다.
- 잠금: +x·+y 쪽 기둥의 M3 × 20에 손잡이를 씌워 판 치마를 옆에서 민다 (너트 홈).
- 받침은 책상에 물지 않고 놓는다 (2026-12-13: 사용자가 3D를 보고 돌림판과 카메라 받침을 나누기로 했고, 물지 않는 것은
  셈으로 정했다. jenga 갈래 006 spec.md). 로봇이 닿기 전에 탑과 같이 판 자리를 잰다. 받침은 탑 무게까지 얹어 판 위 탑보다
  세게 눌리므로, 마찰이 비슷하면 밀 때 받침보다 탑이 먼저 밀린다. 서보는 900 mm 선으로 OpenRB-150에 잇는다. 선은 받침
  테의 홈으로 -x에 나간다.
- 고정 카메라 받침은 이 한 벌에서 뺐다 (2026-12-13 오후). 카메라 2는 카메라 1과 같은 면을 봐서 접었고, 고정 카메라는
  하나를 첫 실물 밀기에서 D405와 견준다. 그 카메라를 기둥에 달지, 기둥 없이 둘지는 따로 정한다 (jenga 갈래 006 spec.md).
- OpenRB-150은 따로 놓는 상자에 둔다 (2026-12-13 사용자: "같이 못두면 케이스라도 만들어주던가", 클램프에 다는 것은
  "필요없어 내가 그냥 상황봐서 두고싶은데 둘테니까"). 돌림판에 넣으면 받침이 다시 커진다 (오전 설계의 띠·뒤 판·OpenRB
  칸·뚜껑이 약 93 g). 상자는 바닥과 네 벽, 옆벽의 비탈 홈에 밀어 넣는 뚜껑이다. 보드는 M2 × 6 넷으로 바닥의 기둥에 단다.
  보드 자리는 오전 설계의 통과 같다 (ROBOTIS OMX 조립 STEP의 보드 모형). USB-C는 뚜껑이 드나드는 끝(-x)의 틈으로,
  다이나믹셀 플러그는 옆(+y)의 창으로 꽂는다. 서보 전원은 USB로 받는다 (전원 단자 쪽 끝 벽은 막혀 있다). 바닥을 판에
  두고 그대로 뽑는다.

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
PLATE_TOP = 42.0  # 판(젠가 상판) 윗면 (책상에서). 탑 밑 높이로 응용에 넘기는 값이다
PLATE_T = 4.0
PLATE_UNDER = PLATE_TOP - PLATE_T
# 상판이 앉는 자리 (테와 상판이 만나는 곳. 바꿔 끼우는 상판은 모두 이것을 맞춘다)
RING_TOP = 40.4  # 테 윗면 = 상판 밑면. 젠가 상판은 그 위 1.6 mm다
RING_IN = 20.5  # 테 가운데 구멍의 반지름
SPIGOT_R = 20.3  # 상판 턱의 반지름 (테 구멍과 옆 틈 0.2)
KEY = (
    22.0,
    2.0,
    180.0,
)  # 상판 턱의 혀: 바깥 반지름, 반폭, 방위각 (핀 구멍 반대쪽. 테의 홈은 0.2씩 크다)
KEY_SLACK = 0.2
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
TICK_TOP = RING_TOP - 0.4  # 눈금은 테에 있다 (윗모서리를 남긴다)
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
HORN_SCREW = 8.0  # M2 × 8: 통 4.0 + 혼 4.0 (확인 필요: 혼 구멍 깊이, 가진 M2 볼트가 혼의 1.6 mm 구멍에 물리는지)
CENTER_UNDER = PLATE_UNDER - 0.4  # 상판 턱 밑면 37.6 (통과 0.6 띄운다)
HEAD_POCKET = (9.5, PLATE_TOP - 2.0)  # 상판 턱 밑면의 M2 머리 자리: 반지름, 천장
PIN_R = 15.0  # 핀이 놓인 반지름 (상판 턱 안에 든다)
PIN_COUNT = 12
PIN_D0 = 5.5  # 핀 지름 (통 밑면 높이에서)
PIN_TAPER = 0.25  # 높이 1 mm에 지름이 느는 양 (1 : 4, 반각 7.1°)
PIN_TOP = (
    PLATE_TOP - 1.6
)  # 핀 윗면 = 테 윗면 (상판 윗면보다 1.6 낮다: 구멍이 0.15 작게 뽑혀도 상판 위로 나오지 않는다)
PIN_SLACK = 0.15  # 구멍 지름에 더하는 값 (확인 필요: 세로 구멍이 줄어드는 양만큼)

# ---- 받침 ----
FLOOR_T = 1.2
FLOOR_R = 32.6
RIM = (31.4, 6.0)  # 치마 안쪽의 낮은 테: 안쪽 반지름, 높이 (먼지가 옆으로 곧게 못 든다)
NECK_T = 3.0  # 치마 밑을 지나는 귀의 두께
THICK_R = BEAD_R + 1.2  # 귀는 이 반지름 안에서 NECK_T까지만 올라온다
CLIP_AZ = (0.0, 90.0, 205.0)  # 누름쇠 셋 (셋째는 서보 선 홈을 비켜 205°에 둔다)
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
CABLE_OUT = THICK_R + 5.6  # 서보 선 홈이 받침 밖으로 나가는 곳 (-x)

# ---- OpenRB-150 케이스 (케이스 좌표: 보드 가운데가 원점, 긴 쪽이 x이고 USB-C 쪽 끝이 -x, 바닥 밑면이 z 0) ----
# 보드 값은 ROBOTIS OMX 조립 STEP의 보드 모형에서 읽었다 (오전 설계의 OpenRB 통과 같다)
ORB = (25.0, 66.0, 1.6)  # 보드 폭, 길이, 두께
ORB_HOLES = (20.5, 61.5)  # 나사 구멍 넷의 간격 (지름 2.5)
ORB_STANDOFF = (
    3.0  # 보드 밑면을 바닥에서 띄운 높이 (OMX는 2 mm. 확인 필요: 보드 밑으로 나온 핀 길이)
)
ORB_TALL = 10.2  # 보드 밑면에서 가장 높은 부품(MKR 소켓)까지
ORB_OVER = 0.9  # 전원 단자가 +x 끝 밖으로 나온 길이
ORB_USB = (9.0, 4.3)  # USB-C 단자의 폭, 높이 (보드 윗면 위)
ORB_DXL = (13.75, 7.5)  # 옆(+y)으로 꽂는 다이나믹셀 단자: 보드 가운데에서 USB 쪽으로, 플러그 폭
ORB_SCREW = 6.0  # M2 × 6
M2_TAP = 1.7  # 확인 필요: M2를 조여 넣는 구멍 (parts/base.py와 같은 임시 값)
CASE_FLOOR = 3.0  # 바닥 두께 (M2 구멍이 바닥 밑으로 뚫리지 않게)
CASE_WALL = 2.0
CASE_GAP = 0.5  # 보드 둘레의 틈
LID_T = 2.0
LID_SIDE = 1.5  # 뚜껑이 옆벽의 홈으로 들어간 길이 (한쪽)
LID_SLACK = 0.2
LID_RUN = 1.9  # 뚜껑 옆 비탈이 안으로 들어간 길이 (높이 2.0에 1.9: 45°보다 서 있다)
LID_GRIP = (3.0, 1.2)  # 뚜껑을 밀어 빼는 턱: x 폭, 높이 (USB 쪽 끝 바깥면)
ORB_BOARD_Z = CASE_FLOOR + ORB_STANDOFF  # 보드 밑면 6.0
LID_Z = math.ceil((ORB_BOARD_Z + ORB_TALL + 0.6) / LAYER - 1e-6) * LAYER  # 뚜껑 밑면 16.8
CASE_TOP = LID_Z + LID_T + 0.4  # 19.2: 벽 윗면 (뚜껑 윗면보다 0.4 높다)
CASE_X = (
    -ORB[1] / 2 - CASE_GAP,
    ORB[1] / 2 + ORB_OVER + CASE_GAP,
)  # 안쪽 x 범위 (USB 쪽, 전원 단자 쪽)
CASE_HW = ORB[0] / 2 + CASE_GAP  # 안쪽 반폭
CASE_OUT_HW = CASE_HW + LID_SIDE + LID_SLACK + 1.8  # 바깥 반폭
USB_GAP = ORB_USB[0] / 2 + 2.5  # USB 플러그가 드는 틈의 반폭 (플러그 몸이 단자보다 넓다)
DXL_GAP = ORB_DXL[1] / 2 + 0.75  # 다이나믹셀 플러그 창의 반폭
STANDOFF_R = 2.5  # 보드를 받치는 기둥의 반지름
TAP_FLOOR = 1.0  # M2 구멍 밑에 남기는 바닥

PROVISIONAL = (
    "XL330 치수와 혼 구멍 (OMX STEP 모형 값, 실물 사진으로 맞춘다)",
    "XL330 뒷면에 꽂은 플러그가 나오는 길이 (자리 7 mm)",
    "가진 M2 볼트가 혼의 1.6 mm 구멍에 물리는지, 혼 구멍 깊이",
    "볼트가 남아 있는지: M3 × 12 넷(굴림대), M3 × 8 넷(누름쇠 셋, 서보 누르기 하나), M3 × 20 하나와 너트 "
    "하나(잠금), M2 × 8 넷(통), M2 × 6 넷(OpenRB)",
    "굴림대 통(지름 5.0)과 테이퍼 핀 구멍(+0.15)의 맞춤: 시험편 값이 없다 (통·핀·통 원판은 흰색, 상판의 핀 구멍은 검정)",
    "상판 턱(검정, 반지름 20.3)과 테 구멍(흰색, 20.5), 혀와 홈의 틈 0.2: 40 mm 넘는 구멍의 시험편 값이 없다",
    "잠금 너트 홈: 흰색의 선 너트 홈 시험편 값이 없어 검정 값(5.8 × 2.8)을 쓴다",
    "OpenRB-150: 보드 밑으로 나온 핀 길이 (띄운 높이 3 mm), USB-C 플러그 몸의 크기 (틈 폭 14), M2를 조여 넣는 구멍 1.7",
)

LABELS = {
    "turntable_base": "돌림판 받침",
    "turntable_top": "젠가 상판",
    "turntable_ring": "돌림판 테",
    "turntable_drum": "돌림판 통 (서보 혼)",
    "turntable_pin": "돌림판 테이퍼 핀",
    "turntable_plug": "돌림판 핀 구멍 마개",
    "turntable_sleeve": "굴림대 통",
    "turntable_clip": "돌림판 누름쇠",
    "turntable_knob": "잠금 손잡이",
    "turntable_case": "OpenRB-150 케이스",
    "turntable_case_lid": "OpenRB-150 케이스 뚜껑",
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


# ------------------------------------------------------------------------------------------------
# 도는 것: 상판, 테, 통, 핀


def _seat() -> tuple[Compound, Compound]:
    """바꿔 끼우는 상판이 모두 맞추는 자리 (핀 구멍이 방위각 0°): 더할 것(턱과 혀)과 뺄 것(M2 머리 자리와 핀 구멍).
    턱은 테 구멍에 들어 가운데를 잡고, 혀는 테의 홈에 들어 테와 같이 돈다. 턱 밑면은 통 윗면에서 0.6 뜬다."""
    r_key, hw, az = KEY
    add = cyl_z(SPIGOT_R, CENTER_UNDER, RING_TOP + 0.01)
    add += _turn(box(SPIGOT_R - 0.5, r_key, -hw, hw, CENTER_UNDER, RING_TOP + 0.01), az)
    cut = cyl_z(HEAD_POCKET[0], CENTER_UNDER - 0.01, HEAD_POCKET[1])
    cut += _pin_hole(PIN_R, 0.0, CENTER_UNDER, PLATE_TOP)
    return solid(add), solid(cut)


@functools.cache
def top() -> Compound:
    """젠가 상판 (핀 구멍이 방위각 0°): 지름 70, 두께 1.6의 판과 밑면의 자리. 윗면을 바닥에 두고 뒤집어 뽑는다:
    턱과 혀가 위로 서고 걸치는 면이 없다."""
    add, cut = _seat()
    t = cyl_z(PLATE_R, RING_TOP, PLATE_TOP) + add
    return _check(solid(t - cut), "상판")


@functools.cache
def ring() -> Compound:
    """테 (상판의 핀 구멍 방위각이 0°인 자리): 굴림대 위에서 돌고 상판을 받친다. 밑면의 둥근 홈이 굴림대를 물고, 치마
    아래 테두리의 턱 위에 누름쇠가 온다. 윗면을 바닥에 두고 뒤집어 뽑는다: 치마와 턱이 위로 서고 걸치는 면이 없다."""
    r = cyl_z(PLATE_R, PLATE_UNDER, RING_TOP)
    r += _ring(SKIRT_RI, PLATE_R, SKIRT_BOTTOM, PLATE_UNDER + 0.01)
    bead = cyl_z(BEAD_R, SKIRT_BOTTOM, BEAD_FLAT_TOP) + _cone(
        BEAD_R, PLATE_R, BEAD_FLAT_TOP - 0.01, BEAD_TOP
    )
    r += solid(bead - cyl_z(SKIRT_RI, SKIRT_BOTTOM - 1.0, BEAD_TOP + 1.0))
    half = BRG_W / 2 + TRACK_SIDE
    r -= _ring(ROLLER_R - half, ROLLER_R + half, PLATE_UNDER - 0.01, TRACK_Z)
    r -= cyl_z(RING_IN, PLATE_UNDER - 1.0, RING_TOP + 1.0)
    r_key, hw, az = KEY
    s = KEY_SLACK
    r -= _turn(
        box(RING_IN - 1.0, r_key + s, -(hw + s), hw + s, PLATE_UNDER - 1.0, RING_TOP + 1.0), az
    )
    w, d = TICK
    for k in range(24):
        az = 15 * k
        z0 = TICK_Z.get(az, TICK_Z_SHORT)
        r -= _turn(box(PLATE_R - d, PLATE_R + 1.0, -w / 2, w / 2, z0, TICK_TOP), az)
    return _check(solid(r), "테")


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
    """핀 구멍 마개: 손으로 돌릴 때(핀을 뺐을 때) 상판의 구멍만 메운다. 통에 닿지 않는다."""
    return _check(_taper(CENTER_UNDER + 0.2, PIN_TOP), "마개")


# ------------------------------------------------------------------------------------------------
# 받침


@functools.cache
def base() -> Compound:
    """돌림판 받침. 바닥을 판에 두고 그대로 뽑는다. 책상에 물지 않고 놓는다."""
    b = cyl_z(FLOOR_R, 0.0, FLOOR_T) + _ring(RIM[0], FLOOR_R, 0.0, RIM[1])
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

    # ---- 따내기 ----
    c = SERVO_CLEAR
    cut = box(-(X330_HW + c), X330_HW + c, -(X330_NEAR + c), X330_FAR + c, SERVO_SEAT, 60.0)
    # 뒷면 커넥터 밑의 빈자리(-x 쪽 것)와 선이 -x로 나가는 홈: 위가 트여, 선을 꽂은 서보를 내리면 선이 홈으로 든다
    (px0, px1), (_, py1) = X330_PLUG
    cut += box(-px1 - 1.6, -px0 + 1.1, CABLE_Y[0] - 0.5, py1 + 1.5, -1.0, SERVO_SEAT + 0.01)
    cut += box(-hx - 1.0, -px0, CABLE_Y[0], CABLE_Y[1], -1.0, WALL_TOP + 1.0)
    cut += box(-CABLE_OUT, -hx - 0.5, CABLE_Y[0], CABLE_Y[1], -1.0, RIM[1] + 0.1)
    cut += cyl_y(j.M3_TAP / 2, SET_BOSS_Y - 1.0, -(X330_NEAR + c) + 1.0, 0.0, SET_SCREW_Z)
    for az in ROLLER_AZ:
        cut += _turn(cyl_x(j.M3_TAP / 2, POST_R[0] - 1.0, POST_R[1] + 1.0, 0.0, ROLLER_Z), az)
    for az in CLIP_AZ:
        cut += _turn(cyl_z(j.M3_TAP / 2, 0.4, CLIP_Z + 2.0, CLIP_BOLT_R, 0.0), az)
    lock = teardrop(
        (LOCK_POST[0] - 1.0, 0.0, LOCK_Z),
        (1.0, 0.0, 0.0),
        LOCK_POST[1] - LOCK_POST[0] + 2.0,
        j.M3_FREE_H,
        (0.0, 0.0, 1.0),
    )
    # 흰색의 선 너트 홈 시험편 값이 없어 검정 값을 쓴다 (PROVISIONAL)
    lock += nut_trap(
        (LOCK_NUT_R, 0.0, LOCK_Z), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), LOCK_HW + 1.0, *j.K_NUT_SLOT
    )
    cut += _turn(solid(lock), LOCK_AZ)
    return _check(solid(b - cut), "받침")


# ------------------------------------------------------------------------------------------------
# 작은 부품


@functools.cache
def sleeve() -> Compound:
    """굴림대 통 (부품 좌표: 축이 z, 턱이 밑). 625ZZ의 5 mm 구멍에 끼워 M3 볼트로 기둥에 조인다."""
    d, t = SLEEVE_FLANGE
    s = cyl_z(d / 2, 0.0, t) + cyl_z(SLEEVE_OD / 2, 0.0, t + BRG_W)
    return _check(solid(s - cyl_z(j.M3_FREE / 2, -1.0, t + BRG_W + 1.0)), "굴림대 통")


def clip(az: float = 0.0) -> Compound:
    """누름쇠: 기둥 위에 M3 × 8로 얹어, 안쪽 끝이 판 치마의 턱 위에 온다."""
    c = box(CLIP_IN, CLIP_POST[1] - 0.4, -CLIP_HW, CLIP_HW, CLIP_Z, CLIP_Z + CLIP_T)
    c -= cyl_z(j.M3_FREE / 2, CLIP_Z - 1.0, CLIP_Z + CLIP_T + 1.0, CLIP_BOLT_R, 0.0)
    return _check(_turn(solid(c), az), "누름쇠")


@functools.cache
def knob() -> Compound:
    """잠금 손잡이 (부품 좌표: 축이 z). 볼트 머리를 위에서 자리에 넣고 볼트가 밑으로 나온다."""
    r, h = KNOB
    k = cyl_z(r, 0.0, h)
    for n in range(8):
        x, y = j.polar(r + 0.6, 45.0 * n)
        k -= cyl_z(1.6, -1.0, h + 1.0, x, y)
    k -= cyl_z(j.M3_FREE / 2, -1.0, h + 1.0)
    k -= cyl_z(BOLT_HEAD[0] + 0.15, h - BOLT_HEAD[1] - 0.2, h + 1.0)
    return _check(solid(k), "손잡이")


# ------------------------------------------------------------------------------------------------
# OpenRB-150 케이스 (케이스 좌표)


def _lid_profile(slack: float) -> list[tuple[float, float]]:
    """뚜껑의 단면 (y, z): 밑이 넓고 옆이 비탈이다. slack은 옆과 위에 더하는 틈이다 (밑은 옆벽의 턱에 얹힌다)."""
    wide = CASE_HW + LID_SIDE + slack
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


def orb_holes() -> list[tuple[float, float]]:
    """보드 나사 구멍 넷 (케이스 좌표 x, y)."""
    hx, hy = ORB_HOLES[1] / 2, ORB_HOLES[0] / 2
    return [(sx * hx, sy * hy) for sx in (1.0, -1.0) for sy in (1.0, -1.0)]


@functools.cache
def case() -> Compound:
    """OpenRB-150 케이스: 바닥, 네 벽, 보드 기둥 넷. 바닥을 판에 두고 그대로 뽑는다. 뚜껑은 -x 끝에서 옆벽의 비탈 홈으로
    밀어 넣어 +x 끝 벽에 닿는다."""
    x0, x1 = CASE_X
    w = CASE_WALL
    c = box(x0 - w, x1 + w, -CASE_OUT_HW, CASE_OUT_HW, 0.0, CASE_TOP)
    cut = box(x0, x1, -CASE_HW, CASE_HW, CASE_FLOOR, CASE_TOP + 1.0)
    cut += j.prism_x(_lid_profile(LID_SLACK), x0 - w - 1.0, x1)
    cut += box(x0 - w - 1.0, x0 + 0.01, -CASE_HW, CASE_HW, LID_Z - 0.01, CASE_TOP + 1.0)
    # USB 플러그가 드는 틈 (-x 끝 벽, 뚜껑 밑까지 트였다)
    usb_z = ORB_BOARD_Z + ORB[2] - 1.0
    cut += box(x0 - w - 1.0, x0 + 0.01, -USB_GAP, USB_GAP, usb_z, LID_Z + 0.01)
    # 다이나믹셀 플러그가 옆(+y)에서 드는 창
    xd = -ORB_DXL[0]
    cut += box(xd - DXL_GAP, xd + DXL_GAP, CASE_HW - 0.01, CASE_OUT_HW + 1.0, ORB_BOARD_Z, LID_Z)
    c = solid(c - cut)
    for x, y in orb_holes():
        c += cyl_z(STANDOFF_R, CASE_FLOOR - 0.01, ORB_BOARD_Z, x, y)
        c -= cyl_z(M2_TAP / 2, TAP_FLOOR, ORB_BOARD_Z + 1.0, x, y)
    return _check(solid(c), "케이스")


@functools.cache
def lid() -> Compound:
    """케이스 뚜껑: 옆벽의 비탈 홈에 -x 끝에서 밀어 넣는 판. 넓은 밑면을 바닥에 두고 뽑는다. -x 끝 윗면의 턱을 밀어
    뺀다."""
    x0, x1 = CASE_X
    p = j.prism_x(_lid_profile(0.0), x0 - CASE_WALL, x1 - LID_SLACK)
    gx, gh = LID_GRIP
    hw = CASE_HW + LID_SIDE - LID_RUN - 1.0
    top = LID_Z + LID_T
    p += box(x0 - CASE_WALL, x0 - CASE_WALL + gx, -hw, hw, top - 0.01, top + gh)
    return _check(solid(p), "뚜껑")


def openrb() -> Compound:
    """OpenRB-150 모형 (케이스 좌표, 그림과 겹침 검사용): 보드, 가장 높은 부품까지의 덩어리, USB 단자."""
    z = ORB_BOARD_Z
    hx, hy = ORB[1] / 2, ORB[0] / 2
    b = box(-hx, hx, -hy, hy, z, z + ORB[2])
    b += box(-hx + 8.0, hx + ORB_OVER, -hy + 1.0, hy - 1.0, z + ORB[2] - 0.01, z + ORB_TALL)
    usb = ORB_USB[0] / 2
    b += box(-hx - 0.1, -hx + 8.0, -usb, usb, z + ORB[2] - 0.01, z + ORB[2] + ORB_USB[1])
    return solid(b)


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


@dataclass(frozen=True)
class Placed:
    name: str
    shape: Compound
    printed: bool
    spins: bool = False  # 판과 함께 도는가


def assembly(plate_az: float = 0.0) -> list[Placed]:
    """조립한 돌림판 (돌림판 좌표). plate_az는 판이 돈 각 [°]이고, 통은 핀으로 판에 묶여 같이 돈다."""
    spin = [
        Placed("테", _turn(ring(), plate_az), True, True),
        Placed("상판", _turn(top(), plate_az), True, True),
        Placed("통", _turn(drum(), plate_az - 15.0), True, True),
        Placed("핀", _turn(pin(), plate_az), True, True),
    ]
    fixed = [
        Placed("받침", base(), True),
        Placed("서보", servo(), False),
        Placed("잠금 손잡이", lock_knob(), True),
    ]
    for az in ROLLER_AZ:
        fixed.append(Placed(f"굴림대 {az:.0f}", roller(az), False))
        fixed.append(Placed(f"굴림대 통 {az:.0f}", roller_sleeve(az), True))
        fixed.append(Placed(f"굴림대 볼트 {az:.0f}", roller_bolt(az), False))
    for az in CLIP_AZ:
        fixed.append(Placed(f"누름쇠 {az:.0f}", clip(az), True))
    return spin + fixed


def case_assembly(lid_out: float = 0.0) -> list[Placed]:
    """조립한 OpenRB-150 케이스 (케이스 좌표): 케이스, 보드 모형, 뚜껑. lid_out은 뚜껑을 -x로 빼낸 길이다."""
    return [
        Placed("케이스", case(), True),
        Placed("OpenRB-150", openrb(), False),
        Placed("케이스 뚜껑", solid(Pos(-lid_out, 0.0, 0.0) * lid()), True),
    ]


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
    """도는 것과 안 도는 것 사이의 가장 좁은 틈 [mm]과 그 쌍 (굴림대와 테의 홈 바닥은 닿는 자리라 뺀다)."""
    best = (1e9, "", "")
    for a in parts:
        if not a.spins:
            continue
        for b in parts:
            rests = (
                a.name == "테" and len(b.name.split()) == 2 and b.name.startswith("굴림대 ")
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


def checks() -> dict[str, float]:
    """치수로 셈하는 틈과 물림 [mm]."""
    head_r = ROLLER_R + BRG_W / 2 + BOLT_HEAD[1]
    corner = math.hypot(X330_HW, X330_FAR)
    radial = (X330_HW + X330_FAR) / math.sqrt(2)  # 서보 먼 끝 모서리의 45° 쪽 반지름 좌표
    tangential = (X330_FAR - X330_HW) / math.sqrt(2)
    return {
        "굴림대 볼트 머리와 치마 사이": SKIRT_RI - head_r,
        "굴림대 볼트가 기둥에 물린 길이": ROLLER_BOLT - BRG_W - SLEEVE_FLANGE[1],
        "굴림대와 서보 먼 끝 모서리 사이 (접선 쪽)": tangential - BRG_OD / 2,
        "서보 먼 끝 모서리의 반지름 좌표와 굴림대 안쪽 면": (ROLLER_R - BRG_W / 2) - radial,
        "서보 먼 끝 모서리 반지름": corner,
        "통 원판과 굴림대 기둥 사이": DISC_Z0 - POST_TOP,
        "통 원판과 굴림대 사이 (반지름)": (ROLLER_R - BRG_W / 2) - DISC_R,
        "통과 상판 턱 밑면 사이": CENTER_UNDER - DRUM_TOP,
        "통과 테 밑면 사이": PLATE_UNDER - DRUM_TOP,
        "통의 테와 서보 앞면 사이": HORN_TOP - HORN_LIP[1] - (SERVO_SEAT + X330_BODY),
        "M2 머리(높이 2.0) 위의 빈자리": HEAD_POCKET[1] - (DRUM_TOP + 2.0),
        "상판 가운데의 남은 살": PLATE_TOP - HEAD_POCKET[1],
        "굴림대 홈 위의 테 살": RING_TOP - TRACK_Z,
        "상판 두께": PLATE_TOP - RING_TOP,
        "상판 턱이 테 구멍에 든 길이": RING_TOP - PLATE_UNDER,
        "상판 턱과 테 구멍 사이 (반지름)": RING_IN - SPIGOT_R,
        "혀와 테 홈 사이 (옆과 끝)": KEY_SLACK,
        "테 홈 끝과 굴림대 홈 사이 (테 살)": ROLLER_R
        - BRG_W / 2
        - TRACK_SIDE
        - (KEY[0] + KEY_SLACK),
        "핀 구멍과 상판 턱 가장자리 사이": SPIGOT_R
        - (PIN_R + (pin_d(RING_TOP + 0.5) + PIN_SLACK) / 2),
        "핀 구멍과 M2 머리 자리 사이": PIN_R
        - (pin_d(HEAD_POCKET[1]) + PIN_SLACK) / 2
        - HEAD_POCKET[0],
        "통의 핀 구멍 사이 벽": 2 * PIN_R * math.sin(math.pi / PIN_COUNT)
        - (pin_d(DRUM_TOP + 0.5) + PIN_SLACK),
        "통의 핀 구멍과 허브 사이 (반지름)": PIN_R
        - (pin_d(DRUM_TOP + 0.5) + PIN_SLACK) / 2
        - HUB_R,
        "핀이 상판에 든 길이": PIN_TOP - CENTER_UNDER,
        "핀이 통에 든 길이": DRUM_TOP - DISC_Z0,
        "핀 밑과 굴림대 기둥 사이 (구멍이 0.15 크게 뽑혔을 때)": DISC_Z0
        - 0.15 / PIN_TAPER
        - POST_TOP,
        "핀 윗면이 상판 윗면보다 낮은 깊이 (구멍이 0.15 작게 뽑혔을 때)": PLATE_TOP
        - PIN_TOP
        - 0.15 / PIN_TAPER,
        "치마 밑과 받침 귀 사이": SKIRT_BOTTOM - NECK_T,
        "턱과 누름쇠 기둥 사이 (반지름)": CLIP_POST[0] - BEAD_R,
        "누름쇠가 턱 위로 들어온 길이": BEAD_R - CLIP_IN,
        "누름쇠 볼트가 기둥에 물린 길이": CLIP_BOLT - CLIP_T,
        "잠금 볼트가 손잡이 밖으로 나온 길이": LOCK_BOLT - (KNOB[1] - BOLT_HEAD[1] - 0.2),
        "잠갔을 때 손잡이와 잠금 기둥 사이": PLATE_R
        + LOCK_BOLT
        - (KNOB[1] - BOLT_HEAD[1] - 0.2)
        - LOCK_POST[1],
        "로봇 쪽(-y)으로 가장 멀리 나온 받침 (판 반지름 35)": FLOOR_R,
        "케이스: M2 × 6이 기둥에 든 길이": ORB_SCREW - ORB[2],
        "케이스: M2 끝과 구멍 바닥 사이": (ORB_BOARD_Z - TAP_FLOOR) - (ORB_SCREW - ORB[2]),
        "케이스: 가장 높은 부품과 뚜껑 사이": LID_Z - (ORB_BOARD_Z + ORB_TALL),
        "케이스: 뚜껑 홈 바깥에 남은 옆벽": CASE_OUT_HW - (CASE_HW + LID_SIDE + LID_SLACK),
        "케이스: 보드 밑과 바닥 사이 (밑으로 나온 핀 자리)": ORB_STANDOFF,
    }


UP = (0.0, 0.0, 1.0)
DOWN = (0.0, 0.0, -1.0)


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    """뽑는 부품: 형상, 뽑을 때 위, 색, 프리셋, 개수. 젠가 상판만 검정이다 (흰 블록이 얹히는 면을 블록과 다른
    색으로 둔다. 검정이 모자라 나머지는 흰색)."""
    return {
        "turntable_top": (top(), DOWN, "black", "strength", 1),
        "turntable_ring": (ring(), DOWN, "white", "strength", 1),
        "turntable_base": (base(), UP, "white", "strength", 1),
        "turntable_drum": (drum(), DOWN, "white", "strength", 1),
        "turntable_pin": (pin(), DOWN, "white", "strength", 1),
        "turntable_plug": (plug(), DOWN, "white", "strength", 1),
        "turntable_sleeve": (sleeve(), UP, "white", "strength", 5),  # 넷과 예비 하나
        "turntable_clip": (clip(), UP, "white", "strength", 3),
        "turntable_knob": (knob(), UP, "white", "strength", 1),
        "turntable_case": (case(), UP, "white", "strength", 1),
        "turntable_case_lid": (lid(), UP, "white", "strength", 1),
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
    hits = overlaps(case_assembly())
    print(
        "케이스 겹침 [mm³]: "
        + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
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
