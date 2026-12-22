"""젠가 돌림판 "길 1" 출력 설계 (jenga 갈래 006, 2026-12-15 Fable). 사용자가 12-14에 고른 A(서보를 판 가운데 밑에 세워
혼에 바로, 보드는 따로, 톱니 없음)를 낮고 넓게 그린 것이다. 12-13 설계(parts/turntable.py)의 서보·보드 값과 확인 필요
목록을 이어받는다.

좌표(mm)는 돌림판 좌표다: 판 축이 원점, z가 위, 책상이 z = 0, 로봇은 −y 면에서 일한다. 판이 0°일 때 젠가 상판의 기준
벽은 −x와 −y 쪽이고 누름판은 +x와 +y 쪽이다.

정한 것과 까닭
- 높이: 탑 밑면 42.4 mm. 쌓임은 바닥 살 0.6 + 플러그 자리 10.0 + 서보와 혼 26 + 혼에 무는 통 2.4 + 당김 0.4 + 상판 3.0이다.
  서보 뒷면에 꽂는 플러그 자리가 높이를 정한다. 플러그가 뒷면에서 나오는 길이는 공식 치수에 없고 재지 않아, 12-13
  가정(7.4)보다 2.6 넉넉히 두었다 (2026-12-17: 시험편 없이 진짜 부품을 바로 뽑기로 해서).
- 넓이: 받침 바닥 지름 140, 도는 판 122, 상판 121. 가로 : 높이는 3.3 : 1이다. 치마가 받침 속을 다 덮어, 보이는 것은
  낮은 북 하나와 그 둘레의 접시 테뿐이다.
- 굴림대는 625ZZ 여섯 (가진 것 20개), 반지름 48. 받치는 여섯모의 가장 좁은 폭이 41.6 mm라 1층(37.5 ~ 39)이 어느 쪽으로도
  그 안이다. 넷이면 같은 반지름에서 33.9 mm라 1층 가장자리가 받침 밖으로 나간다.
- 판은 혼에 휘는 팔 셋으로 물린다 (판과 한 덩어리). 팔은 판이 도는 쪽과 옆으로는 단단하고 위아래로는 무르다. 판 높이는
  굴림대가, 가운데와 각도는 서보가 정해 서로 다투지 않고, 끼워 맞추는 틈이 없어 도는 쪽 놂이 없다 (톱니·핀·홈 없음).
  혼은 판 가운데를 0.4 mm(셈, 0 ~ 0.8) 당겨 판을 굴림대에 눌러 둔다. 귀 셋과 걸림턱이 판이 1.2 mm 넘게 들리지 못하게 막는다.
- 서보는 자리에 앉히고 가까운 끝의 나사로 먼 끝 벽에 밀어 붙인 뒤 누름쇠로 누른다 (돌지 않고 들리지 않는다).
- 젠가 상판은 M3 넷으로 판에 조인다. 구멍 넷이 한 방향으로만 맞는다 (0°, 90°, 195°, 285°). 다른 상판도 같은 자리를 쓴다:
  반지름 57의 M3 넷, 가운데 반지름 8.6 안은 M2 머리 자리, 선 구멍은 반지름 34.
- 1층 쟁반: 기준 벽 둘(ㄱ자, 단단함)과 맞은편 두 쪽의 누름판 여섯 (쪽마다 셋, 상판과 한 덩어리). 누름판은 바닥을 뚫고
  선 얇은 벽(두 줄)이라 벽 줄이 길이 쪽으로 놓인다. 어느 쪽이든 셋이 늘어선 쪽은 바깥 블록의 옆면을 세 곳에서, 길이 쪽은
  블록마다 끝면을 하나씩 누른다. 1층 너비 75 ~ 78 mm를 두 방향 모두 받고, 78.6에서 뒤 벽이 막는다.
- 밀기는 기준 벽 쪽으로 한다 (응용이 지킬 것): 블록 길이 쪽마다 기준 벽이 로봇 반대쪽에 오는 판 각이 하나씩 있고,
  180° 돌려 나온 끝을 당길 때도 같은 벽이 받는다. 누름판 쪽으로 밀리는 힘은 누름 힘과 마찰이 버틴다.
- 보드 상자는 따로 놓는다. 보드 밑 핀(잰 값 10 ~ 11 mm)이 들어가게 보드를 바닥에서 12.4 mm 띄운다.
- 나중 집게 상판(XL330 하나)의 자리: 판의 선 구멍(반지름 34), 서보 자리와 굴림대 고리 벽 사이의 고리 길(선이 굴림대로 못
  간다), +x 쪽 커넥터 앞의 얕은 자리, 상판 나사 넷. 판이 도는 범위는 ±180°이고 소프트웨어가 지킨다 (젠가 상판에는 판을
  넘는 선이 없어 막는 것이 없다. 집게 상판의 선 길이가 이 범위를 정한다).
- 뽑는 방향: 받침·상판·상자는 바닥을, 도는 판은 윗면을 바닥에 두고 뽑는다. 서포트는 쓰지 않는다. 판 윗면의 낮춘 띠 둘
  (깊이 0.6, 폭 12)만 다리로 건넌다.

    uv run python -m horibot_design.parts.turntable_wide
"""

from __future__ import annotations

import functools
import itertools
import math
from dataclasses import dataclass

import numpy as np
from build123d import Align, Compound, Cone, Plane, Polygon, Pos, Rot, extrude

from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.parts import joint as j
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import box, cyl_x, cyl_y, cyl_z, far_apart, rod, solid
from horibot_design.printcheck import (
    air_wall_lines,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)

E_PLA = 3000.0  # [MPa] 확인 필요: 가정. 뽑은 누름판은 시험 테에서 누름 힘으로 고른다
G_PLA = E_PLA / 2.7

# ---- 서보 XL330-M288 (parts/turntable.py의 값. 2026-12-22에 ROBOTIS 공식 도면·STEP과 맞대 봤다: 몸통 20 × 34 × 23,
# 혼 지름 16·높이 3, 커넥터 자리가 같고, 공식 모형을 넣어도 겹치지 않는다. OpenRB-150도 같다) ----
X330_HW = tt.X330_HW
X330_NEAR, X330_FAR = tt.X330_NEAR, tt.X330_FAR
X330_BODY = tt.X330_BODY
X330_HORN_R = tt.X330_HORN_R
X330_HORN_PCD = tt.X330_HORN_PCD
X330_PLUG = tt.X330_PLUG
SERVO_CLEAR = tt.SERVO_CLEAR
HORN_HOLE = 3.0  # 혼 나사 구멍 넷의 깊이 (공식 도면: 지름 1.6, 깊이 3.0까지, M2 태핑). 더 긴 나사는 서보 앞면에 닿는다
PLUG = (
    9.5,
    3.8,
    7.1,
)  # 서보 선 두 끝의 플러그: 폭, 두께, 길이 (JST EH 카탈로그의 EHR-3. 서보와 보드의 공식 커넥터)
WIRE_OD = 1.9  # 선 한 가닥의 가장 굵은 겉지름 (그 플러그의 단자 SEH-001T가 받는 값 1.0 ~ 1.9. 선은 재지 않았다)

# ---- 받침 ----
BASE_R = 70.0
FLOOR_T = 2.4
RIM = (67.0, 6.0)  # 접시 테: 안쪽 반지름, 윗면 높이
SKIN = 0.6  # 선 홈과 플러그 자리 밑에 남기는 바닥 살
SERVO_SEAT = 10.6  # 서보 뒷면이 앉는 높이
PLUG_ROOM = (
    SERVO_SEAT - SKIN
)  # 서보 뒷면 밑의 플러그와 꺾은 선 자리 10.0 (확인 필요: 재지 않아 12-13 가정 7.4보다 2.6 넉넉히, 2026-12-17)
BODY_TOP = SERVO_SEAT + X330_BODY  # 33.6
HORN_TOP = SERVO_SEAT + tt.X330_HORN_TOP  # 36.6
POCKET_WALL = 2.4
POCKET_TOP = 24.0  # 서보 자리 벽의 높이
POCKET_HX = X330_HW + SERVO_CLEAR + POCKET_WALL  # 12.7
POCKET_Y = (-(X330_NEAR + SERVO_CLEAR + POCKET_WALL), X330_FAR + SERVO_CLEAR + POCKET_WALL)
PLUG_CUT_Y = (
    X330_PLUG[1][0] - 3.5,
    X330_PLUG[1][1] + 1.5,
)  # 플러그 자리 (양쪽 옆이 위까지 트인다) 0.5 ~ 15.5
PLUG_CUT_IN = X330_PLUG[0][0] - 1.1  # 플러그 자리의 안쪽 끝 |x| 5.0
PLUG_EXIT_Y = (PLUG_CUT_Y[0], 9.5)  # 선이 옆으로 나가는 틈
SET_SCREW_Z = 13.6  # 서보를 먼 끝 벽으로 미는 나사 (M3 × 8, 가까운 끝에서)
SET_BOSS = (4.5, 4.5, 18.4)  # 그 나사의 돋움: 반폭, 길이, 높이
SET_BOLT = 8.0
STRAP_Y = (11.0, 17.0)  # 누름쇠가 서보 위를 지나는 자리
STRAP_T = 2.0
STRAP_HX = POCKET_HX + 0.2 + 2.1  # 누름쇠 다리의 바깥 면 15.0
STRAP_BOLT_X = 17.9
STRAP_BOSS = (POCKET_HX, 20.9, 9.8, 18.2, 25.2)  # 누름쇠 기둥: x0, x1, y0, y1, 윗면
STRAP_PRELOAD = 0.4  # 조이기 전 누름쇠 귀와 기둥 사이 (조이면 누름쇠가 휘며 서보를 누른다)
STRAP_TAB_T = 2.4
STRAP_BOLT = 10.0  # M3 × 10
STRAP_TAP_DEPTH = 9.0
GROOVE = (5.0, 172.0, (-POCKET_HX, 5.0))  # 선 홈: 폭, 방위각, 시작점 (−x 쪽 플러그 틈)
PASS_TOP = FLOOR_T + 2.0  # 고리 벽 밑 굴의 옆면 꼭대기 (그 위는 45° 지붕)
# 선이 고리 벽을 넘는 자리 (벽 꼭대기를 낮춘 곳): 방위각, 폭, 깊이. 위가 트여 있어 선 끝의 플러그가 어느 구멍도 지나지 않는다.
# 벽 밑 굴(폭 5.0, 가운데 높이 6.3)은 플러그의 가장 작은 면(3.8 × 7.1)보다 작아 못 지나간다 (2026-12-22, 뽑은 뒤에 알았다).
# 그날 뽑은 받침에는 이 자리가 없어 니퍼로 따낸다 (wire_notch). 깊이 4 ~ 10, 폭 6 ~ 14, 방위각 ±6°로 어긋나게 따내도 선이
# 도는 것에 닿지 않는다
NOTCH = (150.0, 7.0, 5.0)

# ---- 굴림대 (625ZZ: 5 × 16 × 5) ----
BRG_ID, BRG_OD, BRG_W = 5.0, 16.0, 5.0
ROLLER_R = 48.0  # 굴림대 폭의 가운데
ROLLER_AZ = (0.0, 60.0, 120.0, 180.0, 240.0, 300.0)
SLEEVE_FLANGE = (7.0, 0.6)  # 통의 턱: 지름, 두께 (안쪽 링을 벽에서 띄운다)
SLEEVE_OD = 5.0  # 확인 필요: 시험편(4.95, 5.00, 5.05)으로 고른다
SLEEVE_LEN = 4.8  # 굴림대 폭보다 0.2 짧다: 볼트 머리가 안쪽 링을 턱에 눌러 잡는다
ROLLER_BOLT = 12.0  # M3 × 12: 머리 | 굴림대 5 | 턱 0.6 | 고리 벽 6.4
BOLT_HEAD = tt.BOLT_HEAD  # 유두 렌치볼트 M3의 머리 반지름과 높이 (둥근머리는 더 낮다)
RING_FACE = ROLLER_R - BRG_W / 2 - SLEEVE_FLANGE[1]  # 굴림대 고리 벽의 바깥 면 44.9
RING_WALL = (RING_FACE - 2.5, RING_FACE)  # 고리 벽 (굴림대 축을 물고, 선이 굴림대로 못 가게 막는다)
RING_BOSS = (RING_FACE - 7.0, 4.5)  # 축 자리 돋움: 안쪽 반지름, 반폭

# ---- 도는 판 ----
HUB_T = 2.4  # 혼에 무는 통의 두께
PULL = 0.4  # 혼이 통을 당겨 내리는 양 (셈. 높이 오차 ±0.4를 받아 0 ~ 0.8)
PLATE_TOP = HORN_TOP + HUB_T + PULL  # 39.4
PLATE_T = 4.0
PLATE_UNDER = PLATE_TOP - PLATE_T  # 35.4
PLATE_R = 61.0
TRACK_DEPTH = 1.0
TRACK_Z = PLATE_UNDER + TRACK_DEPTH  # 굴림대 꼭대기 36.4
TRACK_SIDE = 0.8  # 굴림대 길 홈과 굴림대 옆면 사이 (가운데는 혼이 잡는다. 홈은 닿지 않는다)
ROLLER_Z = TRACK_Z - BRG_OD / 2  # 축 높이 28.4
RING_TOP = ROLLER_Z + 4.0  # 고리 벽 윗면 32.4
SKIRT = (59.0, PLATE_R, FLOOR_T + 1.0)  # 치마: 안·바깥 반지름, 아래 끝 높이
HUB_R = 12.5
HORN_LIP = (
    X330_HORN_R + 0.2,
    10.0,
    1.4,
)  # 혼 둘레를 감싸는 테: 안·바깥 반지름, 내려온 길이 (확인 필요: 틈 0.2)
CENTER_HOLE = 6.4
M2_FREE = tt.M2_FREE
HORN_SCREW = 5.0  # M2 × 5: 통 2.4 + 혼 2.6 (HORN_HOLE 안. M2 × 6은 3.6이 들어 서보 앞면에 닿는다)
ARM_T = 1.0  # 휘는 팔의 두께 (판 윗면 쪽 다섯 층)
ARM_R = (16.5, 22.5)  # 팔 띠의 안·바깥 반지름
ARM_SWEEP = 98.0
ARM_AZ = (10.0, 130.0, 250.0)  # 팔이 통에 붙는 쪽의 방위각
HUB_TAB = 18.0  # 통과 팔을 잇는 조각의 폭 [°]
RING_TAB = 14.0  # 팔과 판을 잇는 조각의 폭 [°]
RING_IN = 25.0  # 판 가운데 구멍의 반지름 (이 안은 통, 팔, 귀뿐이다)
EAR_AZ = (
    117.0  # 귀의 방위각 (팔 시작에서). 다음 팔의 뿌리에 붙고, 앞 팔의 끝과는 3 mm 넘게 떨어진다
)
EAR = (24.2, 2.0)  # 귀: 끝 반지름, 반폭
STOP_GAP = 1.2  # 뽑은 그대로일 때 귀와 걸림턱 사이 (위아래)
STOP_SLOPE = 1.2  # 걸림 면의 기울기 (옆으로 1에 위로 1.2: 뒤집어 뽑을 때 50° 비탈)
STOP_LIP = (23.6, 3.5, 3.2)  # 걸림턱: 안쪽 끝 반지름, 반폭, 판 윗면에서 아래 끝까지
WIRE_HOLE = (
    34.0,
    3.0,
    3.0,
    180.0,
)  # 선 구멍: 반지름, 구멍 반폭, 길이의 반(둥근 끝 가운데까지), 방위각
TOP_BOLT_R = 57.0
TOP_AZ = (0.0, 90.0, 195.0, 285.0)  # 상판 나사 넷 (한 방향으로만 맞는다)
TOP_BOSS = (3.4, 3.0)  # 상판 나사 돋움: 반지름, 판 밑으로 내려온 길이
TOP_BOLT = 8.0  # M3 × 8
RELIEF = 0.6  # 누름판이 판에 끌리지 않게 판 윗면을 낮춘 깊이

# ---- 젠가 상판 ----
TOP_R = 60.5
TOP_T = 3.0
TOWER_Z = PLATE_TOP + TOP_T  # 탑 밑면 42.4
TOP_HOLE_R = 8.6  # 가운데 구멍 (혼 나사 M2 머리 자리. 가운데 블록이 덮는다)
BLOCK = jb.LENGTH  # 75
TRAY_IN = BLOCK  # 기준 벽 사이에 드는 1층의 이름 너비
DATUM = -BLOCK / 2  # 기준 벽의 안쪽 면 −37.5
TRAY_WALL = 3.0
TRAY_H = 6.0  # 기준 벽과 뒤 벽의 높이
TRAY_MAX = 78.0  # 받는 가장 넓은 1층
BEAM_IN = DATUM + TRAY_MAX + 0.5  # 누름판 뿌리 쪽 벽의 안쪽 면 41.0 (78 mm 1층과 0.5 띄운다)
BEAM_L = 19.5  # 누름판 길이 (뿌리에서 닿는 곳 가운데까지)
BEAM_H = 5.0  # 누름판 벽이 쟁반 바닥 위로 선 높이 (바닥 두께를 더한 8.0이 벽의 높이다)
NUBS = (-17.0, 8.0, 33.0)  # 닿는 곳 셋 (블록마다 +쪽 끝에서 4.5 안)
PAD_HL = 1.75  # 닿는 덩이의 반 길이
PAD_FACE = 5.0  # 곧은 닿는 면의 높이 (쟁반 바닥에서)
PAD_RAMP = (3.0, 3.6)  # 그 위 비탈: 뒤로 물러난 길이, 높이
RIB_W = 2.6  # 누름판 뿌리를 뒤 벽에 잇는 살의 폭
GUARD_IN = 46.4  # 뒤 벽의 안쪽 면: 누름판이 여기서 멈춘다
SLOT_GAP = 0.6  # 누름판과 바닥 사이의 틈
K_M3_FREE = j.K_M3_FREE


@dataclass(frozen=True)
class Presser:
    """누름판 한 쪽의 값: 벽 두께와, 힘이 없을 때 닿는 면이 기준 벽에서 떨어진 거리. 두께는 벽 줄 수에 맞춘다
    (params/print.toml의 classic 벽: 두 줄이 0.80 ~ 0.84, 세 줄이 1.20)."""

    name: str
    t: float
    free: float

    @property
    def k(self) -> float:
        """누름판 하나의 단단함 [N/mm] (한쪽이 박힌 곧은 보)."""
        return E_PLA * (TOP_T + BEAM_H) * self.t**3 / (4 * BEAM_L**3)

    def force(self, width: float) -> float:
        """1층 너비 width에서 누름판 하나의 힘 [N]."""
        return self.k * max(0.0, width - self.free)

    def strain(self, width: float) -> float:
        """그때 뿌리의 늘어남."""
        return 3 * self.t * max(0.0, width - self.free) / (2 * BEAM_L**2)

    @property
    def stop(self) -> float:
        """뒤 벽이 막는 너비."""
        return self.free + GUARD_IN - (BEAM_IN + self.t)


SOFT = Presser("약", 0.84, 74.5)
MID = Presser("중", 0.84, 74.0)
FIRM = Presser(
    "센", 0.84, 73.5
)  # 두께는 그대로, 선 자리를 더 안쪽으로 (너비가 달라져도 힘이 덜 변한다)
THICK = Presser("두꺼운", 1.2, 74.5)  # 벽 세 줄 (두 줄이 너무 무르게 뽑혔을 때의 길)
PRESSERS = (SOFT, MID, FIRM, THICK)
PRESSER = MID  # 상판에 쓰는 값 (시험 테로 고른 뒤 바꾼다)

# ---- 보드 상자 (OpenRB-150 값은 parts/turntable.py) ----
BOX = (75.0, 32.0, 19.0)  # 긴 쪽, 짧은 쪽, 높이
BOX_AT = (-92.5, 20.0)  # 상자 가운데 (책상 뒤쪽. 받침에 바닥판으로 붙는다)
BOX_TURN = -90.0  # 상자를 돌린 각: 다이나믹셀 단자가 돌림판(+x)을, USB-C가 +y를 본다
BOX_WALL = 2.0
BOX_FLOOR = 1.2
PIN_ROOM = 12.4  # 보드 밑면과 상자 바닥 사이 (사용자가 잰 핀 10, 검은 소켓 11 mm)
BOARD_Z = BOX_FLOOR + PIN_ROOM  # 보드 밑면 13.6
STANDOFF_R = 3.0
BOARD_DX = (
    -(BOX[0] / 2 - BOX_WALL) + 0.6 + tt.ORB[1] / 2
)  # 상자 안 보드 가운데: USB-C 끝이 벽에서 0.6
CABLE = 180.0  # XL330에 딸려 온 선

PROVISIONAL = (
    "서보 뒷면에서 플러그와 꺾은 선이 나오는 길이 (자리 10.0 mm): 조립할 때 서보가 뜨지 않고 앉는지 본다",
    "가진 M2 × 5(둥근머리 십자)가 혼의 지름 1.6 구멍에 물리는지",
    "굴림대 통이 625ZZ 구멍에 맞는지: 세 크기(4.95, 5.00, 5.05)를 일곱씩 뽑아 맞는 여섯을 쓴다",
    "누름판의 누름 힘: PLA E 3 GPa와 벽 두께 0.84가 가정이다. 쟁반 시험 테 둘(약·중, 센·두꺼운)에 블록을 놓고 밀어 고른다",
    "뽑은 블록의 실제 크기 (25 × 75 가정): 누름판이 힘 없이 선 자리(74.0)가 여기에 달렸다",
    "휘는 팔과 귀가 서로 붙지 않고 뽑히는지 (틈 0.9 ~ 1.2): 통 시험편에서 통을 눌러 0.5 mm쯤 움직이는지 본다",
    "볼트가 남아 있는지: M3 × 12 여섯(굴림대), M3 × 10 둘(누름쇠), M3 × 8 다섯(상판 넷, 서보 밀기), M2 × 5 넷(혼), M2 × 6 넷(OpenRB)",
    "OpenRB-150 다이나믹셀 단자 자리 (OMX 모형 값), M2를 조여 넣는 구멍 1.7: 보드 상자 시험편에 보드를 달고 선을 꽂아 본다",
    "나중 집게 상판의 선: 판이 ±180° 돌 때 받침 안에서 130 mm쯤 쓴다 (셈). 18 cm 선이 판 위 서보까지 닿는지는 그때 잰다",
)

LABELS = {
    "ttw_base": "돌림판 받침 (보드 상자 붙음)",
    "ttw_plate": "도는 판",
    "ttw_top_jenga": "젠가 상판 (1층 쟁반)",
    "ttw_sleeve": "굴림대 통 5.00",
    "ttw_sleeve_495": "굴림대 통 4.95",
    "ttw_sleeve_505": "굴림대 통 5.05",
    "ttw_strap": "서보 누름쇠",
}
COUPON_LABELS = {
    "ttw_fit_box": "보드 상자 시험편 (OpenRB-150 끼워 보기)",
    "ttw_fit_seat": "서보 자리 시험편",
    "ttw_fit_hub": "통 시험편 (혼, 휘는 팔)",
    "ttw_fit_axle": "굴림대 축 시험편",
    "ttw_fit_sleeve_495": "굴림대 통 4.95",
    "ttw_fit_sleeve_500": "굴림대 통 5.00",
    "ttw_fit_sleeve_505": "굴림대 통 5.05",
    "ttw_fit_tray_a": "쟁반 시험 테 가 (약 · 중)",
    "ttw_fit_tray_b": "쟁반 시험 테 나 (센 · 두꺼운)",
}
# 볼트 목록: 이름, 규격, 개수, 쓰는 곳
BOLTS = (
    ("M3 × 12", 6, "굴림대 축 (둥근머리나 유두)"),
    ("M3 × 10", 2, "서보 누름쇠"),
    ("M3 × 8", 4, "젠가 상판"),
    ("M3 × 8", 1, "서보 밀기"),
    ("M2 × 5", 4, "통을 혼에 (둥근머리 십자. 모자라면 M2 × 4)"),
    ("M2 × 6", 4, "OpenRB-150을 상자에"),
)

UP = (0.0, 0.0, 1.0)
DOWN = (0.0, 0.0, -1.0)


# ------------------------------------------------------------------------------------------------
# 형상 도우미


def _turn(shape: Compound, az: float) -> Compound:
    return solid(Rot(0, 0, az) * shape)


def _swap(shape: Compound) -> Compound:
    """x와 y를 맞바꾼다 (+y 쪽 누름판을 +x 쪽으로)."""
    return solid(shape.mirror(Plane(origin=(0, 0, 0), z_dir=(1, -1, 0))))


def _ring(r0: float, r1: float, z0: float, z1: float) -> Compound:
    return solid(cyl_z(r1, z0, z1) - cyl_z(r0, z0 - 0.01, z1 + 0.01))


def _prism_z(pts: list[tuple[float, float]], z0: float, z1: float) -> Compound:
    """(x, y) 다각형(반시계)을 z0 ~ z1로 뽑은 기둥."""
    return solid(Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), amount=z1 - z0))


def _prism_y(pts: list[tuple[float, float]], y0: float, y1: float) -> Compound:
    """(x, z) 다각형을 y0 ~ y1로 뽑은 기둥."""
    return solid(Rot(0, 0, 90) * j.prism_x([(-x, z) for x, z in pts], y0, y1))


def _sector(r0: float, r1: float, a0: float, a1: float, z0: float, z1: float) -> Compound:
    """방위각 a0 ~ a1 [°], 반지름 r0 ~ r1의 고리 조각."""
    n = max(2, int(abs(a1 - a0) / 4) + 1)
    big = (r1 + 5.0) / math.cos(math.radians((a1 - a0) / n / 2))
    pts = [(0.0, 0.0)] + [j.polar(big, a0 + (a1 - a0) * k / n) for k in range(n + 1)]
    return solid(_ring(r0, r1, z0, z1) & _prism_z(pts, z0 - 0.02, z1 + 0.02))


def _check(shape: Compound, name: str) -> Compound:
    if not shape.is_valid or len(shape.solids()) != 1:
        raise RuntimeError(f"{name} 형상이 깨졌다 (입체 {len(shape.solids())}개)")
    return shape


def _groove_frame(s: float, side: float = 0.0, z: float = 0.0) -> tuple[float, float, float]:
    """선 홈을 따라 s만큼 간 점 (side는 홈의 왼쪽으로)."""
    _, az, (x0, y0) = GROOVE
    c, sn = math.cos(math.radians(az)), math.sin(math.radians(az))
    return (x0 + c * s - sn * side, y0 + sn * s + c * side, z)


def groove_exit() -> tuple[float, float, float]:
    """선 홈이 접시 테를 나가는 점."""
    _, az, (x0, y0) = GROOVE
    c, sn = math.cos(math.radians(az)), math.sin(math.radians(az))
    b = x0 * c + y0 * sn
    s = -b + math.sqrt(b * b - (x0 * x0 + y0 * y0 - BASE_R**2))
    return _groove_frame(s, 0.0, SKIN + 0.8)


# ------------------------------------------------------------------------------------------------
# 받침


@functools.cache
def base(notched: bool = True) -> Compound:
    """받침 (흰색, 바닥을 판에 두고 그대로 뽑는다): 바닥, 접시 테, 서보 자리와 누름쇠 기둥, 굴림대 고리 벽, 선 홈, 바닥판으로
    붙은 보드 상자. notched가 거짓이면 선이 벽을 넘는 자리(NOTCH)가 없는, 2026-12-22에 뽑은 그대로다."""
    b = cyl_z(BASE_R, 0.0, FLOOR_T)
    rim_in, rim_top = RIM
    b += _ring(rim_in, BASE_R, 0.0, rim_top - 1.2)
    cone = Cone(BASE_R, BASE_R - 1.2, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    b += solid(Pos(0, 0, rim_top - 1.2) * cone) - cyl_z(rim_in, rim_top - 1.3, rim_top + 0.1)
    # 서보 자리: 덩이 위에 네 모서리 벽
    hx, (y0, y1) = POCKET_HX, POCKET_Y
    b += box(-hx, hx, y0, y1, 0.0, POCKET_TOP)
    bhw, blen, btop = SET_BOSS
    b += box(-bhw, bhw, y0 - blen, y0 + 0.01, 0.0, btop)
    sx0, sx1, sy0, sy1, stop = STRAP_BOSS
    for s in (1.0, -1.0):
        xa, xb = sorted((s * sx0, s * sx1))
        b += box(xa, xb, sy0, sy1, 0.0, stop)
    # 굴림대 고리 벽과 축 자리 돋움 (바깥 면이 평평하다)
    b += _ring(RING_WALL[0], RING_WALL[1], 0.0, RING_TOP)
    for az in ROLLER_AZ:
        b += _turn(box(RING_BOSS[0], RING_FACE, -RING_BOSS[1], RING_BOSS[1], 0.0, RING_TOP), az)

    # ---- 따내기 ----
    c = SERVO_CLEAR
    cut = box(-(X330_HW + c), X330_HW + c, -(X330_NEAR + c), X330_FAR + c, SERVO_SEAT, 60.0)
    py0, py1 = PLUG_CUT_Y
    for s in (1.0, -1.0):
        # 서보 옆벽은 플러그 자리에서 위까지 트인다 (걸치는 다리가 없고, 선을 손으로 잡아 넣는다)
        xa, xb = sorted((s * (X330_HW + c - 0.01), s * (hx + 0.01)))
        cut += box(xa, xb, py0, py1, SERVO_SEAT, 60.0)
        # 플러그 자리: 서보 뒷면 밑에서 바닥 살까지, 옆으로 틈까지
        xa, xb = sorted((s * PLUG_CUT_IN, s * (hx + 0.01)))
        cut += box(xa, xb, py0, py1, SKIN, SERVO_SEAT + 0.01)
    # +x 쪽 틈 앞의 얕은 자리 (나중 집게 상판의 선이 여기서 올라온다)
    cut += box(hx - 0.01, hx + 5.5, 3.0, 8.0, SKIN, FLOOR_T + 0.01)
    # 선 홈: −x 쪽 틈에서 접시 테 밖까지 (바닥 살 0.6을 남긴다). 고리 벽과 테는 홈 위가 트인다
    gw = GROOVE[0] / 2
    g = box(-1.5, BASE_R + 10.0, -gw, gw, SKIN, FLOOR_T + 0.01)
    arch = [
        (-gw, SKIN),
        (gw, SKIN),
        (gw, PASS_TOP),
        (0.0, PASS_TOP + gw),
        (-gw, PASS_TOP),
    ]
    g += j.prism_x(arch, 24.0, 40.0)  # 고리 벽 밑 (45° 지붕)
    g += box(RIM[0] - 17.0, BASE_R + 10.0, -gw, gw, SKIN, rim_top + 1.0)  # 접시 테
    cut += solid(Pos(GROOVE[2][0], GROOVE[2][1], 0.0) * (Rot(0, 0, GROOVE[1]) * solid(g)))
    if notched:
        cut += _notch_box()
    # 나사 구멍: 굴림대 축 여섯, 서보 밀기, 누름쇠 둘
    for az in ROLLER_AZ:
        cut += _turn(cyl_x(j.M3_TAP / 2, RING_BOSS[0] - 1.0, RING_FACE + 1.0, 0.0, ROLLER_Z), az)
    cut += cyl_y(j.M3_TAP / 2, y0 - blen - 1.0, -(X330_NEAR + c) + 1.0, 0.0, SET_SCREW_Z)
    for s in (1.0, -1.0):
        cut += cyl_z(j.M3_TAP / 2, stop - STRAP_TAP_DEPTH, stop + 1.0, s * STRAP_BOLT_X, _strap_y())
    out = solid(b - cut)
    # 보드 상자를 바닥판으로 이어 한 부품으로 뽑는다 (2026-12-15 사용자 생각: 상자를 따로 두면 상자가 밀리거나 USB 선이
    # 당겨질 때 짧은 서보 선이 받침 속 커넥터를 당긴다). 선 홈은 바닥판을 따라 상자 벽 앞까지 잇는다
    out = solid(out + _bridge() + _box_place(board_box()))
    return _check(solid(out - _bridge_channel()), "받침")


def _notch_box() -> Compound:
    """선이 고리 벽을 넘는 자리를 따내는 상자 (벽의 안팎과 위로 1 넘친다)."""
    az, width, depth = NOTCH
    lo = RING_TOP - depth
    cut = box(RING_WALL[0] - 1.0, RING_WALL[1] + 1.0, -width / 2, width / 2, lo, RING_TOP + 1.0)
    return _turn(cut, az)


def wire_notch() -> Compound:
    """12-22에 뽑은 받침에서 니퍼로 따낼 조각: 고리 벽 꼭대기의 NOTCH 자리."""
    lo = RING_TOP - NOTCH[2]
    return solid(_ring(RING_WALL[0], RING_WALL[1], lo, RING_TOP) & _notch_box())


def _box_wall_x() -> float:
    """상자의 돌림판 쪽 바깥 면 x (상자를 BOX_TURN −90°로 돌려 짧은 쪽이 x를 본다)."""
    return BOX_AT[0] + BOX[1] / 2


def _bridge() -> Compound:
    """받침과 보드 상자를 잇는 바닥판 (받침 바닥과 같은 두께): 상자 벽에서 받침 테까지, 상자 길이만큼. 받침 테 안은
    채우지 않는다 (선 홈과 플러그 자리가 있다)."""
    y0, y1 = BOX_AT[1] - BOX[0] / 2, BOX_AT[1] + BOX[0] / 2
    slab = box(_box_wall_x() - 0.5, 0.0, y0, y1, 0.0, FLOOR_T)
    return solid(slab - cyl_z(BASE_R - 0.6, -1.0, FLOOR_T + 1.0))


def channel_end() -> float:
    """바닥판의 선 홈이 끝나는 곳: 선 홈 시작점에서 홈 방향으로 간 길이 (상자 벽 0.5 앞)."""
    _, az, (x0, _y0) = GROOVE
    return (_box_wall_x() - x0) / math.cos(math.radians(az)) - 0.5


def _bridge_channel() -> Compound:
    """받침의 선 홈을 바닥판에서 상자 벽 앞까지 잇는 홈 (바닥 살 SKIN을 남긴다)."""
    gw = GROOVE[0] / 2
    _, az, (x0, y0) = GROOVE
    g = box(BASE_R - 20.0, channel_end(), -gw, gw, SKIN, FLOOR_T + 0.01)
    return solid(Pos(x0, y0, 0.0) * (Rot(0, 0, az) * g))


def _strap_y() -> float:
    return (STRAP_Y[0] + STRAP_Y[1]) / 2


@functools.cache
def strap() -> Compound:
    """서보 누름쇠 (흰색, 옆으로 눕혀 뽑는다): 서보 먼 쪽 위를 지나 양옆 기둥에 M3 × 10 둘로 조인다."""
    tab0 = STRAP_BOSS[4] + STRAP_PRELOAD
    top = BODY_TOP + STRAP_T
    half = [
        (0.0, BODY_TOP),
        (POCKET_HX + 0.2, BODY_TOP),
        (POCKET_HX + 0.2, tab0),
        (STRAP_BOSS[1], tab0),
        (STRAP_BOSS[1], tab0 + STRAP_TAB_T),
        (STRAP_HX, tab0 + STRAP_TAB_T),
        (STRAP_HX, top),
        (0.0, top),
    ]
    s = _prism_y(half, STRAP_Y[0], STRAP_Y[1])
    s += _prism_y([(-x, z) for x, z in reversed(half)], STRAP_Y[0], STRAP_Y[1])
    for sx in (1.0, -1.0):
        s -= cyl_z(
            j.M3_FREE / 2, tab0 - 1.0, tab0 + STRAP_TAB_T + 1.0, sx * STRAP_BOLT_X, _strap_y()
        )
    return _check(solid(s), "누름쇠")


@functools.cache
def sleeve(od: float = SLEEVE_OD) -> Compound:
    """굴림대 통 (부품 좌표: 축이 z, 턱이 밑). 625ZZ의 구멍에 끼워 M3 × 12로 고리 벽에 조인다."""
    d, t = SLEEVE_FLANGE
    s = cyl_z(d / 2, 0.0, t) + cyl_z(od / 2, 0.0, t + SLEEVE_LEN)
    return _check(solid(s - cyl_z(j.M3_FREE / 2, -1.0, t + SLEEVE_LEN + 1.0)), "굴림대 통")


# ------------------------------------------------------------------------------------------------
# 도는 판


def top_bolts() -> list[tuple[float, float]]:
    """상판 나사 넷의 자리 (판이 0°일 때)."""
    return [j.polar(TOP_BOLT_R, az) for az in TOP_AZ]


def _relief() -> Compound:
    """누름판 밑의 판 윗면을 낮추는 띠 (+y 쪽과 +x 쪽)."""
    band = box(-37.0, 36.0, 35.0, GUARD_IN + 0.6, PLATE_TOP - RELIEF, PLATE_TOP + 1.0)
    band = solid(band & cyl_z(58.0, PLATE_TOP - RELIEF - 1.0, PLATE_TOP + 2.0))
    return solid(band + _swap(band))


def _hub_parts() -> Compound:
    """판 가운데: 혼에 무는 통, 휘는 팔 셋, 귀 셋, 걸림턱 셋 (판 윗면과 같은 면에서 시작해 뒤집어 뽑는다)."""
    pt = PLATE_TOP
    h = cyl_z(HUB_R, pt - HUB_T, pt)
    h += _ring(HORN_LIP[0], HORN_LIP[1], pt - HUB_T - HORN_LIP[2], pt - HUB_T + 0.01)
    r_ear, ear_hw = EAR
    slope_r = HUB_T / STOP_SLOPE  # 귀 끝의 비탈이 차지하는 반지름 길이
    lip_r, lip_hw, lip_depth = STOP_LIP
    for az in ARM_AZ:
        h += _sector(ARM_R[0], ARM_R[1], az, az + ARM_SWEEP, pt - ARM_T, pt)
        h += _sector(HUB_R - 0.5, ARM_R[0] + 0.5, az, az + HUB_TAB, pt - ARM_T, pt)
        a1 = az + ARM_SWEEP
        h += _sector(ARM_R[1] - 0.5, RING_IN + 0.5, a1 - RING_TAB, a1, pt - ARM_T, pt)
        # 귀: 통에서 판 쪽으로 뻗고, 끝의 아랫면이 비스듬하다
        ear = box(HUB_R - 0.5, r_ear, -ear_hw, ear_hw, pt - HUB_T, pt)
        ear -= _prism_y(
            [
                (RING_IN - slope_r, pt - HUB_T - 0.01),
                (r_ear + 0.01, pt - HUB_T - 0.01),
                (r_ear + 0.01, pt - (RING_IN - r_ear) * STOP_SLOPE),
            ],
            -ear_hw - 1.0,
            ear_hw + 1.0,
        )
        h += _turn(solid(ear), az + EAR_AZ)
        # 걸림턱: 판에서 귀 밑으로 들어온다 (귀와 위아래로 STOP_GAP)
        over = 0.3
        lip = _prism_y(
            [
                (RING_IN + over, pt - STOP_GAP + over * STOP_SLOPE),
                (lip_r, pt - STOP_GAP - (RING_IN - lip_r) * STOP_SLOPE),
                (lip_r, pt - lip_depth),
                (RING_IN + over, pt - lip_depth),
            ],
            -lip_hw,
            lip_hw,
        )
        h += _turn(lip, az + EAR_AZ)
    h -= cyl_z(CENTER_HOLE / 2, pt - 10.0, pt + 1.0)
    for k in range(4):
        x, y = j.polar(X330_HORN_PCD, 45.0 + 90.0 * k)
        h -= cyl_z(M2_FREE / 2, pt - 10.0, pt + 1.0, x, y)
    return solid(h)


@functools.cache
def plate() -> Compound:
    """도는 판 (흰색, 윗면을 바닥에 두고 뒤집어 뽑는다): 굴림대에 얹히는 판, 치마, 상판 나사 돋움 넷, 가운데의 통과
    휘는 팔. 통을 M2 × 5 넷으로 혼에 조인다."""
    pt, pu = PLATE_TOP, PLATE_UNDER
    p = cyl_z(PLATE_R, pu, pt)
    p += _ring(SKIRT[0], SKIRT[1], SKIRT[2], pu + 0.01)
    for x, y in top_bolts():
        p += cyl_z(TOP_BOSS[0], pu - TOP_BOSS[1], pu + 0.01, x, y)
    cut = cyl_z(RING_IN, pu - 1.0, pt + 1.0)
    half = BRG_W / 2 + TRACK_SIDE
    cut += _ring(ROLLER_R - half, ROLLER_R + half, pu - 0.01, TRACK_Z)
    cut += _relief()
    r, hw, hl, az = WIRE_HOLE
    slot = box(r - hw, r + hw, -hl, hl, pu - 1.0, pt + 1.0)
    slot += cyl_z(hw, pu - 1.0, pt + 1.0, r, -hl) + cyl_z(hw, pu - 1.0, pt + 1.0, r, hl)
    cut += _turn(solid(slot), az)
    for x, y in top_bolts():
        cut += cyl_z(j.M3_TAP / 2, pu - TOP_BOSS[1] - 1.0, pt + 1.0, x, y)
    return _check(solid(solid(p - cut) + _hub_parts()), "도는 판")


# ------------------------------------------------------------------------------------------------
# 젠가 상판


def _datum_wall() -> Compound:
    """−y 쪽 기준 벽 (x로 길다): 안쪽 윗모서리를 2 mm 비스듬히 깎아 블록이 미끄러져 든다."""
    z = TOWER_Z
    y_in, y_out = DATUM, DATUM - TRAY_WALL
    prof = [
        (y_out, z - 0.01),
        (y_in, z - 0.01),
        (y_in, z + TRAY_H - 2.0),
        (y_in - 2.0, z + TRAY_H),
        (y_out + 0.6, z + TRAY_H),
        (y_out, z + TRAY_H - 0.6),
    ]
    return j.prism_x(prof, y_out, BEAM_IN)


def _presser_side(p: Presser) -> tuple[Compound, Compound]:
    """+y 쪽 누름판 셋 (x로 길고 −y로 누른다): 더할 것(누름판, 뿌리, 뒤 벽)과 바닥에서 뺄 것(틈)."""
    z, z0 = TOWER_Z, PLATE_TOP
    y_free = DATUM + p.free
    rim = cyl_z(TOP_R - 0.8, z0 - 1.0, z + 20.0)
    # 첫 누름판의 뿌리: −x 기준 벽이 이어진 덩이
    add = box(DATUM - TRAY_WALL, DATUM + 1.0, BEAM_IN, GUARD_IN + 1.1, z - 0.01, z + TRAY_H)
    add += box(DATUM + 1.0, 37.5, GUARD_IN, GUARD_IN + TRAY_WALL, z - 0.01, z + TRAY_H)  # 뒤 벽
    cut: Compound | None = None
    for i, nub in enumerate(NUBS):
        root = nub - BEAM_L
        if i > 0:
            add += box(root - RIB_W, root, BEAM_IN, GUARD_IN + 0.01, z - 0.01, z + TRAY_H)
        add += box(root - 0.01, nub + PAD_HL, BEAM_IN, BEAM_IN + p.t, z0, z + BEAM_H)
        pad = [
            (y_free, z0),
            (BEAM_IN + 0.01, z0),
            (BEAM_IN + 0.01, z + PAD_FACE + PAD_RAMP[1]),
            (y_free + PAD_RAMP[0], z + PAD_FACE + PAD_RAMP[1]),
            (y_free, z + PAD_FACE),
        ]
        add += j.prism_x(pad, nub - PAD_HL, nub + PAD_HL)
        end = nub + PAD_HL + 0.8
        one = box(root, end, BEAM_IN - SLOT_GAP, GUARD_IN, z0 - 1.0, z + 0.01)
        one += box(nub - PAD_HL - 0.8, end, y_free - SLOT_GAP, BEAM_IN, z0 - 1.0, z + 0.01)
        cut = solid(one) if cut is None else solid(cut + one)
    assert cut is not None
    return solid(solid(add) & rim), cut


def _tray(py: Presser, px: Presser, coupon: bool) -> Compound:
    z0, z = PLATE_TOP, TOWER_Z
    floor = cyl_z(TOP_R, z0, z)
    if coupon:  # 시험 테: 가운데를 비우고 블록 끝이 얹힐 턱만 남긴다
        floor = solid(floor & box(-42.0, 51.0, -42.0, 51.0, z0, z))
        floor -= box(-34.5, 34.5, -34.5, 34.5, z0 - 1.0, z + 1.0)
    else:
        floor -= cyl_z(TOP_HOLE_R, z0 - 1.0, z + 1.0)
        for x, y in top_bolts():
            floor -= cyl_z(K_M3_FREE / 2, z0 - 1.0, z + 1.0, x, y)
    add_y, cut_y = _presser_side(py)
    add_x, cut_x = _presser_side(px)
    wall = _datum_wall()
    t = solid(floor - cut_y - _swap(cut_x))
    t += wall + _swap(wall) + add_y + _swap(add_x)
    return solid(t)


@functools.cache
def top() -> Compound:
    """젠가 상판 (검정, 바닥을 판에 두고 그대로 뽑는다): 1층 쟁반. M3 × 8 넷으로 판에 조인다."""
    return _check(_tray(PRESSER, PRESSER, coupon=False), "젠가 상판")


# ------------------------------------------------------------------------------------------------
# 보드 상자


def _box_place(shape: Compound) -> Compound:
    return solid(Pos(BOX_AT[0], BOX_AT[1], 0.0) * (Rot(0, 0, BOX_TURN) * shape))


def _board_holes() -> list[tuple[float, float]]:
    hx, hy = tt.ORB_HOLES[1] / 2, tt.ORB_HOLES[0] / 2
    return [(BOARD_DX + sx * hx, sy * hy) for sx in (1.0, -1.0) for sy in (1.0, -1.0)]


@functools.cache
def board_box() -> Compound:
    """보드 상자 (위가 트임): 바닥, 낮은 벽, 보드 기둥 넷, USB-C 창과 다이나믹셀 단자 창. 받침에 바닥판으로 붙어 한
    부품으로 뽑히고, 따로는 맞춤 시험편으로만 뽑는다. 상자 좌표는 보드의 긴 쪽이 x, USB-C 끝이 −x, 다이나믹셀 단자가
    +y 쪽이고, 돌림판 옆에는 BOX_TURN만큼 돌려 놓는다."""
    hx, hy, h = BOX[0] / 2, BOX[1] / 2, BOX[2]
    w = BOX_WALL
    b = box(-hx, hx, -hy, hy, 0.0, h)
    b -= box(-hx + w, hx - w, -hy + w, hy - w, BOX_FLOOR, h + 1.0)
    for x, y in _board_holes():
        b += cyl_z(STANDOFF_R, BOX_FLOOR - 0.01, BOARD_Z, x, y)
        b -= cyl_z(tt.M2_TAP / 2, BOARD_Z - (tt.ORB_SCREW - tt.ORB[2]) - 1.0, BOARD_Z + 1.0, x, y)
    board_top = BOARD_Z + tt.ORB[2]
    b -= box(-hx - 1.0, -hx + w + 0.3, -tt.USB_GAP, tt.USB_GAP, board_top - 2.2, h + 1.0)
    dx = BOARD_DX - tt.ORB_DXL[0]
    b -= box(dx - 6.0, dx + 6.0, hy - w - 1.0, hy + 1.0, board_top - 0.6, h + 1.0)
    return _check(solid(b), "보드 상자")


def board() -> Compound:
    """OpenRB-150 (parts/turntable.openrb의 모형)을 상자 기둥 위로 옮긴 것."""
    local = Pos(BOARD_DX - tt.ORB_AT[0], -tt.ORB_AT[1], BOARD_Z - tt.ORB_BOARD_Z) * tt.openrb()
    return _box_place(solid(local))


def dxl_port() -> tuple[float, float, float]:
    """상자에 놓인 보드의 다이나믹셀 단자 입구 (돌림판 좌표)."""
    a = math.radians(BOX_TURN)
    lx, ly = BOARD_DX - tt.ORB_DXL[0], tt.ORB[0] / 2
    x = BOX_AT[0] + lx * math.cos(a) - ly * math.sin(a)
    y = BOX_AT[1] + lx * math.sin(a) + ly * math.cos(a)
    return (x, y, BOARD_Z + tt.ORB[2] + 3.0)


# ------------------------------------------------------------------------------------------------
# 산 부품의 모형과 조립


def servo() -> Compound:
    """XL330-M288 (뒷면이 밑, 혼이 위, 먼 끝이 +y). 출력축이 판 축이다."""
    body = box(-X330_HW, X330_HW, -X330_NEAR, X330_FAR, SERVO_SEAT, BODY_TOP)
    return solid(body + cyl_z(X330_HORN_R, BODY_TOP - 0.01, HORN_TOP))


def roller(az: float) -> Compound:
    """굴림대 625ZZ 하나."""
    r0, r1 = ROLLER_R - BRG_W / 2, ROLLER_R + BRG_W / 2
    ring = cyl_x(BRG_OD / 2, r0, r1, 0.0, ROLLER_Z) - cyl_x(
        BRG_ID / 2, r0 - 0.1, r1 + 0.1, 0.0, ROLLER_Z
    )
    return _turn(solid(ring), az)


def roller_sleeve(az: float) -> Compound:
    """굴림대 통을 끼운 자리 (턱이 고리 벽 쪽)."""
    return _turn(solid(Pos(RING_FACE, 0.0, ROLLER_Z) * (Rot(0, 90, 0) * sleeve())), az)


def roller_bolt(az: float) -> Compound:
    """굴림대 볼트 M3 × 12 (머리가 바깥, 유두 머리로 그린다)."""
    head0 = ROLLER_R + BRG_W / 2
    bolt = cyl_x(j.M3_TAP / 2 - 0.01, head0 - ROLLER_BOLT, head0 + 0.01, 0.0, ROLLER_Z)
    bolt += cyl_x(BOLT_HEAD[0], head0, head0 + BOLT_HEAD[1], 0.0, ROLLER_Z)
    return _turn(solid(bolt), az)


def strap_bolts() -> Compound:
    """누름쇠 볼트 둘의 머리 (유두 머리. 판 밑을 지나는지 보는 데 쓴다)."""
    z = STRAP_BOSS[4] + STRAP_PRELOAD + STRAP_TAB_T  # 조이기 전 높이 (조이면 0.4 내려간다)
    out = cyl_z(BOLT_HEAD[0], z, z + BOLT_HEAD[1], STRAP_BOLT_X, _strap_y())
    return solid(out + cyl_z(BOLT_HEAD[0], z, z + BOLT_HEAD[1], -STRAP_BOLT_X, _strap_y()))


def rollers() -> Compound:
    """굴림대 여섯과 통, 볼트 (그림용 한 덩어리)."""
    out: Compound | None = None
    for az in ROLLER_AZ:
        one = solid(roller(az) + roller_bolt(az))
        out = one if out is None else solid(out + one)
    assert out is not None
    return out


def notch_arc(bend: float = 3.0) -> list[tuple[float, float, float]]:
    """선이 고리 벽을 넘는 활 (선 가운데 줄): 안쪽 굽힘 반지름 bend로 따낸 자리의 두 모서리에 걸친다."""
    az, _width, depth = NOTCH
    mid, half = (RING_WALL[0] + RING_WALL[1]) / 2, (RING_WALL[1] - RING_WALL[0]) / 2
    zc, rc = RING_TOP - depth - math.sqrt(bend**2 - half**2), bend + WIRE_OD / 2
    out = []
    for k in range(-4, 5):
        a = math.radians(17.5 * k)
        out.append((*j.polar(mid + rc * math.sin(a), az), zc + rc * math.cos(a)))
    return out


def cable_inside() -> list[tuple[float, float, float]]:
    """서보 선의 앞 토막: −x 쪽 커넥터 → 플러그 자리 → 왼쪽 틈(누름쇠 기둥 앞) → 벽의 따낸 자리를 넘어 → 바깥 선 홈 →
    접시 테 밖."""
    (px0, px1), (py0, py1) = X330_PLUG
    plug = (-(px0 + px1) / 2, (py0 + py1) / 2)
    zg = SKIN + WIRE_OD / 2
    az = NOTCH[0]
    return [
        (plug[0], plug[1], SERVO_SEAT),
        (plug[0], plug[1] - 1.4, 4.2),
        (-POCKET_HX, 5.2, 3.4),
        (-STRAP_BOSS[1] - 1.6, 5.2, 5.0),
        (*j.polar(33.0, az + 9.0), 14.0),
        *notch_arc(),
        (*j.polar(48.5, az + 3.0), 13.0),
        (*j.polar(51.0, az + 9.0), 4.5),
        _groove_frame(41.0, 0.0, zg),
        _groove_frame(62.0, 0.0, zg),
    ]


def cable_outside() -> list[tuple[float, float, float]]:
    """서보 선의 뒤 토막: 접시 테 밖 → 상자 벽을 따라 → 벽의 트인 곳을 넘어 상자의 다이나믹셀 단자."""
    port = dxl_port()
    x = _box_wall_x() + 3.4
    return [
        _groove_frame(62.0, 0.0, SKIN + WIRE_OD / 2),
        (x, port[1] - 15.0, FLOOR_T + 1.2),
        (x, port[1] - 5.0, 11.0),
        (port[0] + 3.0, port[1], port[2]),
        port,
    ]


def cable_points() -> list[tuple[float, float, float]]:
    """서보 선이 지나는 점들 (서보의 −x 쪽 커넥터에서 보드의 단자까지)."""
    return [*cable_inside(), *cable_outside()[1:]]


def cable_length() -> float:
    """그 길의 길이 [mm] (곧은 토막의 합)."""
    return sum(math.dist(a, b) for a, b in itertools.pairwise(cable_points()))


def cable() -> Compound:
    """서보 선 (그림용)."""
    out: Compound | None = None
    for a, b in itertools.pairwise(cable_points()):
        one = solid(rod(a, b, 1.2))
        out = one if out is None else solid(out + one)
    assert out is not None
    return out


def loop_length() -> float:
    """나중 집게 상판의 선이 받침 안에서 쓰는 길이 [mm] (셈): +x 쪽 커넥터에서 서보 자리의 먼 끝을 돌아, 판이 180° 돌았을
    때의 선 구멍까지. 판이 0°일 때 선 구멍은 +x(커넥터 쪽)에 있고, +180°와 −180°에서 반대쪽에 온다."""
    hx = POCKET_HX + 2.5
    far = POCKET_Y[1] + 2.5
    r = WIRE_HOLE[0]
    pts = [(X330_HW, 9.0), (hx, 9.0), (hx, far), (-hx, far), (-r, 0.0)]
    flat = sum(math.dist(a, b) for a, b in itertools.pairwise(pts))
    return PLUG_ROOM + flat + (PLATE_UNDER - FLOOR_T)


def placed() -> list[tuple[str, Compound, str]]:
    """이름, 형상(돌림판 좌표), 색. 3D 페이지가 쓴다."""
    sleeves: Compound | None = None
    for az in ROLLER_AZ:
        one = roller_sleeve(az)
        sleeves = one if sleeves is None else solid(sleeves + one)
    assert sleeves is not None
    return [
        ("받침", base(), "white"),
        ("굴림대", rollers(), "steel"),
        ("굴림대 통", sleeves, "white"),
        ("서보", servo(), "servo"),
        ("서보 누름쇠", strap(), "white"),
        ("도는 판", plate(), "white"),
        ("젠가 상판", top(), "cap"),
        ("OpenRB-150", board(), "camera"),
        ("서보 선", cable(), "servo"),
    ]


@dataclass(frozen=True)
class Placed:
    name: str
    shape: Compound
    spins: bool = False


def assembly(plate_az: float = 0.0) -> list[Placed]:
    """조립한 돌림판 (겹침과 도는 틈을 보는 데 쓴다). 판과 상판은 plate_az만큼 돈다."""
    out = [
        Placed("도는 판", _turn(plate(), plate_az), True),
        Placed("젠가 상판", _turn(top(), plate_az), True),
        Placed("받침", base()),
        Placed("서보", servo()),
        Placed("서보 누름쇠", strap()),
        Placed("누름쇠 볼트", strap_bolts()),
    ]
    for az in ROLLER_AZ:
        out.append(Placed(f"굴림대 {az:.0f}", roller(az)))
        out.append(Placed(f"굴림대 통 {az:.0f}", roller_sleeve(az)))
        out.append(Placed(f"굴림대 볼트 {az:.0f}", roller_bolt(az)))
    return out


def overlaps(parts: list[Placed], tol: float = 0.05) -> dict[tuple[str, str], float]:
    """겹친 부피 [mm³] (tol 넘는 것만). 굴림대 볼트는 조여 넣는 구멍보다 굵게 그리지 않았다."""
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
    """도는 것과 안 도는 것 사이의 가장 좁은 틈 [mm]과 그 쌍. 굴림대는 판에 닿는 자리라 빼고, 서보는 혼이 통 밑에 닿는
    자리라 뺀다."""
    best = (1e9, "", "")
    for a in parts:
        if not a.spins:
            continue
        for b in parts:
            touching = b.name == "서보" or (
                b.name.startswith("굴림대 ") and len(b.name.split()) == 2
            )
            if b.spins or touching or far_apart(a.shape, b.shape, 3.0):
                continue
            d = a.shape.distance_to(b.shape)
            if d < best[0]:
                best = (d, a.name, b.name)
    return best


# ------------------------------------------------------------------------------------------------
# 휘는 팔의 셈 (굽은 보의 에너지법)


def _arm_compliance(az: float, n: int = 120) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """팔 하나의 통 쪽 끝 Q에서의 6 × 6 무름 (판 쪽 끝이 박혔을 때)과 Q, 그리고 단면마다 힘을 내는 행렬들.
    행렬 한 줄은 Q에 건 (힘, 모멘트)를 그 단면의 (축 힘, 비틀림, 판 밖 굽힘, 판 안 굽힘)으로 옮긴다."""
    rho = (ARM_R[0] + ARM_R[1]) / 2
    b, t = ARM_R[1] - ARM_R[0], ARM_T
    a0 = math.radians(az + HUB_TAB / 2)
    a1 = math.radians(az + ARM_SWEEP - RING_TAB / 2)
    ea, gj = E_PLA * b * t, G_PLA * b * t**3 / 3 * (1 - 0.63 * t / b)
    ei_out, ei_in = E_PLA * b * t**3 / 12, E_PLA * t * b**3 / 12
    d = np.diag([1 / ea, 1 / gj, 1 / ei_out, 1 / ei_in])
    q = np.array([rho * math.cos(a0), rho * math.sin(a0), 0.0])
    ds = rho * (a1 - a0) / n
    c = np.zeros((6, 6))
    rows = []
    for k in range(n):
        a = a0 + (a1 - a0) * (k + 0.5) / n
        p = np.array([rho * math.cos(a), rho * math.sin(a), 0.0])
        e1 = np.array([-math.sin(a), math.cos(a), 0.0])
        e2 = np.array([math.cos(a), math.sin(a), 0.0])
        e3 = np.array([0.0, 0.0, 1.0])
        r = q - p
        cross = np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])  # r × F
        m = np.hstack([cross, np.eye(3)])  # 단면의 모멘트 = M + r × F
        bm = np.vstack([np.hstack([e1, np.zeros(3)]), e1 @ m, e2 @ m, e3 @ m])
        c += bm.T @ d @ bm * ds
        rows.append(bm)
    return c, q, np.array(rows)


@functools.cache
def hub_flex() -> dict[str, float]:
    """통과 판 사이 휘는 팔 셋의 단단함과 늘어남 (셈, E 3 GPa 가정)."""
    k_hub = np.zeros((6, 6))
    arms = []
    for az in ARM_AZ:
        c, q, rows = _arm_compliance(az)
        k_q = np.linalg.inv(c)
        skew = np.array([[0.0, -q[2], q[1]], [q[2], 0.0, -q[0]], [-q[1], q[0], 0.0]])
        tr = np.block(
            [[np.eye(3), -skew], [np.zeros((3, 3)), np.eye(3)]]
        )  # 통의 움직임 → Q의 움직임
        k_hub += tr.T @ k_q @ tr
        arms.append((k_q @ tr, rows))
    b, t = ARM_R[1] - ARM_R[0], ARM_T

    def strain(move: np.ndarray) -> float:
        worst = 0.0
        for to_w, rows in arms:
            f = rows @ (to_w @ move)  # 단면마다 (축 힘, 비틀림, 판 밖 굽힘, 판 안 굽힘)
            sig = np.abs(f[:, 0]) / (b * t) + 6 * np.abs(f[:, 2]) / (b * t * t)
            sig += 6 * np.abs(f[:, 3]) / (t * b * b)
            worst = max(worst, float(sig.max()))
        return worst / E_PLA

    k_ax, k_rz = float(k_hub[2, 2]), float(k_hub[5, 5])
    up = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    twist = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    stall = 520.0  # XL330-M288 멈춤 토크 [N·mm]
    return {
        "위아래 단단함 [N/mm]": k_ax,
        "도는 쪽 단단함 [N·m/rad]": k_rz / 1000.0,
        "옆 단단함 [N/mm]": float(k_hub[0, 0]),
        "당김 0.4에서 혼을 당기는 힘 [N]": k_ax * PULL,
        "당김 0.8에서 혼을 당기는 힘 [N]": k_ax * 2 * PULL,
        "걸림턱까지(1.2) 들렸을 때 팔의 늘어남 [%]": 100 * strain(up * STOP_GAP),
        "멈춤 토크 0.52 N·m에서 팔의 늘어남 [%]": 100 * strain(twist * stall / k_rz),
        "미는 토크 0.04 N·m에 탑 면이 도는 양 [mm]": 40.0 / k_rz * BLOCK / 2,
    }


# ------------------------------------------------------------------------------------------------
# 검사


def support_width(count: int = len(ROLLER_AZ), r: float = ROLLER_R) -> float:
    """굴림대가 받치는 여러모의 가장 좁은 폭의 반 [mm] (판 축에서 변까지)."""
    return r * math.cos(math.pi / count)


def tray_force(width: float, p: Presser = PRESSER) -> float:
    """1층 너비 width에서 한 쪽 누름판 셋이 내는 힘 [N]."""
    return len(NUBS) * p.force(width)


def checks() -> dict[str, float]:
    """치수로 셈하는 틈과 물림 [mm]."""
    head_r = ROLLER_R + BRG_W / 2 + BOLT_HEAD[1]
    strap_corner = math.hypot(STRAP_HX, STRAP_Y[1])
    strap_head_top = STRAP_BOSS[4] + STRAP_PRELOAD + STRAP_TAB_T + BOLT_HEAD[1]
    pad_top = PAD_FACE + PAD_RAMP[1]
    hub_low = PLATE_TOP - HUB_T - 2 * PULL  # 가장 많이 당겨졌을 때 통과 귀의 밑면
    return {
        "탑 밑면 높이": TOWER_Z,
        "가로 : 높이 (받침 지름 / 탑 밑면)": 2 * BASE_R / TOWER_Z,
        "굴림대 받침 폭의 반 (여섯)": support_width(),
        "굴림대 받침 폭의 반 (넷이었다면)": support_width(4),
        "1층 가장자리(78 mm)가 받침 폭 안쪽인 만큼": support_width() - TRAY_MAX / 2,
        "서보 몸통 윗면과 판 밑면 사이": PLATE_UNDER - BODY_TOP,
        "혼 테 밑과 서보 몸통 윗면 사이 (가장 많이 당겨졌을 때)": hub_low - HORN_LIP[2] - BODY_TOP,
        "누름쇠 윗면과 통·귀 밑면 사이 (가장 많이 당겨졌을 때)": hub_low - (BODY_TOP + STRAP_T),
        "누름쇠 모서리와 걸림턱 사이 (반지름)": STOP_LIP[0] - strap_corner,
        "누름쇠 볼트 머리와 판 밑면 사이": PLATE_UNDER - strap_head_top,
        "누름쇠 볼트가 기둥에 물린 길이": STRAP_BOLT - STRAP_TAB_T - STRAP_PRELOAD,
        "서보 밀기 나사가 물린 길이": SET_BOSS[1] + POCKET_WALL,
        "서보 밀기 나사 머리와 고리 벽 사이 (렌치 자리)": RING_WALL[0]
        - (X330_NEAR + SET_BOLT + BOLT_HEAD[1]),
        "굴림대 볼트가 고리 벽에 물린 길이": ROLLER_BOLT - BRG_W - SLEEVE_FLANGE[1],
        "굴림대 볼트 머리와 치마 사이": SKIRT[0] - head_r,
        "굴림대 볼트 머리와 상판 나사 돋움 사이 (위아래)": (PLATE_UNDER - TOP_BOSS[1])
        - (ROLLER_Z + BOLT_HEAD[0]),
        "굴림대와 바닥 사이": ROLLER_Z - BRG_OD / 2 - FLOOR_T,
        "고리 벽 윗면과 판 밑면 사이": PLATE_UNDER - RING_TOP,
        "굴림대 길 위의 판 살": PLATE_T - TRACK_DEPTH - RELIEF,
        "치마 밑과 바닥 사이": SKIRT[2] - FLOOR_T,
        "치마와 접시 테 사이": RIM[0] - SKIRT[1],
        "귀와 걸림턱이 겹친 길이 (반지름)": EAR[0] - STOP_LIP[0],
        "판이 들릴 수 있는 높이 (당김 0.4일 때)": STOP_GAP - PULL,
        "상판 나사가 판에 물린 길이": TOP_BOLT - TOP_T,
        "상판 나사 끝과 돋움 밑 사이": PLATE_T + TOP_BOSS[1] - (TOP_BOLT - TOP_T),
        "상판 나사 머리와 뒤 벽 사이": TOP_BOLT_R - BOLT_HEAD[0] - (GUARD_IN + TRAY_WALL),
        "혼 나사 M2가 혼에 드는 길이": HORN_SCREW - HUB_T,
        "혼 나사 머리(높이 2.0)가 쟁반 바닥보다 낮은 만큼": TOWER_Z - (PLATE_TOP - PULL + 2.0),
        "누름판이 멈추는 1층 너비": PRESSER.stop,
        "닿는 곳과 블록 +쪽 끝 사이": DATUM + jb.WIDTH - NUBS[0],
        "위에서 놓을 때 손가락 어깨(블록 윗면)와 쟁반 꼭대기 사이": jb.THICK - pad_top,
        "앞에서 양옆으로 2층을 물 때 손가락 밑과 쟁반 꼭대기 사이": jb.THICK * 1.5
        - gp.FINGER_HW
        - pad_top,
        "앞에서 양옆으로 2층을 물 때 손가락 밑과 상판 나사 머리 사이": jb.THICK * 1.5
        - gp.FINGER_HW
        - BOLT_HEAD[1],
        "보드 밑과 상자 바닥 사이 (핀 10, 소켓 11)": PIN_ROOM,
        "상자: M2 × 6이 기둥에 든 길이": tt.ORB_SCREW - tt.ORB[2],
        # 벽에 바짝 붙여 접은 선의 꼭대기: 따낸 자리 바닥 + 벽 두께의 반 + 선 굵기
        "벽을 넘는 선과 도는 판 밑면 사이": PLATE_UNDER
        - (RING_TOP - NOTCH[2] + (RING_WALL[1] - RING_WALL[0]) / 2 + WIRE_OD),
        "서보 선이 쓰는 길이": cable_length(),
        "서보 선의 남는 길이 (18 cm)": CABLE - cable_length(),
        "나중 집게 선이 받침 안에서 쓰는 길이 (±180°)": loop_length(),
        "그 선이 판 위로 남는 길이": CABLE - loop_length(),
    }


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    """뽑는 부품: 형상, 뽑을 때 위, 색, 프리셋, 개수. 젠가 상판만 검정이다 (흰 블록이 얹히는 면)."""
    return {
        "ttw_base": (base(), UP, "white", "strength", 1),
        "ttw_plate": (plate(), DOWN, "white", "strength", 1),
        "ttw_top_jenga": (top(), UP, "black", "strength", 1),
        # 굴림대 통은 바깥 지름 셋을 일곱씩(여섯과 예비 하나) 뽑아 베어링에 맞는 것을 쓴다 (2026-12-17: 시험편 없이
        # 바로 뽑는다. 프린터를 수리 보내기 전이라 다시 뽑을 수 없을 수 있다)
        "ttw_sleeve": (sleeve(), UP, "white", "strength", 7),
        "ttw_sleeve_495": (sleeve(4.95), UP, "white", "strength", 7),
        "ttw_sleeve_505": (sleeve(5.05), UP, "white", "strength", 7),
        "ttw_strap": (strap(), (0.0, 1.0, 0.0), "white", "strength", 1),
    }


@functools.cache
def coupon_seat() -> Compound:
    """서보 자리 시험편: 받침의 서보 자리만 잘라낸 것 (벽, 플러그 자리, 누름쇠 기둥, 밀기 나사)."""
    cut = box(-23.0, 23.0, POCKET_Y[0] - 6.0, POCKET_Y[1] + 2.0, 0.0, 30.0)
    return _check(solid(base() & cut), "서보 자리 시험편")


@functools.cache
def coupon_hub() -> Compound:
    """통 시험편: 판 가운데만 잘라낸 것 (혼 테, M2 구멍, 휘는 팔, 귀와 걸림턱)."""
    return _check(solid(plate() & cyl_z(29.0, 0.0, 60.0)), "통 시험편")


@functools.cache
def coupon_axle() -> Compound:
    """굴림대 축 시험편: 고리 벽의 축 자리 하나 (받침과 같은 방향으로 선 가로 구멍)."""
    cut = box(RING_BOSS[0] - 2.0, RING_FACE + 0.5, -9.0, 9.0, 0.0, 40.0)
    return _check(solid(base() & cut), "굴림대 축 시험편")


@functools.cache
def coupon_tray(first: bool) -> Compound:
    """쟁반 시험 테: 기준 벽과 누름판만. 가는 +y 쪽이 약, +x 쪽이 중이고, 나는 +y 쪽이 센, +x 쪽이 두꺼운이다."""
    py, px = (SOFT, MID) if first else (FIRM, THICK)
    return _check(_tray(py, px, coupon=True), "쟁반 시험 테")


def coupons() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    """맞춤 시험편 (큰 부품 전에 먼저 뽑는다). 뽑는 방향과 색이 본 부품과 같다. 보드 상자 시험편은 받침에 붙는 상자와
    같은 형상이다 (보드를 기둥에 달아 보고, USB-C와 다이나믹셀 선을 꽂아 본다)."""
    return {
        "ttw_fit_box": (board_box(), UP, "white", "strength", 1),
        "ttw_fit_seat": (coupon_seat(), UP, "white", "strength", 1),
        "ttw_fit_hub": (coupon_hub(), DOWN, "white", "strength", 1),
        "ttw_fit_axle": (coupon_axle(), UP, "white", "strength", 1),
        "ttw_fit_sleeve_495": (sleeve(4.95), UP, "white", "strength", 1),
        "ttw_fit_sleeve_500": (sleeve(5.00), UP, "white", "strength", 1),
        "ttw_fit_sleeve_505": (sleeve(5.05), UP, "white", "strength", 1),
        "ttw_fit_tray_a": (coupon_tray(True), UP, "black", "strength", 1),
        "ttw_fit_tray_b": (coupon_tray(False), UP, "black", "strength", 1),
    }


PRINT_RATE = 30.0  # [g/시간] 어림: 12-13 돌림판 흰 판이 94.9 g에 3시간 11분이었다


def report() -> None:
    c = checks()
    print(
        f"탑 밑면 {TOWER_Z:g} mm, 받침 지름 {2 * BASE_R:g}, 판 지름 {2 * PLATE_R:g}, 굴림대 여섯 반지름 {ROLLER_R:g}"
    )
    print(f"확인 필요 (가정으로 그렸다): {len(PROVISIONAL)}가지")
    for line in PROVISIONAL:
        print(f"  - {line}")
    print("틈과 물림")
    for name, value in c.items():
        print(f"  {name}: {value:.2f}")
    print("휘는 팔 (셈)")
    for name, value in hub_flex().items():
        print(f"  {name}: {value:.3g}")
    print("누름판 (하나의 힘 [N] / 한 쪽 셋의 힘 [N] / 뿌리 늘어남 [%])")
    for p in PRESSERS:
        row = ", ".join(
            f"{w:g}: {p.force(w):.2f} / {tray_force(w, p):.2f} / {100 * p.strain(w):.2f}"
            for w in (74.6, 75.0, 76.0, 77.0, 78.0)
        )
        print(
            f"  {p.name} (두께 {p.t}, 선 자리 {p.free}, {p.k:.2f} N/mm, 멈춤 {p.stop:.2f}): {row}"
        )
    parts = assembly()
    hits = overlaps(parts)
    print(
        "겹침 [mm³]: " + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
    d, a, b = spin_gap(parts)
    print(f"도는 것과 안 도는 것 사이의 가장 좁은 틈: {d:.2f} mm ({a} ↔ {b})")
    for title, made in (("뽑는 부품", printed()), ("맞춤 시험편", coupons())):
        print(title)
        total = 0.0
        for name, (shape, up, color, preset, n) in made.items():
            size = shape.bounding_box().size
            over = overhangs(shape, up)
            mass = printed_mass_g(shape, up, preset)
            total += mass * n
            print(
                f"  {name:20s} {color} × {n}: {size.X:6.1f} × {size.Y:6.1f} × {size.Z:5.1f} mm  {mass:5.1f} g  "
                f"걸침 {over.total:5.0f} mm² (거의 수평 {over.flat:.0f}, 가장 넓은 자리 {over.largest:.0f})"
            )
        print(f"  모두 {total:.0f} g, 어림 {total / PRINT_RATE * 60:.0f}분")
        print("\n".join(air_wall_lines({k: v[:4] for k, v in made.items()})))
        mid = {n: mid_layer_levels(v[0], v[1]) for n, v in made.items()}
        print(
            "층 가운데에 걸친 수평면 [mm]: "
            + (", ".join(f"{n} {v}" for n, v in mid.items() if v) or "없음")
        )


if __name__ == "__main__":
    report()
