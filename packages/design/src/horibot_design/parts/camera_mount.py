"""손목 D405 받침: 손목 2 몸통(J6의 집) 옆의 돋움 둘에 발을 대고, 팔을 앞·바깥으로 뻗어 카메라를 받친다
(0018, 0029의 "D405 받침").

D405는 J6 원통 옆(-z 쪽, 영점 핀 귀의 반대쪽)에 있고, 광축을 도구 축 쪽으로 20° 기울인다 (0017). 카메라는
광축 둘레로 90° 돌려 단다: 커넥터가 있는 옆면이 J6 축 쪽을 보고, 카메라의 윗면이 +x(J5 반대쪽), 바닥면(1/4
나사 구멍)이 J5 쪽을 본다. 그래서 얇은 USB 2 선의 ㄱ자 플러그(0031)가 카메라의 안쪽 옆에 들고, 선이 J5 쪽으로
나온다. 카메라 뒷면의 M3 구멍 둘(간격 20 mm)은 J6 축에서 멀어지는 쪽으로 나란히 놓이고, 받침의 뒤에서 나사를
조인다. 받침의 발은 손목 몸통의 돋움 둘(parts/wrist.py)에 M3 나사 둘로 단다.

카메라 자리 (2026-12-02): 컬러 그림은 왼쪽 센서(COLOR_ORIGIN)에서 나오는데, 처음 자리(렌즈 면 가운데가 플랜지
면보다 9.2 mm 뒤, J6 축에서 49.3 mm)에서는 그 눈에서 TCP로 가는 시선이 그리퍼 랙 집의 카메라 쪽 모서리를 지나
화면의 51%가 가리고 손가락이 보이지 않았다 (2026-12-02 캘리브레이션 판의 사진). 기울기를 바꿔서는 가림이 그대로라
눈을 앞·바깥으로 옮겼다: 렌즈 면 가운데가 플랜지 면보다 LENS_AHEAD 앞, J6 축에서 LENS_R이다. 설계 모형으로 J6 0°,
손가락 60 mm에서 손가락 끝이 두 센서 모두에 다 보이고(J6 ±30°까지), TCP 높이 ±30 mm가 85%, 그리퍼가 가리는
화면이 27%다. 카메라는 J6와 같이 도는 것에서 14 mm, 그리퍼 선이 나오는 주머니(J6 -90° 근처에서 카메라 쪽으로
온다)에서 9 mm 넘게 떨어진다 (탐색은 이 PC의 build/d405_mount/explore/).

받침은 발(돋움 둘을 덮는다), 팔(두 발 나사 사이에서 솟아 카메라 뒤 판의 안쪽 끝에 닿는다), 카메라 뒤 판, 선 받이다. 발
나사 머리 위와 카메라 나사 머리 뒤는 렌치가 들어가게 비운다. 발의 안쪽 면(돋움에 닿는 면)을 바닥에 두고 세워
뽑는다: 걸치는 면이 나사 구멍 둘레와 선 받이의 창뿐이고, 팔과 판을 발보다 좁게 그려 무게를 줄인다. 흰색으로 뽑는다 (사용자,
2026-12-02): 구멍은 흰색 시험편 값이다.

카메라의 치수는 공식 사양서와 CAD에서 읽은 값이고(docs/hardware.md의 D405), 플러그는 잰 값이다
(data/measured.toml의 d405_usb2_plug). 몸통이 옆면의 어디에 붙는지도 잰 값이다 (PLUG_TOP, 2026-11-19).

플러그 밑에서 선을 잡는 선 받이 (2026-12-03, 0031의 "D405 선"): 고무 끝 1.5 mm 밑에서부터 선을 곧은 홈에 눌러 넣고
찍찍이 타이로 한 바퀴 감는다. 홈은 J6 축에서 멀어지는 쪽(뽑을 때 위)으로 열려 있어 밖에서 엄지로 누른다. 홈 밑의 창으로
타이를 꿴다. 선은 플러그에서 나온 방향 그대로 J5 쪽(-x)으로 곧게 가고, 선 받이의 끝(hold_point)에서 J4·J5를 넘는 고리가
된다. 고무 끝은 팔(x ±ARM_W / 2)보다 12 mm 밖(J5 쪽)이고 그 앞은 플러그 자리라, 선 받이는 팔에서 곧게 낼 수 없다. 그래서
바닥(발의 안쪽 면의 높이)에서 솟는 얇은 벽 둘로 받친다: 팔의 뿌리에서 비스듬히 나오는 벽(플러그 밑을 지난다)과, 거기서
J5 쪽으로 45°로 솟는 벽이다. 선이 당기는 힘은 카메라를 받치는 팔의 끝이 아니라 팔의 뿌리와 발로 간다. 예전에 그린 클립
(판에서 솟아 선을 무는 갈래)은 잰 플러그 자리에서 판 밖에 떠서 뺐고, 카메라 밑면에 테이프로 붙이는 안은 굽은 반지름이
7 mm라 접었다.

좌표는 joint.py의 서보 좌표다 (y가 J6 축, 플랜지 면이 y = ATOP, -x가 J5 쪽).

    uv run python -m horibot_design.parts.camera_mount
"""

from __future__ import annotations

import functools
import itertools
import math

import numpy as np
from build123d import Compound, Location, Plane, Polygon, Pos, Rot, Vector, extrude

from horibot_design.parts import flange, wrist
from horibot_design.parts import joint as j
from horibot_design.parts.shapes import (
    COMB_PITCH,
    COMB_SLIT,
    box,
    cyl_x,
    cyl_z,
    far_apart,
    solid,
)
from horibot_design.printcheck import (
    LAYER,
    SOLID,
    air_wall_lines,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)
from horibot_design.values import ServoModel, load_measured

_MEASURED = load_measured()
assert _MEASURED.d405_usb2_plug is not None and _MEASURED.d405_usb2_cable is not None
_PLUG, _CABLE = _MEASURED.d405_usb2_plug, _MEASURED.d405_usb2_cable
assert _CABLE.diameter_mm is not None
if _MEASURED.velcro_tie is None:
    raise ValueError("찍찍이 타이의 크기(velcro_tie)가 없다")
_TIE = _MEASURED.velcro_tie

# ---- D405 (docs/hardware.md: 공식 사양서와 CAD) ----
# 카메라 자신의 가로(커넥터가 있는 옆면까지) × 세로 × 깊이. 90° 돌려 달아서 가로가 원통에서 멀어지는 쪽이다
CAM_W, CAM_H, CAM_D = 42.0, 42.0, 23.0
CAM_HOLE_X = 10.0  # 뒷면의 M3 구멍 둘: 카메라의 가로 가운데에서 ±10, 세로 가운데
CAM_HOLE_DEPTH = 4.0  # 나사가 들어갈 수 있는 깊이
CONN_BACK = 6.82  # 옆면 커넥터의 가운데: 뒷면에서
# ---- 플러그: 얇은 USB 2 선의 ㄱ자 플러그 (잰 값, 2026-11-15) ----
PLUG_OUT = _PLUG.protrusion_mm  # 커넥터가 있는 옆면에서 플러그의 가장 바깥까지
PLUG_LEN = _PLUG.body_length_mm  # 몸통의 길이: 카메라의 세로 방향이고, 선은 바닥면 쪽 끝에서 나온다
PLUG_BODY = _PLUG.body_out_mm  # 꽂는 방향의 몸통 두께 (선은 그 가운데에서 나온다)
PLUG_ACROSS = _PLUG.body_across_mm  # 카메라의 깊이 방향 폭
if _PLUG.top_mm is None:
    raise ValueError("D405 플러그 몸통의 자리(d405_usb2_plug.top_mm)를 재지 않았다")
# 몸통 위끝이 카메라 윗면에서 내려온 거리 (잰 값, 2026-11-19). 위끝은 비스듬히 깎여 옆면 쪽이 가장 높고, 잰 값은 그
# 가장 높은 곳이다. 상자로 그린 몸통은 그보다 크게 잡는 쪽이다
PLUG_TOP = _PLUG.top_mm
WIRE_D = _CABLE.diameter_mm  # 그 선의 지름
PLUG_GAP = 1.0  # 플러그와 손목 몸통(원통, 벽 나사 머리) 사이에 남길 틈

# ---- 카메라 자리 (2026-12-02에 옮겼다, 위의 "카메라 자리") ----
TILT = 20.0  # 광축을 도구 축 쪽으로 기울인 각 [°] (0017)
LENS_AHEAD = 14.0  # 렌즈 면의 가운데가 플랜지 면보다 앞에 있는 거리 (그리퍼 몸통 옆)
LENS_R = 74.0  # 렌즈 면의 가운데가 J6 축에서 떨어진 거리
_T = math.radians(TILT)
AXIS = (0.0, math.cos(_T), math.sin(_T))  # 광축 (도구 쪽, J6 축 쪽으로 기운다)
INWARD = (0.0, -math.sin(_T), math.cos(_T))  # 카메라의 세로 방향 가운데 J6 축을 보는 쪽
LENS = (0.0, j.ATOP + LENS_AHEAD, -LENS_R)  # 렌즈 면의 가운데
# 카메라 좌표: 원점이 렌즈 면 가운데, x가 서보의 +x(카메라의 윗면 쪽), y가 J6 축에서 멀어지는 쪽(카메라의
# 가로. 커넥터가 있는 옆면은 -y), z가 광축
FRAME = Location(Plane(origin=LENS, x_dir=(1.0, 0.0, 0.0), z_dir=AXIS))
# 컬러와 깊이 그림의 원점 (카메라 좌표, mm): 왼쪽 센서다. 앞면 가운데에서 가로로 기선(18 mm)의 반만큼 커넥터 쪽(-y),
# 앞 유리에서 3.7 mm 뒤 (docs/hardware.md의 D405). 가로 9 mm는 2026-12-02 캘리브레이션 판의 사진 24장으로
# 확인했다: 앞면 가운데로 두면 그리퍼가 가린 끝 선이 84화소, 보드 모서리가 16화소 왼쪽으로 어긋났다. 유리 뒤 3.7 mm는
# 사양서 값이다 (사진으로는 가리지 못한다)
COLOR_ORIGIN = (0.0, -9.0, -3.7)

# ---- 받침 ----
# 카메라 무게에 받침이 휘어 카메라가 기우는 각이 화소 반 칸(1280 화소에서 0.034°)보다 작게 팔·판·발의 크기를 잡았다
# (tilt_under_weight). 무게는 그 안에서 줄였다: 팔과 판을 발보다 좁게 그리고, 판은 카메라 나사 둘을 품는 데까지만 뻗는다
PLATE_T = 6.5  # 카메라 뒤 판의 두께 (팔이 닿는 곳에서 안쪽 카메라 나사까지: 여기가 휜다)
PLATE_W = 20.0  # 판의 폭 (x). 카메라 나사 둘(x = 0)과 머리 자리(반지름 3.1)를 품는다
PLATE_END = 15.0  # 판의 바깥 끝 (카메라 가로). 안쪽 끝은 카메라의 안쪽 옆면(-CAM_W / 2)이다
# 판은 안쪽 나사의 머리 자리를 지난 곳(PLATE_KNEE)부터 바깥 끝으로 가며 뒷면이 얇아진다. 바깥 쪽은 바깥 나사를 잡을 뿐이라
# 머리 밑의 살(PLATE_T - HEAD_REC)만 남으면 된다
PLATE_KNEE = -5.5
PLATE_T_END = 3.5  # 바깥 끝의 두께
HEAD_REC = 3.5  # 카메라 나사 머리 자리의 깊이 (두꺼운 쪽에서): 남은 살 3.0에 M3 × 6이 카메라에 3.0 들어간다
CAM_SCREW = 6.0
MOUNT_W = 31.0  # 발의 폭: 발 나사(x ±12)의 머리를 품는다
FOOT_T = 7.0  # 돋움에 앉는 발의 두께. 팔이 비트는 힘을 돋움 둘로 나른다
FOOT_Y0 = wrist.MOUNT_Y[0] - 0.5  # 발의 뒤 끝
FOOT_Y1 = 6.0  # 발(팔의 뿌리)의 앞 끝. 돋움 앞으로는 팔의 폭만큼만 있다
FOOT_SCREW = 12.0  # M3 × 12: 발 7.0 + 돋움 속 5.0 (너트를 1.0 지나간다)
ARM_W = 14.0  # 팔의 폭 (x): 발 나사 머리(x ±12, 반지름 2.75)와 2.25 띄운다
# 팔의 뒤 모서리가 판 뒷면에 닿는 곳 (카메라 가로). 안쪽 카메라 나사(-10)의 머리 자리(반지름 3.1)와 렌치가 지나갈 틈을
# 남긴다. 팔의 앞 모서리는 판 앞면의 안쪽 끝(카메라의 안쪽 옆면)에 닿는다
ARM_JOIN = -14.6
# ---- 선 받이: 고무 끝 밑에서 선을 홈에 눕히고 찍찍이 타이로 감는다 (머리말) ----
# 높이는 뽑을 때의 바닥(발의 안쪽 면, z = -MOUNT_Z)에서 잰다. 수평면은 모두 층 경계(LAYER의 배수)에 둔다
REST_GAP = 1.5  # 고무 끝과 선 받이 사이 (플러그 길이를 잰 오차와 고무 끝이 휘는 자리)
REST_POST = 1.0  # 홈을 창 양쪽에서 받치는 기둥의 길이 (선 방향)
# 창의 위 모서리 둘을 45°로 메운 크기: 홈 덩어리의 밑이 다리로 건너는 길이를 10 mm 아래로 줄인다 (0035의 공중 벽 선)
REST_CORBEL = 1.0
TIE_SLOT = (
    _TIE.width_mm + 0.6,
    3.0,
)  # 타이를 꿰는 창: 선 방향 길이, 높이 (파이 판의 타이 구멍과 높이가 같다)
GROOVE_D = WIRE_D + 0.2  # 홈의 둥근 바닥 지름: 선을 누르지 않는다
GROOVE_MOUTH = WIRE_D - 0.2  # 홈 입구의 폭: 선이 한쪽 0.1씩 눌리며 들어가고 저절로 나오지 않는다
REST_SIDE = 1.4  # 홈 옆벽의 두께
REST_LIP = 0.4  # 입구가 좁아진 턱의 높이 (두 층)
REST_RAIL = (4.0, 2.4)  # 벽 윗가장자리의 굵은 테: 폭, 높이 (밑은 45°로 벽 두께까지 줄어든다)
REST_WEB = 1.26  # 벽의 두께 (벽 선 셋)
# 벽이 바닥에 닿는 마지막 자리 (x, y). 그 너머로는 벽의 밑 가장자리가 45°로 솟는다. 둘을 비킨다:
# - x: 돋움의 J5 쪽 옆면(-16.5, 손목 2 발 위 21.2 mm)보다 J5 쪽으로 가지 않는다. 그 밑은 손목 2 겉으로 도는 J5 서보
#   선의 높이다 (발 위 11 ~ 16 mm, 0031). 여기서부터 벽 밑이 솟는 길이가 길수록 그 높이에서 벽이 J5 축에서 멀다
# - y: J6의 멈춤 기둥과 너트(축에서 31.3 mm까지, y 25.5부터 앞)가 쓸고 가는 자리보다 2 mm 넘게 뒤다. 바닥 높이의 벽은
#   J6 축에서 32.4 mm뿐이라 그 자리에 설 수 없다
REST_BED_END = (-16.5, 22.5)
PROVISIONAL: tuple[str, ...] = ()


def _yz(p: tuple[float, float, float]) -> tuple[float, float]:
    return (p[1], p[2])


def _back_edge() -> tuple[float, float]:
    """카메라 뒷면의 안쪽 모서리 (y, z)."""
    return (
        LENS[1] - CAM_D * AXIS[1] + CAM_H / 2 * INWARD[1],
        LENS[2] - CAM_D * AXIS[2] + CAM_H / 2 * INWARD[2],
    )


def camera() -> Compound:
    """D405 몸통 (틈 검사와 그림에 쓴다)."""
    body = box(-CAM_W / 2, CAM_W / 2, -CAM_H / 2, CAM_H / 2, -CAM_D, 0.0)
    return solid(body.moved(FRAME))


def plug() -> Compound:
    """커넥터에 꽂은 ㄱ자 플러그가 차지하는 자리: 커넥터가 있는 옆면(-y)에 세로로 붙은 몸통.

    옆면에서 PLUG_OUT까지를 통째로 넣는다 (몸통 두께 PLUG_BODY에 꽂는 목까지). 선은 -x 끝에서 나온다.
    """
    x1 = CAM_H / 2 - PLUG_TOP
    z = -CAM_D + CONN_BACK
    body = box(
        x1 - PLUG_LEN,
        x1,
        -CAM_W / 2 - PLUG_OUT,
        -CAM_W / 2,
        z - PLUG_ACROSS / 2,
        z + PLUG_ACROSS / 2,
    )
    return solid(body.moved(FRAME))


def wire_exit() -> tuple[float, float, float]:
    """플러그에서 선이 나오는 곳 (카메라 좌표): 몸통의 -x 끝, 몸통 두께의 가운데."""
    return (
        CAM_H / 2 - PLUG_TOP - PLUG_LEN,
        -CAM_W / 2 - PLUG_OUT + PLUG_BODY / 2,
        -CAM_D + CONN_BACK,
    )


def to_servo(p: tuple[float, float, float]) -> tuple[float, float, float]:
    """카메라 좌표의 점을 서보 좌표로 옮긴다."""
    x, y, z = p
    oy, oz = -INWARD[1], -INWARD[2]
    return (LENS[0] + x, LENS[1] + y * oy + z * AXIS[1], LENS[2] + y * oz + z * AXIS[2])


# 선이 손목 2 몸통을 따라가는 높이: 받침의 발(x -MOUNT_W / 2까지) 바로 밑이다
RUN_X = -MOUNT_W / 2 - WIRE_D / 2 - 3.0
LEAD_Y = j.BACK_OUT - WIRE_D / 2  # 뒷덮개 바깥 면에 붙어 내려가는 선의 가운데


def _wire_yz() -> tuple[float, float]:
    """플러그에서 나온 선의 가운데 (서보 좌표의 y, z). 선은 여기서 -x로 곧게 간다."""
    _x, y, z = to_servo(wire_exit())
    return (y, z)


def rest_span() -> tuple[float, float]:
    """선 받이의 선 방향 자리 (x): (J5 쪽 끝, 플러그 쪽 끝). 플러그의 자리(PLUG_TOP)를 따라간다."""
    x1 = CAM_H / 2 - PLUG_TOP - PLUG_LEN - REST_GAP
    return (x1 - 2 * REST_POST - TIE_SLOT[0], x1)


def rest_levels() -> dict[str, float]:
    """선 받이의 높이 [mm] (뽑을 때의 바닥에서, 층 경계에 맞춘 값): 벽의 테 윗면(창의 밑), 홈 덩어리의 밑(창의 위),
    입구가 좁아지기 시작하는 높이, 홈 덩어리의 윗면. 선의 가운데 높이도 같이 준다 (층에 맞추지 않은 값)."""
    wire = -_wire_yz()[1] - wrist.MOUNT_Z
    floor = math.floor((wire - GROOVE_D / 2 - 1.3) / LAYER + 1e-6) * LAYER  # 홈 밑의 살이 1.3 넘게
    # 입구는 선의 가장 넓은 곳보다 0.55 넘게 위에서 좁아진다: 놓인 선(지름 WIRE_D)이 턱에 닿지 않는다
    neck = math.ceil((wire + 0.55) / LAYER - 1e-6) * LAYER
    return {
        "테": floor - TIE_SLOT[1],
        "밑": floor,
        "턱": neck,
        "위": neck + REST_LIP,
        "선": wire,
    }


def hold_point() -> tuple[float, float, float]:
    """선 받이의 J5 쪽 끝에서 선의 가운데 (서보 좌표): 여기서 J4·J5를 넘는 고리가 시작한다 (studies/wiring.py)."""
    y, z = _wire_yz()
    return (rest_span()[0], y, z)


HOLD_R = math.hypot(
    hold_point()[1] - wrist.AX_Y, hold_point()[2]
)  # 잡는 자리가 J5 축에서 떨어진 거리
HOLD_H = hold_point()[0] - wrist.X_FOOT  # 잡는 자리의 높이: 손목 2의 발 바닥에서 선 가운데까지


def wire_run() -> list[tuple[float, float, float]]:
    """플러그에서 나온 선이 선 받이의 끝까지 가는 길 (서보 좌표): 고무 끝에서 J5 쪽(-x)으로 곧다.

    그 뒤는 J4·J5를 넘는 고리다 (관절 밖 길, 0031). 끝은 J5 축에서 HOLD_R이라 J5의 이음매 둘레(멈춤 기둥과 귀가 쓸고
    가는 반지름 33.4 mm 안, 2026-11-22에 선이 낀 자리)보다 25 mm 밖이다.
    """
    return [to_servo(wire_exit()), hold_point()]


def wire_run_layer() -> list[tuple[float, float, float]]:
    """선을 두 몸통 사이의 층으로 넘길 때의 길 (0031의 "안 될 때": 고리가 자꾸 걸리는 관절만 층으로 넘긴다).

    플러그 끝에서 J5 쪽으로 곧게 나와 받침의 발 밑에서 뒤로 돌고, 목의 뒤 모서리를 돌아 뒷덮개의 가운데에서
    끝난다. 그 밑으로는 J5를 넘는 느슨한 구간이다 (studies/wiring.py의 d405_crossings).
    """
    ex, ey, ez = to_servo(wire_exit())
    side = -(j.NECK_HW + WIRE_D / 2 + 4.0)  # 목의 옆벽에서 조금 뜬 자리
    return [
        (ex, ey, ez),
        (ex - 5.0, ey, ez),
        (RUN_X, ey - 9.0, (ez + side) / 2),
        (RUN_X, j.BACK_OUT + 6.0, side),
        (RUN_X, LEAD_Y - 1.5, -(j.NECK_HW - 3.0)),  # 뒤 모서리를 돈다
        (RUN_X, LEAD_Y, 0.0),
    ]


def _prism_y(pts: list[tuple[float, float]], y0: float, y1: float) -> Compound:
    """(x, z) 다각형을 y0 ~ y1로 뽑은 기둥."""
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1], strict=True))
    if area < 0:
        pts = pts[::-1]  # 반시계 방향으로 맞춘다
    body = extrude(Polygon(*pts, align=None), amount=y1 - y0)
    return solid(Pos(0, y1, 0) * (Rot(90, 0, 0) * body))


def wire_stub() -> Compound:
    """플러그의 고무 끝에서 J5 쪽(-x)으로 곧게 나와 선 받이의 끝까지 가는 선 (틈 검사와 그림에 쓴다).

    선 받이 밑으로 관절 밖의 고리로 가는 길은 그리지 않는다.
    """
    x, _y, _z = wire_exit()
    y, z = _wire_yz()
    return solid(cyl_x(WIRE_D / 2, rest_span()[0], x, y, z))


def _wall_section(top: float) -> list[tuple[float, float]]:
    """선 받이를 받치는 벽의 단면 (벽에 직각인 쪽, z): 바닥에서 top까지 선 얇은 벽과, 윗가장자리의 굵은 테.

    테의 밑은 45°로 벽 두께까지 줄어들어 뽑을 때 걸치지 않는다."""
    hw, (rw, rh) = REST_WEB / 2, REST_RAIL
    bed = -wrist.MOUNT_Z
    under = rw / 2 - hw  # 45°로 줄어드는 높이
    return [
        (-hw, bed),
        (-hw, bed - (top - rh)),
        (-rw / 2, bed - (top - rh + under)),
        (-rw / 2, bed - top),
        (rw / 2, bed - top),
        (rw / 2, bed - (top - rh + under)),
        (hw, bed - (top - rh)),
        (hw, bed),
    ]


def rest_path() -> list[tuple[float, float]]:
    """선 받이의 벽이 가는 길 (x, y), 받침 쪽부터: 받침에 묻히는 끝(발의 앞 끝 안쪽) → 바닥에 닿는 마지막 자리 →
    홈의 플러그 쪽 끝 밑 → 홈의 J5 쪽 끝 밑.

    첫 구간은 바닥에 서고 팔의 J5 쪽 옆면과 앞면을 지나 받침에 묻힌다. 둘째와 셋째 구간은 밑 가장자리가 45°로 솟는다.
    셋째 구간이 선 바로 밑이다."""
    x0, x1 = rest_span()
    yw, _zw = _wire_yz()
    return [(-ARM_W / 2 + 2.0, FOOT_Y1 - 1.0), REST_BED_END, (x1, yw), (x0, yw)]


def _wall(
    a: tuple[float, float], b: tuple[float, float], top: float, low: tuple[float, float]
) -> Compound:
    """a에서 b까지 선 벽 (서보 좌표). 밑 가장자리는 a에서 low[0], b에서 low[1] 높이다 (바닥에서)."""
    bed = -wrist.MOUNT_Z
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    over = 0.6  # 꺾인 곳에서 이웃 벽과 겹치는 길이
    body = j.prism_x(_wall_section(top), -over, length + over)
    if max(low) > 0:
        slope = (low[1] - low[0]) / length
        under = [
            (-over - 1.0, bed + 1.0),
            (length + over + 1.0, bed + 1.0),
            (length + over + 1.0, bed - (low[1] + slope * (over + 1.0))),
            (-over - 1.0, bed - (low[0] - slope * (over + 1.0))),
        ]
        body = solid(body - _prism_y(under, -REST_RAIL[0], REST_RAIL[0]))
    turn = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    return solid(Pos(a[0], a[1], 0) * (Rot(0, 0, turn) * body))


def rest_low() -> list[float]:
    """벽의 밑 가장자리 높이 (바닥에서): rest_path의 점마다. 바닥에 닿는 마지막 자리부터 길을 따라 45°로 솟는다."""
    path = rest_path()
    out = [0.0, 0.0]
    for a, b in itertools.pairwise(path[1:]):
        out.append(out[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return out


def rest_parts() -> dict[str, Compound]:
    """선 받이의 조각들 (서보 좌표): 벽 셋, 기둥 둘, 홈 덩어리. mount()가 합친다.

    - 벽 (rest_path): 얇은 벽 위에 굵은 테가 있다. 첫 구간은 바닥에 서고 플러그 밑을 1 mm 넘게 띄워 지난다. 그 뒤로는
      밑 가장자리가 45°로 솟아, J6의 멈춤 기둥이 쓸고 가는 자리와 J5 서보 선이 도는 높이를 비킨다.
    - 기둥 둘과 홈 덩어리: 테 위에 기둥 둘이 서고 그 위에 홈 덩어리가 걸친다. 사이가 타이를 꿰는 창이다. 창의 위
      모서리는 45°로 메웠고, 홈 덩어리의 밑 첫 층은 빗살로 갈라 벽 선이 기둥에서 기둥으로 곧게 건넌다 (0035).
    """
    lv = rest_levels()
    x0, x1 = rest_span()
    yw, zw = _wire_yz()
    bed = -wrist.MOUNT_Z
    path, low = rest_path(), rest_low()
    walls = {
        name: _wall(path[k], path[k + 1], lv["테"], (low[k], low[k + 1]))
        for k, name in enumerate(("바닥에 선 벽", "솟는 벽", "선 밑의 벽"))
    }
    # 기둥: 테의 폭에서 홈 덩어리의 폭으로 벌어진다. 창 쪽으로는 맨 위 REST_CORBEL만 45°로 나온다
    half = GROOVE_D / 2 + REST_SIDE
    flare = [
        (yw - REST_RAIL[0] / 2, bed - lv["테"]),
        (yw - half, bed - lv["밑"]),
        (yw + half, bed - lv["밑"]),
        (yw + REST_RAIL[0] / 2, bed - lv["테"]),
    ]
    c = REST_CORBEL
    side = [
        (x0, bed - lv["테"]),
        (x0, bed - lv["밑"]),
        (x0 + REST_POST + c, bed - lv["밑"]),
        (x0 + REST_POST, bed - (lv["밑"] - c)),
        (x0 + REST_POST, bed - lv["테"]),
    ]
    mirror = [(x0 + x1 - x, z) for x, z in side]
    both = solid(_prism_y(side, yw - half, yw + half) + _prism_y(mirror, yw - half, yw + half))
    posts = solid(both & j.prism_x(flare, x0, x1))
    # 홈 덩어리: 둥근 바닥(지름 GROOVE_D)과 그 위의 목, 맨 위 REST_LIP만 GROOVE_MOUTH로 좁다
    block = box(x0, x1, yw - half, yw + half, bed - lv["위"], bed - lv["밑"])
    block -= cyl_x(GROOVE_D / 2, x0 - 1, x1 + 1, yw, zw)
    block -= box(x0 - 1, x1 + 1, yw - GROOVE_D / 2, yw + GROOVE_D / 2, bed - lv["턱"], zw)
    block -= box(
        x0 - 1,
        x1 + 1,
        yw - GROOVE_MOUTH / 2,
        yw + GROOVE_MOUTH / 2,
        bed - lv["위"] - 1,
        bed - lv["턱"],
    )
    # 밑 첫 층을 끝에서 끝까지 틈 셋으로 갈라 띠 넷으로 만든다: 띠마다 벽 선이 기둥에서 기둥으로 곧게 건넌다
    # (shapes.comb_ceiling의 틈과 간격. 틈을 덩어리 안에서 끝내면 틈을 도는 벽 고리가 공중에 뜬다)
    for k in (-1, 0, 1):
        y = yw + k * COMB_PITCH
        block -= box(
            x0 - 1,
            x1 + 1,
            y - COMB_SLIT / 2,
            y + COMB_SLIT / 2,
            bed - lv["밑"] - LAYER,
            bed - lv["밑"] + 1,
        )
    return {**walls, "기둥": posts, "홈": solid(block)}


def rest_volume() -> float:
    """선 받이의 부피 [mm³] (받침의 다른 조각과 겹친 곳은 뺀다)."""
    return mount().volume - body().volume


def cam_yz(yc: float, zc: float) -> tuple[float, float]:
    """카메라 좌표의 (가로, 광축) 점이 서보 좌표의 (y, z)에서 어디인지 (세로 x = 0인 평면)."""
    _x, y, z = to_servo((0.0, yc, zc))
    return (y, z)


def pieces() -> list[tuple[list[tuple[float, float]], float]]:
    """받침을 이루는 볼록한 조각: ((y, z) 다각형, x 반폭). 발의 뒤(돋움을 덮는다), 발의 앞(팔 밑), 팔, 카메라 뒤 판.
    선 받이는 여기에 없다 (rest_parts).

    팔의 뒤 모서리는 발의 뒤 끝에서 솟아 판 뒷면의 ARM_JOIN에, 앞 모서리는 발의 앞 끝에서 솟아 판 앞면의 안쪽 끝에
    닿는다. 팔은 두 발 나사 사이(x ±ARM_W / 2)에 있어 나사 머리 위가 비고, 판에서는 안쪽 카메라 나사의 머리 자리
    앞에서 끝나 그 뒤가 빈다.
    """
    z_in, z_out = -wrist.MOUNT_Z, -(wrist.MOUNT_Z + FOOT_T)
    y_mid = wrist.MOUNT_Y[1] + 1.0  # 돋움의 앞 끝 바로 앞: 그 앞으로 발은 팔의 폭이다
    back = [(FOOT_Y0, z_in), (y_mid, z_in), (y_mid, z_out), (FOOT_Y0, z_out)]
    front = [(y_mid, z_in), (FOOT_Y1, z_in), (FOOT_Y1, z_out), (y_mid, z_out)]
    edge = -CAM_W / 2
    arm = [
        (FOOT_Y0, z_out + 0.01),
        cam_yz(ARM_JOIN, -CAM_D - PLATE_T),
        cam_yz(edge, -CAM_D),
        (FOOT_Y1, z_out + 0.01),
    ]
    plate = [
        cam_yz(edge, -CAM_D),
        cam_yz(PLATE_END, -CAM_D),
        cam_yz(PLATE_END, -CAM_D - PLATE_T_END),
        cam_yz(PLATE_KNEE, -CAM_D - PLATE_T),
        cam_yz(edge, -CAM_D - PLATE_T),
    ]
    return [(back, MOUNT_W / 2), (front, ARM_W / 2), (arm, ARM_W / 2), (plate, PLATE_W / 2)]


def body() -> Compound:
    """선 받이를 뺀 받침: 발, 팔, 카메라 뒤 판과 나사 구멍."""
    z_in, z_out = -wrist.MOUNT_Z, -(wrist.MOUNT_Z + FOOT_T)
    m: Compound | None = None
    for pts, half in pieces():
        p = j.prism_x(pts, -half, half)
        m = p if m is None else solid(m + p)
    assert m is not None
    for x, y in wrist.mount_xy():  # 발 나사 (뽑을 때 세로 구멍)
        m = solid(m - cyl_z(j.M3_FREE / 2, z_out - 1, z_in + 1, x, y))
    r = j.M3_FREE_H / 2
    for sy in (
        1,
        -1,
    ):  # 카메라 나사와 머리 자리 (카메라 좌표: J6 축에서 멀어지는 쪽으로 나란하다, 뽑을 때 가로 구멍)
        hole = cyl_z(r, -CAM_D - PLATE_T - 1, -CAM_D + 1, 0.0, sy * CAM_HOLE_X)
        hole += cyl_z(3.1, -CAM_D - PLATE_T - 1, -CAM_D - PLATE_T + HEAD_REC, 0.0, sy * CAM_HOLE_X)
        m = solid(m - solid(hole).moved(FRAME))
    return m


@functools.cache
def mount() -> Compound:
    """D405 받침 (흰색). 발의 안쪽 면(돋움에 닿는 면)을 바닥에 두고 세워 뽑는다: 팔과 판이 바닥에서 45°보다 서서
    서포트가 없고, 팔과 판을 발보다 좁게 그릴 수 있다. 발 나사 구멍은 세로로, 카메라 나사 구멍은 거의 눕게 뽑힌다.
    선 받이의 첫 벽도 바닥에서 서고, 홈 덩어리의 밑(창의 위)만 기둥 둘 사이에 다리로 걸친다."""
    m = body()
    for part in rest_parts().values():
        m = solid(m + part)
    if not m.is_valid or len(m.solids()) != 1:
        raise RuntimeError("D405 받침 형상이 깨졌다")
    return m


def mass_g() -> float:
    """받침의 출력 무게 어림 [g]. 선 받이는 벽이 얇아 속까지 벽 선으로 찬다고 보고 부피로 센다 (printed_mass_g는
    겉넓이에 벽 두께를 곱해 얇은 벽을 두 번 센다)."""
    up, preset = printed()["d405_mount"][1], printed()["d405_mount"][3]
    return printed_mass_g(body(), up, preset) + SOLID * rest_volume()


def hardware() -> list[j.Part]:
    """카메라 나사 M3 × 6 둘, 발 나사 M3 × 12 둘과 돋움 속 너트. 머리는 유두 렌치볼트(지름 5.5, 높이 3.0)다."""
    out: list[j.Part] = []
    seat = -CAM_D - PLATE_T + HEAD_REC  # 카메라 좌표에서 머리 밑면
    for k, sy in enumerate((1, -1), start=1):
        s = cyl_z(1.5, seat, seat + CAM_SCREW, 0.0, sy * CAM_HOLE_X)
        s += cyl_z(2.75, seat - 3.0, seat, 0.0, sy * CAM_HOLE_X)
        out.append(
            j.Part(f"카메라 나사 M3x6 {k}", solid(solid(s).moved(FRAME)), j.STEEL, False, "metal")
        )
    z_out = -(wrist.MOUNT_Z + FOOT_T)
    roof = wrist.MOUNT_NUT[2]
    for k, (x, y) in enumerate(wrist.mount_xy(), start=1):
        s = cyl_z(1.5, z_out, z_out + FOOT_SCREW, x, y) + cyl_z(2.75, z_out - 3.0, z_out, x, y)
        out.append(j.Part(f"받침 나사 M3x12 {k}", solid(s), j.STEEL, False, "metal"))
        z0 = -(wrist.MOUNT_Z - roof)
        nut = j.hex_z(x, y, z0, z0 + j.NUT_T, 5.4) - cyl_z(1.5, z0 - 1, z0 + j.NUT_T + 1, x, y)
        out.append(j.Part(f"너트 (돋움) {k}", solid(nut), j.STEEL, False, "metal"))
    return out


def assembly(model: ServoModel = "STS3215") -> list[j.Part]:
    """J6 조립(parts/flange.py)에 D405와 받침, 얇은 USB 2 선의 ㄱ자 플러그와 선 받이의 끝까지의 선을 더한 것."""
    parts = flange.assembly(model)
    parts += [
        j.Part("D405 받침", mount(), color="cap"),
        j.Part("D405", camera(), color="servo"),
        j.Part("D405 플러그", plug(), color="plug"),
        j.Part("D405 선", wire_stub(), color="plug"),
    ]
    return parts + hardware()


def plug_clearance(parts: list[j.Part]) -> dict[str, float]:
    """플러그와 선 받이까지의 선에서 손목 몸통, 벽 나사, 받침까지의 틈 [mm] (가까운 것만).

    받침과의 틈은 플러그에서만 잰다 (선은 받침의 홈에 놓인다).
    """
    mine = [p for p in parts if p.name in ("D405 플러그", "D405 선")]
    out: dict[str, float] = {}
    for other in parts:
        if not other.name.startswith(("손목 몸통", "벽 나사", "D405 받침", "받침 나사", "뒷덮개")):
            continue
        key = other.name.rstrip("0123456789 ").strip()
        for p in mine:
            if other.name == "D405 받침" and p.name == "D405 선":
                continue
            if far_apart(p.shape, other.shape, 8.0):
                continue
            out[key] = min(out.get(key, 8.0), p.shape.distance_to(other.shape))
    return out


def rest_clearance(parts: list[j.Part]) -> dict[str, float]:
    """선 받이에서 둘레의 것(손목 몸통, 벽 나사, 뒷덮개, 받침 나사, 카메라, 플러그)까지의 틈 [mm] (10 안쪽만)."""
    shape = Compound(children=list(rest_parts().values()))
    out: dict[str, float] = {}
    for other in parts:
        if (
            not other.name.startswith(
                ("손목 몸통", "벽 나사", "뒷덮개", "받침 나사", "D405 플러그", "너트 (돋움)")
            )
            and other.name != "D405"
        ):
            continue
        if far_apart(shape, other.shape, 10.0):
            continue
        key = other.name if other.name == "D405" else other.name.rstrip("0123456789 ").strip()
        d = shape.distance_to(other.shape)
        if d < out.get(key, 10.0):
            out[key] = d
    return out


def rest_checks() -> dict[str, float]:
    """선 받이의 치수 [mm]: 뽑을 수 있는지와 끼울 수 있는지를 정하는 값들."""
    lv = rest_levels()
    x0, x1 = rest_span()
    plug_end = CAM_H / 2 - PLUG_TOP - PLUG_LEN
    return {
        "고무 끝에서 선 받이까지": plug_end - x1,
        "선이 홈에 놓인 길이": x1 - x0,
        f"타이 창의 길이 (타이 폭 {_TIE.width_mm:.1f})": TIE_SLOT[0],
        f"타이 창의 높이 (타이 두께 {_TIE.thickness_mm:.2f})": lv["밑"] - lv["테"],
        "홈 밑의 살": lv["선"] - GROOVE_D / 2 - lv["밑"],
        "입구의 턱이 선의 가장 넓은 곳보다 위": lv["턱"] - lv["선"],
        "턱의 높이에서 놓인 선의 반폭과 입구 반폭의 차 (0보다 커야 선을 누르지 않는다)": GROOVE_MOUTH
        / 2
        - math.sqrt(max((WIRE_D / 2) ** 2 - (lv["턱"] - lv["선"]) ** 2, 0.0)),
        "홈 밑이 다리로 건너는 길이 (10보다 작아야 한다, 0035)": TIE_SLOT[0] - 2 * REST_CORBEL,
        "벽의 끝에서 45° 선과 테 밑 사이 (0보다 커야 테가 온전하다)": (lv["테"] - REST_RAIL[1])
        - rest_low()[-1],
        "선 받이 끝에서 손목 2의 발 바닥까지": x0 - wrist.X_FOOT,
        "잡는 자리가 J5 축에서": HOLD_R,
    }


def screw_checks() -> dict[str, float]:
    """나사가 물린 길이와 여유 [mm]."""
    roof = wrist.MOUNT_NUT[2]
    foot_tip = FOOT_SCREW - FOOT_T  # 돋움 면에서 나사 끝까지
    return {
        "카메라 나사가 카메라에 들어간 길이": CAM_SCREW - (PLATE_T - HEAD_REC),
        "카메라 나사 끝과 구멍 바닥 사이": CAM_HOLE_DEPTH - (CAM_SCREW - (PLATE_T - HEAD_REC)),
        "받침 나사가 너트(2.4)에 물린 길이": min(foot_tip - roof, j.NUT_T),
        "받침 나사 끝과 나사 구멍 바닥 사이": wrist.MOUNT_HOLE - foot_tip,
        "돋움 나사 구멍 바닥과 원통 옆면 사이": math.hypot(
            wrist.MOUNT_X, wrist.MOUNT_Z - wrist.MOUNT_HOLE
        )
        - j.R_DRUM,
    }


CAM_LOAD_N = (
    0.65  # 카메라 58 ~ 60 g에 플러그와 선의 몫 6 g을 더한 무게 [N] (얇은 선 전체가 31.3 g이다)
)
PIXEL_DEG = 87.0 / 1280  # 가장 촘촘한 영상(가로 1280 화소)의 한 화소


PRINT_WALL = 6 * 0.42  # "strength" 프리셋의 벽 (벽 6줄, params/print.toml)
PRINT_INFILL = 0.25  # 그 채움


def tilt_parts(e_gpa: float = 2.0) -> dict[str, float]:
    """카메라 무게(y-z 평면에서 가장 나쁜 방향)에 카메라가 기우는 각 [°]과 그 몫: 팔, 판, 뿌리.

    - 팔: 발에서 판까지 뻗은 외팔보. 단면은 폭 ARM_W, 깊이가 뿌리에서 판 쪽으로 줄어드는 상자이고, 벽(PRINT_WALL)과
      채움(PRINT_INFILL)을 넣는다. 굽힘 모멘트는 카메라 무게 중심(몸통 가운데)에서 그 단면까지의 팔 길이로 센다.
    - 판: 팔이 닿는 곳(판의 안쪽 끝)에서 안쪽 카메라 나사까지. 카메라 몸통은 굽지 않는다고 본다.
    - 뿌리: 발이 팔의 모멘트를 돋움 둘로 나르며 비틀리는 몫과 돋움 면이 눌리는 몫 (돋움 둘, 9 × 9.9 mm, 깊이 5 mm를
      PLA로 본다).
    탄성 계수는 PLA의 낮은 쪽 값(2.0 GPa)을 기본으로 쓴다 (0029의 허브 판 계산과 같은 범위 2.0 ~ 2.75).
    """
    e = e_gpa * 1000
    z_out = -(wrist.MOUNT_Z + FOOT_T)
    jb, bi = np.array(cam_yz(ARM_JOIN, -CAM_D - PLATE_T)), np.array(cam_yz(-CAM_W / 2, -CAM_D))
    r0 = np.array([(FOOT_Y0 + FOOT_Y1) / 2, z_out])
    r1 = (jb + bi) / 2
    length = float(np.linalg.norm(r1 - r0))
    axis = (r1 - r0) / length
    nrm = np.array([-axis[1], axis[0]])
    d0, d1 = (FOOT_Y1 - FOOT_Y0) * abs(axis[1]), abs(float((jb - bi) @ nrm))
    com = np.array(cam_yz(0.0, -CAM_D / 2))
    t, fill = PRINT_WALL, PRINT_INFILL

    def lever(p: np.ndarray, f: np.ndarray) -> float:
        v = com - p
        return abs(float(v[0] * f[1] - v[1] * f[0]))

    best: dict[str, float] = {}
    n = 100
    for phi in np.radians(np.arange(0.0, 180.0, 5.0)):
        f = CAM_LOAD_N * np.array([math.cos(phi), math.sin(phi)])
        arm = 0.0
        for k in range(n):
            s = (k + 0.5) / n
            d = d0 + (d1 - d0) * s
            inertia = (ARM_W * d**3 - (ARM_W - 2 * t) * max(d - 2 * t, 0.0) ** 3 * (1 - fill)) / 12
            arm += lever(r0 + (r1 - r0) * s, f) / (e * inertia) * length / n
        yj = (ARM_JOIN - CAM_W / 2) / 2  # 팔이 닿는 곳의 가운데 (카메라 가로)
        plate = lever(np.array(cam_yz(yj, -CAM_D - PLATE_T / 2)), f) * (-CAM_HOLE_X - yj)
        plate /= e * PLATE_W * PLATE_T**3 / 12
        m_root = lever(r0, f)
        twist = 0.24 * (FOOT_Y1 - FOOT_Y0) * FOOT_T**3  # 발 단면의 비틀림 상수
        root = (m_root / 2) * 5.0 / (e / 2.7 * twist) + m_root / (e * (2 * 9 * 9.9**3 / 12) / 5.0)
        if arm + plate + root > best.get("합", 0.0):
            best = {"합": arm + plate + root, "팔": arm, "판": plate, "뿌리": root}
    return {k: math.degrees(v) for k, v in best.items()}


def tilt_under_weight(e_gpa: float = 2.0) -> float:
    """카메라 무게에 카메라가 기우는 각 [°] (tilt_parts의 합)."""
    return tilt_parts(e_gpa)["합"]


def _arm_axis() -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float, float]:
    """팔을 외팔보로 볼 때: 뿌리의 가운데, 축 방향, 축에 직각인 방향 (y, z), 길이, 뿌리와 끝의 깊이."""
    z_out = -(wrist.MOUNT_Z + FOOT_T)
    jb, bi = np.array(cam_yz(ARM_JOIN, -CAM_D - PLATE_T)), np.array(cam_yz(-CAM_W / 2, -CAM_D))
    r0 = np.array([(FOOT_Y0 + FOOT_Y1) / 2, z_out])
    r1 = (jb + bi) / 2
    length = float(np.linalg.norm(r1 - r0))
    axis = (r1 - r0) / length
    nrm = np.array([-axis[1], axis[0]])
    return r0, axis, nrm, length, (FOOT_Y1 - FOOT_Y0) * abs(axis[1]), abs(float((jb - bi) @ nrm))


def _torsion(a: float, b: float) -> float:
    """직사각형 단면(a × b)의 비틀림 상수."""
    a, b = max(a, b), max(min(a, b), 1e-6)
    return a * b**3 * (1 / 3 - 0.21 * b / a * (1 - b**4 / (12 * a**4)))


def _arm_side(
    point: tuple[float, float], force: float, upto: float, e_gpa: float
) -> tuple[float, float]:
    """x 방향 힘이 (y, z) 점에 걸릴 때, 팔이 뿌리에서 upto까지 옆으로 굽는 각과 비틀리는 각 [rad]."""
    e = e_gpa * 1000
    r0, axis, nrm, length, d0, d1 = _arm_axis()
    v = np.array(point) - r0
    along, off = float(v @ axis), abs(float(v @ nrm))
    t, fill, w = PRINT_WALL, PRINT_INFILL, ARM_W
    bend = twist = 0.0
    n = 100
    for k in range(n):
        s = (k + 0.5) / n * min(upto, length)
        d = d0 + (d1 - d0) * s / length
        inner = (max(w - 2 * t, 0.0), max(d - 2 * t, 0.0))
        lateral = (d * w**3 - inner[1] * inner[0] ** 3 * (1 - fill)) / 12
        tors = _torsion(w, d) - (1 - fill) * _torsion(*inner)
        step = min(upto, length) / n
        bend += force * abs(along - s) / (e * lateral) * step
        twist += force * off / (e / 2.7 * tors) * step
    return bend, twist


def tilt_sideways(e_gpa: float = 2.0) -> dict[str, float]:
    """카메라 무게가 옆(x, J5 축 방향)으로 걸릴 때 카메라가 기우는 각 [°]과 그 몫.

    도구가 옆을 보는 자세(J5 축이 선다: 젠가의 밀기와 탑 옆 보기)에서 걸리는 방향이다. tilt_parts는 y-z 평면의 힘만 본다.
    - 팔: 옆으로 굽는 몫(폭 ARM_W 쪽이 깊이다)과 비틀리는 몫 (카메라 무게 중심이 팔의 축에서 벗어난 만큼).
    - 판: 팔이 닿는 곳에서 안쪽 카메라 나사까지 비틀린다 (무게 중심이 판 앞으로 CAM_D / 2).
    - 뿌리: 돋움 둘(x ±MOUNT_X)이 눌리는 몫.
    세 몫은 도는 축이 서로 달라서, 합은 위쪽으로 잡은 값이다."""
    e = e_gpa * 1000
    com = cam_yz(0.0, -CAM_D / 2)
    _r0, _axis, _nrm, length, _d0, _d1 = _arm_axis()
    bend, twist = _arm_side(com, CAM_LOAD_N, length, e_gpa)
    span = -CAM_HOLE_X - (ARM_JOIN - CAM_W / 2) / 2
    plate = (
        CAM_LOAD_N
        * (CAM_D / 2 + PLATE_T / 2)
        * span
        / (e / 2.7 * 0.75 * _torsion(PLATE_W, PLATE_T))
    )
    pad = e * 9 * 9.9 / 5.0  # 돋움 하나가 눌리는 뻣뻣함 [N/mm]
    root = CAM_LOAD_N * abs(com[1] + wrist.MOUNT_Z) / (2 * wrist.MOUNT_X) / pad / wrist.MOUNT_X
    out = {"팔의 옆 굽힘": bend, "팔의 비틀림": twist, "판의 비틀림": plate, "뿌리": root}
    out["합"] = sum(out.values())
    return {k: math.degrees(v) for k, v in out.items()}


PULL_N = 2.0  # 선이 선 받이를 당기는 힘의 기준 [N]: 평소 힘(고리 무게 0.06 N, 선의 뻣뻣함 0.1 N쯤)의 10배
PULL_USUAL_N = 0.2  # 평소 힘 (어림)
PLA_ALLOW_MPA = 15.0  # 영구로 휘지 않는다고 보는 응력 (PLA가 버티는 값 50 MPa쯤의 1/3. 층 사이로 걸려도 남는 값)
SCREW_PRELOAD_N = (
    100.0  # 손으로 조인 M3 하나가 누르는 힘의 아래쪽 어림 (가정. 렌치로 조이면 몇 배다)
)


def rest_joint() -> tuple[float, float]:
    """바닥에 선 벽이 팔의 J5 쪽 옆면에 닿는 곳 (y, z, 테의 가운데 높이): 선이 당기는 힘이 여기서 팔로 들어간다."""
    lv = rest_levels()
    (ax, ay), (bx, by) = rest_path()[:2]
    t = (-ARM_W / 2 - ax) / (bx - ax)
    return (ay + (by - ay) * t, -wrist.MOUNT_Z - (lv["테"] - REST_RAIL[1] / 2))


def pull_checks(force: float = PULL_N, e_gpa: float = 2.0) -> dict[str, float]:
    """선이 선 받이를 force [N]로 당길 때 (어느 방향이든 가장 나쁜 쪽): 카메라가 기우는 각, 선 받이의 응력과 처짐,
    발 나사가 버티는지.

    힘은 선 밑의 벽 → 솟는 벽 → 바닥에 선 벽 → 팔의 뿌리 쪽 옆면(rest_joint)과 발의 앞 끝으로 간다. 카메라의 각은 그
    아래(뿌리에서 벽이 닿는 곳까지의 팔과 뿌리)가 휘는 만큼만 바뀐다. 벽이 닿는 곳 위의 팔과 판에는 이 힘이 걸리지
    않는다.
    - 선 받이: 벽의 테만 힘을 받는다고 보고(얇은 벽과 홈 덩어리는 뺀다), 팔에서 홈 가운데까지를 테의 폭 쪽으로 굽는
      곧은 외팔보로 편다. 응력과 처짐을 크게 잡는 쪽이다.
    - 발 나사: 당기는 힘의 모멘트에 돋움 면(길이 9.9)이 들뜨지 않을 만큼 나사 하나가 눌러야 하는 힘."""
    e = e_gpa * 1000
    r0, axis, _nrm, length, d0, d1 = _arm_axis()
    hold = np.array(_wire_yz())
    joint = np.array(rest_joint())
    upto = float(np.clip((joint - r0) @ axis, 0.0, length))
    t, fill = PRINT_WALL, PRINT_INFILL
    twist_k = 0.24 * (FOOT_Y1 - FOOT_Y0) * FOOT_T**3
    best = 0.0
    for phi in np.radians(np.arange(0.0, 180.0, 5.0)):
        f = force * np.array([math.cos(phi), math.sin(phi)])

        def lever(p: np.ndarray, f: np.ndarray = f) -> float:
            v = hold - p
            return abs(float(v[0] * f[1] - v[1] * f[0]))

        arm = 0.0
        n = 50
        for k in range(n):
            s = (k + 0.5) / n * upto
            d = d0 + (d1 - d0) * s / length
            inertia = (ARM_W * d**3 - (ARM_W - 2 * t) * max(d - 2 * t, 0.0) ** 3 * (1 - fill)) / 12
            arm += lever(r0 + axis * s) / (e * inertia) * upto / n
        m_root = lever(r0)
        root = (m_root / 2) * 5.0 / (e / 2.7 * twist_k) + m_root / (e * (2 * 9 * 9.9**3 / 12) / 5.0)
        best = max(best, arm + root)
    side = sum(_arm_side((float(hold[0]), float(hold[1])), force, upto, e_gpa))
    # 선 받이: 팔에 닿는 곳에서 홈 가운데까지의 테
    x0, x1 = rest_span()
    path = rest_path()
    (ax, ay), (bx, by) = path[:2]
    k = (-ARM_W / 2 - ax) / (bx - ax)
    start = (-ARM_W / 2, ay + (by - ay) * k)
    mid = ((x0 + x1) / 2, path[-1][1])
    along = [start, path[1], path[2], mid]
    reach = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in itertools.pairwise(along))
    rw, rh = REST_RAIL
    inertia = rh * rw**3 / 12
    boss = np.array([wrist.MOUNT_SCREW_Y, -wrist.MOUNT_Z])
    m_foot = force * float(np.linalg.norm(hold - boss))
    return {
        "카메라가 기우는 각, 평면 안 [°]": math.degrees(best),
        "카메라가 기우는 각, 옆(x)으로 당길 때 [°]": math.degrees(side),
        "평소 힘에 기우는 각 [°]": math.degrees(max(best, side)) * PULL_USUAL_N / force,
        "선 받이의 가장 큰 응력 [MPa]": force * reach * (rw / 2) / inertia,
        "홈 가운데가 밀리는 거리 [mm]": force * reach**3 / (3 * e * inertia),
        "발 나사 하나에 필요한 누름 [N]": 6 * m_foot / (2 * 9.9),
    }


KEY_R = 1.6  # 2.5 mm 육각렌치의 꼭짓점 반지름에 여유
KEY_REACH = (
    20.0  # 나사 머리 위로 비어 있어야 하는 길이: 가진 2.5 mm ㄱ자 렌치의 짧은 쪽 (docs/hardware.md)
)


def key_gaps() -> dict[str, float]:
    """나사 넷의 머리 위(렌치가 들어오는 쪽)로 KEY_REACH 길이, 반지름 KEY_R인 기둥과 받침·카메라·플러그 사이 [mm]
    (0보다 커야 한다).

    발 나사는 머리 위로 곧게(-z), 카메라 나사는 판 뒤로 광축을 따라 렌치를 넣는다."""
    around = [mount(), camera(), plug()]
    out: dict[str, float] = {}
    z_top = -(wrist.MOUNT_Z + FOOT_T) - 3.0  # 발 나사 머리 윗면
    for k, (x, y) in enumerate(wrist.mount_xy(), start=1):
        key = cyl_z(KEY_R, z_top - KEY_REACH, z_top, x, y)
        out[f"발 나사 {k}"] = min(s.distance_to(key) for s in around)
    seat = -CAM_D - PLATE_T + HEAD_REC - 3.0  # 카메라 좌표에서 머리 윗면
    for k, sy in enumerate((1, -1), start=1):
        key = solid(cyl_z(KEY_R, seat - KEY_REACH, seat, 0.0, sy * CAM_HOLE_X).moved(FRAME))
        out[f"카메라 나사 {k}"] = min(s.distance_to(key) for s in around)
    return out


def plug_travel(limit: float = 8.0) -> float:
    """플러그가 뽑히는 쪽(카메라의 안쪽 옆면에서 J6 축 쪽)으로 받침에 닿기 전까지 갈 수 있는 거리 [mm] (limit까지).

    선 받이의 벽이 플러그의 고무 끝 쪽 밑을 지나서, 플러그는 이만큼만 밀려 나올 수 있다 (옛 받침에서는 손목 2의 원통이
    1.3 mm 뒤에서 막았다). 플러그를 뽑을 때는 타이를 풀고 선을 홈에서 뺀 뒤 카메라 나사 둘을 풀어 카메라째 앞으로 뺀다."""
    shape = mount()
    step = 0.25
    k = 0
    while k * step < limit:
        d = (k + 1) * step
        moved = solid(plug().moved(Location(Vector(0.0, d * INWARD[1], d * INWARD[2]))))
        if moved.distance_to(shape) <= 0.0:
            break
        k += 1
    return k * step


def gripper_cable_gap() -> float:
    """그리퍼로 가는 서보 선이 그리퍼 몸통의 눕힌 끝벽 주머니에서 나와 6 mm 곧게 나간 끝(J6를 돌리면 이 자리가 축
    둘레를 돈다)과 D405·플러그·받침 사이의 가장 좁은 거리 [mm]. 선의 반지름(선 두께의 반)을 뺀다."""
    from horibot_design.parts import gripper as gp

    (_x0, zc), (x1, _z1), h = gp.wire_exit()
    r = math.hypot(x1, zc)
    y = j.ATOP + h
    ring = [(r * math.cos(a), y, r * math.sin(a)) for a in np.radians(np.arange(0.0, 360.0, 5.0))]
    shapes = [camera(), plug(), mount()]
    return min(min(s.distance_to(Vector(*p)) for s in shapes) for p in ring) - j.WIRE_T / 2


def sweep_gaps(parts: list[j.Part]) -> dict[str, float]:
    """J6를 멈춤 각까지 돌릴 때, 도는 부품과 D405·받침·플러그 사이의 가장 좁은 틈 [mm]."""
    fixed = [p for p in parts if p.name in ("D405", "D405 받침", "D405 플러그", "D405 선")]
    moving = [p for p in parts if p.moving]
    out: dict[str, float] = {}
    for q in range(-165, 166, 15):
        for a in moving:
            shape = j.turned(a.shape, float(max(-j.STOP_DEG, min(j.STOP_DEG, q))))
            for b in fixed:
                key = f"{a.name.rstrip('0123456789 ').strip()} ↔ {b.name}"
                if far_apart(shape, b.shape, out.get(key, 6.0)):
                    continue
                d = shape.distance_to(b.shape)
                if d < out.get(key, 6.0):
                    out[key] = d
    return out


# 뽑는 부품: 이름 → (형상, 뽑을 때 위를 보는 방향, 색, 프리셋)
LABELS = {"d405_mount": "D405 받침"}  # 출력 안내의 한글 이름


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str]]:
    # 발의 안쪽 면(돋움에 닿는 면, z = -MOUNT_Z)이 바닥이고 J6 축에서 멀어지는 쪽(-z)이 위다
    return {"d405_mount": (mount(), (0.0, 0.0, -1.0), "white", "strength")}


def report(model: ServoModel = "STS3215") -> None:
    parts = assembly(model)
    by, bz = _back_edge()
    print(
        f"D405 받침 ({model}): 렌즈 면 가운데 y {LENS[1]:.1f} (플랜지 면보다 {LENS_AHEAD} 앞), 축에서 {-LENS[2]:.1f}, "
        f"기울기 {TILT:.0f}°, 카메라 뒷면 안쪽 모서리 (y {by:.1f}, z {bz:.1f})"
    )
    cam = next(p for p in parts if p.name == "D405")
    bb = cam.shape.bounding_box()
    print(
        f"카메라가 차지하는 범위: y {bb.min.Y:.1f} ~ {bb.max.Y:.1f}, 축에서 {-bb.max.Z:.1f} ~ {-bb.min.Z:.1f} mm"
    )
    if PROVISIONAL:
        print(f"임시 값: {', '.join(PROVISIONAL)}")
    print("\n뽑는 부품")
    for name, (shape, up, color, preset) in printed().items():
        size = shape.bounding_box().size
        over = overhangs(shape, up)
        print(
            f"  {name:11s} {color:5s} {size.X:5.1f} × {size.Y:5.1f} × {size.Z:5.1f} mm  "
            f"{printed_mass_g(shape, up, preset):5.1f} g  걸침 {over.total:5.0f} mm² (거의 수평 {over.flat:.0f})"
        )
    print(
        f"  무게 어림 {mass_g():.1f} g: 선 받이 {SOLID * rest_volume():.1f} g을 부피로 센 값 "
        "(위 줄은 얇은 벽을 두 번 세어 크게 나온다)"
    )
    print("\n".join(air_wall_lines(printed())))
    mid = {n: mid_layer_levels(s, up) for n, (s, up, _c, _p) in printed().items()}
    print(
        "층 가운데에 걸친 수평면 [mm]: "
        + (", ".join(f"{n} {v}" for n, v in mid.items() if v) or "없음")
    )
    print("선 받이")
    for name, value in rest_checks().items():
        print(f"  {name}: {value:.2f}")
    for name, value in screw_checks().items():
        print(f"  {name}: {value:.2f}")
    print(
        f"  카메라 무게에 기우는 각: {tilt_under_weight(2.75):.3f} ~ {tilt_under_weight(2.0):.3f}° "
        f"(화소 반 칸 {PIXEL_DEG / 2:.3f}°), 몫 "
        + ", ".join(f"{k} {v:.4f}" for k, v in tilt_parts(2.0).items() if k != "합")
    )
    side = tilt_sideways(2.0)
    print(
        f"  무게가 옆(x)으로 걸릴 때 기우는 각: {tilt_sideways(2.75)['합']:.3f} ~ {side['합']:.3f}°, 몫 "
        + ", ".join(f"{k} {v:.4f}" for k, v in side.items() if k != "합")
    )
    print(f"  선이 {PULL_N:.0f} N으로 당길 때 (평소 힘은 {PULL_USUAL_N} N쯤)")
    for name, value in pull_checks().items():
        print(f"    {name}: {value:.3f}")
    print(
        f"    기준: 평소 힘에 화소 반 칸 {PIXEL_DEG / 2:.3f}°, 응력 {PLA_ALLOW_MPA:.0f} MPa, "
        f"나사 누름 {SCREW_PRELOAD_N:.0f} N (손으로 조인 M3의 아래쪽 어림)"
    )
    print(
        f"  렌치(짧은 쪽 {KEY_REACH:.0f} mm)가 들어갈 자리와 받침·카메라·플러그 사이: "
        + ", ".join(f"{k} {v:.2f}" for k, v in key_gaps().items())
    )
    print(f"  플러그가 뽑히는 쪽으로 받침에 닿기 전까지 갈 수 있는 거리: {plug_travel():.2f}")
    print(f"  그리퍼 선이 나오는 자리(J6를 돌리며)와 카메라·받침 사이: {gripper_cable_gap():.1f}")
    near = plug_clearance(parts)
    print(
        "  플러그와 선에서 가까운 것까지: "
        + ", ".join(f"{k} {v:.2f}" for k, v in sorted(near.items(), key=lambda kv: kv[1]))
    )
    around = rest_clearance(parts)
    print(
        "  선 받이에서 가까운 것까지: "
        + ", ".join(f"{k} {v:.2f}" for k, v in sorted(around.items(), key=lambda kv: kv[1]))
    )
    solids = [p for p in parts if "핀" not in p.name and "손잡이" not in p.name]
    hits = j.overlaps(solids)
    print(
        "\n겹침 [mm³]: " + (", ".join(f"{a} ∩ {b} {v:.2f}" for (a, b), v in hits.items()) or "없음")
    )
    body = next(p for p in parts if p.name == "손목 몸통")
    print(f"카메라와 손목 몸통 사이 {cam.shape.distance_to(body.shape):.2f} mm")
    print("J6를 돌릴 때 도는 부품과의 가장 좁은 틈 [mm] (6 아래만)")
    for key, d in sorted(sweep_gaps(parts).items(), key=lambda kv: kv[1]):
        print(f"  {key}: {d:.2f}")


if __name__ == "__main__":
    report()
