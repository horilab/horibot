"""젠가 도구 (jenga 갈래 007, 2026-12-15 설계): 그리퍼가 집어 쓰는 출력 도구.

- 휘는 손끝 (`flex_tip`) = 머리 (`head`) + 힘 재는 부분 (`cartridge`) + 조임 볼트 하나. 도구는 하나(판 길이 LEAF)다.
  머리는 홈이 위로, 힘 재는 부분은 눕혀 뽑아야 해서(머리가 두께 방향으로 몸보다 넓다) 두 조각으로 뽑고 볼트 하나로 한 번
  묶는다 (바꿔 끼우려는 것이 아니다. 2026-12-15 사용자가 정함: 도구는 하나로 한다).
  - 머리: 블록을 짧게 자른 꼴에 블록과 같은 홈(parts/jenga.slot). 오므린 손가락 끝을 넣고 벌려 쥔다. 손가락 어깨가
    얹히는 곳이 x ±13 mm까지라 길이를 30 mm로 줄였다: 머리 끝 모서리가 표식의 시선을 덜 가린다. 밑면에 제비꼬리 홈.
  - 힘 재는 부분: 한 덩어리로 눕혀 뽑는다 (도구 y가 위). 단면이 xz 평면 한 장이라 얇은 판의 단면(두께 × 길이)이 벽 줄로
    그려지고, 표식 턱과 제비꼬리도 벽 줄로 그려진다.
    - 틀: 제비꼬리, 머리 밑의 판, −x 기둥. 덩이: +x 기둥, 발, 가는 끝, 양 끝의 바깥 기둥. 판 두 장이 틀 기둥과 덩이
      기둥을 나란히 잇는다. 끝을 밀면 덩이가 도구 축을 따라 곧게 움직인다.
    - 멈춤턱 둘 (STOP): 덩이 기둥 위 끝과 틀 판 밑, 틀 기둥 밑 끝과 발. 끝이 미는 줄(x = 0)의 양쪽에 있다.
    - 단단함 (셈, PLA E 3 GPa 가정): 2 × E × 판 폭 × 판 두께³ ÷ 판 길이³. 판 길이로만 바뀐다. 실물에서 다른 단단함이
      필요하다고 나오면 판 길이 후보(VARIANTS)로 도구를 하나 더 뽑는다. 뽑은 것마다 눈금 접시로 잰다.
  - 조립: 힘 재는 부분의 제비꼬리를 머리 밑 홈에 +y 쪽에서 밀어 넣어 막힌 끝에 대고, 머리 +x 끝면의 M3 × 8 볼트
    (2.5 mm 렌치) 하나를 조인다. 볼트 끝이 제비꼬리의 기운 옆면을 밀어 반대쪽 옆면에 붙이고, 기운 면이 판을 머리
    밑면으로 당겨 붙인다. 자리는 고정 옆면(x), 머리 밑면(z), 막힌 끝(y)이 정한다. 미는 힘은 판 윗면에서 머리 밑면으로
    바로 간다.
- 표식 (`mark_set`): 모두 힘 재는 부분에 있다. 도구 축을 보는 턱(법선 +z)의 홈에 펜으로 칠한다. D405는 도구 축에서
  약 67 mm 옆, 머리 윗면에서 78 mm 뒤에서 앞을 보므로, 축과 직각인 옆면(처음 그림)은 61 ~ 65°로 비스듬히 보이고 축을
  보는 턱은 31 ~ 41°로 보인다. 턱은 머리가 가리지 않게 머리 끝(x ±15) 바깥에 둔다: 양 끝(+x, −x)에 한 벌씩이고, 한 벌은
  안쪽부터 틀의 낮은 턱, 틀의 높은 턱(RULER 위), 덩이의 턱이다. 줄은 x 방향이라 휨(z)이 화면에서 줄과 직각으로 움직인다.
  - 읽는 법: 덩이 줄이 틀의 높은 줄과 어긋난 양이 휨이다 (휘지 않았을 때 두 줄은 같은 높이다). 틀의 두 줄은 높이가
    RULER만큼 달라, 그 어긋남이 그 자리의 "z 1 mm가 몇 화소"를 준다 (초점 거리, 깊이, 쥔 자리를 쓰지 않는다).
  - 턱은 축을 보는 면이라 카메라가 −y 쪽(J6 0° 둘레)에 있든 +y 쪽(180° 둘레)에 있든 같은 턱을 읽는다.
  - 몸이 xz 평면의 얇은 한 장(두께 8 mm)이라 밀 때 카메라에는 모로 선다: 과녁 블록과 그 둘레가 처음 그림만큼 보인다.
- 거치대 (`holder`): 머리가 얹히는 선반(칸 둘: 둘째 칸은 도구를 하나 더 뽑을 때의 자리). 힘 재는 부분은 칸의 틈으로
  내려간다. 뒤판을 바닥에 눕혀 뽑는다.
- 눈금 접시 (`dish`): 끝의 가로 구멍에 M3 × 12 볼트로 거는 접시. 블록(잰 값 11.93 g)을 0 ~ 5개 얹는다.

좌표 (도구): x가 손가락이 벌어지는 쪽(머리 길이), y가 머리 폭(−y가 J6 0°에서 D405 쪽), z가 플랜지 쪽이고 머리 윗면이
z = 0이다. 거치대와 접시는 책상 좌표처럼 z가 위다.

확인 필요 (재지 않은 값): PLA의 E(3 GPa 가정), 판이 벽 두 줄로 잘리는지(자른 그림에서 본다), 제비꼬리 맞춤 틈
(GROOVE_PLAY), 접시와 볼트의 무게(저울로 잰다).

    uv run python -m horibot_design.parts.jenga_tools
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from build123d import Axis, Compound, Location, Plane, Polygon, chamfer, extrude, fillet

from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.parts.shapes import box, cyl_x, cyl_y, nut_trap, solid
from horibot_design.printcheck import printed_mass_g

Up = tuple[float, float, float]

# ---- 머리 ----
HEAD = (
    30.0,
    25.0,
    22.0,
)  # 길이(x), 폭(y), 높이(z). 위 18 mm가 블록 꼴이고 밑 4 mm는 제비꼬리 홈의 살이다
SEAT_Z = -HEAD[2]  # 머리 밑면 = 힘 재는 부분이 앉는 면
# 제비꼬리 (힘 재는 부분의 수 쪽. 머리의 홈은 같은 꼴에 틈을 더한다)
RAIL_ROOT = 5.0  # 앉는 면에서의 반폭 (x)
RAIL_H = 6.4  # 높이
# 옆면이 세로에서 기운 각 [°]: 위로 갈수록 넓다. 마찰각(마찰 0.3 ~ 0.4에 17 ~ 22°)보다 커야 볼트가 미는 힘이 판을
# 머리 밑면으로 끌어 올린다
RAIL_LEAN = 30.0
GROOVE_PLAY = 0.4  # 홈이 조임 볼트 쪽(+x)으로 더 넓은 양 (확인 필요: 한 벌 뽑아 끼워 본다)
GROOVE_TOP = 0.6  # 제비꼬리 위와 홈 천장 사이 (천장이 층 경계 7.0 mm에 온다)
GROOVE_END = 0.15  # 막힌 끝(−y)과 힘 재는 부분 옆면 사이
FOOT_RELIEF = 0.6  # 첫 층이 퍼지는 자리를 45°로 깎는 길이: 머리 홈의 입구, 힘 재는 부분의 앉는 면과 제비꼬리의 옆 모서리
# 조임 볼트: 유두 렌치볼트 M3 × 8과 M3 너트 (가진 것). 구멍과 너트 홈은 흰 PLA 공차 시험편의 값 (data/measured.toml)
BOLT_UP = 4.4  # 앉는 면에서 볼트 축까지
BOLT_LEN = 8.0
BOLT_D = 3.3  # 가로 구멍
BOLT_HEAD = (5.5, 3.0)  # 머리 지름, 높이
BOLT_TIP_R = 1.2  # 볼트 끝 평면의 반지름 (M3 골 지름 2.4)
NUT_X = 12.05  # 너트 홈의 가운데 (x)
NUT_SLOT = (5.6, 2.8)  # 너트 홈의 폭(맞변), 볼트 방향 두께. 밑에서 넣는다

# ---- 힘 재는 부분 ----
BODY_HW = 4.0  # 반두께 (y): 8 mm 한 장. 출력할 때 높이다
PLATE_T = 7.0  # 틀 판 두께 (앉는 면에서 판 밑까지)
LEDGE_UP = (
    1.0  # 표식의 높은 턱이 앉는 면보다 높은 양: 조임 볼트에 꽂은 렌치가 그 위 1.2 mm로 지나간다
)
SEAT_X = 15.5  # 머리 밑면에 닿는 판 윗면의 끝
# 틀의 표식 턱: 낮은 턱의 안쪽 끝, 낮은 턱과 높은 턱의 경계, 높은 턱의 바깥 끝. 카메라는 늘 도구 축 쪽에서 보므로
# 바깥으로 갈수록 높아야 안쪽 턱이 바깥 턱의 줄을 가리지 않는다
FRAME_X = (21.5, 26.0, 30.5)
MOVER_X = (32.0, 36.5)  # 덩이의 바깥 기둥 (표식 턱): 틀 끝에서 1.5 mm 뜬다
RULER = 4.0  # 틀의 낮은 턱이 높은 턱보다 낮은 양 (화면 속 자). 머리 끝에서 낮은 턱까지 판 윗면도 이 높이다
STOP = 3.0  # 멈춤턱까지 휠 수 있는 길이
LEAF_T = 0.8  # 판 두께 (벽 두 줄)
LEAF_W = 2 * BODY_HW  # 판 폭 (y): 몸 두께와 같다
LEAF_DROP = 3.0  # 덩이 기둥 위 끝에서 위 판까지
LEAF_GAP = 30.0  # 두 판 사이 (z)
LEAF_ROOT_R = 0.8  # 판 뿌리의 둥근 모서리 (꺾이는 자리의 힘 몰림을 줄인다)
FOOT_T = 4.0  # 덩이 발의 두께 (z)
TIP = (
    8.0,
    2 * BODY_HW,
    45.0,
)  # 가는 끝: x(손가락이 벌어지는 쪽), y, 길이(z). 블록 끝면(25 × 18)에 8 × 8로 들어간다
TIP_ROUND = 2.0  # 끝면의 x 쪽 모서리를 깎는 길이
HANG_HOLE = (3.4, 7.0)  # 접시를 거는 가로 구멍 (지름, 끝에서). 축은 y (출력할 때 세로 구멍)
MARK = (1.2, 0.4)  # 표식 홈의 폭(y)과 깊이(z)
MARK_HALF = 1.5  # 표식 줄의 반길이 (x)
ID_NOTCH_X = 10.0  # 판 길이를 가르는 금의 첫 자리 (−x 쪽, 3 mm 간격)
E_PLA = 3000.0  # N/mm² (확인 필요)
# 판 길이 후보 (셈 단단함 0.20, 0.29, 0.41, 0.57 N/mm). studies/jenga_tool_view가 하나하나 본다. 도구는 LEAF 하나로
# 뽑고, 실물에서 다른 단단함이 필요하다고 나오면 이 가운데 하나로 도구를 머리째 하나 더 뽑는다 (2026-12-15 사용자가
# 정함: 도구는 바꿔 끼우지 않고 하나로 한다)
VARIANTS = (50.0, 44.0, 39.0, 35.0)
LEAF = 44.0  # 뽑는 도구의 판 길이: 멈춤턱에 닿는 힘(셈 0.87 N)이 탑 전체가 판에서 밀리기 시작하는 힘(셈 약 0.9 N)과 같다


def layout(leaf: float) -> dict[str, float]:
    """휘는 손끝의 높이(z)와 폭(x) 자리. 판 길이 leaf는 틀 기둥과 덩이 기둥의 안쪽 면 자리만 바꾼다."""
    plate_bot = SEAT_Z - PLATE_T
    mover_top = plate_bot - STOP
    leaf1 = mover_top - LEAF_DROP  # 위 판의 윗면
    leaf2 = leaf1 - LEAF_GAP
    rail_bot = leaf2 - LEAF_T - 1.2  # 틀 기둥 밑 끝
    foot_top = rail_bot - STOP
    foot_bot = foot_top - FOOT_T
    return {
        "plate_bot": plate_bot,
        "mover_top": mover_top,
        "leaf1": leaf1,
        "leaf2": leaf2,
        "rail_bot": rail_bot,
        "foot_top": foot_top,
        "foot_bot": foot_bot,
        "tip_end": foot_bot - TIP[2],
        "x_in": leaf / 2,  # 기둥 안쪽 면
        "x_out": MOVER_X[1],
    }


def stiffness(leaf: float) -> float:
    """판 두 장의 단단함 [N/mm] (셈: 양 끝이 묶인 판 둘. 뿌리의 둥근 모서리는 넣지 않았다)."""
    return 2 * E_PLA * LEAF_W * LEAF_T**3 / leaf**3


def strain_at_stop(leaf: float) -> float:
    """멈춤턱에 닿았을 때 판 겉의 늘어남 (셈: 3 × 두께 × 휨 ÷ 길이²)."""
    return 3 * LEAF_T * STOP / leaf**2


def _prism(
    points: list[tuple[float, float]], origin: Up, x_dir: Up, z_dir: Up, amount: float
) -> Compound:
    """평면 위의 다각형을 z_dir 쪽으로 amount만큼 민 기둥. 점은 (지역 x, 지역 y)이고 지역 y = z_dir × x_dir이다."""
    area = sum(
        a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1], strict=True)
    )
    pts = points if area > 0 else points[::-1]  # 시계 방향이면 면이 뒤집혀 반대쪽으로 밀린다
    body = extrude(Polygon(*pts, align=None), amount=amount)
    return solid(body.moved(Location(Plane(origin=origin, x_dir=x_dir, z_dir=z_dir))))


def _prism_y(points: list[tuple[float, float]], y0: float, y1: float) -> Compound:
    """(x, z) 다각형을 y0 ~ y1로 민 기둥."""
    return _prism(points, (0.0, y1, 0.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), y1 - y0)


def _prism_x(points: list[tuple[float, float]], x0: float, x1: float) -> Compound:
    """(y, z) 다각형을 x0 ~ x1로 민 기둥."""
    return _prism(points, (x0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), x1 - x0)


def _lean() -> float:
    return math.tan(math.radians(RAIL_LEAN))


def bolt_tip_x() -> float:
    """조였을 때 볼트 끝의 x: 볼트 끝의 위 모서리가 제비꼬리의 기운 +x 옆면에 먼저 닿는 자리."""
    return RAIL_ROOT + (BOLT_UP + BOLT_TIP_R) * _lean()


def head() -> Compound:
    """머리 (윗면이 z = 0). 블록처럼 홈을 위로 놓고 뽑는다: 밑면의 제비꼬리 홈은 천장이 다리로 뽑히고, 옆면은 위로
    갈수록 넓어져 걸치는 면이 없다."""
    hx, hy, hz = HEAD[0] / 2, HEAD[1] / 2, HEAD[2]
    body = solid(chamfer(box(-hx, hx, -hy, hy, -hz, 0.0).edges(), jb.EDGE))
    body = solid(body - jb.slot(0.0))
    t = _lean()
    lo, hi = -1.0, RAIL_H + GROOVE_TOP  # 앉는 면에서 잰 높이
    groove = [
        (-(RAIL_ROOT + lo * t), SEAT_Z + lo),
        (RAIL_ROOT + GROOVE_PLAY + lo * t, SEAT_Z + lo),
        (RAIL_ROOT + GROOVE_PLAY + hi * t, SEAT_Z + hi),
        (-(RAIL_ROOT + hi * t), SEAT_Z + hi),
    ]
    body = solid(body - _prism_y(groove, -BODY_HW - GROOVE_END, hy + 1.0))  # −y 끝이 막힌 홈
    r = FOOT_RELIEF  # 홈 입구(출력할 때 바닥)의 퍼진 첫 층이 제비꼬리 뿌리를 밀어내지 않게 깎는다
    for s, x in ((-1, RAIL_ROOT), (1, RAIL_ROOT + GROOVE_PLAY)):
        mouth = [
            (s * (x - 0.01), SEAT_Z - 0.01),
            (s * (x + r), SEAT_Z - 0.01),
            (s * (x + r), SEAT_Z),
            (s * (x + r * t), SEAT_Z + r),
        ]
        body = solid(body - _prism_y(mouth, -BODY_HW - GROOVE_END, hy + 1.0))
    z = SEAT_Z + BOLT_UP
    width, thick = NUT_SLOT
    body = solid(
        body
        - nut_trap((NUT_X, 0.0, z), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0), BOLT_UP + 1.0, width, thick)
    )
    body = solid(body - cyl_x(BOLT_D / 2, bolt_tip_x() - 1.0, hx + 1.0, 0.0, z))
    if not body.is_valid or len(body.solids()) != 1:
        raise RuntimeError("머리 형상이 깨졌다")
    return body


def clamp_bolt() -> Compound:
    """조인 볼트 (그림과 가림 검사용): 끝이 제비꼬리 옆면에 닿고 머리는 머리 끝면 밖에 있다."""
    x0 = bolt_tip_x()
    d, h = BOLT_HEAD
    z = SEAT_Z + BOLT_UP
    return solid(
        cyl_x(1.5, x0, x0 + BOLT_LEN, 0.0, z)
        + cyl_x(d / 2, x0 + BOLT_LEN, x0 + BOLT_LEN + h, 0.0, z)
    )


def mark_points() -> list[tuple[float, float, str]]:
    """+x 쪽 한 벌의 표식 (x, z, 붙은 곳): 틀의 낮은 턱, 틀의 높은 턱, 덩이의 턱. −x 쪽은 x의 부호만 다르다."""
    hi = SEAT_Z + LEDGE_UP
    return [
        ((FRAME_X[0] + FRAME_X[1]) / 2, hi - RULER, "frame"),
        ((FRAME_X[1] + FRAME_X[2]) / 2, hi, "frame"),
        ((MOVER_X[0] + MOVER_X[1]) / 2, hi, "mover"),
    ]


def _mark_groove(x: float, z: float) -> Compound:
    """턱(윗면 z)의 표식 홈. 출력할 때 위(+y) 쪽 벽을 45°로 눕혀 걸치는 면이 없다."""
    w, depth = MARK
    return _prism_x(
        [
            (-w / 2, z + 1.0),
            (-w / 2, z - depth),
            (w / 2, z - depth),
            (w / 2 + depth, z),
            (w / 2 + depth, z + 1.0),
        ],
        x - MARK_HALF,
        x + MARK_HALF,
    )


def cartridge(leaf: float = LEAF) -> Compound:
    """힘 재는 부분 한 덩어리 (도구 좌표, 머리 밑면 SEAT_Z에 앉는다). −y 면을 바닥에 놓고 뽑는다."""
    if leaf not in VARIANTS:
        raise ValueError(f"판 길이 {leaf}는 VARIANTS에 없다")
    p = layout(leaf)
    xi = p["x_in"]

    def bar(x0: float, x1: float, z0: float, z1: float) -> Compound:
        return box(min(x0, x1), max(x0, x1), -BODY_HW, BODY_HW, z0, z1)

    t = _lean()
    lo, top = (
        RAIL_ROOT - 0.5 * t,
        RAIL_ROOT + RAIL_H * t,
    )  # 옆면은 앉는 면에서 반폭 RAIL_ROOT를 지난다
    frame = _prism_y(
        [
            (-lo, SEAT_Z - 0.5),
            (lo, SEAT_Z - 0.5),
            (top, SEAT_Z + RAIL_H),
            (-top, SEAT_Z + RAIL_H),
        ],
        -BODY_HW,
        BODY_HW,
    )  # 제비꼬리 (밑 0.5 mm는 판에 묻힌다)
    hi = SEAT_Z + LEDGE_UP
    frame += bar(-SEAT_X, SEAT_X, p["plate_bot"], SEAT_Z)  # 머리 밑면에 닿는 판
    frame += bar(-FRAME_X[1], FRAME_X[1], p["plate_bot"], hi - RULER)  # 판과 낮은 턱
    for s in (1, -1):
        frame += bar(s * FRAME_X[1], s * FRAME_X[2], p["plate_bot"], hi)  # 높은 턱
    frame += bar(-FRAME_X[2], -xi, p["rail_bot"], p["plate_bot"] + 0.5)  # −x 기둥
    mover = bar(xi, MOVER_X[1], p["foot_bot"], p["mover_top"])  # +x 기둥 (위 끝이 멈춤턱)
    for s in (1, -1):
        mover += bar(s * MOVER_X[0], s * MOVER_X[1], p["foot_bot"], hi)  # 바깥 기둥 (표식 턱)
    mover += bar(-MOVER_X[1], MOVER_X[1], p["foot_bot"], p["foot_top"])  # 발
    leaves = Compound([])
    for z in (p["leaf1"], p["leaf2"]):
        leaves += box(-xi - 0.5, xi + 0.5, -LEAF_W / 2, LEAF_W / 2, z - LEAF_T, z)
    tx = TIP[0] / 2
    tip = bar(-tx, tx, p["tip_end"], p["foot_bot"] + 0.5)
    tip = solid(chamfer(tip.edges().filter_by(Axis.Y).group_by(Axis.Z)[0], TIP_ROUND))
    body = solid(frame + mover + leaves + tip)
    roots = [
        e
        for e in body.edges().filter_by(Axis.Y)
        if abs(abs(e.center().X) - xi) < 1e-3
        and any(
            abs(e.center().Z - (z - dz)) < 1e-3
            for z in (p["leaf1"], p["leaf2"])
            for dz in (0.0, LEAF_T)
        )
    ]
    if len(roots) != 8:
        raise RuntimeError(f"판 뿌리 모서리가 {len(roots)}개다 (여덟이어야 한다)")
    body = solid(fillet(roots, LEAF_ROOT_R))
    # 앉는 면과 제비꼬리의 옆 모서리 (y = ±BODY_HW): 바닥에 닿아 퍼진 첫 층이 머리 밑면과 홈 옆면에 먼저 닿지 않게 깎는다
    rims = [
        e
        for e in body.edges()
        if e.center().Z > SEAT_Z - 1e-3
        and abs(abs(e.center().Y) - BODY_HW) < 1e-3
        and abs(e.center().X) < SEAT_X
        and e.bounding_box().size.Y < 1e-3
    ]
    if len(rims) != 10:
        raise RuntimeError(f"앉는 면과 제비꼬리의 옆 모서리가 {len(rims)}개다 (열이어야 한다)")
    body = solid(chamfer(rims, FOOT_RELIEF))
    d, at = HANG_HOLE
    body = solid(body - cyl_y(d / 2, -BODY_HW - 1, BODY_HW + 1, 0.0, p["tip_end"] + at))
    for s in (1, -1):
        for x, z, _part in mark_points():
            body = solid(body - _mark_groove(s * x, z))
    # 판 길이를 눈으로 가르는 금: 발 밑면의 −x 쪽(힘이 지나지 않는 쪽)에 VARIANTS의 차례 + 1개 (무른 것이 하나). 도구를
    # 하나 더 뽑으면 둘을 이것으로 가른다
    for k in range(VARIANTS.index(leaf) + 1):
        x = -(ID_NOTCH_X + 3.0 * k)
        body = solid(body - bar(x - 1.2, x, p["foot_bot"] - 1.0, p["foot_bot"] + 1.0))
    if not body.is_valid or len(body.solids()) != 1:
        raise RuntimeError("힘 재는 부분 형상이 깨졌다")
    return body


def flex_tip(leaf: float = LEAF) -> Compound:
    """휘는 손끝: 머리에 힘 재는 부분을 끼우고 볼트를 조인 모습 (머리 윗면이 z = 0). 가림 검사가 이 형상을 쓴다."""
    return Compound([head(), cartridge(leaf), clamp_bolt()])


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


def mark_set(leaf: float = LEAF) -> list[Mark]:
    """표식 전부 (studies/jenga_tool_view가 J6마다 가운데와 양 끝이 보이는지 본다): 도구의 +x 끝과 −x 끝에 한 벌씩,
    벌마다 틀 둘과 덩이 하나. 모두 도구 축을 보는 턱(법선 +z) 위의 x 방향 줄이다. 판 길이와 상관없이 같은 자리다."""
    return [
        Mark((s * x, 0.0, z), (0.0, 0.0, 1.0), (MARK_HALF, 0.0, 0.0), part, face)
        for s, face in ((1, "+x"), (-1, "-x"))
        for x, z, part in mark_points()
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


def ink(leaf: float = LEAF) -> Compound:
    """표식 홈에 칠한 펜 (그림용 얇은 판)."""
    out = Compound([])
    w, depth = MARK
    for mark in mark_set(leaf):
        x, _y, z = mark.at
        out += box(x - MARK_HALF, x + MARK_HALF, -w / 2, w / 2, z - depth, z + 0.05)
    return solid(out)


def length(leaf: float = LEAF) -> float:
    """머리 윗면에서 끝까지 [mm]."""
    return -layout(leaf)["tip_end"]


# ---- 거치대 ----
SHELF_Z = 110.0  # 선반 윗면: 도구 끝이 책상에서 13 mm 뜬다
SHELF_T = 4.0
SLOT_W = 12.0  # 칸 폭 (두께 8 mm인 힘 재는 부분이 ±2 mm 여유로 지나간다)
SLOT_LEAD = 2.0  # 칸 위 모서리의 45° 비탈
SLOT_X = (-27.0, 27.0)  # 칸 둘의 가운데
SEAT = (
    HEAD[1] + 1.0,
    HEAD[0] + 1.2,
)  # 머리 자리: x 폭(머리 폭 + 1), y 길이(머리 길이 + 1.2: 뒤 멈춤이 층 경계에 온다)
GUIDE_H = 3.0  # 머리 자리 둘레 비탈 높이 (45°)
DEPTH_Y = (-40.0, 40.0)  # 앞뒤 (−y가 열린 앞, +y가 뒤판)
BASE = (110.0, DEPTH_Y[1] - DEPTH_Y[0], 3.0)
SIDE_T = 3.0  # 옆판과 뒤판 두께
TOOL_Y = -2.0  # 얹힌 도구의 가운데 (y): 힘 재는 부분의 뒤 끝이 뒤판에서 2.5 mm 뜬다


def holder() -> Compound:
    """거치대 (책상 위, z가 위, 칸은 −y 쪽으로 열림): ㄷ자 바닥, 옆판 둘, 뒤판, 칸 둘이 있는 선반, 머리 자리 둘레의 45° 비탈.
    모든 꼴이 y로 곧게 이어지고 창은 앞으로 트여, 뒤판을 바닥에 눕혀 뽑으면 걸치는 면이 없다. 도구는 위에서 내려놓거나
    앞에서 밀어 넣는다."""
    bx, bt = BASE[0] / 2, BASE[2]
    y0, y1 = DEPTH_Y
    yb = y1 - SIDE_T  # 뒤판 앞면
    top = SHELF_Z + GUIDE_H
    out = box(-bx, bx, yb - 22.0, y1, 0.0, bt)  # 바닥의 뒤 띠
    back = box(-bx, bx, yb, y1, 0.0, top)  # 뒤판 (창 둘)
    for s in (1, -1):
        back -= box(min(s * 8.0, s * 45.0), max(s * 8.0, s * 45.0), yb - 1, y1 + 1, 16.0, 84.0)
    out += back
    for s in (1, -1):
        x0, x1 = sorted((s * (bx - 22.0), s * bx))
        out += box(x0, x1, y0, y1, 0.0, bt)  # 바닥의 옆 띠 (앞 끝까지: 앞으로 넘어지지 않는다)
        x0, x1 = sorted((s * (bx - SIDE_T), s * bx))
        side = box(x0, x1, y0, y1, 0.0, SHELF_Z)  # 옆판 (앞이 트인 창: 도구가 보이고 가볍다)
        side -= box(x0 - 1, x1 + 1, y0 - 1, 14.0, bt + 10.0, SHELF_Z - SHELF_T - 14.0)
        out += side
    out += box(-bx, bx, y0, y1, SHELF_Z - SHELF_T, SHELF_Z)  # 선반
    out += box(
        -SIDE_T / 2, SIDE_T / 2, y0 + 8.0, y1, SHELF_Z - SHELF_T - 20.0, SHELF_Z - SHELF_T + 0.5
    )  # 가운데 선반 밑 살
    out = solid(out)
    sx = SEAT[0] / 2
    stop_y = TOOL_Y + SEAT[1] / 2  # 머리 뒤 끝이 닿는 곳
    for cx in SLOT_X:
        for s in (1, -1):  # 머리 자리 양옆의 비탈 (안쪽 면 45°)
            xa, xb = cx + s * sx, cx + s * (sx + 4.0)
            out += _prism_y(
                [
                    (xa, SHELF_Z - 0.5),
                    (xb, SHELF_Z - 0.5),
                    (xb, top),
                    (xa + s * GUIDE_H, top),
                    (xa, SHELF_Z),
                ],
                y0,
                yb + 0.5,
            )
        out += box(cx - sx - 4.0, cx + sx + 4.0, stop_y, yb + 0.5, SHELF_Z - 0.5, top)  # 뒤 멈춤
    out = solid(out)
    for cx in SLOT_X:
        hw = SLOT_W / 2
        # 칸 (뒤 멈춤도 가른다: 볼트 머리와 힘 재는 부분의 뒤 끝이 지나간다)
        cut = box(cx - hw, cx + hw, y0 - 1, yb, SHELF_Z - SHELF_T - 1, top + 1)
        for s in (1, -1):
            cut += _prism_y(
                [
                    (cx + s * (hw - 0.01), SHELF_Z - SLOT_LEAD),
                    (cx + s * (hw + SLOT_LEAD), SHELF_Z),
                    (cx + s * (hw + SLOT_LEAD), SHELF_Z + 0.01),
                    (cx + s * (hw - 0.01), SHELF_Z + 0.01),
                ],
                y0 - 1,
                stop_y,
            )
        out = solid(out - cut)
    if not out.is_valid or len(out.solids()) != 1:
        raise RuntimeError("거치대 형상이 깨졌다")
    return out


def tool_on_holder(slot: int, leaf: float = LEAF) -> tuple[float, float, float]:
    """칸 slot(0, 1)에 얹힌 도구의 머리 윗면 가운데 (거치대 좌표). 도구의 x는 거치대의 y다 (볼트가 뒤판 쪽)."""
    return (SLOT_X[slot], TOOL_Y, SHELF_Z + HEAD[2])


# ---- 눈금 접시 ----
DISH = (82.0, 15.0, 1.6)  # 바닥: 길이(접시 y = 도구 x), 깊이(접시 x = 걸이 구멍 축), 두께
DISH_WALL = (1.2, 6.0)  # 끝벽과 걸이 팔의 두께, 블록 끝이 닿는 턱의 높이
HANGER = (
    2.0,
    6.0,
    100.0,
)  # 걸이: 위 가로대 두께(z), 구멍 판의 반폭(y), 걸이 구멍에서 접시 바닥 윗면까지(z): 블록 다섯(90 mm)이 든다
HANG_TAB = 3.0  # 구멍 판의 두께 (x): M3 볼트를 바로 조여 넣는다
HANG_TAP = 2.8  # 조여 넣는 구멍 (흰 PLA 공차 시험편의 값)
HANG_BOLT = (
    12.0  # M3 × 12: 가는 끝(8 mm)을 지나 구멍 판에 3 mm 물리고, 머리와 가는 끝 사이가 0.5 mm 논다
)
HANG_TOP = 5.0  # 걸이 구멍에서 위 가로대 윗면까지: 볼트 머리(반지름 2.75)가 가로대 밑으로 지나간다


def dish() -> Compound:
    """눈금 접시 (걸이 구멍이 원점이고 구멍 축이 x = 도구 y, 접시가 밑). 블록을 접시 y로 눕혀 얹는다 (블록 폭 25가 접시
    깊이 15에 양쪽 5 mm씩 걸친다). 끝벽이 위로 올라가 걸이 팔이 되고, 위 가로대 가운데의 구멍 판(−x 쪽 하나)에 M3 볼트를
    가는 끝의 가로 구멍을 지나 조여 넣는다. 조이지 않고 놀게 두어 접시가 볼트에서 그네처럼 매달린다. 단면이 yz 평면 한
    장이라 구멍 판을 바닥에 놓고(x가 위) 뽑으면 걸치는 면이 없다."""
    ly, dx, t = DISH[0] / 2, DISH[1] / 2, DISH[2]
    wt, wh = DISH_WALL
    beam, hub, drop = HANGER
    floor = -drop
    clear = TIP[1] / 2 + 0.5  # 가는 끝이 지나가는 자리의 반폭
    out = box(-dx, dx, -ly, ly, floor - t, floor)  # 바닥
    for s in (1, -1):
        y0, y1 = sorted((s * (ly - wt), s * ly))
        out += box(-dx, dx, y0, y1, floor - t, HANG_TOP)  # 끝벽 = 걸이 팔
        y0, y1 = sorted((s * (ly - wt - 2.0), s * ly))
        out += box(-dx, dx, y0, y1, floor - 0.01, floor + wh)  # 블록 끝이 닿는 턱
        y0, y1 = sorted((s * clear, s * ly))
        out += box(-dx, dx, y0, y1, HANG_TOP - beam, HANG_TOP)  # 위 가로대 (가운데는 가는 끝 자리)
    out += box(-dx, -dx + HANG_TAB, -hub, hub, -HANG_TOP, HANG_TOP)  # 구멍 판
    out = solid(out - cyl_x(HANG_TAP / 2, -dx - 1, -dx + HANG_TAB + 1, 0.0, 0.0))
    if not out.is_valid or len(out.solids()) != 1:
        raise RuntimeError("접시 형상이 깨졌다")
    return out


# ---- 출력 ----
LABELS = {
    "jenga_tool_head": "휘는 손끝 머리",
    f"jenga_tool_force_{LEAF:.0f}": f"힘 재는 부분 (판 {LEAF:.0f} mm)",
    "jenga_tool_holder": "도구 거치대",
    "jenga_tool_dish": "눈금 접시",
}


def printed() -> dict[str, tuple[Compound, Up, str, str, int]]:
    """뽑는 부품: 형상, 뽑을 때 위, 색, 프리셋, 개수. 모두 흰색이다 (표식은 홈에 어두운 펜). 도구 하나 = 머리 하나 + 힘 재는
    부분(판 LEAF) 하나 (2026-12-15 사용자가 정함: 바꿔 끼우지 않는 도구 하나). 다른 단단함은 실물 시험 뒤 도구째 하나 더 뽑는다."""
    out: dict[str, tuple[Compound, Up, str, str, int]] = {
        "jenga_tool_head": (head(), (0.0, 0.0, 1.0), "white", "strength", 1),
        f"jenga_tool_force_{LEAF:.0f}": (cartridge(LEAF), (0.0, 1.0, 0.0), "white", "strength", 1),
    }
    out["jenga_tool_holder"] = (holder(), (0.0, -1.0, 0.0), "white", "standard", 1)
    out["jenga_tool_dish"] = (dish(), (1.0, 0.0, 0.0), "white", "standard", 1)
    return out


def report() -> None:
    print(
        f"휘는 손끝: 머리 {HEAD[0]:g} × {HEAD[1]:g} × {HEAD[2]:g}, 길이 {length():.1f} mm, 폭 {2 * MOVER_X[1]:.0f} mm, "
        f"두께 {2 * BODY_HW:g} mm, 멈춤턱 {STOP:g} mm"
    )
    for leaf in VARIANTS:
        print(
            f"  판 길이 {leaf:g} mm: 단단함 {stiffness(leaf):.3f} N/mm (셈), 멈춤턱에서 {stiffness(leaf) * STOP:.2f} N, "
            f"판 늘어남 {strain_at_stop(leaf) * 100:.2f} %"
        )
    print(
        f"조임 볼트 M3 × {BOLT_LEN:g}: 볼트 끝 x {bolt_tip_x():.2f}, 머리 밑과 머리 끝면 사이 "
        f"{bolt_tip_x() + BOLT_LEN - HEAD[0] / 2:.2f} mm (0보다 커야 조여진다)"
    )
    for name, (shape, up, color, preset, n) in printed().items():
        bb = shape.bounding_box()
        print(
            f"{LABELS[name]} ({name}): {bb.size.X:.0f} × {bb.size.Y:.0f} × {bb.size.Z:.0f} mm, "
            f"{printed_mass_g(shape, up, preset):.1f} g, {color}, {preset}, {n}개, 위 {up}"
        )


if __name__ == "__main__":
    report()
