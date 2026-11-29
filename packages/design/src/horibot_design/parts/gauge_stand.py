"""다이얼 게이지 받침: 젠가의 미는 자세에서 그리퍼의 높이 반복 정밀도를 잰다 (0012, studies/jenga.py의 gauge).

게이지(Mitutoyo 2046A)를 세로로 잡아, 바늘이 그리퍼 랙 집의 윗면을 위에서 누른다. 랙 집은 플랜지에 나사로 붙어
있어 손가락 받침이 통로에서 노는 틈이 섞이지 않는다. 받침 하나를 두 자리에서 쓴다: 책상 왼쪽 변(9층 블록을 가까운
쪽에서 미는 자세)과 앞 변(9층 블록을 먼 쪽에서 미는 자세). 두 자세의 랙 집 윗면이 같은 높이(171.3 mm)라 게이지를
잡는 팔이 받침과 한 덩어리다.

좌표는 받침 좌표다 [mm]: 원점이 게이지 줄기 축 밑의 책상 면, x가 도구 축 방향(플랜지 → 손가락 끝), z가 위,
y = z × x다. 팔 쪽에서 보면 받침은 손가락 끝 너머에 서 있고, 게이지를 잡는 팔이 손가락 위로 되돌아와 랙 집 위에 온다.

- 밑판(두께 8): 줄기 밑에서 기둥 밑까지. 앞 변에서 쓸 때는 밑판의 -x 끝이 책상 변 쪽이고, 클램프가 그 끝을 문다.
- 옆 발: 밑판에서 +y로 나온 발. 왼쪽 변에서 쓸 때 이 발의 끝이 책상 변 쪽이고, 클램프가 이 발을 문다.
- 기둥(20 × 24)과 팔: 팔 끝의 세로 구멍에 게이지 줄기(지름 8)를 넣고, 팔 끝 면에서 M3 × 10을 구멍에 바로 돌려 넣어
  나사 끝으로 줄기를 누른다 (옛 관절 시험대의 게이지 받침과 같은 방식과 값, parts/joint_test.py).
- 조립: 나사 하나뿐이다. 클램프는 가진 플라스틱 C 클램프다 (docs/hardware.md: 다 벌린 틈 약 6 cm, 나사 축이 등에서
  약 2 cm, 위 턱이 약 5 cm 들어간다. 사진으로 어림한 값이다).
- 출력: y = -12 면을 바닥에 두고 눕힌다 (위가 +y). 모든 부분이 그 면에서 곧게 올라오고, 줄기 구멍은 옆으로 누워 위로
  45° 지붕을 낸다.
- 재는 법: 팔이 재는 자세보다 UNDER만큼 낮게 들어와 곧게 올라온다. 눌린 바늘 밑으로 옆에서 들어오면 바늘 끝이 랙 집의
  옆면에 걸려 게이지의 축을 옆으로 민다.

    uv run python -m horibot_design.parts.gauge_stand
"""

from __future__ import annotations

from build123d import Compound, Polygon, Pos, Rot, extrude

from horibot_design.parts import gripper as gp
from horibot_design.parts.shapes import box, cyl_x, cyl_z, solid, teardrop
from horibot_design.printcheck import (
    air_wall_lines,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)

# 재는 면: 미는 자세에서 랙 집의 윗면. 도구 축이 9층 블록의 가운데 높이(153 mm)이고 랙 집의 반폭이 18.31 mm다
BLOCK_T = 18.0
LAYER = 9
TOP = BLOCK_T * (LAYER - 0.5) + gp.HOUSE_HW  # 랙 집 윗면의 높이 171.31
# 닿는 점의 도구 좌표 H (플랜지 면에서): 윗면의 평평한 띠(바닥판 윗면 ~ 밑 모서리를 깎기 시작하는 곳)의 가운데 46.8
TOUCH_H = (gp.H_FRONT + gp.H_BOTTOM - gp.TUB_CHAMFER) / 2
# 다이얼 게이지 Mitutoyo 2046A (미츠토요 자료, parts/joint_test.py와 같은 값): 줄기 지름 8 mm, 길이 16.9 mm, 누르지 않았을
# 때 줄기 끝에서 바늘 끝까지 19.8 mm, 바늘 움직임 10 mm, 눈금판 지름 57 mm
STEM_D, STEM_L, TIP, STROKE, DIAL_D = 8.0, 16.9, 19.8, 10.0, 57.0
STEM_HOLE = 8.4  # 가로 구멍이라 작게 뽑히는 몫(0.2)과 미끄러질 여유
SET_SCREW = 10.0  # 누름 나사 M3 × 10
SET_TAP = 3.0  # 누름 나사를 돌려 넣는 가로 구멍 (세로 값 2.8에 0.2)
PRELOAD = (
    5.0  # 게이지 목이 팔 윗면에 닿게 끝까지 넣었을 때 바늘이 눌리는 양 (움직임 10 mm의 가운데)
)
UNDER = (
    8.0  # 팔이 재는 자세보다 낮게 들어오는 높이: 눌리지 않은 바늘 끝과 랙 집 윗면 사이가 3 mm 뜬다
)
# 팔 (게이지를 잡는 곳)
ARM_H = 16.0
ARM_TOP = TOP + STEM_L + TIP - PRELOAD  # 203.01: 여기에 게이지 목이 얹힌다
ARM_Z = (ARM_TOP - ARM_H, ARM_TOP)
ARM_TIP = -12.5  # 팔 끝 면 (누름 나사가 들어오는 면)
HALF = 12.0  # 기둥과 팔의 반폭 (y)
# 기둥: 손가락 끝(닿는 점에서 x로 H_TIP - TOUCH_H = 48.6) 너머
POST_X = (60.0, 80.0)
GUSSET = 25.0  # 팔 밑과 기둥 사이의 살
FOOT_GUSSET = 20.0  # 기둥 밑과 밑판 사이의 살
# 밑판과 옆 발
BASE_T = 8.0
# 책상 변의 자리 (받침 좌표): 앞 변에서 쓸 때는 x = -EDGE_FRONT, 왼쪽 변에서 쓸 때는 y = EDGE_LEFT가 책상 변이다.
# 고른 탑 자리의 재는 자세에서 나온 값이다 (studies/jenga.py의 gauge, tests/test_jenga.py가 견준다)
EDGE_FRONT, EDGE_LEFT = 23.9, 62.0
BASE_X = (-21.0, POST_X[1])  # 앞 변에서 쓸 때 책상 변에 2.9 mm 못 미친다 (받침을 맞추느라 밀 몫)
BASE_Y = (-HALF, 28.0)
SIDE_X = (20.0, 60.0)
SIDE_Y = (BASE_Y[1], 58.0)  # 왼쪽 변에서 쓸 때 책상 변에 4 mm 못 미친다
# 가진 플라스틱 C 클램프 (docs/hardware.md, 사진으로 어림): 다 벌린 틈, 나사 축이 등에서 떨어진 거리, 위 턱이 들어가는 깊이
CLAMP_OPEN, CLAMP_AXIS, CLAMP_REACH = 60.0, 20.0, 50.0
CLAMP_ROOM = (
    30.0,
    45.0,
)  # 클램프가 차지한다고 보는 폭과 책상 위 높이 (어림. 팔과 닿는지 볼 때 쓴다)
DESK_T = 40.0  # 책상 상판 두께 (0014)
# 클램프가 누르는 점 (x, y): 책상 변에서 나사 축만큼 안쪽
CLAMP_FRONT = (-EDGE_FRONT + CLAMP_AXIS, (BASE_Y[0] + BASE_Y[1]) / 2)  # 앞 변: 밑판의 -x 끝 쪽
CLAMP_LEFT = ((SIDE_X[0] + SIDE_X[1]) / 2, EDGE_LEFT - CLAMP_AXIS)  # 왼쪽 변: 옆 발
UP = (0.0, 1.0, 0.0)  # 뽑을 때 위


def _profile(pts: list[tuple[float, float]], y0: float, y1: float) -> Compound:
    """(x, z) 다각형을 y0 ~ y1로 뽑은 기둥."""
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1], strict=True))
    ccw = pts if area > 0 else pts[::-1]  # 시계 방향이면 면이 뒤집힌다
    body = extrude(Polygon(*ccw, align=None), amount=y1 - y0)  # 지역 (x, y) → 뽑는 방향이 지역 z
    return solid(Pos(0, y1, 0) * Rot(90, 0, 0) * body)  # 지역 y → z, 지역 z → -y


def stand() -> Compound:
    """받침 (한 부품)."""
    x0, x1 = POST_X
    z0, z1 = ARM_Z
    s = box(*BASE_X, *BASE_Y, 0.0, BASE_T)
    s += box(*SIDE_X, *SIDE_Y, 0.0, BASE_T)
    s += box(x0, x1, -HALF, HALF, 0.0, z1)  # 기둥
    s += box(ARM_TIP, x0, -HALF, HALF, z0, z1)  # 팔
    s += _profile([(x0 - GUSSET, z0), (x0, z0), (x0, z0 - GUSSET)], -HALF, HALF)
    s += _profile(
        [(x0 - FOOT_GUSSET, BASE_T), (x0, BASE_T), (x0, BASE_T + FOOT_GUSSET)], -HALF, HALF
    )
    # 줄기 구멍 (세로, 뽑을 때는 누워서 +y로 지붕)과 누름 나사 (팔 끝 면에서 +x로)
    s -= teardrop((0.0, 0.0, z0 - 1.0), (0.0, 0.0, 1.0), ARM_H + 2.0, STEM_HOLE, UP)
    s -= cyl_x(SET_TAP / 2, ARM_TIP - 1.0, 0.0, 0.0, (z0 + z1) / 2)
    out = solid(s)
    if not out.is_valid or len(out.solids()) != 1:
        raise RuntimeError("게이지 받침 형상이 깨졌다")
    return out


def gauge(preload: float = PRELOAD, pressed: float = 0.0) -> dict[str, Compound]:
    """게이지의 자리만 잡은 형상 (받침 좌표). preload는 재는 자세에서 바늘이 눌리는 양이고(줄기를 구멍 안에서 올리면
    준다), pressed는 지금 바늘이 눌린 양이다. 눈금판은 줄기를 어느 쪽으로 돌려 잡아도 덮는 세로 원통으로 넣는다."""
    stem0 = TOP + TIP - preload  # 줄기 밑 끝
    stem1 = stem0 + STEM_L
    tip = stem0 - TIP + pressed
    return {
        "줄기": cyl_z(STEM_D / 2, stem0, stem1),
        "바늘": cyl_z(2.5, tip, stem0),
        "눈금판": cyl_z(DIAL_D / 2, stem1 + 6.0, stem1 + 6.0 + DIAL_D),
        "바늘 위 끝": cyl_z(4.0, stem1 + 6.0 + DIAL_D, stem1 + 6.0 + DIAL_D + 12.0 + pressed),
    }


def clamp_room(edge: str) -> Compound:
    """클램프가 차지한다고 보는 자리 (받침 좌표, 어림 상자): 책상 변 밖 15 mm부터 위 턱이 들어가는 깊이까지.
    edge는 "front"(앞 변)나 "left"(왼쪽 변)다."""
    half, top = CLAMP_ROOM[0] / 2, CLAMP_ROOM[1]
    if edge == "front":
        x, y = CLAMP_FRONT
        return box(-EDGE_FRONT - 15.0, -EDGE_FRONT + CLAMP_REACH, y - half, y + half, BASE_T, top)
    x, y = CLAMP_LEFT
    return box(x - half, x + half, EDGE_LEFT - CLAMP_REACH, EDGE_LEFT + 15.0, BASE_T, top)


def set_screw() -> dict[str, float]:
    """누름 나사(M3 × 10)가 줄기를 누를 때 [mm]. 줄기는 나사에 밀려 구멍의 기둥 쪽 벽에 붙는다."""
    face = -ARM_TIP
    near = STEM_D - STEM_HOLE / 2  # 줄기가 먼 벽에 붙었을 때 가까운 면 (구멍 축에서)
    return {
        "나사가 플라스틱에 물리는 길이": face - STEM_HOLE / 2,
        "다 조였을 때 나사 머리와 팔 끝 면 사이": SET_SCREW - (face - near),
        "구멍 옆의 살": HALF - STEM_HOLE / 2,
    }


def preload_range() -> tuple[float, float]:
    """줄기를 구멍 안에서 밀어 맞출 수 있는, 재는 자세에서 바늘이 눌리는 양 [mm]: 줄기가 구멍에 8 mm만 물렸을 때 ~
    목이 팔 윗면에 닿을 때."""
    shallow = TOP - (ARM_TOP - 8.0 - TIP)
    return shallow, PRELOAD


def clamp_fit() -> dict[str, float]:
    """클램프가 무는 자리 [mm]."""
    fx, fy = CLAMP_FRONT
    lx, ly = CLAMP_LEFT
    return {
        "책상과 밑판을 문 두께 (다 벌린 틈 약 60)": DESK_T + BASE_T,
        "앞 변: 누르는 점에서 밑판 가장자리까지": min(
            fx - BASE_X[0], fy - BASE_Y[0], BASE_Y[1] - fy
        ),
        "앞 변: 위 턱 끝(변에서 50)과 기둥 밑의 살 사이": (POST_X[0] - FOOT_GUSSET)
        - (-EDGE_FRONT + CLAMP_REACH),
        "왼쪽 변: 누르는 점에서 옆 발 가장자리까지": min(
            lx - SIDE_X[0], SIDE_X[1] - lx, SIDE_Y[1] - ly
        ),
        "왼쪽 변: 위 턱 끝(변에서 50)의 y (기둥은 x 60부터라 비킨다)": EDGE_LEFT - CLAMP_REACH,
    }


LABELS = {"gauge_stand": "다이얼 게이지 받침 (젠가 미는 자세)"}


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    return {"gauge_stand": (stand(), UP, "white", "strength", 1)}


def report() -> None:
    made = printed()
    shape, up, color, preset, _n = made["gauge_stand"]
    bb = shape.bounding_box()
    over = overhangs(shape, up)
    print(
        f"다이얼 게이지 받침 gauge_stand ({color}, {preset}): {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm, "
        f"뽑을 때 높이 {bb.size.Y:.1f} mm, {printed_mass_g(shape, up, preset):.1f} g"
    )
    print(
        f"  걸침 {over.total:.0f} mm² (수평 {over.flat:.0f}, 가장 넓은 한 자리 {over.largest:.0f}), "
        f"층 가운데에 걸친 수평면: {mid_layer_levels(shape, up) or '없음'}"
    )
    print("\n".join(air_wall_lines({k: v[:4] for k, v in made.items()})))
    print(
        f"재는 면(랙 집 윗면) 높이 {TOP:.2f} mm, 닿는 점은 플랜지 면에서 {TOUCH_H:.1f} mm, 팔 {ARM_Z[0]:.2f} ~ {ARM_Z[1]:.2f} mm "
        f"(랙 집 윗면 위 {ARM_Z[0] - TOP:.1f} mm부터)"
    )
    lo, hi = preload_range()
    print(
        f"재는 자세에서 바늘이 눌리는 양: {max(lo, 0.0):.1f} ~ {hi:.1f} mm (움직임 {STROKE:.0f} mm). "
        f"팔이 {UNDER:.0f} mm 낮게 들어올 때 바늘 끝과 랙 집 윗면 사이 {UNDER - PRELOAD:.1f} mm"
    )
    for name, value in {**set_screw(), **clamp_fit()}.items():
        print(f"  {name}: {value:.1f}")


if __name__ == "__main__":
    report()
