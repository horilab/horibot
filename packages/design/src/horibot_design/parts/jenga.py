"""젠가 블록 (studies/jenga.py의 자세 검토와 같이 본다).

겉모양은 25 × 75 × 18 mm 직육면체다 (2026-11-29, 사용자 결정). 로봇이 처음 탑을 쌓을 때 평행 그리퍼가 윗면의 홈에
손가락 끝을 넣고 벌려 잡는다 (0030의 박스 구멍과 같은 방식). 좌표는 블록 좌표다: x가 길이, y가 폭, z가 위이고
밑면이 z = 0이다. 눕혀서(z가 위) 뽑는다.

- 홈: 박스의 둥근 구멍(지름 16, 0014)은 속 지름이 22.4 mm라 폭 25 mm에 들어가지 않는다. 그래서 입구를 길이
  방향으로 긴 둥근 끝 모양(길이 18, 폭 14)으로 하고, 손가락 턱이 걸리는 45° 경사는 손가락이 벌어지는 양 끝에만
  둔다. 끝의 둥근 벽(반지름 7)이 밑으로 원뿔로 넓어져, 턱의 양 모서리 넷이 원뿔에 닿으며 블록이 가운데로 온다
  (둥근 구멍과 같다). 원뿔은 홈의 폭 안으로 잘라서 옆벽이 5.5 mm 남는다. 길이 16, 폭 12면 닫은 손가락 끝이
  1 mm만 어긋나도 턱의 모서리가 입구에 걸려서 키웠다 (지금은 2 mm 남짓).
- 모서리: 열두 모서리를 0.8 mm 깎는다. 첫 층이 퍼진 턱이 쌓임을 띄우지 않고, 손에 거칠지 않고, 블록 사이의
  경계가 그늘로 보이고, 미는 손가락이 들어가는 입구가 넓어진다.
- 얇은 블록: 한 층(0.2 mm) 얇게 뽑은 것. 섞으면 탑에서 눌리지 않는 헐거운 블록이 생긴다.
- 비전용 자리 (후보, 시험 블록으로 견준다): 옆면의 세로 홈(같은 색의 그늘) 또는 검정 조각을 꽂는 구멍.

    uv run python -m horibot_design.parts.jenga
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Literal

import numpy as np
from build123d import Compound, Cone, Pos, Rot, chamfer

from horibot_design.parts import gripper as gp
from horibot_design.parts.shapes import box, cyl_x, cyl_y, cyl_z, solid
from horibot_design.printcheck import (
    BOTTOM_T,
    INFILL,
    SOLID,
    TOP_T,
    _mesh,
    air_wall_lines,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
)

LENGTH, WIDTH, THICK = 75.0, 25.0, 18.0
THIN = THICK - 0.2  # 한 층 얇은 블록
EDGE = 0.8  # 모서리를 깎는 길이 (층 넷)
# 홈 (윗면에서). 입구의 반 길이와 반폭, 끝의 둥근 벽은 반폭과 같은 반지름이다
SLOT_HL = 9.0
SLOT_HW = 7.0
SLOT_C = SLOT_HL - SLOT_HW  # 끝 둥근 벽의 가운데 (x = ±SLOT_C)
LIP_T = gp.BOX_LIP_T  # 입구의 곧은 깊이 3.0
RISE = gp.BOX_CAVITY_R - gp.BOX_LIP_R  # 원뿔이 넓어지는 양 3.2 (45°)
DEPTH = gp.BOX_HOLE_DEPTH  # 12.0
# 비전용 자리 (후보)
MARK_X = (
    -29.0,
    -17.0,
    -6.5,
    9.0,
    20.0,
    31.0,
)  # 긴 옆면의 자리: 간격이 서로 달라 두 눈 영상에서 헷갈리지 않는다
MARK_Y = (-6.0, 4.5)  # 끝면의 자리
# 끝면에만 내는 세로 홈 넷 (제안, 2026-11-29): 사용자가 홈만 펜으로 칠한다. 끝면은 탑 안에서 다른 블록에 닿지 않고,
# 밀기 직전에 D405가 보는 면이다. 간격(3.5, 5.5, 6.0)이 서로 달라 두 눈 영상에서 줄을 헷갈리지 않는다
END_MARK_Y = (-8.0, -4.5, 1.0, 7.0)
GROOVE = (1.2, 0.4)  # 세로 홈의 폭과 깊이
PEG_HOLE = (
    2.6,
    3.0,
)  # 검정 조각 구멍의 지름과 깊이 (0019의 글자 핀 구멍과 같은 지름. 가로 구멍이라 시험편으로 맞춘다)
PEG_Z = 9.0  # 구멍의 높이 (블록 두께의 가운데)
Marks = Literal["none", "grooves", "holes", "ends"]
# 0.20mm Standard의 껍데기 두께 [mm]: 벽 2겹, 윗면 5층, 아랫면 3층, 채움 15% (스튜디오 프리셋의 값으로 알고 있다. 잘라서 확인한다)
STANDARD_WALL = 0.84
STANDARD_INFILL = 0.15 / 0.25 * INFILL


def slot(top: float) -> Compound:
    """홈의 빈 곳 (블록 윗면이 z = top)."""
    z0, z1 = top - DEPTH, top + 1.0
    cut = box(-SLOT_C, SLOT_C, -SLOT_HW, SLOT_HW, z0, z1)
    for s in (1, -1):
        cx = s * SLOT_C
        cut = cut + cyl_z(SLOT_HW, z0, z1, cx, 0.0)
        cone = Pos(cx, 0, top - LIP_T - RISE / 2) * Cone(SLOT_HW + RISE, SLOT_HW, RISE)
        wide = cyl_z(SLOT_HW + RISE, z0, top - LIP_T - RISE + 0.01, cx, 0.0)
        cut = cut + solid((cone + wide) & box(-40, 40, -SLOT_HW, SLOT_HW, z0, z1))
    return solid(cut)


def block(thick: float = THICK, width: float = WIDTH, marks: Marks = "none") -> Compound:
    """블록 하나. 밑면이 z = 0, 가운데가 원점 위다."""
    hx, hy = LENGTH / 2, width / 2
    body = box(-hx, hx, -hy, hy, 0.0, thick)
    body = solid(chamfer(body.edges(), EDGE))
    body = solid(body - slot(thick))
    if marks == "grooves":
        w, d = GROOVE
        for x in MARK_X:
            for s in (1, -1):
                body = solid(
                    body - box(x - w / 2, x + w / 2, s * hy - d, s * hy + d, -1, thick + 1)
                )
        for y in MARK_Y:
            for s in (1, -1):
                body = solid(
                    body - box(s * hx - d, s * hx + d, y - w / 2, y + w / 2, -1, thick + 1)
                )
    elif marks == "ends":
        w, d = GROOVE
        for y in END_MARK_Y:
            for s in (1, -1):
                body = solid(
                    body - box(s * hx - d, s * hx + d, y - w / 2, y + w / 2, -1, thick + 1)
                )
    elif marks == "holes":
        r, depth = PEG_HOLE[0] / 2, PEG_HOLE[1]
        for x in MARK_X[1::2]:
            for s in (1, -1):
                y0, y1 = sorted((s * hy, s * (hy - depth)))
                body = solid(body - cyl_y(r, y0, y1, x, PEG_Z))
        for s in (1, -1):
            x0, x1 = sorted((s * hx, s * (hx - depth)))
            body = solid(body - cyl_x(r, x0, x1, MARK_Y[0] * s, PEG_Z))
    if not body.is_valid or len(body.solids()) != 1:
        raise RuntimeError("블록 형상이 깨졌다")
    return body


def grasp_x() -> float:
    """홈을 잡았을 때 손가락 안쪽 면의 x: 턱의 끝 모서리(폭 ±TIP_HW)가 끝 원뿔에 닿는 자리 (gripper.grasp_x와 같은 셈)."""
    r = SLOT_HW + (gp.BARB_DEPTH - LIP_T)
    return SLOT_C + math.sqrt(r * r - gp.TIP_HW**2) - gp.BARB_U


def in_gripper(shape: Compound, thick: float = THICK) -> Compound:
    """블록을 그리퍼의 좌표(parts/gripper.py)에 놓는다: 윗면이 손가락 어깨에 닿고, 길이 방향이 손가락이 벌어지는 쪽이다."""
    turned = Rot(90, 0, 0) * shape  # 블록의 z가 그리퍼의 -y(플랜지 쪽), y가 z
    return solid(Pos(0, gp._y(gp.H_SHOULDER) + thick, 0) * turned)


def fit() -> dict[str, float]:
    """손가락 끝과 홈의 맞춤 [mm]."""
    b = in_gripper(block())
    closed, open_ = gp.tip(0.0), gp.tip(grasp_x())
    tight = gp.tip(grasp_x() + 0.3)
    lip = solid(
        b & box(-40, 40, gp._y(gp.H_SHOULDER) - 1, gp._y(gp.H_SHOULDER + LIP_T - 0.05), -40, 40)
    )
    return {
        "잡은 열림 폭": 2 * grasp_x(),
        "닫은 손가락 끝과 홈 사이": closed.distance_to(b),
        "잡았을 때 손가락 끝과 블록 사이 (닿는다)": open_.distance_to(b),
        "0.3 mm 더 벌리면 겹치는 부피 [mm³]": solid(tight & b).volume,
        "잡았을 때 손가락 목과 입구 사이": open_.distance_to(lip),
        "손가락 끝과 홈 바닥 사이": DEPTH - gp.TIP_LEN,
        "홈 옆벽": WIDTH / 2 - SLOT_HW,
        "홈 밑의 살": THICK - DEPTH,
        "어깨가 윗면에 얹히는 길이 (손가락 하나)": grasp_x() + gp.SHANK_U - SLOT_HL,
    }


def insert_room() -> dict[str, float]:
    """닫은 손가락 끝(턱 10.8 × 폭 8)이 홈 입구에 들어갈 때 받아 주는 어긋남 (어림: 턱의 네 모서리가 입구 안)."""
    hx, hz = gp.BARB_U, gp.TIP_HW

    def inside(dx: float, dy: float, yaw: float) -> bool:
        c, s = math.cos(yaw), math.sin(yaw)
        for px in (hx, -hx):
            for pz in (hz, -hz):
                x, y = dx + c * px - s * pz, dy + s * px + c * pz
                ex = max(abs(x) - SLOT_C, 0.0)
                if math.hypot(ex, y) > SLOT_HW or abs(y) > SLOT_HW:
                    return False
        return True

    def reach(test: Callable[[float], bool], limit: float) -> float:
        v = 0.0
        while v < limit and test(v + 0.05):
            v += 0.05
        return v

    return {
        "길이 쪽 [mm]": reach(lambda v: inside(v, 0.0, 0.0), 10.0),
        "폭 쪽 [mm]": reach(lambda v: inside(0.0, v, 0.0), 10.0),
        "돌아간 각 [°]": reach(lambda v: inside(0.0, 0.0, math.radians(v)), 90.0),
        "폭 쪽 1 mm 어긋난 채 돌아간 각 [°]": reach(
            lambda v: inside(0.0, 1.0, math.radians(v)), 90.0
        ),
    }


def standard_mass_g(shape: Compound) -> float:
    """0.20mm Standard로 뽑은 무게 어림 [g] (printcheck의 식에 Standard의 껍데기 두께를 넣었다. 잰 값으로 맞추지 않았다)."""
    _, area, normal = _mesh(shape)
    nz = normal[:, 2]
    flat = np.where(nz > 0, TOP_T, BOTTOM_T) * np.abs(nz)
    wall = STANDARD_WALL * np.sqrt(np.clip(1 - nz**2, 0, 1))
    shell = min(float((area * np.maximum(flat, wall)).sum()), shape.volume)
    return SOLID * (shell + STANDARD_INFILL * (shape.volume - shell))


# 시험 블록 첫 출력분의 이름 → 한글 이름. 검정 조각 구멍 블록(block(marks="holes"))은 후보로 형상만 두고 뽑지 않는다
LABELS = {
    "jenga_block_strength": "젠가 시험 블록 (Strength)",
    "jenga_block_standard": "젠가 시험 블록 (Standard)",
    "jenga_block_thin": "젠가 시험 블록 (한 층 얇은 것, Strength)",
    "jenga_block_grooves": "젠가 시험 블록 (옆면 세로 홈, Strength)",
}
UP = (0.0, 0.0, 1.0)


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str, int]]:
    """시험 블록 첫 출력분 (모두 흰색): 무게가 다른 두 프리셋을 여섯 개씩, 얇은 블록과 세로 홈 블록을 하나씩.

    - 얇은 블록은 Strength다: Strength 블록 사이에 섞어 두께 0.2 mm의 차이만 본다.
    - 세로 홈 블록도 Strength다: 벽이 여섯 겹이라 속이 비치지 않아, 민무늬 Strength 블록과 견주면 홈의 몫만 남는다
      (Standard는 벽이 두 겹이라 흰색에 속 채움이 비칠 수 있고, 그것은 민무늬 Standard 블록으로 본다).
    45개의 수와 프리셋은 시험 블록으로 정한 뒤 고친다."""
    return {
        "jenga_block_strength": (block(), UP, "white", "strength", 6),
        "jenga_block_standard": (block(), UP, "white", "standard", 6),
        "jenga_block_thin": (block(THIN), UP, "white", "strength", 1),
        "jenga_block_grooves": (block(marks="grooves"), UP, "white", "strength", 1),
    }


def candidates() -> dict[str, Compound]:
    """뽑지 않고 형상만 둔 후보."""
    return {"jenga_block_holes": block(marks="holes")}


def report() -> None:
    print(f"젠가 블록 {LENGTH:.0f} × {WIDTH:.0f} × {THICK:.0f} mm, 모서리 깎기 {EDGE} mm")
    made = printed()
    total = 0.0
    for name, (shape, up, color, preset, n) in made.items():
        bb = shape.bounding_box()
        over = overhangs(shape, up)
        mass = printed_mass_g(shape, up) if preset == "strength" else standard_mass_g(shape)
        total += mass * n
        print(
            f"  {name} {color} {preset} × {n}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm, "
            f"부피 {shape.volume / 1000:.2f} cm³, 무게 어림 {mass:.1f} g (속을 다 채우면 {SOLID * shape.volume:.1f} g) | "
            f"걸침 {over.total:.0f} mm² (수평 {over.flat:.0f})"
        )
        print(f"    층 가운데에 걸친 수평면: {mid_layer_levels(shape, up) or '없음'}")
    count = sum(v[4] for v in made.values())
    print(f"  모두 {count}개, 무게 어림 {total:.0f} g (Standard의 식은 잰 값으로 맞추지 않았다)")
    for name, shape in candidates().items():
        over = overhangs(shape, UP)
        print(f"  후보 {name} (뽑지 않는다): 걸침 {over.total:.0f} mm² (수평 {over.flat:.0f})")
    print("\n".join(air_wall_lines({k: v[:4] for k, v in made.items()})))
    print("손가락 끝과 홈:")
    for name, value in fit().items():
        print(f"  {name}: {value:.2f}")
    print("홈에 넣을 때 받아 주는 어긋남:")
    for name, value in insert_room().items():
        print(f"  {name}: {value:.2f}")
    solid_block = box(-LENGTH / 2, LENGTH / 2, -WIDTH / 2, WIDTH / 2, 0, THICK)
    print(f"홈과 모서리로 빠진 부피: {(solid_block.volume - block().volume) / 1000:.2f} cm³")


if __name__ == "__main__":
    report()
