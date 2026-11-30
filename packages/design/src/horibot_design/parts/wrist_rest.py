"""손목 받침 (0037): 며칠씩 쓰지 않을 때 손목 2의 원통(J6 집) 밑에 손으로 놓는 흰색 받침. 팔과 베이스에 붙지 않는다.

전원을 끄고 팔을 쉬는 자세에 둔 뒤 원통 밑에 옆에서 밀어 넣고, 전원을 켜기 전에 옆으로 빼서 치운다. 출력 부품 셋과
가진 M3 볼트 하나, M3 너트 둘이다.

- 받침 몸통: 책상에 서는 바닥과 낮은 기둥. 윗면에 바퀴가 얹히고, 양 끝의 기둥 둘이 안장의 홈에 들어가 안장이
  돌거나 기울지 않게 잡는다.
- 바퀴: 너트를 품은 손바퀴. 받침 몸통의 윗면에 얹혀 돌고, 양옆으로 4 mm씩 나와 손가락 하나로 굴린다.
- 안장: 윗면이 평평한 받침 면이다. 가운데에 볼트가 위에서 꽂혀 안장 속의 너트에 조여 있고(볼트가 안장에 굳는다),
  볼트의 아래쪽이 바퀴의 너트를 지난다. 바퀴를 돌리면 안장이 한 바퀴에 0.5 mm 오르내린다. 무게는 안장 → 볼트 →
  바퀴의 너트 → 바퀴 → 받침 몸통으로 간다.

받침 면이 V가 아니라 평평한 까닭: 원통은 뒷덮개 테와 플랜지 원판 사이에 있어 축 방향으로는 넣지 못하고 옆에서
넣는다. V의 뿔은 원통 밑보다 높아서, 넣고 뺄 때마다 바퀴를 여러 바퀴 돌려 내려야 한다. 평평한 면은 맞춘 높이
그대로 밀어 넣고 빼고, 깜빡 두고 팔을 움직여도 원통이 위로 들릴 뿐 걸리는 것이 없다. 원통 밑 한쪽에는 벽 나사
머리(원통보다 1.05 mm 나온다)가 있어서, 받침 면은 그 나사를 비킨 뒷덮개 쪽 절반에만 두고 플랜지 쪽 절반은 낮춘다.

좌표(mm)는 받침의 좌표다: 원점은 책상 위의 받침 가운데(볼트 축), x는 원통의 축 방향(플랜지 쪽이 +), z는 위다.
팔의 쉬는 자세에 놓는 자리와 틈은 studies/wrist_rest.py가 본다.

    uv run python -m horibot_design.parts.wrist_rest
"""

from __future__ import annotations

import math

from build123d import Compound, Pos

from horibot_design.parts import joint as j
from horibot_design.parts.shapes import box, cyl_z, nut_trap, solid, teardrop
from horibot_design.printcheck import air_wall_lines, mid_layer_levels, overhangs, printed_mass_g

Flat = tuple[float, float]

# ---- 받칠 자리 (손목 2의 원통, J6의 서보 좌표에서 축 방향 y) ----
# 원통을 받칠 수 있는 범위: 뒷덮개 테의 앞 끝(테는 원통보다 반지름이 2 mm 크다)부터, J6와 같이 도는 멈춤 나사의
# 끝까지 (멈춤 기둥과 귀는 원통 밖 반지름 24.7 ~ 33.4에서 돈다)
SPAN = (j.BACK_END + j.COVER_SKIRT, j.ATOP - j.POST_HEAD_SINK - 10.0)  # -17.8 ~ 24.5
A0 = 3.3  # 받침 가운데를 놓는 자리 (범위의 가운데)
# 원통 밑의 벽 나사 머리 (누름 틀을 잠그는 다섯째 벽 나사): 축 방향 자리와 원통 밖으로 나온 높이
WALL_SCREW = (j.RET_SCREW_Y - 2.85, j.RET_SCREW_Y + 2.85)
WALL_SCREW_OUT = j.SPOT_R + 1.65 - j.R_DRUM  # 1.05

# ---- 받침 몸통 ----
BASE = (22.0, 22.0)  # 바닥의 반 길이(x), 반폭(y): 44 × 44 mm
BASE_LIP = 2.4  # 바닥 가장자리의 두께
NECK_HW = 7.0  # 윗면의 반폭. 바퀴가 양옆으로 나온다
NECK_Z = 12.0  # 이 높이부터 옆면이 곧게 선다 (그 아래는 바닥까지 비스듬하다)
TOP = 16.0  # 윗면 (바퀴가 얹힌다)
TAIL_HOLE = 3.8  # 볼트 끝이 드나드는 구멍 (바닥까지 뚫는다)
# 기둥 둘: 안장의 끝 홈에 들어간다. 꼭대기는 가장 낮춘 원통 밑(38.0)보다 3 mm, 그 밑의 벽 나사 머리보다 1.9 mm 낮다
POST_X = (12.6, 16.5)
POST_HW = 4.0
POST_TOP = 35.0

# ---- 바퀴 ----
WHEEL_R = 11.0  # 기둥 안쪽 면(12.6)과 1.6 mm 뜬다
WHEEL_T = 6.0
WHEEL_NUT = 2.6  # 윗면에서 눌러 끼우는 육각 홈의 깊이 (너트 2.4). 볼트가 너트를 밑으로 눌러 홈 바닥이 받는다
KNURL = (12, 1.6)  # 둘레의 홈 수와 반지름

# ---- 안장 ----
# 반 길이 (33 mm): 받칠 수 있는 범위 42.3 mm 안에 양쪽 4.6 mm씩 남아, 2 mm 어긋나게 놓아도 2 mm가 넘는다
SADDLE_HL = 16.5
SADDLE_T = 16.0  # 밑면에서 받침 면까지
PAD_HW = 12.0  # 받침 면의 반폭
PAD_ROUND = 3.0  # 받침 면 양옆의 둥근 모서리: 옆에서 밀어 넣을 때 원통을 타고 오른다
# 받침 면은 x가 여기까지다. 그 너머(플랜지 쪽)는 RELIEF만큼 낮다: 벽 나사 머리는 받침 좌표로 x 5.9 ~ 11.5에 오고
# 원통 밑보다 1.05 mm 낮다
PAD_END = 1.5
RELIEF = 3.4
NOTCH = (POST_X[0] - 0.3, POST_HW + 0.3)  # 끝 홈: 시작하는 |x|, 반폭 (기둥과 사방 0.3 mm)
# 볼트 머리 자리의 지름과 깊이 (유두 렌치볼트의 머리 5.5 × 3.0이 낮춘 면 밑으로 든다)
HEAD_POCKET = (6.4, 3.3)
HEAD_SEAT = SADDLE_T - RELIEF - HEAD_POCKET[1]  # 머리가 앉는 면 (밑면에서 9.3)
# 안장 속 너트 홈: 뽑을 때 위(+x 끝)에서 떨어뜨리는 홈 (흰색 fit1_nut_drops의 5.6 × 2.8). 머리 밑 살이 2.4 mm다
_DROP = j._WHITE
assert _DROP.m3_nut_drop_width_mm is not None and _DROP.m3_nut_drop_thickness_mm is not None
NUT_SLOT = (_DROP.m3_nut_drop_width_mm, _DROP.m3_nut_drop_thickness_mm)
NUT_Z = HEAD_SEAT - 2.4 - NUT_SLOT[1] / 2  # 너트 홈의 가운데 (밑면에서 5.5)

# ---- 높이 ----
LIFT_MAX = 8.0  # 바퀴로 올리는 범위
PAD_MIN = TOP + WHEEL_T + SADDLE_T  # 가장 낮춘 받침 면의 높이 (책상에서 38.0)
BOLT = 30.0  # 유두 렌치볼트 M3 × 30. × 25와 × 20도 범위 전체에서 바퀴의 너트를 다 지난다
BOLT_HEAD = (2.75, 3.0)  # 머리의 반지름과 높이

LABELS = {
    "wrist_rest_base": "손목 받침 몸통",
    "wrist_rest_wheel": "손목 받침 바퀴",
    "wrist_rest_saddle": "손목 받침 안장",
}


def pad_height(lift: float = 0.0) -> float:
    """바퀴로 lift만큼 올렸을 때 받침 면의 높이 (책상에서) [mm]."""
    return PAD_MIN + lift


def lift_for(height: float) -> float:
    """받침 면을 책상에서 height에 두는 올림 [mm]. 범위 밖이면 오류다."""
    lift = height - PAD_MIN
    if not -1e-6 <= lift <= LIFT_MAX + 1e-6:
        raise ValueError(
            f"받침 면 {height:.1f} mm는 범위 {PAD_MIN:.1f} ~ {PAD_MIN + LIFT_MAX:.1f} 밖이다"
        )
    return min(max(lift, 0.0), LIFT_MAX)


def base() -> Compound:
    """받침 몸통. 바닥을 판에 두고 세워 뽑는다 (걸치는 면이 없다)."""
    hx, hy = BASE
    profile = [
        (-hy, 0.0),
        (hy, 0.0),
        (hy, BASE_LIP),
        (NECK_HW, NECK_Z),
        (NECK_HW, TOP),
        (-NECK_HW, TOP),
        (-NECK_HW, NECK_Z),
        (-hy, BASE_LIP),
    ]
    s = j.prism_x(profile, -hx, hx)
    for side in (1, -1):
        x0, x1 = sorted((side * POST_X[0], side * POST_X[1]))
        s = solid(s + box(x0, x1, -POST_HW, POST_HW, TOP - 0.01, POST_TOP))
    s = solid(s - cyl_z(TAIL_HOLE / 2, -1.0, TOP + 1.0))
    if not s.is_valid or len(s.solids()) != 1:
        raise RuntimeError("받침 몸통 형상이 깨졌다")
    return s


def wheel() -> Compound:
    """바퀴 (받침 몸통의 윗면에 얹힌 자리). 눕혀 뽑고, 윗면의 육각 홈에 너트를 눌러 끼운다."""
    w = cyl_z(WHEEL_R, TOP, TOP + WHEEL_T)
    n, r = KNURL
    for k in range(n):
        a = 2 * math.pi * k / n
        cx, cy = (WHEEL_R + 0.4) * math.cos(a), (WHEEL_R + 0.4) * math.sin(a)
        w = solid(w - cyl_z(r, TOP - 1.0, TOP + WHEEL_T + 1.0, cx, cy))
    w = solid(w - j.hex_z(0.0, 0.0, TOP + WHEEL_T - WHEEL_NUT, TOP + WHEEL_T + 1.0))
    w = solid(w - cyl_z(j.M3_FREE / 2, TOP - 1.0, TOP + WHEEL_T + 1.0))
    if not w.is_valid or len(w.solids()) != 1:
        raise RuntimeError("바퀴 형상이 깨졌다")
    return w


def _saddle_profile() -> list[Flat]:
    """안장의 단면 (y, 밑면에서의 높이): 밑은 바퀴보다 좁고(손가락이 바퀴에 닿는다) 위는 받침 면의 폭이다."""
    r, t = PAD_ROUND, SADDLE_T
    right = [(NECK_HW, 0.0), (NECK_HW, 7.0), (PAD_HW, 11.5)]
    right += [
        (PAD_HW - r + r * math.cos(a), t - r + r * math.sin(a))
        for a in (math.radians(90.0 * k / 8) for k in range(9))
    ]
    return right + [(-y, z) for y, z in reversed(right)]


def saddle(lift: float = 0.0) -> Compound:
    """안장 (바퀴 위에 lift만큼 올린 자리). 뒷덮개 쪽 끝(-x)을 판에 두고 세워 뽑는다: 단면이 그대로 서고, 볼트
    구멍과 머리 자리는 가로 구멍이라 지붕을 45°로 낸다. 너트 홈은 뽑을 때 위에서 떨어뜨리는 홈이다."""
    hl = SADDLE_HL
    s = j.prism_x(_saddle_profile(), -hl, hl)
    # 플랜지 쪽 절반을 낮춘다 (벽 나사 머리를 비킨다)
    s = solid(
        s - box(PAD_END, hl + 1.0, -PAD_HW - 1.0, PAD_HW + 1.0, SADDLE_T - RELIEF, SADDLE_T + 1.0)
    )
    x_n, hw = NOTCH
    for side in (1, -1):
        x0, x1 = sorted((side * x_n, side * (hl + 1.0)))
        s = solid(s - box(x0, x1, -hw, hw, -1.0, SADDLE_T + 1.0))
    up = (1.0, 0.0, 0.0)  # 뽑을 때 위
    s = solid(s - teardrop((0.0, 0.0, -1.0), (0.0, 0.0, 1.0), SADDLE_T + 2.0, j.M3_FREE_H, up))
    s = solid(s - teardrop((0.0, 0.0, HEAD_SEAT), (0.0, 0.0, 1.0), SADDLE_T, HEAD_POCKET[0], up))
    s = solid(
        s - nut_trap((0.0, 0.0, NUT_Z), (0.0, 0.0, 1.0), up, x_n + 1.0, NUT_SLOT[0], NUT_SLOT[1])
    )
    if not s.is_valid or len(s.solids()) != 1:
        raise RuntimeError("안장 형상이 깨졌다")
    return solid(Pos(0.0, 0.0, TOP + WHEEL_T + lift) * s)


def hardware(lift: float = 0.0, bolt: float = BOLT) -> list[j.Part]:
    """볼트와 너트 둘 (받침의 좌표). 볼트는 안장과 같이 오르내리고, 바퀴의 너트는 바퀴에 남는다."""
    under = TOP + WHEEL_T + lift  # 안장의 밑면
    seat = under + HEAD_SEAT
    r, h = BOLT_HEAD
    screw = cyl_z(1.5, seat - bolt, seat) + cyl_z(r, seat, seat + h)
    hole = cyl_z(1.5, 0.0, 100.0)
    z_n = under + NUT_Z
    inner = j.hex_z(0.0, 0.0, z_n - j.NUT_T / 2, z_n + j.NUT_T / 2, 5.4) - hole
    z_w = TOP + WHEEL_T - WHEEL_NUT
    outer = j.hex_z(0.0, 0.0, z_w, z_w + j.NUT_T, 5.4) - hole
    name = f"볼트 M3x{bolt:.0f} (유두 렌치볼트)"
    return [
        j.Part(name, solid(screw), j.STEEL, True, "metal"),
        j.Part("너트 (안장)", solid(inner), j.STEEL, True, "metal"),
        j.Part("너트 (바퀴)", solid(outer), j.STEEL, False, "metal"),
    ]


def parts(lift: float = 0.0) -> list[j.Part]:
    """받침의 모든 부품 (받침의 좌표). moving은 바퀴를 돌릴 때 오르내리는 것이다."""
    return [
        j.Part("손목 받침 몸통", base(), color="body"),
        j.Part("손목 받침 바퀴", wheel(), color="body"),
        j.Part("손목 받침 안장", saddle(lift), moving=True, color="body"),
        *hardware(lift),
    ]


def checks(bolt: float = BOLT) -> dict[str, float]:
    """높이와 볼트의 여유 [mm]."""
    end_low = PAD_MIN - SADDLE_T + HEAD_SEAT - bolt  # 가장 낮췄을 때 볼트 끝의 높이
    nut_low = TOP + WHEEL_T - WHEEL_NUT  # 바퀴 너트의 밑면
    x_n, hw = NOTCH
    return {
        "받침 면의 가장 낮은 높이": PAD_MIN,
        "받침 면의 가장 높은 높이": PAD_MIN + LIFT_MAX,
        "가장 낮췄을 때 볼트 끝과 책상 사이": end_low,
        "가장 올렸을 때 볼트 끝이 바퀴 너트 밑으로 지난 길이": nut_low - (end_low + LIFT_MAX),
        "가장 올렸을 때 기둥이 안장의 홈에 든 길이": POST_TOP - (TOP + WHEEL_T + LIFT_MAX),
        "가장 낮췄을 때 기둥 꼭대기와 원통 밑 사이": PAD_MIN - POST_TOP,
        "가장 낮췄을 때 기둥 꼭대기와 벽 나사 머리 사이": PAD_MIN - WALL_SCREW_OUT - POST_TOP,
        "낮춘 면과 벽 나사 머리 사이": RELIEF - WALL_SCREW_OUT,
        "받침 면의 끝과 벽 나사 머리 사이 (축 방향)": WALL_SCREW[0] - (A0 + PAD_END),
        "안장과 뒷덮개 테 사이 (축 방향)": (A0 - SADDLE_HL) - SPAN[0],
        "안장과 멈춤 나사 끝 사이 (축 방향)": SPAN[1] - (A0 + SADDLE_HL),
        "기둥과 홈 사이 (사방)": min(POST_X[0] - x_n, hw - POST_HW),
        "바퀴가 받침 몸통과 안장 옆으로 나온 길이": WHEEL_R - NECK_HW,
        "바퀴와 기둥 사이": POST_X[0] - WHEEL_R,
        "머리 밑의 살 (머리 자리와 너트 홈 사이)": HEAD_SEAT - (NUT_Z + NUT_SLOT[1] / 2),
        "볼트 머리 윗면이 낮춘 면보다 낮은 깊이": HEAD_POCKET[1] - BOLT_HEAD[1],
    }


def fit_gaps(lift: float = 0.0) -> dict[tuple[str, str], tuple[float, float]]:
    """받침의 부품끼리: (틈 [mm], 겹친 부피 [mm³]). 3 mm 안의 쌍만 낸다."""
    made = parts(lift)
    out: dict[tuple[str, str], tuple[float, float]] = {}
    for i, a in enumerate(made):
        for b in made[i + 1 :]:
            d = a.shape.distance_to(b.shape)
            if d < 3.0:
                v = solid(a.shape & b.shape).volume if d < 1e-6 else 0.0
                out[(a.name, b.name)] = (d, v)
    return out


def printed() -> dict[str, tuple[Compound, tuple[float, float, float], str, str]]:
    """셋 다 흰색 0.20mm Standard다 (받는 힘이 손목 무게 5 N쯤이고, 맞춤은 헐거운 것뿐이다)."""
    return {
        "wrist_rest_base": (base(), (0.0, 0.0, 1.0), "white", "standard"),
        "wrist_rest_wheel": (wheel(), (0.0, 0.0, 1.0), "white", "standard"),
        "wrist_rest_saddle": (saddle(), (1.0, 0.0, 0.0), "white", "standard"),
    }


def report() -> None:
    print(
        f"손목 받침: 받침 면 {pad_height():.1f} ~ {pad_height(LIFT_MAX):.1f} mm (책상에서), 받침 면 "
        f"{SADDLE_HL + PAD_END:.1f} × {2 * PAD_HW:.0f} mm, 바닥 {2 * BASE[0]:.0f} × {2 * BASE[1]:.0f} mm, "
        f"볼트 M3 × {BOLT:.0f} 하나와 너트 둘"
    )
    made = printed()
    total = 0.0
    for name, (shape, up, color, preset) in made.items():
        bb = shape.bounding_box()
        over = overhangs(shape, up)
        mass = printed_mass_g(shape, up, preset)
        total += mass
        print(
            f"  {name} {color} {preset} {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm  "
            f"부피 {shape.volume / 1000:.2f} cm³, 속을 다 채운 무게 {mass:.1f} g  걸침 {over.total:.0f} mm² "
            f"(수평 {over.flat:.0f}, 가장 넓은 한 자리 {over.largest:.0f})"
        )
        print(f"    층 가운데에 걸친 수평면: {mid_layer_levels(shape, up) or '없음'}")
    print(f"  셋의 무게는 속을 다 채워도 {total:.1f} g이다 (Standard는 속이 15%라 이보다 가볍다)")
    print("\n".join(air_wall_lines(made)))
    for name, value in checks().items():
        print(f"  {name}: {value:.2f}")
    for lift in (0.0, LIFT_MAX):
        print(f"부품끼리의 틈과 겹침 (올림 {lift:.0f} mm, 3 mm 안의 쌍)")
        for (a, b), (d, v) in fit_gaps(lift).items():
            print(f"  {a} ↔ {b}: 틈 {d:.2f} mm, 겹침 {v:.2f} mm³")


if __name__ == "__main__":
    report()
