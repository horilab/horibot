"""배선 검토 (0031): 선이 관절을 넘는 길이, 구간마다 쓸 서보 선, D405 선이 넘는 자리와 길이.

선은 부모의 살(멈춤 홈 가운데, 방위각 180°) 쪽에서 나와 출력 원판의 테에 감기며 자식으로 넘어간다 (0029).
범위 가운데에서 나가는 자리와 들어가는 자리가 같은 방위각에 오고, 관절이 돌면 그 사이의 선이 테에 감긴다.

- 관절마다: 나가는 자리와 들어가는 자리 사이에 필요한 선 길이(관절 각의 함수), 가장 길 때, 범위 가운데에서 남는 길이.
- 선마다: 몸통 속 길(부품 좌표의 꺾은선)과 관절을 넘는 길이를 더해, 가진 선(20 cm, 300 mm, 900 mm)으로 닿는지.
- 살 위 통로: 멈춤 기둥과 귀가 지나가지 않는 폭.
- D405 선(얇은 USB 2 선): 서보 선과 같은 자리(살 위, 두 몸통 사이 층)로 넘는다. 서보 선 위에 겹쳐 테에
  감기고, 몸통과 링크에서는 겉을 따라간다. 층에 드는 굵기인지, 감기는 반지름과 범위 가운데에서 남는 길이,
  멈춤 각에서 귀와의 틈, 카메라에서 베이스의 띠 밑 누르개까지의 길이를 본다 (0031).

좌표는 부품 코드와 같다 (parts/joint.py의 서보 좌표, mm). 몸통 속 길의 점은 그 부품의 치수에서 낸다.
서보 선의 폭과 두께, D405 선의 길이·지름·무게는 잰 값이다 (data/measured.toml).

    uv run python -m horibot_design.studies.wiring
"""

from __future__ import annotations

import functools
import itertools
import math
import tomllib
from dataclasses import dataclass

import numpy as np
import shapely
from build123d import Compound
from shapely import LineString, MultiPoint, Polygon
from shapely.geometry.base import BaseGeometry

from horibot_design import placement as pl
from horibot_design.parts import base as bp
from horibot_design.parts import camera_mount as cmt
from horibot_design.parts import flange as fp
from horibot_design.parts import gripper as gp
from horibot_design.parts import joint as j
from horibot_design.parts import links as lp
from horibot_design.parts import pi_mount as pm
from horibot_design.parts import shapes
from horibot_design.parts import shoulder as sp
from horibot_design.parts import wrist as wp
from horibot_design.values import REPO_ROOT, load_measured

Point = tuple[float, float, float]

# ---- 선 (가정과 실측) ----
PLUG = (9.58, 9.01, 4.75)  # 서보 선 플러그: 꽂는 방향 길이, 폭, 두께 (실측, docs/hardware.md)
# 가진 선의 길이는 커넥터 끝에서 끝까지다 (docs/hardware.md). 선이 플러그 뒤에서 나오는 곳 사이는 플러그 둘만큼 짧다
CABLES_MM = (200.0, 300.0, 900.0)
SPARE = 15.0  # 선마다 남겨 둘 길이: 조립 오차, 꺾이는 자리의 둥근 몫, 커넥터를 당기지 않을 여유
PLUG_X = -14.2  # 꽂은 플러그의 가운데 (서보 좌표 x)
PLUG_Z = 4.95  # 커넥터 둘의 가운데 |z|
PLUG_Y = j.PLUG_TOP  # 플러그 뒤 끝 (선이 나오는 곳)
BACK_Y = (j.WIRE_TOP + PLUG_Y) / 2  # 뒷면에 눕힌 선의 가운데
_MEASURED = load_measured()
_D405, _D405_OLD = _MEASURED.d405_usb2_cable, _MEASURED.d405_cable
assert _D405 is not None and _D405_OLD is not None
assert _D405.diameter_mm is not None and _D405.mass_g is not None
# D405 선: 얇은 USB 2 마이크로 USB 선 (잰 값: 지름 3.0, 플러그 끝에서 끝까지 1,550 mm, 선 전체 31.3 g)
D405_D = _D405.diameter_mm
D405_STOCK_MM = _D405.length_mm
# 1 m의 무게: 양쪽 플러그까지 길이로 고르게 편 값이라, 팔에 실리는 몫을 선 자체보다 무겁게 센다
D405_KG_M = _D405.mass_g / _D405.length_mm
D405_OLD_D = _D405_OLD.diameter_mm  # 쓰지 않기로 한 기본 선(USB 3, 1 m)의 지름 (잰 값, 5.12)
LAYER_GAP = 2.0  # 두 몸통 사이 층에서 선 위에 남길 틈 (0017의 움직이는 틈)
# D405 선이 굽는 반지름의 기준 (선 지름의 배수, docs/design.md의 "D405 케이블"): 테에 감기는 자리와, 감기는 쪽이
# 바뀌며 꺾이는 자리(살 위에서 테로 들어가는 곳, 자식 몸통에서 층으로 내려오는 곳)
WRAP_RATIO = 8.0
FLEX_RATIO = 4.0
# 링크의 납작한 면에서 D405 선을 잡는 자리: 관절 축에서 관 쪽으로 (살 위를 지나 테로 들어가는 선이 이 길이만큼
# 풀려 있어 완만하게 굽는다)
LINK_HOLD_R = 50.0
HEEL_RISE = 18.0  # 링크 발의 끝벽을 타고 올라가 잡히는 높이 (링크를 그릴 때 확정한다)
# 관절마다 D405 선에 더 두는 길이: 멈춤 각에서도 선이 팽팽해지지 않는다. 손목 1에서는 두 관절의 선이 같은 쪽으로
# 감길 때 목 앞면 위에서 되돌아 굽는데, 팽팽하면 그 반지름이 작아진다 (d405_wrist1_turn)
D405_SPARE = 8.0
# 무게: 20 cm 서보 선이 3.5 g이다 (실측). 플러그 하나를 0.45 g으로 어림하면 선은 1 m에 14.4 g이다
SERVO_WIRE_KG_M = (3.5 - 2 * 0.45) / (200.0 - 2 * PLUG[0])
PLUG_KG = 0.45e-3


def length(points: list[Point]) -> float:
    """꺾은선의 길이 [mm]."""
    return sum(math.dist(a, b) for a, b in itertools.pairwise(points))


def usable(cable_mm: float) -> float:
    """플러그 뒤에서 플러그 뒤까지 쓸 수 있는 선 길이."""
    return cable_mm - 2 * PLUG[0]


@dataclass(frozen=True)
class Crossing:
    """관절 하나를 넘는 선. 방위각은 부모의 서보 좌표다 (살이 180°). 들어가는 자리는 범위 가운데에서의 값이다."""

    name: str
    drum_r: float  # 선이 감기는 면의 반지름 (출력 원판의 테. J1은 베이스 몸통의 띠)
    exit_r: float  # 부모에서 나가는 자리
    exit_az: float
    entry_r: float  # 자식으로 들어가는 자리
    entry_az: float
    rise: float  # 두 자리의 축 방향 차이
    extra: float = 0.0  # 감기는 면 밖에서 늘 드는 길이 (J1: 띠에서 귀 위 누르개까지)
    stop_deg: float = j.STOP_DEG

    def length(self, q_deg: float, wire_d: float = j.WIRE_T) -> float:
        """관절 각 q에서 두 자리 사이에 필요한 선 길이. 선의 가운데가 감기는 면에서 반 두께만큼 뜬다."""
        r = self.drum_r + wire_d / 2
        re, ra = max(self.exit_r, r), max(self.entry_r, r)
        delta = abs(math.radians(self.entry_az + q_deg - self.exit_az))
        wrapped = delta - math.acos(r / re) - math.acos(r / ra)
        if wrapped > 0:
            plane = math.sqrt(re * re - r * r) + r * wrapped + math.sqrt(ra * ra - r * r)
        else:  # 감기지 않고 곧게 간다
            plane = math.sqrt(max(re * re + ra * ra - 2 * re * ra * math.cos(delta), 0.0))
        return math.hypot(plane, self.rise) + self.extra

    def longest(self, wire_d: float = j.WIRE_T) -> float:
        return max(self.length(s * self.stop_deg, wire_d) for s in (1, -1))

    def slack(self, q_deg: float = 0.0, wire_d: float = j.WIRE_T) -> float:
        """가장 길 때에 맞춘 선이 관절 각 q에서 남는 길이 (느슨한 고리)."""
        return self.longest(wire_d) - self.length(q_deg, wire_d)


Flat = tuple[float, float]


def around(hull: Polygon, a: Flat, b: Flat) -> list[Flat]:
    """볼록한 둘레 hull 밖의 두 점을 잇는 가장 짧은 길 (둘레를 뚫지 않는다)."""
    if LineString([a, b]).intersection(hull).length < 1e-6:
        return [a, b]
    tent = MultiPoint([*hull.exterior.coords, a, b]).convex_hull
    ring = [(float(u), float(v)) for u, v in shapely.get_coordinates(tent)][:-1]
    at = [min(range(len(ring)), key=lambda k, p=p: math.dist(ring[k], p)) for p in (a, b)]
    if any(math.dist(ring[k], p) > 1e-6 for k, p in zip(at, (a, b), strict=True)):
        return [a, b]  # 한 점이 다른 점과 둘레가 만든 볼록한 테 안에 있다: 곧게 보인다
    i, k = at
    one = [ring[(i + n) % len(ring)] for n in range((k - i) % len(ring) + 1)]
    other = [ring[(i - n) % len(ring)] for n in range((i - k) % len(ring) + 1)]
    return min(one, other, key=lambda c: sum(math.dist(p, q) for p, q in itertools.pairwise(c)))


@dataclass(frozen=True)
class OverBody(Crossing):
    """자식 몸통의 겉으로 도는 선 (0031의 손목 관절). 테에 감기지 않고 자식 몸통의 단면 둘레를 돈다.

    자리는 자식 몸통에서 본 (u, v)다: u = y - AX_Y(자식의 앞이 +), v = z. 높이 h는 자식의 발 바닥에서 잰다.
    face는 선이 자식 몸통에서 나오는 자리, start는 거기서 나온 방향으로 곧게 간 끝이다 (그 사이는 몸통에 붙어
    같이 돈다). hull은 선이 도는 높이에서 자식 몸통의 볼록한 둘레다. flip이면 자식을 반 바퀴 돌려 단 관절이다 (J4).
    부모에서 나가는 자리(exit_r, exit_az)는 Crossing과 같다. drum_r은 둘레를 고르게 편 반지름이다 (표에만 쓴다).

    mirror는 자식을 그린 좌표가 부모의 좌표와 거울상인지다. 손목 몸통은 부모 좌표로 옮길 때 z가 뒤집힌다
    (parts/wrist.py의 as_child). J6의 도구는 부모(손목 2)의 서보 좌표에 바로 그려서 뒤집히지 않는다: (u, v) = (x, z).
    """

    face: Flat = (0.0, 0.0)
    start: Flat = (0.0, 0.0)
    h: float = 0.0
    hull: tuple[Flat, ...] = ()
    flip: bool = False
    mirror: bool = True

    def parent_at(self, q_deg: float, r: float | None = None, az: float | None = None) -> Flat:
        """부모에 붙은 점(반지름, 방위각. 기본은 선이 나가는 자리)이 관절 각 q에서 자식 몸통에서 보이는 자리."""
        r = self.exit_r if r is None else r
        a = math.radians((self.exit_az if az is None else az) - q_deg)
        u, v = r * math.cos(a), r * math.sin(a) * (-1.0 if self.mirror else 1.0)
        return (-u, -v) if self.flip else (u, v)

    def to_parent(self, uv: np.ndarray, q_deg: float) -> np.ndarray:
        """자식 몸통에서 본 점들 (u, v)를 관절 각 q에서 부모의 (x, z)로 옮긴다 (parent_at의 반대)."""
        sign = -1.0 if self.flip else 1.0
        u, v = sign * uv[:, 0], sign * uv[:, 1] * (-1.0 if self.mirror else 1.0)
        a = math.radians(q_deg)
        return np.column_stack(
            (u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a))
        )

    def outline(self, off: float) -> Polygon:
        """선의 가운데가 도는 둘레: 몸통의 둘레에서 off만큼 띄운 것."""
        grown = Polygon(self.hull).buffer(off, quad_segs=4)
        assert isinstance(grown, Polygon)
        return grown

    def path(self, q_deg: float, off: float = j.WIRE_T / 2) -> list[Flat]:
        """관절 각 q에서 start부터 부모의 나가는 자리까지 몸통 둘레를 도는 가장 짧은 길 (축에서 본 모습)."""
        return around(self.outline(off), self.start, self.parent_at(q_deg))

    def length(self, q_deg: float, wire_d: float = j.WIRE_T) -> float:
        plane = sum(math.dist(a, b) for a, b in itertools.pairwise(self.path(q_deg, wire_d / 2)))
        return math.hypot(plane, self.rise) + self.extra


def j5_in_layer() -> Crossing:
    """J5를 두 몸통 사이 층에서 테에 감아 넘기던 길 (2026-11-17 첫 시험의 길. 지금은 손목 2의 겉으로 돈다, over_wrist2).

    손목 1 앞벽의 가운데 홈에서 나와 테에 감기고, 손목 2의 뒷덮개 쪽 모서리(앞 관절 원판 가장자리와 덮개 사이)로
    들어간다. 그 시험의 작업 안내(guide/cables.py)가 쓴다.
    """
    r5, a5 = _az(j.BACK_IN + 1.5 - wp.AX_Y, wp.SIDE_LANE)
    rise = j.ATOP + 1.5 - j.FRONT
    return Crossing("J5", j.R_DRUM, -(wp.X_FOOT + 1.2), 180.0, r5, a5, rise)


def _az(x: float, z: float) -> tuple[float, float]:
    """(x, z) → (반지름, 방위각 [°])."""
    return math.hypot(x, z), math.degrees(math.atan2(z, x)) % 360.0


WRAP_OFF = (
    j.WIRE_T / 2 + 0.5
)  # 몸통 둘레를 도는 선의 가운데가 몸통 겉에서 뜬 거리 (선 반 두께 + 0.5)


def over_wrist2() -> OverBody:
    """J5: 손목 1 앞벽의 옆 홈(+z)에서 나와 손목 2의 겉을 돌아 뒷덮개의 창으로 들어가는 선 (parts/wrist.py).

    부모에서 나가는 자리는 가운데 홈이 아니라 옆 홈이다: 선이 홈에서 곧게 올라오는 자리가 축에서 멀어서, 영점 핀
    귀가 쓸고 가는 반지름(33.4)과 더 뜬다 (strand_gap). 손목 몸통은 그대로다 (옆 홈은 이미 있다).
    """
    foot_x = wp.X_FOOT + wp.NOTCH_H / 2
    exit_r, exit_az = _az(foot_x, sum(wp.NOTCH) / 2)
    out = wp.wrist2_wire()
    (x0, y0, z0), (x1, y1, _z1) = out[0], out[1]
    assert abs(x1 - x0) < 1e-9  # 덮개 밖에서는 축에서 멀어지는 쪽으로 곧게 간다
    start, face = (y0 - wp.AX_Y, z0), (y1 - wp.AX_Y, z0)
    h = x0 - wp.X_FOOT
    side = j.NECK_HW + 2.0  # 뒷덮개의 테
    back, skirt = j.BACK_OUT - wp.AX_Y, j.BACK_END + j.COVER_SKIRT - wp.AX_Y
    front = j.FRONT - wp.AX_Y
    hull = (
        (back, -side),
        (skirt, -side),
        (front, -j.NECK_HW),
        (front, j.NECK_HW),
        (skirt, side),
        (back, side),
    )
    entry_r, entry_az = _az(start[0], -start[1])  # 범위 가운데에서 부모가 보는 자리
    even = Polygon(hull).length / (2 * math.pi)
    rise = j.ATOP + h - j.FRONT
    return OverBody(
        "J5", even, exit_r, exit_az, entry_r, entry_az, rise, 0.0, j.STOP_DEG, face, start, h, hull
    )


def crossings() -> dict[str, Crossing]:
    """관절마다 서보 선이 넘는 자리."""
    out: dict[str, Crossing] = {}
    win = sum(j.WIN_X) / 2  # 링크의 선 창 가운데
    rise = j.ATOP + 1.5 - j.FRONT  # 앞면에서 자식 발 바닥 조금 위까지
    slot_z = sum(lp.FOOT_SLOT_Z) / 2

    def foot_entry(foot: lp.Foot) -> tuple[float, float]:
        return _az(-(foot.hx - lp.WALL / 2), slot_z)  # 발 끝벽 밑의 구멍

    # J1: 몸통의 띠에 감긴다. 띠에서 J1 몸통 귀 위 누르개까지는 늘 드는 길이다 (돌림판과 귀를 넘어 올라간다)
    ear_r, _ = _az(*bp.EAR_CLAMP)
    up = (bp.ATOP + j.EAR_T) - (bp.FRONT - bp.BAND_H / 2)
    out["J1"] = Crossing(
        "J1", bp.R_CORE, bp.R_CORE, 180.0, bp.R_CORE, 180.0, 0.0, up + (bp.R_CORE - ear_r)
    )
    # J2: J1 몸통 왼쪽 면(어깨 앞면)의 바닥판 띠에 단 누르개에서 살 위로 올라온다
    r2, a2 = foot_entry(lp.SHOULDER_FOOT)
    sh_rise = sp.ATOP + 1.5 - sp.FRONT
    out["J2"] = Crossing("J2", sp.R_DRUM, STRIP_R, 180.0, r2, a2, sh_rise)
    r3, a3 = foot_entry(lp.STS_FOOT)
    out["J3"] = Crossing("J3", j.R_DRUM, -win, 180.0, r3, a3, rise)
    # J4: 손목 1은 반 바퀴 돌려 달아서 그 앞벽의 옆 홈이 살 쪽에 온다
    r4, a4 = _az(-(j.NECK_FRONT_IN + 1.2 - wp.AX_Y), wp.SIDE_LANE)
    out["J4"] = Crossing("J4", j.R_DRUM, -win, 180.0, r4, a4, rise)
    # J5: 손목 2의 겉을 돌아 뒷덮개의 창(발 위 13 mm)으로 들어온다
    out["J5"] = over_wrist2()
    # J6: 손목 2 앞벽의 옆 홈(+z)에서 나와 그리퍼 몸통의 겉을 돌아, 눕힌 끝벽의 주머니로 들어간다
    out["J6"] = over_gripper()
    return out


def j6_in_layer() -> Crossing:
    """J6를 플랜지 원판의 테에 감아 넘기던 길 (2026-11-19에 그리퍼 몸통의 겉으로 바꿨다, over_gripper). 견줄 때만 쓴다.

    손목 2 앞벽의 가운데 홈에서 나와 테에 감기고, 그리퍼 몸통의 판을 튼 자리(플랜지 면 위 2 mm, 영점 핀 귀의 바로
    위)로 들어갔다.
    """
    r6, a6 = _az(-fp.ADAPTER_R, 0.0)
    return Crossing("J6", j.R_DRUM, -(wp.X_FOOT + 1.2), 180.0, r6, a6, 2.0)


# J1 몸통 왼쪽 면에서 J3로 가는 선이 누르개 밑을 지나는 높이 (책상에서): 누르개 나사 머리의 바로 위 줄이다
STRIP_LANE = bp.STRIP_SCREW_UP + 2.85 + 0.25 + 0.8 + j.WIRE_W / 2
# 그 선이 선 창 밑에서 위로 꺾여 살로 올라가기 시작하는 자리: 어깨 축에서의 거리 (J2를 넘는 선이 나가는 자리)
STRIP_R = bp.SHOULDER_H - STRIP_LANE


# ------------------------------------------------------------------------------------------------
# 몸통 속 길 (꺾은선)


def _plug(side: int) -> list[Point]:
    """커넥터에서 뒷면에 눕기까지 (side는 꽂는 커넥터의 z 쪽)."""
    return [(PLUG_X, PLUG_Y, side * PLUG_Z), (PLUG_X - 3.3, BACK_Y, side * PLUG_Z)]


def wrist_out(side: bool = False) -> list[Point]:
    """손목 몸통: 커넥터 → 서보 먼 끝 밑(앞 관절 원판 위의 틈) → 앞벽 가운데 홈. side면 +z 쪽 옆 홈으로 곧게 나간다 (손목 1)."""
    xg = (wp.X_FOOT - j.FAR) / 2  # 서보 먼 끝과 발 바닥 사이 틈의 가운데
    lane = wp.SIDE_LANE
    run: list[Point] = [
        *_plug(1),
        (-33.5, BACK_Y, lane),
        (xg, j.L1 - 2.0, lane),
        (xg, j.L0, lane),
    ]
    if side:
        return [*run, (xg, j.FRONT, lane)]
    return [
        *run,
        (xg, 12.0, lane),  # 혼 볼트 머리를 지난 뒤 가운데로 온다
        (xg, j.NECK_FRONT_IN - 1.5, 0.0),
        (xg, j.FRONT, 0.0),
    ]


def wrist_in(front: bool) -> list[Point]:
    """손목 몸통으로 들어오는 선 → 커넥터. front면 앞벽 옆 홈(손목 1), 아니면 뒷덮개의 창(손목 2: 덮개 밖 6 mm부터)."""
    xg = (wp.X_FOOT - j.FAR) / 2
    lane = -wp.SIDE_LANE
    if not front:
        return wp.wrist2_wire()
    return [
        (wp.X_FOOT - 0.8, j.NECK_FRONT_IN - 1.0, lane),
        (xg, j.NECK_FRONT_IN - 4.0, lane),
        (xg, j.L0, lane),
        (xg, j.L1 - 2.0, lane),
        (-33.5, BACK_Y, lane),
        *_plug(-1)[::-1],
    ]


def _far_gap() -> float:
    """링크 끝 집: 서보 먼 끝과 목 끝 벽 사이 틈의 가운데 (선이 뒷면에서 관 쪽으로 넘어가는 자리)."""
    return (-j.FAR + lp.NECK_END + lp.WALL) / 2


def link_out() -> list[Point]:
    """링크 끝 집: 커넥터 → 서보 먼 끝을 돌아 → 앞면의 선 창."""
    xf, win = _far_gap(), sum(j.WIN_X) / 2
    return [
        *_plug(1),
        (-33.5, BACK_Y, 3.0),
        (xf, j.L1 - 2.5, 3.0),
        (xf, j.LABEL + 4.0, 0.0),
        (win, j.NECK_FRONT_IN - 1.0, 0.0),
        (win, j.FRONT, 0.0),
    ]


def link_in(name: str) -> list[Point]:
    """링크: 발 끝벽 밑의 구멍 → 발 바닥의 긴 틈 → 관 속 → 끝 집의 서보 먼 끝을 돌아 → 커넥터."""
    span, tube_r, foot = lp.LINKS[name]
    xa, xf = -span, _far_gap()
    yc = j.FRONT - (tube_r - lp.EMBED)  # 관 가운데
    z = sum(lp.FOOT_SLOT_Z) / 2
    reach = lp.slot_reach(foot)
    return [
        (xa - foot.hx, j.FRONT - 1.3, z),
        (xa - reach - 2.0, j.FRONT - 1.3, z),  # 긴 틈을 따라 발 속으로
        (xa - reach + 6.0, j.FRONT - lp.WALL - 3.0, z),
        (xa + foot.hx, yc, 0.0),
        (lp.NECK_END - 4.0, yc, 0.0),
        (xf, j.LABEL + 2.0, -3.0),
        (xf, j.L1 - 2.5, -3.0),
        (-33.5, BACK_Y, -3.0),
        *_plug(-1)[::-1],
    ]


def core_in() -> list[Point]:
    """베이스 몸통 속: J1 서보 커넥터(어댑터에서 온 선을 꽂는 쪽) → 뒷면에 눕혀 → 몸통 뒤 아래의 선 구멍."""
    y_hole = bp.Y_FLOOR + bp.WIRE_EXIT[1] / 2
    return [*_plug(1), (-j.FAR, BACK_Y, 0.0), (-bp.R_CORE - 1.0, y_hole, 0.0)]


def adapter_leads() -> dict[str, float]:
    """서보 어댑터(몸통 바로 뒤 가운데, parts/pi_mount.py)의 단자에서 몸통까지 가는 길이 [mm].

    플러그 위로 곧게 올라와 반 바퀴 도는 고리, 선 창으로 내려가 책상 뒤에 늘어진 고리(설계 반지름), 다시 올라와
    몸통으로 가는 굽이까지 넣은 길이다 (pi_mount.servo_leads). 남는 길이는 창 밑의 고리를 더 크게 한다.
    """
    return {name: length(points) for name, points in pm.servo_leads().items()}


def core_run() -> list[Point]:
    """베이스 몸통: J1 서보 커넥터 → 몸통 뒤 아래의 선 구멍 → 몸통 밖을 따라 띠 밑의 누르개까지."""
    az = math.radians(bp.WIRE_AZ)
    y_hole = bp.Y_FLOOR + bp.WIRE_EXIT[1] / 2
    clamp = (
        bp.R_CORE * math.cos(az),
        bp.FRONT - bp.BAND_H - bp.CLAMP_DROP,
        bp.R_CORE * math.sin(az),
    )
    return [
        *_plug(
            -1
        ),  # 누르개가 있는 왼쪽(-z)의 커넥터. 오른쪽 커넥터에는 어댑터에서 온 선을 꽂는다 (core_in)
        (-j.FAR, BACK_Y, 0.0),
        (-bp.R_CORE - 1.0, y_hole, 0.0),
        (-bp.R_CORE - 1.0, y_hole + 12.0, 0.0),
        clamp,
    ]


# J1 몸통의 길 (어깨 좌표: x 위, y 왼쪽, z 뒤). 귀 위 누르개에서 목 뒷벽 밑을 따라 왼쪽으로 가 뒤 왼쪽 모서리를 돌고,
# 왼쪽 면의 누르개(parts/wire_clamps.py)를 지나 선 창 밑까지 간다. 선 둘은 왼쪽 면에서 위아래로 나란히 간다
def j1_strip() -> list[Point]:
    cx, cz = bp.EAR_CLAMP
    x = bp.NECK_X + j.EAR_T + j.WIRE_W / 2  # 귀 윗면에 선 폭의 반만큼 선 가운데
    lane = STRIP_LANE - bp.SHOULDER_H  # 왼쪽 면에서 선이 가는 높이
    return [
        (bp.NECK_X + j.EAR_T + 1.0, sp.J1_AXIS_Y - cz, -cx),
        (x, sp.J1_AXIS_Y - cz, sp.NECK_HW + 1.0),  # 목 뒷벽 밑
        (x, sp.FRONT + 1.0, sp.NECK_HW + 1.0),  # 뒤 왼쪽 모서리
        (lane, sp.FRONT + 1.0, -bp.STRIP_SCREW_X),  # 왼쪽 면의 누르개
        (lane, sp.FRONT + 1.0, 0.0),  # 선 창 밑
    ]


def j1_into_shoulder() -> list[Point]:
    """왼쪽 면의 누르개 → 선 창 → 어깨 서보 앞의 빈자리 → 서보 옆 틈 → 옆면 커넥터 (뒤쪽 것)."""
    win = sum(sp.WIN_X) / 2
    side = (sp.HW + sp.NECK_IN) / 2  # 서보 옆면과 목 안쪽 벽 사이 틈의 가운데
    cx, cy = sum(sp.CONN_X) / 2, sum(sp.CONN_Y) / 2
    above_pad = sp.PAD_X[1] + 4.0
    return [
        (win, sp.FRONT + 1.0, -sp.WIN_Z - 6.0),  # 선 창 높이로 올라와 뒤쪽에서 창으로 꺾여 든다
        (win, sp.FRONT + 1.0, 0.0),
        (win, sp.NECK_FRONT_IN - 4.0, 0.0),
        (above_pad, sp.NECK_FRONT_IN - 8.0, 8.0),  # 턱 위로 올라온다
        (above_pad, sp.HT + 6.0, side),
        (above_pad, cy, side),
        (cx, cy, side),
        (cx, cy, sp.HW + sp.PLUG_OUT),
    ]


def gripper_tail() -> list[Point]:
    """그리퍼: 눕힌 끝벽의 주머니 → 턱 → 서보 뒷면 커넥터 (도구 좌표를 J6의 서보 좌표로: 플랜지 면이 ATOP)."""
    return [(x, j.ATOP + h, z) for x, h, z in gp.wire_tail()]


# ------------------------------------------------------------------------------------------------
# 선마다의 길이


@dataclass(frozen=True)
class Wire:
    name: str
    parts: tuple[tuple[str, float], ...]  # (구간, 길이)

    @property
    def need(self) -> float:
        return sum(v for _, v in self.parts)

    @property
    def cable(self) -> float:
        """이 길이에 SPARE를 더해도 닿는 가장 짧은 선."""
        for c in CABLES_MM:
            if usable(c) >= self.need + SPARE:
                return c
        raise ValueError(f"{self.name}: 가진 선으로 닿지 않는다 ({self.need:.0f} mm)")

    @property
    def left(self) -> float:
        return usable(self.cable) - self.need


def wires() -> list[Wire]:
    """서보 선 일곱 가닥 (0016의 두 줄: 어댑터 → J1 → J2, 어댑터 → J3 → J4 → J5 → J6 → 그리퍼).

    어댑터는 몸통 바로 뒤 가운데에 있다 (0038). 어댑터에서 몸통까지는 플러그 위의 고리와 선 창 밑의 고리(설계 반지름)를
    넣어 세고, 남는 길이는 창 밑의 고리를 더 크게 한다. J1 → J2 선의 남는 길이도 같은 창으로 내린다.
    """
    lead = adapter_leads()
    x = crossings()
    over = {k: c.longest() for k, c in x.items()}
    for k in (
        "J2",
        "J3",
    ):  # 테에 감는 길과 자식 겉으로 도는 길 가운데 긴 쪽 (어느 길을 골라도 닿는다)
        over[k] = max(over[k], over_link(k).longest())
    strip = length(j1_strip())
    return [
        Wire(
            "어댑터 → J1",
            (
                ("어댑터 ~ 몸통의 선 구멍 (고리 둘)", lead["어댑터 → J1"]),
                ("베이스 몸통 속", length(core_in())),
            ),
        ),
        Wire(
            "J1 → J2",
            (
                ("베이스 몸통", length(core_run())),
                ("J1 넘기", over["J1"]),
                ("J1 몸통 겉", strip),
                ("J1 몸통 속", length(j1_into_shoulder())),
            ),
        ),
        Wire(
            "어댑터 → J3",
            (
                ("어댑터 ~ 띠 밑 누르개 (고리 둘)", lead["어댑터 → 띠 밑 누르개"]),
                ("J1 넘기", over["J1"]),
                ("J1 몸통 겉", strip),
                ("J2 넘기", over["J2"]),
                ("위팔 속", length(link_in("upper_arm"))),
            ),
        ),
        Wire(
            "J3 → J4",
            (
                ("위팔 끝 집", length(link_out())),
                ("J3 넘기", over["J3"]),
                ("아래팔 속", length(link_in("forearm"))),
            ),
        ),
        Wire(
            "J4 → J5",
            (
                ("아래팔 끝 집", length(link_out())),
                ("J4 넘기", over["J4"]),
                ("손목 1 속", length(wrist_in(front=True))),
            ),
        ),
        Wire(
            "J5 → J6",
            (
                ("손목 1 속", length(wrist_out(side=True))),
                ("J5 넘기", over["J5"]),
                ("손목 2 속", length(wrist_in(front=False))),
            ),
        ),
        Wire(
            "J6 → 그리퍼",
            (
                ("손목 2 속", length(wrist_out(side=True))),
                ("J6 넘기", over["J6"]),
                ("그리퍼", length(gripper_tail())),
            ),
        ),
    ]


# ------------------------------------------------------------------------------------------------
# 살 위 통로와 D405 선


def corridor(
    drum_r: float, post_r: float, q_deg: float, ear_hw: float = j.EAR_HW
) -> tuple[float, float]:
    """관절 각 q에서 살 가운데 선(180°)과 (멈춤 기둥, 귀의 옆면) 사이 거리 [mm]. 귀는 테의 면에서 잰다.

    선은 이 폭 안에서 살을 넘는다. 기둥은 살 윗면부터 테 밑까지, 귀(반폭 ear_hw)는 테 높이를 지나간다.
    """
    d = math.radians(180.0 - abs(q_deg))
    post = post_r * math.sin(d) - j.BOSS_R
    ear = drum_r * math.sin(d) - ear_hw * math.cos(d)
    return post, ear


def exit_to_ear(z_exit: float, q_deg: float) -> float:
    """손목 몸통 앞벽의 홈(살 가운데에서 z_exit)에서 나와 팽팽히 감긴 선의 가운데와 멈춤 귀 끝 사이 [mm].

    귀가 홈과 같은 쪽으로 다가온 관절 각(q > 0)에서 잰다. 이때 선은 귀의 반대쪽으로 감겨 있다.
    """
    r = j.R_DRUM + j.WIRE_T / 2
    ex, ez = wp.X_FOOT + 1.2, z_exit
    r_e, az_e = math.hypot(ex, ez), math.atan2(ez, ex)
    az_t = az_e + math.acos(r / r_e)  # 선이 테에 닿는 곳
    tx, tz = r * math.cos(az_t), r * math.sin(az_t)
    q = math.radians(q_deg)
    cx, cz = j.R_POST * math.cos(q), j.R_POST * math.sin(q)  # 귀 끝의 둥근 자리 (반지름 EAR_HW)
    dx, dz = tx - ex, tz - ez
    t = max(0.0, min(1.0, ((cx - ex) * dx + (cz - ez) * dz) / (dx * dx + dz * dz)))
    return math.hypot(ex + t * dx - cx, ez + t * dz - cz) - j.EAR_HW


def layer_height() -> float:
    """부모의 앞면과 자식의 발 바닥 사이 층의 높이 (선이 감기는 테의 둘레)."""
    return j.ATOP - j.FRONT


def d405_max_diameter() -> float:
    """두 몸통 사이 층에 감길 수 있는 선의 지름 한도 (위에 LAYER_GAP을 남긴다)."""
    return layer_height() - LAYER_GAP


def loop_radius(chord: float, arc: float) -> float:
    """두 끝 사이(chord)에 길이 arc인 선이 둥근 호 하나로 놓일 때의 반지름. 호가 가장 완만한 모양이다."""
    if arc <= chord:
        return math.inf
    lo, hi = (
        arc / (2 * math.pi),
        1e6,
    )  # 2R·sin(arc / 2R) = chord. 반지름이 클수록 호가 펴져 현이 길다
    for _ in range(80):
        mid = (lo + hi) / 2
        if 2 * mid * math.sin(arc / (2 * mid)) < chord:
            lo = mid
        else:
            hi = mid
    return hi


# D405 선은 서보 선 위에 겹쳐 감긴다: 선의 가운데가 테에서 (서보 선 두께 + 반지름)만큼 뜬다.
# Crossing.length는 가운데가 wire_d / 2만큼 뜬다고 보므로, 그 값이 되는 두께를 넘긴다
D405_OVER = 2 * j.WIRE_T + D405_D


def d405_crossings() -> dict[str, Crossing]:
    """관절마다 D405 선이 넘는 자리. 방위각은 서보 선과 같다 (부모는 살 쪽, 자식은 멈춤 귀의 맞은편).

    - J5: 자식(손목 2)은 뒷덮개 가운데의 클립에서 층으로 내려온다 (parts/camera_mount.py의 wire_run). 부모(손목 1)는
      목 앞면이 짧아 선을 잡지 않는다: 선이 목 앞면 위에서 그대로 J4의 층으로 넘어간다. 길이는 목 앞면의
      가운데를 경계로 나눠 센다.
    - J4: 자식은 손목 1의 목 앞면(위와 같은 선), 부모는 아래팔의 납작한 면.
    - J3, J2: 자식은 링크 발의 끝벽을 타고 올라가 잡히고, 부모는 링크의 납작한 면(J2는 J1 몸통 왼쪽 면의 누르개).
    - J1: 서보 선과 같은 띠에 나란히 감긴다 (겹치지 않는다).
    """
    x = crossings()
    lift = j.WIRE_T + D405_D / 2  # 서보 선 위에 놓인 선의 가운데 높이
    neck_mid = (j.R_DRUM - wp.X_FOOT) / 2  # 손목 1 목 앞면의 가운데: J5 축에서
    clip_r = wp.AX_Y - cmt.LEAD_Y  # 손목 2 뒷덮개의 클립: J5 축에서
    clip_rise = (j.ATOP + cmt.RUN_X - wp.X_FOOT) - (j.FRONT + lift)
    top_r = j.FRONT - wp.AX_Y + lift  # 손목 1 목 앞면 위의 선: J4 축에서
    heel_u, heel_f = lp.SHOULDER_FOOT.hx + D405_D, lp.STS_FOOT.hx + D405_D
    return {
        "J1": x["J1"],
        "J2": Crossing("J2", sp.R_DRUM, STRIP_R, 180.0, heel_u, 180.0, HEEL_RISE),
        "J3": Crossing("J3", j.R_DRUM, LINK_HOLD_R, 180.0, heel_f, 180.0, HEEL_RISE),
        "J4": Crossing("J4", j.R_DRUM, LINK_HOLD_R, 180.0, top_r, 180.0, -wp.X_FOOT - neck_mid),
        "J5": Crossing("J5", j.R_DRUM, neck_mid, 180.0, clip_r, 180.0, clip_rise),
    }


def _d405_wire_d(name: str) -> float:
    """Crossing.length에 넘길 두께: J1은 띠에 바로 놓이고, 나머지는 서보 선 위에 겹친다."""
    return D405_D if name == "J1" else D405_OVER


def d405_wrap_radius(name: str) -> float:
    """D405 선의 가운데가 감기는 반지름 [mm]."""
    return d405_crossings()[name].drum_r + _d405_wire_d(name) / 2


def d405_lead_radius(name: str) -> float:
    """부모에서 살 위를 지나 테로 들어가는 선이 굽는 반지름 [mm].

    선이 잡힌 자리(축에서 exit_r)에서 축을 보고 오다가, 감기는 쪽으로 둥글게 꺾여 테에 닿는다. 그 호의 반지름은
    (exit_r² - r²) / 2r이다 (r은 감기는 반지름). 잡힌 자리가 멀수록 완만하다.
    """
    c, r = d405_crossings()[name], d405_wrap_radius(name)
    return (c.exit_r**2 - r**2) / (2 * r)


def d405_child_lead(name: str) -> float | None:
    """자식 몸통에서 잡힌 자리부터 층까지 내려오는 길이 [mm]: 선이 감기는 쪽으로 꺾이는 반지름이 이쯤이다.

    손목 1(J4의 자식)은 선을 잡지 않으므로 없다.
    """
    rise = d405_crossings()[name].rise
    return None if name in ("J1", "J4") else rise


def d405_wrist1_gap() -> float:
    """손목 1의 목 앞면 위에서, J5의 테에 감긴 선과 J4의 테에 감긴 선이 가장 가까운 두 접선 사이 [mm].

    두 관절의 선이 반대쪽으로 감기면 선이 이 사이를 비스듬히 건너고(완만하다), 같은 쪽으로 감기면 되돌아 굽는다.
    되돌아 굽는 반지름은 선이 팽팽할 때 이 거리의 절반쯤에서 시작하고, 남는 길이가 있으면 커진다.
    """
    r = d405_wrap_radius("J5")
    return (-wp.X_FOOT + layer_height() / 2) - r


def d405_ear_gap(drum_r: float, ear_hw: float, q_deg: float = j.STOP_DEG) -> float:
    """멈춤 각에서, 살 가운데를 넘는 D405 선의 옆과 멈춤 귀의 옆면 사이 [mm]. 감기는 반지름에서 잰다."""
    r = drum_r + j.WIRE_T + D405_D / 2
    d = math.radians(180.0 - abs(q_deg))
    return r * math.sin(d) - ear_hw * math.cos(d) - D405_D / 2


def d405_path() -> list[tuple[str, float]]:
    """D405 선이 카메라의 플러그에서 베이스의 띠 밑 누르개까지 가는 길 (관절은 가장 길 때)."""
    x = d405_crossings()
    over = {k: c.longest(_d405_wire_d(k)) + D405_SPARE for k, c in x.items()}
    span_u, _, foot_u = lp.LINKS["upper_arm"]
    span_f, _, foot_f = lp.LINKS["forearm"]
    return [
        ("손목 2 겉", length(cmt.wire_run_layer())),
        ("J5 넘기", over["J5"]),
        ("J4 넘기", over["J4"]),
        ("아래팔 겉", span_f - LINK_HOLD_R + foot_f.hx + D405_D),
        ("J3 넘기", over["J3"]),
        ("위팔 겉", span_u - LINK_HOLD_R + foot_u.hx + D405_D),
        ("J2 넘기", over["J2"]),
        ("J1 몸통 겉", length(j1_strip())),
        ("J1 넘기", over["J1"]),
    ]


def wire_masses() -> dict[str, float]:
    """팔 전체 모델(studies/ur_arm.py)에 넣을 선의 무게 [kg]: 위팔과 아래팔은 (가운데, 끝 집), 손목 몸통 둘.

    서보 선은 고른 선의 길이 전체(남는 길이는 그 선이 지나는 관이나 몸통 속에 접어 둔다)와 플러그, D405 선은
    관절 밖 길(d405_outer_path)의 길이다 (1 m의 무게는 플러그까지 고르게 편 값). J6 → 그리퍼 선은 그리퍼의 무게에 들어 있다.
    J2보다 아래(J1 몸통, 베이스)의 선은 넣지 않는다.
    """
    by = {w.name: w for w in wires()}

    def mm(name: str, *keys: str) -> float:
        parts = dict(by[name].parts)
        return sum(parts[k] for k in keys)

    def servo(length_mm: float, plugs: int) -> float:
        return length_mm * 1e-3 * SERVO_WIRE_KG_M + plugs * PLUG_KG

    d = dict(d405_outer_path())

    def cam(length_mm: float) -> float:
        return length_mm * 1e-3 * D405_KG_M

    to_j3, j34, j45, j56 = "어댑터 → J3", "J3 → J4", "J4 → J5", "J5 → J6"
    lead = d["플러그 ~ 카메라 쪽 잡는 자리"]
    # D405 선: 고리는 양 끝의 몸통이 반씩 든다고 본다. J4·J5 고리는 손목 2와 아래팔 끝이, J1·J2 고리는 위팔과 베이스가 든다
    # J3 → J4 선의 남는 길이는 위팔 관 가운데에 접어 둔다 (2026-11-22, 0031): 위팔 끝 집 쪽에 두면 주 작업 영역의
    # 한 칸(반지름 30 cm, 높이 2 cm)에서 J2가 정격의 0.8배를 넘는다
    return {
        "upper_mid": servo(mm(to_j3, "위팔 속") + mm(to_j3, "J2 넘기") / 2 + by[j34].left, 1)
        + cam(d["위팔 겉"] + (d["J1·J2 고리"] + d["J3 고리"]) / 2),
        "upper_end": servo(mm(j34, "위팔 끝 집"), 1),
        "fore_mid": servo(mm(j34, "J3 넘기", "아래팔 속"), 1)
        + cam(d["아래팔 겉"] + d["J3 고리"] / 2),
        "fore_end": servo(mm(j45, "아래팔 끝 집"), 1) + cam(d["J4·J5 고리"] / 2),
        "wrist1": servo(mm(j45, "J4 넘기", "손목 1 속") + by[j45].left + mm(j56, "손목 1 속"), 2),
        "wrist2": servo(mm(j56, "J5 넘기", "손목 2 속") + by[j56].left, 1)
        + cam(lead + d["J4·J5 고리"] / 2),
    }


# ------------------------------------------------------------------------------------------------
# 자식 몸통 겉으로 도는 선과, 그 몸통에 붙어 같이 도는 튀어나온 것 (영점 핀 귀, 발 나사 머리, D405 받침)
#
# 선의 두 끝은 형상이 정한다: 부모의 홈에서 축과 나란히 곧게 올라오는 구간(부모에 붙어 있다)과, 자식 몸통에서
# 나와 곧게 가는 구간(자식과 같이 돈다). 그 사이는 자유로운 고리라 형상으로 정해지지 않는다. 그래서 따지는 것은 셋이다:
#   1. 부모 쪽 구간과 자식의 귀가 쓸고 가는 자리 사이 (strand_gap)
#   2. 자식 쪽 구간의 높이와 방향 (OverBody.h, face → start)
#   3. 관절 각마다, 두 구간을 잇는 길 가운데 튀어나온 것들을 피하는 길이 선 길이 안에 있는지 (clear_routes)
# 고리가 실제로 그 길로 가는지는 뽑은 뒤 돌려 봐야 안다.


@dataclass(frozen=True)
class Lump:
    """자식 몸통에 붙어 같이 도는 튀어나온 것: 축에서 본 단면 (u, v)와 높이 범위 (발 바닥에서)."""

    name: str
    area: BaseGeometry
    h0: float
    h1: float


def _box_lump(name: str, shape: Compound) -> Lump:
    """형상을 감싸는 상자 (서보 좌표의 형상 → 자식 몸통에서 본 자리). 기운 형상은 실제보다 크게 잡힌다."""
    bb = shape.bounding_box()
    area = shapely.box(bb.min.Y - wp.AX_Y, bb.min.Z, bb.max.Y - wp.AX_Y, bb.max.Z)
    return Lump(name, area, bb.min.X - wp.X_FOOT, bb.max.X - wp.X_FOOT)


@functools.cache
def wrist_lumps(post_front: bool, d405: bool) -> tuple[Lump, ...]:
    """손목 몸통이 자식일 때 같이 도는 것들. post_front면 앞 관절 원판의 멈춤 귀가 이 몸통의 앞쪽에 있다 (손목 2).

    d405면 손목 2에 단 D405 받침(조각마다, 선 받이는 높이 REST_SLICE씩 썬 상자로), 카메라, 플러그와 선 받이까지의 선,
    받침을 다는 돋움도 넣는다.
    """
    top = j.EAR_T
    heads = MultiPoint([(dy, z) for dy, z in j.RIM]).buffer(2.85)
    sg = 1.0 if post_front else -1.0
    u0, u1 = sorted((sg * j.R_STEP, sg * j.R_POST))
    post = shapely.Point(sg * j.R_POST, 0.0).buffer(j.EAR_HW)
    post = post.union(shapely.box(u0, -j.EAR_HW, u1, j.EAR_HW))
    out = [
        Lump("영점 핀 귀", Polygon(wp.ear_section(True)), 0.0, top),
        Lump("반대쪽 귀", Polygon(wp.ear_section(False)), 0.0, top),
        Lump("발 나사 머리", heads, top, top + wp.HEAD_H),
        Lump("앞 관절의 멈춤 귀", post, j.POST_TIP - j.NUT_T - j.ATOP, 0.0),
    ]
    if d405:
        for pts, half in cmt.pieces():  # 발의 뒤, 발의 앞, 팔, 카메라 뒤 판
            section = Polygon([(y - wp.AX_Y, z) for y, z in pts])
            out.append(Lump("D405 받침", section, -half - wp.X_FOOT, half - wp.X_FOOT))
        out += _rest_lumps()
        y0, y1 = wp.MOUNT_Y
        ramp = 1.1 * (wp.MOUNT_Z - 15.0)  # 돋움 밑의 비탈까지 (parts/wrist.py의 _mount_bosses)
        for x, _y in wp.mount_xy():
            boss = shapely.box(y0 - wp.AX_Y, -wp.MOUNT_Z, y1 + ramp - wp.AX_Y, -j.NECK_HW)
            out.append(
                Lump("받침 돋움", boss, x - wp.MOUNT_HW - wp.X_FOOT, x + wp.MOUNT_HW - wp.X_FOOT)
            )
        out += [
            _box_lump("D405", cmt.camera()),
            _box_lump("D405 플러그", cmt.plug()),
            _box_lump("D405 선", cmt.wire_stub()),
        ]
    return tuple(out)


def strand_points(x_in: float, z_in: float) -> list[tuple[float, float]]:
    """부모의 홈에서 곧게 올라오는 선이 축에 가장 가까이 놓일 때, 그 폭의 두 끝과 가운데의 (반지름, 방위각).

    x_in은 홈의 축 쪽 가장자리, z_in은 홈의 가운데 쪽 가장자리다 (서보 좌표). 선은 홈에서 폭이 z 방향으로 눕는다.
    """
    x = x_in - j.WIRE_T / 2
    return [_az(x, z_in + k * j.WIRE_W / 2) for k in (0, 1, 2)]


def strand_gap(strand: list[tuple[float, float]], lumps: tuple[Lump, ...], name: str) -> float:
    """부모 쪽 구간(축과 나란히 곧게 올라오는 선)의 면과, 이름이 name인 것이 쓸고 가는 반지름 사이 [mm].

    그것이 살 위를 지나는 관절 각이 범위 안에 있으면(영점 핀 귀: 핀 자세) 쓸고 가는 자리는 고리 전체다.
    """
    reach = max(
        math.hypot(u, v)
        for lump in lumps
        if lump.name == name
        for u, v in shapely.get_coordinates(lump.area)
    )
    return min(r for r, _az in strand) - j.WIRE_T / 2 - reach


@dataclass(frozen=True)
class Route:
    """관절 각 q에서 튀어나온 것들과 가장 멀리 띄운 길."""

    q: float
    gap: float  # 선의 겉과 가장 가까운 것 사이 [mm]
    near: str  # 그것의 이름
    length: float  # 그 길의 길이 [mm]
    wrap_h: float  # 자식 몸통 둘레를 도는 높이
    join_h: float  # 부모 쪽 구간으로 넘어가는 높이


def _lump_gaps(
    lumps: tuple[Lump, ...], uv: np.ndarray, h_lo: np.ndarray, h_hi: np.ndarray
) -> tuple[float, str]:
    """점들(uv, 높이 h_lo ~ h_hi로 선 것)과 가장 가까운 것 사이의 거리와 그 이름."""
    best, near = math.inf, ""
    pts = shapely.points(uv)
    for lump in lumps:
        flat = shapely.distance(lump.area, pts)
        up = np.maximum(np.maximum(lump.h0 - h_hi, h_lo - lump.h1), 0.0)
        d = float(np.min(np.hypot(flat, up)))
        if d < best:
            best, near = d, lump.name
    return best, near


def clear_route(
    c: OverBody,
    lumps: tuple[Lump, ...],
    strand: list[tuple[float, float]],
    q_deg: float,
    wraps: tuple[float, ...],
    floor: float,
    fixed: tuple[Lump, ...] = (),
    ceiling: float = 40.1,
    step: float = 2.0,
    drop: float | None = None,
) -> Route:
    """관절 각 q에서 자식 쪽 구간의 끝(start)과 부모 쪽 구간을 잇는 길 가운데 가장 멀리 띄운 것.

    길의 모양: start에서 자식 몸통의 둘레까지 가며 도는 높이(wraps 가운데 하나)로 오르내리고, 둘레를 그 높이로
    돌고, 둘레를 떠나 부모 쪽 구간까지 곧게 가며 넘어가는 높이로 오르내린다. 부모 쪽 구간은 홈(높이 floor)에서
    그 높이까지 곧게 선다. 자유로운 구간은 선이 어느 쪽으로 누울지 몰라 반폭(WIRE_W / 2)을, 부모 쪽 구간은 축
    쪽으로 반 두께를 뺀다. 넘어가는 높이는 floor + 2부터 ceiling까지 step 간격으로 찾는다 (부모 쪽 구간이 설 수 있는
    높이: 그 위를 자식 몸통이 지나가면 ceiling으로 막는다).

    fixed는 부모에 붙어 서 있는 것들이다: 단면은 부모의 (x, z), 높이는 같은 기준이다. 자식과 같이 도는 구간(자식
    쪽 구간과 자유로운 구간)을 부모의 자리로 옮겨 잰다.

    drop을 주면 둘레를 떠난 선이 도는 높이를 지키다가 부모 쪽 구간 앞 drop mm에서만 넘어가는 높이로 오르내린다
    (주지 않으면 그 곧은 구간 전체에 걸쳐 고르게 오르내린다).
    """
    flat = c.path(q_deg, WRAP_OFF)
    seg = [math.dist(a, b) for a, b in itertools.pairwise(flat)]
    n = [max(2, math.ceil(s) + 1) for s in seg]
    uv = np.concatenate(
        [np.linspace(a, b, k) for (a, b), k in zip(itertools.pairwise(flat), n, strict=True)]
    )
    part = np.concatenate([np.full(k, i) for i, k in enumerate(n)])
    frac = np.concatenate([np.linspace(0.0, 1.0, k) for k in n])
    tail = seg[-1]
    late = drop is not None and tail > drop
    # 마지막 구간에서 높이가 바뀐 몫 (0 ~ 1)
    sink = np.clip((frac * tail - (tail - drop)) / drop, 0.0, 1.0) if late and drop else frac
    posts = np.array([c.parent_at(q_deg, r, az) for r, az in strand])
    last = len(seg) - 1
    stub = np.linspace(c.face, c.start, 7)
    stub_gap, stub_near = _lump_gaps(lumps, stub, np.full(7, c.h), np.full(7, c.h))
    uv_parent = c.to_parent(uv, q_deg)
    if fixed:
        there = _lump_gaps(fixed, c.to_parent(stub, q_deg), np.full(7, c.h), np.full(7, c.h))
        stub_gap, stub_near = min((stub_gap, stub_near), there)
    best: Route | None = None
    for wrap in wraps if last > 0 else (c.h,):
        for join in np.arange(floor + 2.0, ceiling, step):
            h = np.full(len(uv), wrap)
            if last > 0:
                h = np.where(part == 0, c.h + (wrap - c.h) * frac, h)
                h = np.where(part == last, wrap + (join - wrap) * sink, h)
            else:
                h = c.h + (join - c.h) * sink
            free, name = _lump_gaps(lumps, uv, h, h)
            if fixed:
                free, name = min((free, name), _lump_gaps(fixed, uv_parent, h, h))
            free -= j.WIRE_W / 2
            lo, hi = np.full(len(posts), floor), np.full(len(posts), float(join))
            held, name2 = _lump_gaps(lumps, posts, lo, hi)
            held -= j.WIRE_T / 2
            gap, near = min((free, name), (held, name2), (stub_gap - j.WIRE_W / 2, stub_near))
            if last > 0:
                rises = [wrap - c.h] + [0.0] * (last - 1) + [float(join) - wrap]
            else:
                rises = [float(join) - c.h]
            run = sum(math.hypot(s, r) for s, r in zip(seg, rises, strict=True))
            if late and drop:
                run += tail - drop + math.hypot(drop, rises[-1]) - math.hypot(tail, rises[-1])
            total = math.dist(c.face, c.start) + run + (join - floor)
            if best is None or gap > best.gap + 1e-9:
                best = Route(q_deg, gap, near, total, float(wrap), float(join))
    assert best is not None
    return best


def clear_routes(
    c: OverBody,
    lumps: tuple[Lump, ...],
    strand: list[tuple[float, float]],
    wraps: tuple[float, ...],
    fixed: tuple[Lump, ...] = (),
    ceiling: float = 40.1,
    step: float = 2.0,
    drop: float | None = None,
) -> list[Route]:
    """멈춤 각에서 멈춤 각까지 1° 간격으로 본 clear_route."""
    floor = j.FRONT - j.ATOP  # 부모의 앞면 (자식의 발 바닥에서)
    stop = round(c.stop_deg)
    return [
        clear_route(c, lumps, strand, float(q), wraps, floor, fixed, ceiling, step, drop)
        for q in range(-stop, stop + 1)
    ]


def wrist1_strand(side: bool) -> list[tuple[float, float]]:
    """손목 1 앞벽의 홈에서 J5 쪽으로 곧게 올라오는 선이 J5 축에 가장 가까이 놓인 자리. side면 옆 홈, 아니면 가운데 홈."""
    x_in = wp.X_FOOT + wp.NOTCH_H
    return strand_points(x_in, wp.NOTCH[0] if side else -wp.EXIT_HW)


def over_wrist1() -> OverBody:
    """J4: 아래팔 끝 집의 선 창에서 나와 손목 1 앞벽의 옆 홈(-z, 영점 핀 귀의 반대쪽)으로 들어가는 선.

    손목 1은 J4 원판에 반 바퀴 돌려 달아서(0029) 앞벽이 살 쪽에 온다. 옆 홈은 발 바닥에서 NOTCH_H까지라, 이
    선은 귀와 같은 높이에서 축에서 멀어지는 쪽으로 나온다. 앞벽의 그 위는 J5의 멈춤 홈이라 더 올릴 자리가 없다.
    """
    win = sum(j.WIN_X) / 2
    front = j.FRONT - wp.AX_Y
    back = j.BACK_OUT - wp.AX_Y
    face = (front, -wp.SIDE_LANE)
    start = (front + 6.0, -wp.SIDE_LANE)
    h = wp.NOTCH_H / 2
    side = j.NECK_HW + 2.0
    hull = ((back, -side), (front, -j.NECK_HW), (front, j.NECK_HW), (back, side))
    entry_r, entry_az = _az(-start[0], start[1])
    even = Polygon(hull).length / (2 * math.pi)
    rise = j.ATOP + h - j.FRONT
    return OverBody(
        "J4",
        even,
        -win,
        180.0,
        entry_r,
        entry_az,
        rise,
        0.0,
        j.STOP_DEG,
        face,
        start,
        h,
        hull,
        True,
    )


def forearm_strand() -> list[tuple[float, float]]:
    """아래팔 끝 집의 선 창에서 J4 쪽으로 곧게 올라오는 선이 J4 축에 가장 가까이 놓인 자리 (창의 축 쪽 끝)."""
    return strand_points(j.WIN_X[1], -j.WIN_Z)


REST_SLICE = 1.0  # 선 받이를 써는 높이 (손목 2의 발 바닥에서 재는 쪽, 서보 좌표의 x)


def _rest_lumps() -> list[Lump]:
    """받침의 선 받이 (parts/camera_mount.py의 rest_parts). 벽의 밑 가장자리가 45°로 솟아서, 통째로 감싸는 상자는 손목 2
    겉으로 도는 서보 선의 높이에서 실제보다 J6 축 쪽으로 크게 잡힌다. 그래서 높이 REST_SLICE마다 썰어 감싼다."""
    out: list[Lump] = []
    for name, shape in cmt.rest_parts().items():
        bb = shape.bounding_box()
        x = bb.min.X
        while x < bb.max.X - 1e-6:
            x1 = min(x + REST_SLICE, bb.max.X)
            cut = shape & shapes.box(x, x1, bb.min.Y - 1, bb.max.Y + 1, bb.min.Z - 1, bb.max.Z + 1)
            if cut is not None and shapes.solid(cut).volume > 1e-3:
                out.append(_box_lump(f"D405 선 받이 ({name})", shapes.solid(cut)))
            x = x1
    return out


WRAP_OVER = (
    j.EAR_T + wp.HEAD_H + j.WIRE_W / 2 + 2.0
)  # 귀와 발 나사 머리 위로 도는 높이 (머리 위 2 mm)


# ------------------------------------------------------------------------------------------------
# J6: 그리퍼 몸통의 겉으로 도는 선 (자식은 플랜지 원판과 그리퍼, 부모는 손목 2)
#
# 자식에서 본 자리는 손목 2의 서보 좌표 그대로다: (u, v) = (x, z), 높이는 플랜지 면에서 도구 쪽으로 잰다 (gripper의 H).
# J5와 다른 것은 둘이다. 그리퍼 몸통의 서보 먼 끝(축에서 37.4 ~ 40.2)이 손목 2의 홈(35.3 ~ 37.7) 위를 지나가서, 부모
# 쪽 구간이 그 밑으로만 선다 (tool_ceiling). 그리고 부모에 붙어 서 있는 것(J5 원판의 멈춤 귀, D405)이 있다.


def wrist2_strand(side: bool) -> list[tuple[float, float]]:
    """손목 2 앞벽의 홈에서 도구 쪽으로 곧게 올라오는 선이 J6 축에 가장 가까이 놓인 자리. side면 +z 옆 홈, 아니면 가운데 홈."""
    return wrist1_strand(side)  # 손목 1과 손목 2는 같은 부품이다


def over_gripper() -> OverBody:
    """J6: 손목 2 앞벽의 옆 홈(+z)에서 나와 그리퍼 몸통의 겉을 돌아 눕힌 끝벽의 주머니로 들어가는 선 (parts/gripper.py).

    둘레는 선이 도는 높이(플랜지 면 위 5.35)에서 선이 기대는 것들의 볼록한 테다: 서보를 품는 틀, 플랜지에 앉는 둥근
    판(윗면 6.2), 손나사 손잡이 둘(6.5부터). 손잡이는 둥근 기둥이라 걸릴 것이 아니라 둘레로 센다.
    """
    exit_r, exit_az = _az(wp.X_FOOT + wp.NOTCH_H / 2, sum(wp.NOTCH) / 2)
    face, start, h = gp.wire_exit()
    x0, x1 = gp.CRADLE_X[0] - gp.WALL, gp.CRADLE_X[1] + gp.WALL
    zo = gp.CRADLE_Z + gp.WALL
    around_it = [shapely.box(x0, -zo, x1, zo), shapely.Point(0.0, 0.0).buffer(fp.ADAPTER_R, 8)]
    around_it += [shapely.Point(x, z).buffer(fp.KNOB[0], 8) for x, z in fp.TOOL_SCREWS]
    ring = shapely.get_coordinates(shapely.union_all(around_it).convex_hull)[:-1]
    hull = tuple((float(u), float(v)) for u, v in ring)
    entry_r, entry_az = _az(*start)
    even = Polygon(hull).length / (2 * math.pi)
    rise = j.ATOP + h - j.FRONT
    return OverBody(
        "J6",
        even,
        exit_r,
        exit_az,
        entry_r,
        entry_az,
        rise,
        0.0,
        j.STOP_DEG,
        face,
        start,
        h,
        hull,
        False,
        False,
    )


@functools.cache
def tool_lumps() -> tuple[Lump, ...]:
    """J6의 자식(플랜지 원판과 평행 그리퍼)에 붙어 같이 도는 튀어나온 것들. 높이는 플랜지 면에서 잰다."""
    brim = -j.BRIM_T
    pin = shapely.Point(-j.R_PIN, 0.0).buffer(fp.EAR_HW)
    pin = pin.union(shapely.box(-j.R_PIN, -fp.EAR_HW, -j.R_STEP, fp.EAR_HW))
    post = shapely.Point(j.R_POST, 0.0).buffer(j.EAR_HW)
    post = post.union(shapely.box(j.R_STEP, -j.EAR_HW, j.R_POST, j.EAR_HW))
    x0, x1 = gp.CRADLE_X[0] - gp.WALL, gp.CRADLE_X[1] + gp.WALL
    heads = MultiPoint([(-gp.TS[0], s * gp.TS[1]) for s in (1, -1)]).buffer(2.85)
    bosses = shapely.union_all(
        [
            shapely.box(x1, s * gp.FS[1] - gp.BOSS_HW, gp.BOSS_X1, s * gp.FS[1] + gp.BOSS_HW)
            for s in (1, -1)
        ]
    )
    return (
        Lump("영점 핀 귀", pin, brim, 0.0),
        Lump("멈춤 귀", post, brim, 0.0),
        Lump(
            "멈춤 기둥",
            shapely.Point(j.R_POST, 0.0).buffer(j.BOSS_R),
            j.POST_TIP - j.NUT_T - j.ATOP,
            brim,
        ),
        Lump(
            "그리퍼 몸통의 귀",
            shapely.box(-gp.END_OUT, -gp.LUG_HW, x0, gp.LUG_HW),
            gp.LUG_H0 - (gp.END_OUT + x0),
            gp.H_FRONT,
        ),
        Lump("귀 나사 머리", heads, gp.LUG_H0 - wp.HEAD_H, gp.LUG_H0),
        Lump("바닥판 나사의 돋움", bosses, gp.BOSS_H0 - (gp.BOSS_X1 - x1), gp.H_FRONT),
        Lump(
            "랙 집",
            shapely.box(-gp.END_OUT, -gp.HOUSE_HW, gp.END_OUT, gp.HOUSE_HW),
            gp.H_FRONT,
            gp.H_BOTTOM,
        ),
    )


def _fixed_box(name: str, shape: Compound) -> Lump:
    """손목 2에 붙어 서 있는 형상을 감싸는 상자: 단면은 손목 2의 (x, z), 높이는 플랜지 면에서."""
    bb = shape.bounding_box()
    area = shapely.box(bb.min.X, bb.min.Z, bb.max.X, bb.max.Z)
    return Lump(name, area, bb.min.Y - j.ATOP, bb.max.Y - j.ATOP)


@functools.cache
def wrist2_fixed() -> tuple[Lump, ...]:
    """손목 2(J6의 부모)에 붙어 서 있는 것들: 손목 2가 앉은 J5 출력 원판의 멈춤 귀, D405와 받침, 플러그.

    J5 원판의 멈춤 귀는 손목 2의 앞쪽을 보고 가운데 홈의 바로 뒤에 선다 (끝이 플랜지 면 0.6 밑).
    """
    ear = shapely.box(wp.X_FOOT - j.BRIM_T, -j.EAR_HW, wp.X_FOOT, j.EAR_HW)
    top = wp.AX_Y + j.R_POST + j.EAR_HW - j.ATOP
    return (
        Lump("J5 원판의 멈춤 귀", ear, wp.AX_Y + j.R_STEP - j.ATOP, top),
        _fixed_box("D405", cmt.camera()),
        _fixed_box("D405 받침", cmt.mount()),
        _fixed_box("D405 플러그", cmt.plug()),
    )


def tool_ceiling(margin: float = 0.5) -> float:
    """손목 2의 홈에서 올라온 선이 설 수 있는 높이 (플랜지 면에서): 그 위로 그리퍼 몸통의 눕힌 끝벽(45°)이 지나간다.

    선의 축 쪽 면(홈의 축 쪽 가장자리)에서 끝벽의 바깥 면까지를 재고 margin을 뺀다.
    """
    return -gp.RELIEF_X - (wp.X_FOOT + wp.NOTCH_H) - margin


# J6에서 둘레를 떠난 선이 손목 2의 홈 앞에서 내려오는 길이. 홈 옆에는 J5 원판의 멈춤 귀가 서 있고 멈춤 각에서는
# 플랜지 원판의 멈춤 귀가 그 앞까지 온다: 선은 그 위를 도는 높이로 지난 뒤에 내려온다
J6_DROP = 6.0


def gripper_routes() -> list[Route]:
    """J6의 관절 각마다 귀와 나사 머리, 멈춤 귀를 가장 멀리 피하는 길 (D405와 J5 원판의 멈춤 귀까지 넣는다)."""
    c = over_gripper()
    return clear_routes(
        c, tool_lumps(), wrist2_strand(True), (c.h,), wrist2_fixed(), tool_ceiling(), 1.0, J6_DROP
    )


# ------------------------------------------------------------------------------------------------
# J2와 J3: 남는 선을 자식(링크의 발) 겉으로 돌리는 길 (0031: 손목처럼. 주안이다)
#
# 선은 부모의 살 쪽에서 나와(J2는 J1 몸통 왼쪽 면의 누르개 위, J3는 위팔 끝 집의 선 창) 링크 발의 겉을 돌아,
# 발 뒤 끝벽의 창으로 들어간다 (parts/links.py의 FOOT_WINDOW). 창은 손목 2 뒷덮개의 창처럼 발 바닥 위 LINK_WINDOW_H에
# 있다 (영점 핀 귀와 그 위로 나온 핀보다 높다). 층과 테, 끝벽 밑의 낮은 구멍은 그대로 두므로, 테에 감는 길(crossings의
# J2, J3)도 된다. 첫 출력에서 900 mm 선으로 J2를 돌려 보고 고른다.
# J3가 156°를 넘으면 위팔의 선 창이 접힌 아래팔의 납작한 면 밑에 온다. 이 모델은 그때의 길을 몸통을 가로지르는 곧은
# 선으로 세어 10 mm쯤 짧게 본다 (선은 484 mm가 남아 닿는 데는 상관없다. 실물로 돌려 볼 때 이 끝을 본다)
LINK_WINDOW_H = (
    sum(lp.FOOT_WINDOW) / 2
)  # 창의 가운데 높이 (발 바닥에서 13.7. 손목 2 뒷덮개의 창은 13.0 ~ 14.5다)
LINK_WINDOW = (  # 창의 폭과 높이 (선이 누워 지나간다)
    lp.FOOT_SLOT_Z[1] - lp.FOOT_SLOT_Z[0],
    lp.FOOT_WINDOW[1] - lp.FOOT_WINDOW[0],
)
LINK_WINDOW_OUT = 6.0  # 창 밖으로 곧게 나온 길이


def link_window_v() -> float:
    """창의 옆 자리 (발 가운데에서): 끝벽 밑의 낮은 구멍과 같은 줄이라 가운데의 영점 핀 귀를 비킨다."""
    return sum(lp.FOOT_SLOT_Z) / 2


def over_link(name: str) -> OverBody:
    """J2(위팔)나 J3(아래팔)를 링크 발의 겉으로 넘는 선. 자식에서 본 자리는 (u, v): u는 발에서 관 쪽이 +."""
    upper = name == "J2"
    span, tube_r, foot = lp.LINKS["upper_arm" if upper else "forearm"]
    atop, front = (sp.ATOP, sp.FRONT) if upper else (j.ATOP, j.FRONT)
    exit_r = STRIP_R if upper else -sum(j.WIN_X) / 2
    half = max(foot.hw, tube_r)
    hull = ((-foot.hx, -half), (span / 2, -half), (span / 2, half), (-foot.hx, half))
    v = link_window_v()
    face, start = (-foot.hx, v), (-foot.hx - LINK_WINDOW_OUT, v)
    entry_r, entry_az = _az(start[0], start[1])
    even = Polygon(hull).length / (2 * math.pi)
    rise = atop + LINK_WINDOW_H - front
    return OverBody(
        name,
        even,
        exit_r,
        180.0,
        entry_r,
        entry_az,
        rise,
        0.0,
        j.STOP_DEG,
        face,
        start,
        LINK_WINDOW_H,
        hull,
        False,
        False,
    )


def link_crossings() -> dict[str, tuple[Crossing, OverBody]]:
    """J2와 J3의 두 길: (테에 감는 길, 자식 겉으로 도는 길)."""
    x = crossings()
    return {k: (x[k], over_link(k)) for k in ("J2", "J3")}


# ------------------------------------------------------------------------------------------------
# D405 선: 관절 밖 길 (0031의 "D405 선", 2026-11-17)
#
# 선은 서보 선과 따로 간다. 아래팔과 위팔의 관 양 끝(글자 구간 밖)과 베이스의 파이 판을 찍찍이 타이로 묶고, 그 사이
# (J4·J5, J3, J1·J2)는 묶지 않은 고리다. 고리의 길이는 관절이 범위 끝에 있을 때도 당기지 않는 값이다: 두 묶은 자리
# 사이를, 관절의 몸통(반지름 LOOP_R의 원통으로 본다)을 돌아가는 가장 짧은 길이에 D405_SPARE를 더한다.
# 묶는 자리와 길이는 다 조립한 팔에서 묶어 보며 맞추는 어림이다 (0031). 링크와 J1 몸통에는 잡는 자리를 내지 않는다.
# 타이의 자리(관 끝에서 14 mm와 19 mm)는 멈춤 귀 끝과 선 창을 비킨 자리다 (parts/links.py의 TIE_IN, tie_x)
LOOP_R = j.R_DRUM + D405_D / 2 + 2.0  # 고리가 돌아가는 STS 관절 몸통 (원통 23.6에 선 반지름과 2 mm)
BASE_LOOP_R = 50.0  # J1 몸통과 어깨 집을 돌아가는 반지름 (목 모서리가 축에서 47.5 mm)
# 카메라 쪽에서 선을 잡는 자리: 받침의 선 받이 끝이다 (parts/camera_mount.py의 hold_point). 손목 2의 발 바닥에서 위로
# CAM_HOLD_H, J5 축에서 CAM_HOLD_R인 곳에서 선이 J5 축과 나란히 손목 1 쪽으로 나간다.
# J5의 멈춤 기둥과 영점 핀 귀는 이음매 둘레 반지름 SEAM_SWEEP_R 안을 쓸고 가므로(2026-11-22에 선이 낀 자리),
# 팽팽한 선이 이음매 높이를 그 밖에서 지나야 한다 (d405_hold_check)
CAM_HOLD_R = cmt.HOLD_R
CAM_HOLD_H = cmt.HOLD_H
CAM_SIDE_AZ = (
    90.0  # 범위 가운데(J5 = 0)에서 J5 축 둘레로 카메라가 아래팔 쪽(손목 1의 발 쪽)과 이루는 각 [°]
)
SEAM_SWEEP_R = 33.4  # 영점 핀 귀의 끝 (멈춤 귀는 32.6, 손목 2 발의 모서리는 30.9)
SEAM_KEEP = (
    3.0,
    9.0,
)  # 선의 옆과 쓸고 가는 자리 사이에 둘 틈, 이음매 아래로 지킬 깊이 (멈춤 기둥은 7 mm 내려온다)
# J1·J2 고리를 볼 J2의 범위 [°]: 팔꿈치 집이 책상에 닿는 +128°와 뒤로 넘어가는 -120°까지
BASE_LOOP_Q2 = (-120.0, 128.0)
D405_TAIL_BEND = 15.0  # 파이의 USB 단자 뒤에서 선이 되돌아 꺾이는 반지름 (지름의 5배)


def _around(r: float, re: float, ra: float, delta_deg: float) -> float:
    """축에서 re와 ra인 두 점이 방위각으로 delta만큼 떨어져 있을 때, 반지름 r인 원통을 뚫지 않고 잇는 가장 짧은 길."""
    re, ra = max(re, r), max(ra, r)
    delta = abs(math.radians(delta_deg))
    wrapped = delta - math.acos(r / re) - math.acos(r / ra)
    if wrapped > 0:
        return math.sqrt(re * re - r * r) + r * wrapped + math.sqrt(ra * ra - r * r)
    return math.sqrt(max(re * re + ra * ra - 2 * re * ra * math.cos(delta), 0.0))


@dataclass(frozen=True)
class Loop:
    """묶지 않은 고리 하나: 길이(가장 길 때 + D405_SPARE), 가장 짧을 때와 범위 가운데에서 두 묶은 자리 사이."""

    name: str
    length: float
    shortest: float
    middle: float

    @property
    def slack_mid(self) -> float:
        return self.length - self.middle


def d405_elbow_loop() -> Loop:
    """J3 고리: 위팔 끝의 타이와 아래팔 발 쪽의 타이 사이. 선은 팔꿈치 바깥쪽 관 가장자리로 간다."""
    _, r_u, _ = lp.LINKS["upper_arm"]
    span_f, r_f, _ = lp.LINKS["forearm"]
    re = math.hypot(lp.tie_x("upper_arm")[1], r_u)  # 위팔의 끝 집 쪽 타이: J3 축에서
    ra = math.hypot(span_f + lp.tie_x("forearm")[0], r_f)  # 아래팔의 발 쪽 타이: J3 축에서
    rise = (r_u - lp.EMBED) + (j.ATOP - j.FRONT) + (r_f - lp.EMBED)  # 두 관의 가운데 사이 (축 방향)

    def need(q: float) -> float:  # 곧게 폈을 때 두 자리가 팔꿈치 바깥에서 반 바퀴 떨어져 있다
        return math.hypot(_around(LOOP_R, re, ra, 180.0 + q), rise)

    values = [need(q) for q in range(-int(j.SOFT_DEG), int(j.SOFT_DEG) + 1, 5)]
    return Loop("J3", max(values) + D405_SPARE, min(values), need(0.0))


def d405_base_tie() -> Point:
    """베이스에서 D405 선을 묶는 자리 (로봇 좌표: x 앞, y 왼쪽, z 책상 위): 카메라 파이(왼쪽) 판의 안쪽 긴 변의 타이 구멍."""
    slot = pm.tie_slots()[1]  # 옆 -쪽 긴 변 = 왼쪽 파이의 몸통 쪽
    v = (slot[2] + slot[3]) / 2
    return (bp.PI_CX, bp.PI_CZ + v, bp.TRAY_UNDER + bp.TRAY_T)


def _upper_tie(q2: float) -> Point:
    """위팔의 어깨 쪽 타이 자리 (로봇 좌표, J1 = 0). 선은 관의 가장자리(팔꿈치 바깥: 팔을 세우면 뒤)에 있다."""
    y, z = lp.cable_yz("upper_arm")
    T = pl.frames_mm(np.radians([0.0, q2, 0.0, 180.0, 0.0, 0.0]))["j3"]
    p = T @ np.array([lp.tie_x("upper_arm")[0], y, z, 1.0])
    return (float(p[0]), float(p[1]), float(p[2]))


def d405_base_loop() -> Loop:
    """J1·J2 고리: 위팔의 어깨 쪽 타이와 베이스의 타이 사이. J1 몸통과 어깨 집을 반지름 BASE_LOOP_R로 돌아간다.

    두 자리의 방위각 차이는 J1을 따라 이어서 센다 (선이 몸통을 감는 쪽이 중간에 바뀌지 않는다).
    """
    bx, by, bz = d405_base_tie()
    rb, az_b = math.hypot(bx, by), math.degrees(math.atan2(by, bx))

    def need(q1: float, q2: float) -> float:
        x, y, z = _upper_tie(q2)
        delta = math.degrees(math.atan2(y, x)) + q1 - az_b
        return math.hypot(_around(BASE_LOOP_R, rb, math.hypot(x, y), delta), z - bz)

    lo, hi = BASE_LOOP_Q2
    grid = [
        need(float(q1), float(q2))
        for q1 in range(-int(j.SOFT_DEG), int(j.SOFT_DEG) + 1, 10)
        for q2 in np.linspace(lo, hi, 32)
    ]
    return Loop("J1·J2", max(grid) + D405_SPARE, min(grid), need(0.0, 0.0))


def d405_wrist_loop(hold_r: float = CAM_HOLD_R, hold_h: float = CAM_HOLD_H) -> Loop:
    """J4·J5 고리 (어림): 카메라 쪽에서 잡은 자리(J5 축에서 hold_r, 손목 2의 발 바닥에서 hold_h)와 아래팔 끝의
    타이 사이.

    손목 1에는 묶지 않는다. 길이는 손목 1의 발에 가상의 길잡이 점을 두고 두 구간으로 나눠 센 위쪽 값이다:
    J5 구간은 손목 1의 원통을 돌아 길잡이 점까지, J4 구간은 거기서 J4 집의 가장자리를 넘어 아래팔의 타이까지다.
    범위 가운데에서 카메라는 J5 축 둘레로 아래팔 쪽과 90° 떨어져 있어서, J5가 한쪽 끝(250°)에서 가장 길다.
    """
    _, r_f, _ = lp.LINKS["forearm"]
    guide_r = -wp.X_FOOT + 2.0  # 손목 1의 발 (J5 축에서)
    drop = hold_h + (j.FRONT - wp.AX_Y)  # 잡는 자리에서 J5 원통의 가운데 높이까지

    def j5(q: float) -> float:
        return math.hypot(_around(LOOP_R, hold_r, guide_r, CAM_SIDE_AZ + q), drop)

    # J4 구간: 길잡이 점(J4 축 가까이, guide_off)에서 J4 집의 앞 가장자리를 넘어 아래팔의 타이까지
    guide_off = 15.0
    tie_r = math.hypot(lp.tie_x("forearm")[1], r_f)  # 아래팔의 끝 집 쪽 타이: J4 축에서
    axial = (j.ATOP - j.FRONT) + j.EAR_T + (r_f - lp.EMBED)

    def j4(q: float) -> float:
        return math.hypot(_around(LOOP_R, LOOP_R, tie_r, q), axial) + (LOOP_R - guide_off)

    qs = range(-int(j.SOFT_DEG), int(j.SOFT_DEG) + 1, 5)
    a, c = [j5(float(q)) for q in qs], [j4(float(q)) for q in qs]
    return Loop("J4·J5", max(a) + max(c) + D405_SPARE, min(a) + min(c), j5(0.0) + j4(0.0))


def d405_hold_check(hold_r: float = CAM_HOLD_R, hold_h: float = CAM_HOLD_H) -> dict[str, float]:
    """J5가 가장 많이 감긴 끝에서, 팽팽한 선이 이음매 둘레(멈춤 기둥과 귀가 쓸고 가는 자리)를 비키는지.

    잡은 자리(J5 축에서 hold_r, 이음매 위 hold_h)에서 손목 1의 원통(LOOP_R)에 닿을 때까지 선은 곧다. 그 선이
    이음매 아래 SEAM_KEEP[1]까지 내려오는 동안 축에서 SEAM_SWEEP_R + 선 반지름 + SEAM_KEEP[0]보다 멀어야 한다.
    """
    guide_r = -wp.X_FOOT + 2.0
    drop = hold_h + (j.FRONT - wp.AX_Y)
    plane = _around(LOOP_R, hold_r, guide_r, CAM_SIDE_AZ + j.SOFT_DEG)
    slope = drop / plane  # 평면에서 1 mm 갈 때 축 방향으로 내려가는 길이
    tangent = math.sqrt(hold_r**2 - LOOP_R**2)
    keep_r = SEAM_SWEEP_R + D405_D / 2 + SEAM_KEEP[0]
    t = min((hold_h + SEAM_KEEP[1]) / slope, tangent)  # 지킬 깊이까지 내려왔을 때 평면에서 간 길이
    at = math.hypot(LOOP_R, tangent - t)
    t_need = math.sqrt(keep_r**2 - LOOP_R**2)
    need = math.hypot(LOOP_R, t_need + (hold_h + SEAM_KEEP[1]) / slope)
    return {
        "지킬 반지름": keep_r,
        "지킬 깊이에서 선의 반지름": at,
        "여유": at - keep_r,
        "잡는 자리에 필요한 반지름 (같은 기울기로 어림)": need,
    }


# 팽팽한 선과 이음매 둘레 (2026-11-22). 관절 밖 고리는 관절이 돌면 그 관절의 몸통에 감긴다. 고리가 팽팽해졌을 때 선이
# 놓이는 길은 두 묶은 자리 사이를 원통(관절의 집)을 뚫지 않고 잇는 가장 짧은 길이다: 곧은 선이거나, 원통에 닿아 일정한
# 기울기로 감긴 선이다. 그 길이 이음매 둘레(멈춤 기둥이 내려오는 깊이부터 자식 발의 귀와 영점 핀 위까지)에서 축에
# SEAM_SWEEP_R + 선 반지름 + SEAM_KEEP[0]보다 가까우면, 멈춤 기둥이나 귀가 선을 쓸고 간다.
SEAM_ABOVE = (
    (j.ATOP - j.FRONT) + j.EAR_T + 3.0
)  # 이음매 위로 지킬 높이: 층 5.8, 발의 귀 6.2, 귀 위로 나온 영점 핀 3.0
# 손목 2에서 선이 떠나는 자리의 후보 (손목 2의 서보 좌표: x가 J5 축 쪽, 발 바닥이 x = X_FOOT, 카메라는 -z 쪽).
# 카메라를 광축 둘레로 반 바퀴 돌려 달면 플러그가 바깥에 오고, 되돈 선은 J6 축에서 88 mm쯤에서 받침을 떠난다
D405_EXITS: dict[str, Point] = {
    "받침의 선 받이 끝 (J5 축에서 59, 발 위 4)": cmt.hold_point(),
    # 옛 받침에서 가정한 자리 (견줄 값). studies/home_view.py가 이 이름으로 읽는다
    "카메라 바닥면 밑 (앞선 가정, J5 축에서 62)": (wp.X_FOOT + 15.2, 2.8, -62.0),
    "받침 바깥 뒤, 발 위 21 (J5 축에서 88)": (wp.X_FOOT + 20.7, -1.6, -88.0),
    "받침 바깥에서 발 높이까지 내린 팔 (88, 발 위 3)": (wp.X_FOOT + 3.0, -1.6, -88.0),
    "받침 바깥에서 발 밑까지 내린 팔 (88, 발 밑 5)": (wp.X_FOOT - 5.0, -1.6, -88.0),
    "받침 바깥, J5 반대쪽 끝 (88, 발 위 60)": (wp.X_FOOT + 60.0, -1.6, -88.0),
    "아래팔 쪽으로 돌린 팔 (J5 축에서 75, 발 밑 5)": (wp.X_FOOT - 5.0, -60.0, -40.0),
    "멀리 낸 팔 (J5 축에서 110, 발 위 3)": (wp.X_FOOT + 3.0, -1.6, -110.0),
}


# 박스 쌓기와 옮기는 길의 손목 각 (studies/rest_pose.py의 작업 자세 56개: J4 117° ~ 179°, J5 90°)을 덮는 범위
WORK_J4 = (110.0, 180.0)
WORK_J5 = (60.0, 120.0)


def _taut_path(p1: Flat, p2: Flat, delta: float, drum: float, zone: Flat) -> tuple[float, float]:
    """원통(반지름 drum, 선의 가운데)을 도는 팽팽한 선: (zone 높이에서 축에 가장 가까운 반지름 - 지킬 반지름, 길이).

    p = (축에서의 반지름, 축 방향 높이), delta는 이어서 센 방위각 차이 [rad]. zone을 지나지 않으면 여유는 무한대다.
    """
    keep = SEAM_SWEEP_R + D405_D / 2 + SEAM_KEEP[0]
    (r1, y1), (r2, y2) = p1, p2
    r1, r2 = max(r1, drum), max(r2, drum)
    wrapped = abs(delta) - math.acos(drum / r1) - math.acos(drum / r2)
    worst = math.inf
    if wrapped > 0:
        t1, t2 = math.sqrt(r1 * r1 - drum * drum), math.sqrt(r2 * r2 - drum * drum)
        arc = drum * wrapped
        plane = t1 + arc + t2
        for k in range(241):
            d = plane * k / 240
            if zone[0] <= y1 + (y2 - y1) * k / 240 <= zone[1]:
                off = t1 - d if d < t1 else (0.0 if d < t1 + arc else d - t1 - arc)
                worst = min(worst, math.hypot(drum, off))
    else:
        bx, bz = r2 * math.cos(delta), r2 * math.sin(delta)
        plane = math.hypot(bx - r1, bz)
        for k in range(241):
            t = k / 240
            if zone[0] <= y1 + (y2 - y1) * t <= zone[1]:
                worst = min(worst, math.hypot(r1 + (bx - r1) * t, bz * t))
    return worst - keep, math.hypot(plane, y2 - y1)


def d405_taut_scan(exit_j6: Point, joint: str = "J5", step: float = 10.0) -> dict[str, float]:
    """손목 2의 한 자리(exit_j6)와 아래팔 끝의 타이 사이에서 팽팽해진 선이 joint("J5"나 "J4")의 이음매 둘레를 비키는지,
    J4(20° ~ 340°)와 J5(±160°)의 모든 각에서 훑는다 (운동학의 각). 방위각 차이는 범위 가운데에서 이어서 센다.

    돌려주는 값: 본 칸 수, 어기는 칸 수, 가장 나쁜 여유 [mm], 작업 자세 둘레(WORK_J4 × WORK_J5)의 칸 수와 그 가운데
    어기는 칸 수, J5 양 끝(±160°)에서 어기는 칸 수, 가장 긴 길 [mm]과 작업 자세 둘레에서 가장 긴 길 [mm]
    (고리를 가장 긴 길에 맞추면 작업 자세에서 그 차이만큼 남는다).
    """
    frame = "j5" if joint == "J5" else "j4"
    tie = np.array([lp.tie_x("forearm")[1], *lp.cable_yz("forearm"), 1.0])
    out = np.array([*exit_j6, 1.0])
    drum = j.R_DRUM + D405_D / 2
    zone = (j.FRONT - SEAM_KEEP[1], j.FRONT + SEAM_ABOVE)
    q4s = np.arange(20.0, 340.0 + 1e-9, step)
    q5s = np.arange(-j.SOFT_DEG, j.SOFT_DEG + 1e-9, step)
    rad = np.zeros((len(q4s), len(q5s), 2, 2))
    az = np.zeros((len(q4s), len(q5s)))
    for a, q4 in enumerate(q4s):
        for c, q5 in enumerate(q5s):
            frames = pl.frames_mm(np.radians([0.0, 0.0, 0.0, q4, q5, 0.0]))
            inv = np.linalg.inv(frames[frame])
            pe, pt = inv @ frames["j6"] @ out, inv @ frames["j4"] @ tie
            rad[a, c] = ((math.hypot(pe[0], pe[2]), pe[1]), (math.hypot(pt[0], pt[2]), pt[1]))
            az[a, c] = math.atan2(pe[2], pe[0]) - math.atan2(pt[2], pt[0])
    mid4, mid5 = len(q4s) // 2, len(q5s) // 2
    az[mid4] = np.concatenate((np.unwrap(az[mid4, mid5::-1])[::-1], np.unwrap(az[mid4, mid5:])[1:]))
    az[mid4] += (
        -2 * math.pi * round(az[mid4, mid5] / (2 * math.pi))
    )  # 가운데에서는 감기지 않게 단다
    for c in range(len(q5s)):
        az[:, c] = np.concatenate((np.unwrap(az[mid4::-1, c])[::-1], np.unwrap(az[mid4:, c])[1:]))
    bad = work = work_bad = ends = 0
    worst, longest, work_longest = math.inf, 0.0, 0.0
    for a, q4 in enumerate(q4s):
        for c, q5 in enumerate(q5s):
            p1, p2 = rad[a, c]
            m, length_mm = _taut_path((p1[0], p1[1]), (p2[0], p2[1]), float(az[a, c]), drum, zone)
            at_work = WORK_J4[0] <= q4 <= WORK_J4[1] and WORK_J5[0] <= q5 <= WORK_J5[1]
            worst, longest = min(worst, m), max(longest, length_mm)
            work += at_work
            if at_work:
                work_longest = max(work_longest, length_mm)
            if m < 0:
                bad += 1
                work_bad += at_work
                ends += abs(q5) >= j.SOFT_DEG - 1e-6
    return {
        "본 칸": float(az.size),
        "어기는 칸": float(bad),
        "가장 나쁜 여유": worst,
        "작업 자세 둘레의 칸": float(work),
        "작업 자세 둘레에서 어기는 칸": float(work_bad),
        "J5 양 끝에서 어기는 칸": float(ends),
        "가장 긴 길": longest,
        "작업 자세 둘레에서 가장 긴 길": work_longest,
    }


def j5_soft_limits() -> tuple[float, float]:
    """J5의 프로그램 한계 [°] (data/robot.toml: 구운 값)."""
    with (REPO_ROOT / "data" / "robot.toml").open("rb") as f:
        lo, hi = tomllib.load(f)["joints"]["j5"]["soft_limits_deg"]
    return (float(lo), float(hi))


def _d405_on_wrist2() -> list[pl.ArmPart]:
    """손목 2에 붙어 J5와 같이 도는 D405 쪽: 받침(선 받이 포함), 카메라, 플러그, 선 받이 끝까지의 선."""
    return [
        pl.ArmPart("D405/받침", "j6", cmt.mount()),
        pl.ArmPart("D405/카메라", "j6", cmt.camera()),
        pl.ArmPart("D405/플러그", "j6", cmt.plug()),
        pl.ArmPart("D405/잡힌 선", "j6", cmt.wire_stub()),
    ]


def d405_j5_sweep(step: float = 5.0, limit: float = 25.0) -> dict[str, tuple[float, float]]:
    """J5를 프로그램 한계 끝에서 끝까지 돌릴 때, D405 쪽(받침과 선 받이, 카메라, 플러그, 잡힌 선)과 손목 1 쪽 사이의 가장
    좁은 틈 [mm]과 그 J5 각 [°]. limit보다 먼 것은 limit으로 적는다.

    손목 1 쪽은 손목 1에 붙어 서 있는 것(몸통, 서보, 덮개, 나사)과, J5 출력 원판에 붙어 손목 2와 같이 도는 것(멈춤 귀와
    기둥, 그 나사와 너트: 각과 상관없이 틈이 같다)을 나눠 적는다. 실제 부품 형상으로 잰다 (placement)."""
    lo, hi = j5_soft_limits()
    mine = _d405_on_wrist2()
    wrist1 = [p for p in pl.group("wrist1") if "핀" not in p.name]
    out: dict[str, tuple[float, float]] = {}
    angles = [float(q) for q in np.arange(lo, hi + 1e-6, step)]
    for q in angles:
        placed = dict(
            (p.name, s) for p, s in pl.place([*mine, *wrist1], np.radians([0, 0, 0, 180, q, 0]))
        )
        for a in mine:
            for b in wrist1:
                if b.link == 5 and q != angles[0]:
                    continue  # 손목 2와 같이 도는 것은 한 번만 잰다
                kind = "J5 원판 쪽" if b.link == 5 else "손목 1"
                key = f"{a.name.split('/')[1]} ↔ {kind}의 {b.name.split('/')[1].rstrip('0123456789 ')}"
                best = out.get(key, (limit, q))[0]
                sa, sb = placed[a.name], placed[b.name]
                if shapes.far_apart(sa, sb, best):
                    continue
                d = sa.distance_to(sb)
                if d < best:
                    out[key] = (d, q)
    return out


def d405_fold_sweep(
    step4: float = 20.0, step5: float = 15.0, limit: float = 30.0
) -> dict[str, float]:
    """J4와 J5를 같이 돌릴 때(J4 20° ~ 340°, J5 프로그램 한계), 아래팔과 D405 쪽 사이의 틈 [mm].

    손목이 아래팔 쪽으로 접히면 카메라나 받침이 아래팔 관에 닿는다 (팔 전체의 부딪힘 검사가 막는 자세다). 여기서 보는
    것은 선 받이와 잡힌 선이 그보다 먼저 닿는 자세가 있는지다: 카메라·플러그·받침 몸통(발, 팔, 판)이 margin 넘게 떨어진
    칸 가운데 선 받이 쪽이 가장 가까운 틈을 적는다."""
    margin = 5.0  # 팔 전체의 부딪힘 검사가 지키는 틈 (컨트롤러 3 mm + 계획 2 mm)
    lo, hi = j5_soft_limits()
    rest = Compound(children=list(cmt.rest_parts().values()))
    mine = {
        "앞": [
            pl.ArmPart("D405/카메라", "j6", cmt.camera()),
            pl.ArmPart("D405/플러그", "j6", cmt.plug()),
            pl.ArmPart("D405/받침 몸통", "j6", cmt.body()),
        ],
        "선 받이": [
            pl.ArmPart("D405/선 받이", "j6", rest),
            pl.ArmPart("D405/잡힌 선", "j6", cmt.wire_stub()),
        ],
    }
    fore = [p for p in pl.group("forearm") if not p.hardware and "핀" not in p.name]
    every = [p for parts in mine.values() for p in parts]
    cells = free = only = 0
    rest_when_free = limit
    for q4 in np.arange(20.0, 340.0 + 1e-6, step4):
        for q5 in np.arange(lo, hi + 1e-6, step5):
            placed = {
                p.name: s for p, s in pl.place([*every, *fore], np.radians([0, 0, 0, q4, q5, 0]))
            }
            gap = dict.fromkeys(mine, limit)
            for kind, parts in mine.items():
                for a in parts:
                    for b in fore:
                        sa, sb = placed[a.name], placed[b.name]
                        if shapes.far_apart(sa, sb, gap[kind]):
                            continue
                        gap[kind] = min(gap[kind], sa.distance_to(sb))
            cells += 1
            if gap["앞"] > margin:
                free += 1
                rest_when_free = min(rest_when_free, gap["선 받이"])
                only += gap["선 받이"] <= margin
    return {
        "본 칸": float(cells),
        "카메라·플러그·받침 몸통이 5 mm 넘게 떨어진 칸": float(free),
        "그 가운데 선 받이나 잡힌 선이 5 mm 안에 든 칸": float(only),
        "그 칸들에서 선 받이·잡힌 선과 아래팔 사이의 가장 좁은 틈": rest_when_free,
    }


def d405_outer_path() -> list[tuple[str, float]]:
    """D405 선이 카메라의 플러그에서 카메라 파이의 USB 단자까지 가는 길 (관절 밖, 고리는 가장 길 때 + 여유)."""
    wrist, elbow, base = d405_wrist_loop(), d405_elbow_loop(), d405_base_loop()
    bx, by, _bz = d405_base_tie()
    usb = _MEASURED.base_plug["d405_usb_a"]
    back = bp.PI_FRONT - bp.PI_BOARD[0] - bp.PI_PORTS  # USB 단자의 뒤 끝 (x)
    tail = (bx - back) + abs(by - (bp.PI_CZ + 19.0)) + usb.out_mm + math.pi * D405_TAIL_BEND
    return [
        ("플러그 ~ 카메라 쪽 잡는 자리", length(cmt.wire_run())),
        ("J4·J5 고리", wrist.length),
        ("아래팔 겉", lp.tie_x("forearm")[1] - lp.tie_x("forearm")[0]),
        ("J3 고리", elbow.length),
        ("위팔 겉", lp.tie_x("upper_arm")[1] - lp.tie_x("upper_arm")[0]),
        ("J1·J2 고리", base.length),
        ("베이스의 타이 ~ 카메라 파이의 USB 단자", tail),
    ]


def d405_left() -> float:
    """가진 선(플러그 끝에서 끝까지)에서 관절 밖 길과 카메라 쪽 플러그 몸통을 빼고 남는 길이 [mm]."""
    return D405_STOCK_MM - sum(v for _, v in d405_outer_path()) - cmt.PLUG_LEN


def report() -> None:
    x = crossings()
    print(
        "## 관절을 넘는 서보 선 (가장 길 때는 멈춤 각 ±163°, 남는 길이는 그 길이에 맞춘 선이 느슨해지는 양)"
    )
    print(
        "| 관절 | 감기는 반지름 | 가장 길 때 | 범위 가운데 | 가운데에서 남는 길이 | 한쪽 끝 / 다른 쪽 끝 |"
    )
    print("|---|---|---|---|---|---|")
    for k, c in x.items():
        ends = " / ".join(f"{c.length(s * c.stop_deg):.0f}" for s in (1, -1))
        print(
            f"| {k} | {c.drum_r + j.WIRE_T / 2:.1f} | {c.longest():.0f} | {c.length(0.0):.0f} | "
            f"{c.slack(0.0):.0f} | {ends} |"
        )
    print("\n## 서보 선 (길이는 플러그 뒤에서 플러그 뒤까지, mm)")
    for w in wires():
        parts = " + ".join(f"{n} {v:.0f}" for n, v in w.parts)
        print(f"- {w.name}: {w.need:.0f} = {parts} → {w.cable:.0f} mm 선 (남는 길이 {w.left:.0f})")
    print(
        f"  (선마다 {SPARE:.0f} mm를 남기고 고른다. 쓸 수 있는 길이: "
        + ", ".join(f"{c:.0f} → {usable(c):.0f}" for c in CABLES_MM)
        + ")"
    )
    print(
        "\n## 어댑터에서 몸통까지 서보 선이 굽는 곳 (반지름은 선 가운데 [mm]. 플러그 위로 "
        f"{pm.AD_STRAIGHT:.0f} mm는 곧다)"
    )
    for name, bends in pm.lead_bends().items():
        text = ", ".join(f"{v.where} {v.radius:.0f} · {v.angle:.0f}°" for v in bends)
        print(f"- {name}: {text} (합 {sum(v.angle for v in bends):.0f}°)")
    print("\n## 살 위 통로: 살 가운데 선에서 (멈춤 기둥, 귀)까지 [mm]")
    for name, r, post, ear in (
        ("STS 관절", j.R_DRUM, j.R_POST, j.EAR_HW),
        ("어깨", sp.R_DRUM, sp.R_POST, sp.EAR_HW),
    ):
        soft, hard = corridor(r, post, j.SOFT_DEG, ear), corridor(r, post, j.STOP_DEG, ear)
        print(
            f"- {name}: 프로그램 한계에서 {soft[0]:.1f}, {soft[1]:.1f} / 멈춤 각에서 {hard[0]:.1f}, {hard[1]:.1f} "
            f"(서보 선 반폭 {j.WIRE_W / 2:.2f})"
        )
    side = sum(wp.NOTCH) / 2
    print(
        "- 손목 몸통의 홈에서 나와 팽팽히 감긴 선의 가운데와 멈춤 귀 끝 사이 (프로그램 한계 / 멈춤 각): "
        f"옆 홈 {exit_to_ear(side, j.SOFT_DEG):.1f} / {exit_to_ear(side, j.STOP_DEG):.1f}, "
        f"가운데 홈 {exit_to_ear(0.0, j.SOFT_DEG):.1f} / {exit_to_ear(0.0, j.STOP_DEG):.1f}"
    )
    dx = d405_crossings()
    print(
        f"\n## D405 선 (얇은 USB 2 선, 지름 {D405_D} mm, {D405_STOCK_MM:.0f} mm, 1 m에 "
        f"{D405_KG_M * 1000:.1f} g): 층으로 넘기는 길 (안 될 때의 길, 0031. 관절 밖 길은 맨 아래)"
    )
    print(
        f"- 굵기: 두 몸통 사이 층 {layer_height():.1f} mm에 감길 수 있는 지름 한도 {d405_max_diameter():.1f} mm "
        f"(선 위에 {LAYER_GAP:.0f} mm를 남긴다). 쓰지 않기로 한 기본 선은 {D405_OLD_D} mm다"
    )
    print(
        "| 관절 | 감기는 반지름 (지름의 배수) | 부모 쪽에서 굽는 반지름 | 자식 쪽에서 굽는 반지름 | 선 길이 | "
        "가운데에서 남는 길이 | 프로그램 한계에서 남는 길이 |"
    )
    print("|---|---|---|---|---|---|---|")
    for k, c in dx.items():
        wd, r = _d405_wire_d(k), d405_wrap_radius(k)
        full = c.longest(wd) + D405_SPARE
        parent = "띠" if k == "J1" else "손목 1" if k == "J5" else f"{d405_lead_radius(k):.0f}"
        lead = d405_child_lead(k)
        child = "띠" if k == "J1" else "손목 1" if lead is None else f"{lead:.0f}"
        soft = full - max(c.length(sg * j.SOFT_DEG, wd) for sg in (1, -1))
        print(
            f"| {k} | {r:.1f} ({r / D405_D:.1f}) | {parent} | {child} | {full:.0f} | "
            f"{full - c.length(0.0, wd):.0f} | {soft:.0f} |"
        )
    print(
        f"  (기준: 감기는 반지름은 지름의 {WRAP_RATIO:.0f}배 {WRAP_RATIO * D405_D:.0f} mm, 꺾이는 자리는 "
        f"{FLEX_RATIO:.0f}배 {FLEX_RATIO * D405_D:.0f} mm 이상. 선 길이는 멈춤 각에서 {D405_SPARE:.0f} mm가 남는 값이다)"
    )
    print(
        f"- 손목 1: 선을 잡지 않는다. 목 앞면 위에서 J5 쪽 접선과 J4 쪽 접선 사이가 {d405_wrist1_gap():.1f} mm다 "
        "(같은 쪽으로 감길 때 선이 이 사이에서 되돌아 굽는다)"
    )
    print(
        f"- 멈춤 각에서 선의 옆과 멈춤 귀 사이: STS 관절 {d405_ear_gap(j.R_DRUM, j.EAR_HW):.1f}, "
        f"어깨 {d405_ear_gap(sp.R_DRUM, sp.EAR_HW):.1f} mm"
    )
    path = d405_path()
    total = sum(v for _, v in path)
    print(
        f"- 길이: 카메라의 플러그에서 띠 밑 누르개까지 {total:.0f} mm, 그 뒤로 {D405_STOCK_MM - total:.0f} mm가 남는다 "
        "(플러그 끝에서 끝까지 잰 길이에서 뺀 값)"
    )
    print("  " + ", ".join(f"{n} {v:.0f}" for n, v in path))
    masses = wire_masses()
    print()
    print("## 손목 관절: 자식 몸통 겉으로 도는 선과 같이 도는 튀어나온 것 (선의 겉에서 잰 틈, mm)")
    c5, c4 = over_wrist2(), over_wrist1()
    bare, cam = wrist_lumps(True, False), wrist_lumps(True, True)
    low = c5.h - j.WIRE_T / 2
    print(
        f"- J5 손목 2의 뒷덮개: 선이 발 위 {low:.2f} ~ {low + j.WIRE_T:.2f}에서 축에서 멀어지는 쪽으로 나온다 "
        f"(귀 윗면에서 {low - j.EAR_T:.2f}, 발 나사 머리에서 {low - j.EAR_T - wp.HEAD_H:.2f}, 부모의 앞면에서 "
        f"{low + j.ATOP - j.FRONT:.2f})"
    )
    print(
        "- J5 손목 1의 홈에서 곧게 올라오는 선과 영점 핀 귀가 쓸고 가는 자리: "
        f"옆 홈 {strand_gap(wrist1_strand(True), bare, '영점 핀 귀'):.2f}, "
        f"가운데 홈 {strand_gap(wrist1_strand(False), bare, '영점 핀 귀'):.2f}"
    )
    for label, lumps in (("D405 없이", bare), ("D405를 달고", cam)):
        routes = clear_routes(c5, lumps, wrist1_strand(True), (c5.h,))
        worst = min(routes, key=lambda r: r.gap)
        tight = [r.q for r in routes if r.gap < 2.0]
        span = f", 2 mm보다 좁은 각 {tight[0]:+.0f} ~ {tight[-1]:+.0f}°" if tight else ""
        print(
            f"- J5 피하는 길 ({label}): 가장 좁은 곳 {worst.gap:.2f} ({worst.q:+.0f}°, {worst.near}){span}, "
            f"가장 긴 길 {max(r.length for r in routes):.0f}"
        )
    plain = wrist_lumps(False, False)
    ear = Polygon(wp.ear_section(True))
    print(
        f"- J4 손목 1의 옆 홈: 선이 발 위 {c4.h - j.WIRE_T / 2:.2f} ~ {c4.h + j.WIRE_T / 2:.2f}(귀와 같은 높이)에서 "
        f"축에서 멀어지는 쪽으로 나온다. 축에서 본 귀까지 {ear.distance(LineString([c4.face, c4.start])):.1f}"
    )
    print(
        "- J4 아래팔 끝 집의 선 창에서 곧게 올라오는 선과 영점 핀 귀가 쓸고 가는 자리: "
        f"{strand_gap(forearm_strand(), plain, '영점 핀 귀'):.2f} (선이 창의 축 쪽 끝에 놓일 때)"
    )
    for label, wraps in (("발 높이로만", (c4.h,)), ("귀 위로 올라서", (c4.h, WRAP_OVER))):
        routes = clear_routes(c4, plain, forearm_strand(), wraps)
        worst = min(routes, key=lambda r: r.gap)
        print(
            f"- J4 피하는 길 ({label}): 가장 좁은 곳 {worst.gap:.2f} ({worst.q:+.0f}°, {worst.near}), "
            f"가장 긴 길 {max(r.length for r in routes):.0f}"
        )
    c6 = over_gripper()
    tool = tool_lumps()
    low6 = c6.h - j.WIRE_T / 2
    print(
        f"- J6 그리퍼 몸통의 주머니: 선이 플랜지 면 위 {low6:.2f} ~ {low6 + j.WIRE_T:.2f}에서 축에서 멀어지는 쪽으로 "
        f"나온다 (플랜지 원판의 귀 윗면에서 {low6:.2f}, J5 원판의 멈춤 귀 끝에서 {low6 - wrist2_fixed()[0].h1:.2f}). "
        f"손목 2의 홈에서 올라온 선은 플랜지 면 위 {tool_ceiling(0.0):.2f}까지 선다 (그 위로 그리퍼의 눕힌 끝벽이 지나간다)"
    )
    print(
        "- J6 손목 2의 홈에서 곧게 올라오는 선과 플랜지 원판의 귀가 쓸고 가는 자리: "
        + ", ".join(
            f"{name} 옆 홈 {strand_gap(wrist2_strand(True), tool, name):.2f} · "
            f"가운데 홈 {strand_gap(wrist2_strand(False), tool, name):.2f}"
            for name in ("영점 핀 귀", "멈춤 귀")
        )
    )
    routes6 = gripper_routes()
    worst6 = min(routes6, key=lambda r: r.gap)
    old6 = j6_in_layer()
    print(
        f"- J6 피하는 길: 가장 좁은 곳 {worst6.gap:.2f} ({worst6.q:+.0f}°, {worst6.near}), 가장 긴 길 "
        f"{max(r.length for r in routes6):.0f}. 선 길이는 가장 길 때 {c6.longest():.0f}, 범위 가운데에서 "
        f"{c6.slack(0.0):.0f} 남는다 (테에 감던 길은 {old6.longest():.0f}, {old6.slack(0.0):.0f})"
    )
    print()
    print(
        f"## 팔에 실리는 선의 무게 (J2 위쪽): {sum(masses.values()) * 1000:.0f} g = "
        + ", ".join(f"{k} {v * 1000:.1f}" for k, v in masses.items())
    )


def report_outer() -> None:
    """J2·J3의 두 길과 D405 선의 관절 밖 길."""
    print(
        "\n## J2와 J3: 테에 감는 길과 링크 발의 겉으로 도는 길 (가장 길 때 / 범위 가운데에서 남는 길이) [mm]"
    )
    for name, (brim, over) in link_crossings().items():
        print(
            f"- {name}: 테 {brim.longest():.0f} / {brim.slack():.0f}, 겉 {over.longest():.0f} / {over.slack():.0f}"
        )
    w, h = LINK_WINDOW
    print(
        f"- 겉으로 도는 길의 창 (parts/links.py): 발 뒤 끝벽에 폭 {w:.1f} × 높이 {h:.1f} mm, 가운데가 발 바닥 위 "
        f"{LINK_WINDOW_H:.2f} mm, 발 가운데에서 옆으로 {link_window_v():.2f} mm (끝벽 밑의 낮은 구멍과 같은 줄이고, "
        "세로 틈으로 이어져 있다)"
    )
    print(
        f"\n## D405 선: 관절 밖 길 (찍찍이 타이로 묶고 관절은 고리로 넘는다. 어림, 다 조립한 팔에서 맞춘다)\n"
        f"- 묶는 자리: 아래팔과 위팔의 관 양 끝(발 상자의 끝, 끝 집의 목)에서 {lp.TIE_IN[0]:.0f} mm와 "
        f"{lp.TIE_IN[1]:.0f} mm 안쪽, 베이스는 카메라 파이(왼쪽) 판의 몸통 쪽 "
        f"긴 변의 타이 구멍 {tuple(round(v, 1) for v in d405_base_tie())} (로봇 좌표)"
    )
    for loop in (d405_wrist_loop(), d405_elbow_loop(), d405_base_loop()):
        print(
            f"- {loop.name} 고리: {loop.length:.0f} mm (두 자리 사이가 가장 짧을 때 {loop.shortest:.0f}, 범위 가운데 "
            f"{loop.middle:.0f}: 가운데에서 {loop.slack_mid:.0f} mm가 남아 늘어진다)"
        )
    path = d405_outer_path()
    print("- 길이: " + ", ".join(f"{k} {v:.0f}" for k, v in path))
    total = sum(v for _, v in path)
    print(
        f"  합 {total:.0f} mm, 가진 선 {D405_STOCK_MM:.0f} mm에서 카메라 쪽 플러그 몸통까지 빼고 {d405_left():.0f} mm가 "
        f"남는다 (기준 50 mm)"
    )
    check = d405_hold_check()
    print(
        f"- J5 이음매 둘레 (멈춤 기둥과 귀가 쓸고 가는 반지름 {SEAM_SWEEP_R} mm): 카메라 쪽에서 J5 축에서 "
        f"{CAM_HOLD_R:.0f} mm, 이음매 위 {CAM_HOLD_H:.1f} mm에 잡을 때 (받침의 선 받이 끝), J5가 가장 많이 감긴 끝의 팽팽한 선은 "
        f"이음매 아래 {SEAM_KEEP[1]:.0f} mm에서 축에서 {check['지킬 깊이에서 선의 반지름']:.1f} mm다 "
        f"(지킬 반지름 {check['지킬 반지름']:.1f}, 여유 {check['여유']:.1f}). 같은 기울기로 비키려면 잡는 자리가 "
        f"{check['잡는 자리에 필요한 반지름 (같은 기울기로 어림)']:.0f} mm는 되어야 한다"
    )
    print(
        "- 팽팽한 선이 이음매 둘레를 비키는가 (J4 20° ~ 340° × J5 ±160°를 10°씩 훑은 1,089칸. 지킬 반지름 "
        f"{SEAM_SWEEP_R + D405_D / 2 + SEAM_KEEP[0]:.1f} mm, 이음매 아래 {SEAM_KEEP[1]:.0f} mm부터 위 {SEAM_ABOVE:.0f} mm까지)"
    )
    for label, point in D405_EXITS.items():
        r5, r4 = d405_taut_scan(point, "J5"), d405_taut_scan(point, "J4")
        print(
            f"    {label}: J5 이음매 {r5['어기는 칸']:.0f}칸 (작업 자세 둘레 {r5['작업 자세 둘레의 칸']:.0f}칸 중 "
            f"{r5['작업 자세 둘레에서 어기는 칸']:.0f}, J5 양 끝 {r5['J5 양 끝에서 어기는 칸']:.0f}, 가장 나쁜 여유 "
            f"{r5['가장 나쁜 여유']:.1f} mm), J4 이음매 {r4['어기는 칸']:.0f}칸 (작업 자세 둘레 "
            f"{r4['작업 자세 둘레에서 어기는 칸']:.0f}). 팽팽한 길은 가장 길 때 {r5['가장 긴 길']:.0f}, 작업 자세 둘레에서 "
            f"{r5['작업 자세 둘레에서 가장 긴 길']:.0f} mm"
        )
    lo, hi = j5_soft_limits()
    print(
        f"- J5를 {lo:.0f}° ~ {hi:.0f}°로 돌릴 때 D405 쪽(받침과 선 받이, 카메라, 플러그, 잡힌 선)과 손목 1 쪽 사이 "
        "(25 mm 아래만, 실제 형상)"
    )
    sweep = d405_j5_sweep()
    for key, (d, q) in sorted(sweep.items(), key=lambda kv: kv[1][0])[:8]:
        print(f"    {key}: {d:.1f} mm (J5 {q:+.0f}°)")
    if not sweep:
        print("    25 mm 안에 든 것이 없다")
    fold = d405_fold_sweep()
    print(
        "- J4와 J5를 같이 돌릴 때 아래팔과 D405 쪽: "
        + ", ".join(f"{k} {v:.1f}" for k, v in fold.items())
    )
    m = wire_masses()
    print(
        f"- 팔에 실리는 선의 무게 (J2 위쪽): {sum(m.values()) * 1000:.1f} g ("
        + ", ".join(f"{k} {v * 1000:.1f}" for k, v in m.items())
        + ")"
    )


if __name__ == "__main__":
    report()
    report_outer()
