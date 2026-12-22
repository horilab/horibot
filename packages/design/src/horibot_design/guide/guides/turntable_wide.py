"""젠가 돌림판 길 1 조립 (jenga 갈래 006, 2026-12-22): 받침의 벽 꼭대기를 한 군데 따내고, 굴림대, 서보, 선, 보드를 달고, 도는
판을 얹어 손으로 돌려 본 뒤 혼에 조이고, 검정 상판과 USB-C로 끝낸다 (parts/turntable_wide.py).

정한 것 (2026-12-22):
- 12-22에 뽑은 받침은 고리 벽 밑의 선 구멍이 작아 선 끝 플러그(9.5 × 3.8 × 7.1)가 어느 쪽으로 돌려도 못 지나간다. 받침을 다시
  뽑기, 바닥 칼질, 테이프, 인두, 플러그에서 선 빼기는 사용자가 다 안 된다고 했다. 그래서 구멍은 쓰지 않고, 벽 꼭대기 한 군데를
  니퍼로 낮춰 선을 그 위로 넘긴다 (첫 단계, tw.NOTCH). 판을 덮기 전에는 위가 트여 있어 플러그가 지날 구멍이 없다.
- 통을 혼에 조이는 나사는 M2 × 5다. 공식 도면의 혼 구멍은 깊이 3.0까지라 M2 × 6(통 2.4를 지나 3.6)은 서보 앞면에 닿는다.
- 도는 판은 나사 없이 얹어 먼저 손으로 돌려 본다. 조인 뒤에는 감속기가 물려 손으로 돌리지 않는다.
- 굴림대 통은 세 크기를 구별하지 않고, 베어링에 손으로 들어가는 것 가운데 덜 헐거운 여섯을 쓴다.
- 서보를 전기로 돌려 보는 것은 안내에 넣지 않는다: Claude가 hori3에서 돌리고, 사용자가 곁에서 시작 말을 한다.
- 사람이 알려 줄 것은 안 되는 것뿐이다. 재는 일은 없다.

장면 좌표는 돌림판 좌표를 x축 둘레로 -90° 돌린 것이다 (안내 틀은 y가 관절 축): 장면 (x, y, z) = 돌림판 (x, z, -y).
사람은 돌림판의 -y 쪽(서보 밀기 나사 쪽)에서 본다: 보드 상자가 왼쪽이다.
"""

from __future__ import annotations

import itertools
from dataclasses import replace

from build123d import Compound, Location, Plane, Pos, Rot, Sphere, Vector

from horibot_design.guide import reach
from horibot_design.guide.catalog import printed_items
from horibot_design.guide.model import (
    Guide,
    Item,
    Label,
    Move,
    ScenePart,
    Step,
    Tag,
    Use,
    View,
)
from horibot_design.parts import turntable as tt
from horibot_design.parts import turntable_wide as tw
from horibot_design.parts.joint import polar
from horibot_design.parts.shapes import box, cyl_y, cyl_z, rod, solid

Vec = tuple[float, float, float]
TO_SCENE = Rot(-90, 0, 0)  # 돌림판 좌표 → 장면 좌표


def v(x: float, y: float, z: float) -> Vec:
    """돌림판 좌표의 점이나 방향을 장면 좌표로."""
    return (x, z, -y)


def _s(shape: Compound) -> Compound:
    return solid(TO_SCENE * shape)


def _radial(az: float, d: float) -> Vec:
    x, y = polar(d, az)
    return v(x, y, 0.0)


def _down(h: float) -> Vec:
    """위에서 h만큼 내려오는 움직임."""
    return v(0.0, 0.0, h)


def _join(shapes: list[Compound]) -> Compound:
    out = shapes[0]
    for s in shapes[1:]:
        out = solid(out + s)
    return out


# ------------------------------------------------------------------------------------------------
# 부품 목록

UP = (0.0, 1.0, 0.0)
_THUMB = View(UP, (0.3, 0.0, 1.0), 40, 0)
_KEYS = ("ttw_base", "ttw_plate", "ttw_strap", "ttw_sleeve", "ttw_top_jenga")
PRINTED: dict[str, Item] = {
    k: replace(it, thumb=_THUMB)
    for k, it in printed_items(
        tw.LABELS,
        {k: (None, None, "black" if k == "ttw_top_jenga" else "white") for k in _KEYS},
    ).items()
}
PRINTED["ttw_sleeve"] = replace(
    PRINTED["ttw_sleeve"], name="굴림대 통", meta="흰색 · 21개에서 고른 여섯"
)


def _cap(key: str, name: str, length: int) -> Item:
    return Item(key, name, "hardware", "유두 렌치볼트 (가진 것)", draw={"t": "cap", "L": length})


SERVO_KEY, ORB_KEY, CABLE_KEY = "xl330", "openrb150", "xl330_cable"
BEARING_KEY, USB_KEY = "bearing_625zz", "usb_c_cable"
OTHER: dict[str, Item] = {
    it.key: it
    for it in (
        Item(
            SERVO_KEY,
            "XL330-M288 서보 (ID 1)",
            "bought",
            "12-13 hori3 시험에서 대답한 것",
            thumb=View(UP, (0.6, 0.0, 1.0), 25, 0),
        ),
        Item(
            ORB_KEY,
            "OpenRB-150",
            "bought",
            "가진 보드. 전원 점퍼는 +5V 쪽 (12-13에 옮겨 둠)",
            thumb=View(UP, (1.0, 0.0, 0.3), 50, 0),
        ),
        Item(CABLE_KEY, "서보 선 18 cm", "bought", "XL330에 딸려 온 로보티즈 선", icon="wire"),
        Item(
            BEARING_KEY,
            "베어링 625ZZ",
            "bought",
            "안지름 5 · 바깥 지름 16 · 두께 5 mm",
            thumb=View(UP, (0.6, 0.0, 1.0), 25, 0),
        ),
        Item(USB_KEY, "USB-C 선", "bought", "OpenRB-150 → hori3", icon="wire"),
        _cap("m3x8", "M3 × 8", 8),
        _cap("m3x10", "M3 × 10", 10),
        _cap("m3x12", "M3 × 12", 12),
        _cap("m2x6", "M2 × 6", 6),
        Item(
            "m2x5",
            "M2 × 5",
            "hardware",
            "둥근머리 십자 (가진 것). 모자라면 M2 × 4",
            draw={"t": "tap", "L": 6.3},
        ),
        Item("nipper", "니퍼", "tool", "벽 꼭대기를 자를 때", icon="pliers"),
        Item("hexkey", "육각렌치 2.5 mm", "tool", "M3 유두 볼트", icon="hex"),
        Item("hexkey_15", "육각렌치 1.5 mm", "tool", "M2 유두 볼트", icon="hex"),
        Item("driver", "작은 십자 드라이버", "tool", "M2 × 5", icon="driver"),
    )
}

# ------------------------------------------------------------------------------------------------
# 장면 부품

BASE, PIECE = "받침", "떼어 낼 조각"
WIRE_IN0, WIRE_IN = "선 (느슨히)", "선 (벽을 넘어 홈까지)"
WIRE_OUT0, WIRE_OUT = "선 (바깥 끝, 느슨히)", "선 (보드까지)"
PLUG_S, PLUG_B = "플러그 (서보 쪽)", "플러그 (보드 쪽)"
SLEEVE, BEARING, ROLLER_BOLT = "굴림대 통", "베어링", "굴림대 볼트"
SERVO, SET, KEY = "XL330 서보", "밀기 나사", "렌치"
STRAP, STRAP_BOLT = "누름쇠", "누름쇠 볼트"
STRAP_ONLY = f"{STRAP}$"
BOARD, BOARD_SCREW = "OpenRB-150", "보드 나사"
PLATE, HUB_SCREW = "도는 판", "혼 나사"
TOP, TOP_BOLT = "검정 상판", "상판 볼트"
USB = "USB-C 플러그"

BX, BY = tw.BOX_AT[0], tw.BOX_AT[1] - tw.BOARD_DX  # 상자에 앉은 보드의 가운데
BZ = tw.BOARD_Z
PORT_Y = 13.75  # 옆으로 꽂는 다이나믹셀 단자의 가운데 (보드 가운데에서 USB-C 쪽으로)
WIRE_R = 0.8  # 그림의 선 한 가닥 반지름
OVER = polar(1.0, tw.NOTCH[0] + 90.0)  # 벽을 넘을 때 세 가닥이 나란히 서는 방향


OUT0 = (-72.0, -20.0, 5.0)  # 벽을 넘긴 끝을 잠깐 놓아두는 자리 (상자와 받침 사이의 앞쪽 책상)


def _wire(pts: list[Vec], lat: tuple[float, float] = OVER) -> Compound:
    """서보 선: 가닥 셋을 나란히 (lat은 가닥을 벌리는 가로 방향)."""
    out: list[Compound] = []
    for k in (-1, 0, 1):
        dx, dy = lat[0] * k * 2 * WIRE_R, lat[1] * k * 2 * WIRE_R
        line = [(x + dx, y + dy, z) for x, y, z in pts]
        out += [rod(a, b, WIRE_R) for a, b in itertools.pairwise(line)]
        out += [Pos(*p) * _ball() for p in line[1:-1]]
    return _join(out)


def _ball() -> Compound:
    return solid(Sphere(WIRE_R))


def _servo() -> Compound:
    """XL330: 몸통, 혼(나사 구멍 넷), 뒷면(밑)의 커넥터 자리 둘 (공식 도면의 자리)."""
    s = tw.servo()
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * 6.1, sx * 10.1))
        s = solid(s - box(x0, x1, 4.0, 14.0, tw.SERVO_SEAT - 0.1, tw.SERVO_SEAT + 9.0))
    for k in range(4):
        x, y = polar(tt.X330_HORN_PCD, 45.0 + 90.0 * k)
        s = solid(s - cyl_z(0.8, tw.HORN_TOP - tw.HORN_HOLE, tw.HORN_TOP + 1.0, x, y))
    return solid(s - cyl_z(2.6, tw.HORN_TOP - 1.0, tw.HORN_TOP + 1.0))


def _plug_servo() -> Compound:
    """서보의 왼쪽(상자 쪽) 커넥터에 밑에서 꽂힌 플러그."""
    return box(-9.8, -6.2, 4.3, 13.7, tw.SERVO_SEAT - 1.5, tw.SERVO_SEAT + 8.8)


def _board() -> Compound:
    """OpenRB-150 (공식 도면의 자리와 크기로 단순하게): 보드, 핀 소켓 두 줄과 밑의 핀, 전원 단자, 다이나믹셀 단자 넷
    (가운데 둘은 위로, 양옆 둘은 옆으로 꽂는다), USB-C."""
    b = box(-12.5, 12.5, -33.0, 33.0, 0.0, 1.6)
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * 9.0, sx * 11.4))
        b += box(x0, x1, -27.9, 7.6, 1.5, 10.2)
        x0, x1 = sorted((sx * 9.9, sx * 10.5))
        b += box(x0, x1, -27.2, 7.0, -10.0, 0.1)
        x0, x1 = sorted((sx * 4.5, sx * 12.6))
        side = box(x0, x1, PORT_Y - 5.0, PORT_Y + 5.0, 1.5, 5.9)
        x0, x1 = sorted((sx * 6.0, sx * 13.0))
        b += solid(side - box(x0, x1, PORT_Y - 4.9 + 0.7, PORT_Y + 4.9 - 0.7, 2.1, 5.3))
        x0, x1 = sorted((sx * 0.15, sx * 3.95))
        mid = box(x0, x1, PORT_Y - 5.0, PORT_Y + 5.0, 1.5, 7.6)
        x0, x1 = sorted((sx * 0.75, sx * 3.35))
        b += solid(mid - box(x0, x1, PORT_Y - 4.3, PORT_Y + 4.3, 2.5, 8.0))
        for y in (30.75, -30.75):
            b = solid(b - cyl_z(1.25, -1.0, 2.0, sx * 10.25, y))
    b += box(-3.5, 4.1, -33.9, -26.3, 1.5, 9.9)
    usb = box(-4.5, 4.5, 25.6, 32.9, 1.5, 4.8) - box(-4.0, 4.0, 27.0, 34.0, 2.1, 4.3)
    b = solid(b + solid(usb))
    return solid(Pos(BX, BY, BZ) * b)


def _plug_board() -> Compound:
    """보드의 돌림판 쪽 옆 단자에 꽂힌 플러그."""
    y = BY + PORT_Y
    return box(BX + 6.4, BX + 15.0, y - 4.1, y + 4.1, BZ + 2.2, BZ + 5.2)


def _cap_z(
    x: float, y: float, z: float, length: float, r: float, head: tuple[float, float]
) -> Compound:
    """머리 밑면이 z인 볼트 (축이 z, 몸이 밑으로)."""
    return solid(cyl_z(r, z - length, z + 0.01, x, y) + cyl_z(head[0], z, z + head[1], x, y))


def _set_screw() -> Compound:
    """서보를 먼 끝 벽으로 미는 M3 × 8 (앞에서 들어온다)."""
    under = -tt.X330_NEAR - tw.SET_BOLT
    r, h = tw.BOLT_HEAD
    z = tw.SET_SCREW_Z
    body = cyl_y(1.35, under, -tt.X330_NEAR - 0.02, 0.0, z)
    return solid(body + cyl_y(r, under - h, under + 0.01, 0.0, z))


SET_TOP = v(0.0, -tt.X330_NEAR - tw.SET_BOLT - tw.BOLT_HEAD[1], tw.SET_SCREW_Z)
KEY_TURN = 0.0  # 긴 팔이 위로 (reach.l_key의 각)


def _key() -> Compound:
    """밀기 나사에 꽂은 L자 렌치 (장면 좌표): 짧은 팔을 꽂고 긴 팔이 위로 온다."""
    return Compound([reach.l_key(Vector(*SET_TOP), Vector(0.0, 0.0, 1.0), KEY_TURN)])


def _loose_plug(at: Vec, turn: float) -> Compound:
    """아직 꽂지 않은 플러그 (선 방향이 +x인 것을 turn만큼 돌려 놓는다). 폭 9.5를 세운다."""
    p = box(0.0, 8.0, -1.9, 1.9, -4.75, 4.75)
    return solid(
        p.moved(Location(Plane(origin=at, x_dir=(*polar(1.0, turn), 0.0), z_dir=(0, 0, 1))))
    )


def scene() -> list[ScenePart]:
    inside, outside = tw.cable_inside(), tw.cable_outside()
    in0 = (-29.0, -4.0, 30.0)  # 서보를 앉힐 때 선의 다른 끝을 세워 둔 자리
    parts = [
        ScenePart(BASE, _s(tw.base()), "ttw_base", "body"),
        ScenePart(PIECE, _s(tw.wire_notch()), "ttw_base", "pin", count=False),
        ScenePart(
            WIRE_IN0,
            _s(
                solid(
                    _wire([*inside[:4], (-27.0, 1.5, 16.0), in0], (0.0, -1.0))
                    + _loose_plug(in0, 150.0)
                )
            ),
            CABLE_KEY,
            "wire",
        ),
        ScenePart(PLUG_S, _s(_plug_servo()), CABLE_KEY, "plug", count=False),
        ScenePart(WIRE_IN, _s(_wire(inside)), CABLE_KEY, "wire", count=False),
        ScenePart(
            WIRE_OUT0,
            _s(solid(_wire([outside[0], (-72.4, -4.0, 5.0), OUT0]) + _loose_plug(OUT0, -80.0))),
            CABLE_KEY,
            "wire",
            count=False,
        ),
        ScenePart(WIRE_OUT, _s(_wire(outside, (0.0, -1.0))), CABLE_KEY, "wire", count=False),
        ScenePart(PLUG_B, _s(_plug_board()), CABLE_KEY, "plug", count=False),
    ]
    for az in tw.ROLLER_AZ:
        a = f"{az:.0f}"
        parts += [
            ScenePart(f"{SLEEVE} {a}", _s(tw.roller_sleeve(az)), "ttw_sleeve", "body"),
            ScenePart(f"{BEARING} {a}", _s(tw.roller(az)), BEARING_KEY, "metal"),
            ScenePart(f"{ROLLER_BOLT} {a}", _s(tw.roller_bolt(az)), "m3x12", "metal"),
        ]
    ear = tw.STRAP_BOSS[4] + tw.STRAP_PRELOAD + tw.STRAP_TAB_T
    parts += [
        ScenePart(SERVO, _s(_servo()), SERVO_KEY, "servo"),
        ScenePart(SET, _s(_set_screw()), "m3x8", "metal"),
        ScenePart(KEY, _key(), "hexkey", "metal", count=False),
        ScenePart(STRAP, _s(tw.strap()), "ttw_strap", "body"),
    ]
    parts += [
        ScenePart(
            f"{STRAP_BOLT} {k + 1}",
            _s(_cap_z(sx * tw.STRAP_BOLT_X, tw._strap_y(), ear, tw.STRAP_BOLT, 1.35, tw.BOLT_HEAD)),
            "m3x10",
            "metal",
        )
        for k, sx in enumerate((-1.0, 1.0))
    ]
    parts.append(ScenePart(BOARD, _s(_board()), ORB_KEY, "frame"))
    parts += [
        ScenePart(
            f"{BOARD_SCREW} {k + 1}",
            _s(_cap_z(BX + sx * 10.25, BY + sy * 30.75, BZ + 1.6, tt.ORB_SCREW, 0.85, (1.9, 2.0))),
            "m2x6",
            "metal",
        )
        for k, (sx, sy) in enumerate(((1, -1), (-1, -1), (1, 1), (-1, 1)))
    ]
    parts.append(ScenePart(PLATE, _s(tw.plate()), "ttw_plate", "body", moving=True))
    for k in range(4):
        x, y = polar(tt.X330_HORN_PCD, 45.0 + 90.0 * k)
        shape = _cap_z(x, y, tw.PLATE_TOP, tw.HORN_SCREW, 0.8, (1.9, 1.3))
        parts.append(ScenePart(f"{HUB_SCREW} {k + 1}", _s(shape), "m2x5", "metal", moving=True))
    parts.append(ScenePart(TOP, _s(tw.top()), "ttw_top_jenga", "cap", moving=True))
    for k, (x, y) in enumerate(tw.top_bolts()):
        shape = _cap_z(x, y, tw.TOWER_Z, tw.TOP_BOLT, 1.35, tw.BOLT_HEAD)
        parts.append(ScenePart(f"{TOP_BOLT} {k + 1}", _s(shape), "m3x8", "metal", moving=True))
    y0, zc = BY + 33.0, BZ + 3.2
    usb = box(BX - 5.5, BX + 5.5, y0 + 0.4, y0 + 22.0, zc - 3.1, zc + 3.1)
    usb += box(BX - 3.9, BX + 3.9, y0 - 5.5, y0 + 0.5, zc - 1.0, zc + 1.0)
    usb += cyl_y(1.9, y0 + 21.9, y0 + 45.0, BX, zc)
    parts.append(ScenePart(USB, _s(solid(usb)), USB_KEY, "plug", count=False))
    return parts


# ------------------------------------------------------------------------------------------------
# 단계

PHOTO = "막히면 억지로 하지 말고 그 자리를 사진으로 보내 주세요."
FRONT = View(UP, (0.25, 0.0, 1.0), 38, 0)
HIGH = View(UP, (0.0, 0.0, 1.0), 62, 0)
FROM_BOX = View(UP, (-1.0, 0.0, 0.0), 42, 0)  # 상자 쪽(왼쪽) 위에서
FRONT_LEFT = View(UP, (-0.5, 0.0, 1.0), 62, 0)  # 왼쪽 앞의 높은 데서: 선이 지나는 길이 다 보인다
SIDES = (
    Tag(v(0.0, -tw.BASE_R - 14.0, 2.0), "앞 (내 쪽)"),
    Tag(v(tw.BOX_AT[0], tw.BOX_AT[1] - 52.0, 2.0), "보드 상자 (왼쪽)"),
)
_NX, _NY = polar(sum(tw.RING_WALL) / 2, tw.NOTCH[0])
_NOTCH = v(_NX, _NY, tw.RING_TOP - tw.NOTCH[2])


def _boss(az: float) -> Vec:
    """굴림대 볼트 구멍이 있는 네모난 자리의 바깥 (이름표 자리)."""
    x, y = polar(tw.RING_WALL[1] + 0.5, az)
    return v(x, y, tw.ROLLER_Z)


_PORT = v(BX + 13.0, BY + PORT_Y, BZ + 4.0)

PREP = Step(
    "prep",
    "준비물",
    "준비물 꺼내 놓기",
    kind="prep",
    do=(
        "뽑은 부품: 받침(보드 상자가 붙은 큰 것), 도는 판, 서보 누름쇠, 굴림대 통 21개, 검정 상판.",
        "산 부품: XL330 서보(ID 1), 서보에 딸려 온 18 cm 선, OpenRB-150, 베어링 625ZZ 여섯, USB-C 선.",
        "볼트: M3 × 12 여섯, M3 × 10 둘, M3 × 8 다섯, M2 × 6 넷(유두), M2 × 5 넷(둥근머리 십자).",
        "공구: 니퍼, 육각렌치 2.5 mm와 1.5 mm, 작은 십자 드라이버.",
    ),
    check=(
        "볼트 수가 맞다. 모자라는 길이가 있으면 대화창에 알려 주세요.",
        "M2 × 5 십자가 넷 있다. 모자라면 M2 × 4를 써도 됩니다.",
    ),
    stuck="갈라지거나 덜 뽑힌 부품이 있으면 사진으로 보내 주세요.",
    uses=(Use("nipper"), Use("hexkey"), Use("hexkey_15"), Use("driver")),
)

STEPS_WORK: tuple[Step, ...] = (
    Step(
        "notch",
        "벽 따내기",
        "동그란 벽 꼭대기 한 군데를 니퍼로 떼어 내기",
        do=(
            "보드 상자 쪽에서 동그란 벽을 봅니다. 볼트 구멍 둘 사이의 가운데, 노란 자리입니다.",
            "니퍼를 위에서 대고 5 mm쯤 깊이로 두 번 자릅니다. 두 자리 사이는 7 mm쯤이고, 어림이면 됩니다.",
            "가운데 조각을 물고 바깥쪽으로 꺾어 떼어 냅니다. 한 번에 안 떨어지면 조금씩 잘라 냅니다.",
        ),
        warn=(
            "자르지 않고 바로 잡아 뜯지 않습니다. 벽이 옆으로 길게 갈라질 수 있습니다.",
            "조각이 튈 수 있으니 얼굴을 가까이 대지 않습니다.",
        ),
        check=("서보 선 세 가닥을 나란히 눕혀 보면 선이 벽 꼭대기보다 낮다.",),
        stuck="울퉁불퉁하거나 깊이 10 mm, 폭 14 mm까지 커져도 그대로 쓰면 됩니다. 벽이 옆으로 길게 갈라지면 멈추고 사진으로 보내 주세요.",
        adds=(BASE, PIECE),
        still=(BASE,),
        removes=(PIECE,),
        uses=(Use("nipper"),),
        view=FROM_BOX,
        zoom=4.2,
        center=_NOTCH,
        labels=(
            Label(PIECE, "여기를 떼어 냅니다 (폭 7 · 깊이 5 mm)", v(_NX, _NY, tw.RING_TOP + 1.5)),
            Label(BASE, "볼트 구멍", _boss(120.0)),
            Label(BASE, "볼트 구멍", _boss(180.0)),
        ),
    ),
    Step(
        "sleeves",
        "굴림대 통",
        "베어링 여섯에 통을 하나씩 끼우기",
        do=(
            "작은 통을 베어링 구멍에 하나씩 넣어 봅니다. 손으로 들어가면서 가장 덜 헐거운 것 여섯 개를 고릅니다.",
            "턱(넓은 끝)이 베어링에 닿을 때까지 밀어 넣습니다. 여섯 개 다 같습니다.",
        ),
        check=(
            "베어링 여섯에 통이 들어갔고, 턱이 베어링 한쪽 면에 닿았다 (크기가 섞여도 됩니다).",
        ),
        stuck="손으로 들어가는 통이 여섯 개가 안 되면 알려 주세요.",
        adds=(SLEEVE, BEARING),
        focus=(SLEEVE, BEARING),
        moves=tuple(Move((f"{SLEEVE} {az:.0f}",), _radial(az, -12.0), 0.0) for az in tw.ROLLER_AZ),
        view=View(UP, (0.35, 0.0, 1.0), 22, 0),
        zoom=3.4,
        center=v(42.0, 0.0, tw.ROLLER_Z),
        labels=(
            Label(f"{SLEEVE} 0", "통 (넓은 끝이 턱)", v(41.0, 0.0, tw.ROLLER_Z + 5.0)),
            Label(f"{BEARING} 0", "베어링 625ZZ", v(48.0, 0.0, tw.ROLLER_Z + 8.5)),
        ),
    ),
    Step(
        "rollers",
        "굴림대",
        "굴림대 여섯을 동그란 벽 바깥에 M3 × 12로 달기",
        do=(
            "통을 끼운 베어링을 벽 바깥의 네모난 자리에 댑니다. 턱이 벽 쪽입니다.",
            "M3 × 12를 바깥에서 넣어 조입니다. 머리가 베어링에 닿으면 멈춥니다. 여섯 곳 다 같습니다.",
        ),
        check=("여섯 개 다 손가락으로 굴리면 잘 돈다.",),
        stuck="뻑뻑하면 볼트를 조금 풀어 봅니다. 그래도 안 돌면 사진으로 보내 주세요.",
        adds=(ROLLER_BOLT,),
        mount=(SLEEVE, BEARING, ROLLER_BOLT),
        uses=(Use("hexkey"),),
        moves=tuple(
            Move((f"{SLEEVE} {az:.0f}", f"{BEARING} {az:.0f}"), _radial(az, 14.0))
            for az in tw.ROLLER_AZ
        )
        + tuple(Move((f"{ROLLER_BOLT} {az:.0f}",), _radial(az, 26.0), 1.2) for az in tw.ROLLER_AZ),
        view=FRONT,
        zoom=1.5,
        center=v(0.0, 0.0, 20.0),
        labels=(
            Label(f"{ROLLER_BOLT} 300", "M3 × 12"),
            Label(f"{BEARING} 240", "베어링 (턱이 벽 쪽)"),
        ),
    ),
    Step(
        "servo",
        "서보",
        "선을 서보에 꽂고 서보를 자리에 내리기",
        do=(
            "18 cm 선의 한쪽 플러그를 서보 뒷면(혼 반대쪽)에 꽂습니다. 커넥터 둘 가운데 상자 쪽(왼쪽)입니다.",
            "혼이 위로 오게 들고, 혼에서 먼 쪽 끝이 뒤로 가게 해서 네모난 자리에 내립니다. 선은 왼쪽 벽의 트인 틈으로 나옵니다.",
        ),
        warn=("선이 서보 밑에 깔리지 않게 합니다.",),
        check=("서보가 바닥에 닿아 뜨지 않는다.", "선이 왼쪽 틈으로 나왔다."),
        stuck=PHOTO,
        adds=(SERVO, PLUG_S, WIRE_IN0),
        removes=(WIRE_IN0,),
        moves=(Move((SERVO, PLUG_S, WIRE_IN0), _down(34.0)),),
        view=View(UP, (-0.75, 0.0, 1.0), 22, 0),
        shell=(BASE,),
        ghost=True,
        zoom=2.0,
        center=v(-6.0, 5.0, 26.0),
        labels=(Label(SERVO, "XL330 (ID 1)"), Label(PLUG_S, "플러그 (상자 쪽 커넥터)")),
    ),
    Step(
        "wire",
        "선 넘기기",
        "선을 벽의 따낸 자리로 넘겨 바깥 홈에 눕히기",
        do=(
            "서보에서 나온 선을 따낸 자리에 세 가닥 나란히 눕혀 벽 밖으로 넘깁니다. 벽 밑의 작은 구멍은 쓰지 않습니다.",
            "벽을 넘은 선은 벽에 붙여 바닥까지 내리고, 손가락으로 꺾어 눌러 좁은 홈에 나란히 눕힙니다. 홈을 따라 상자 쪽으로 보냅니다.",
            "안쪽 선이 불룩하게 남으면 바깥으로 조금만 빼냅니다. 팽팽하게 당기지는 않습니다 (바깥 선이 홈에서 뜹니다).",
        ),
        check=(
            "벽을 넘는 선이 벽 꼭대기보다 낮다.",
            "손을 떼도 바깥 선이 홈에 누워 있고, 양옆 굴림대에 닿지 않는다.",
        ),
        stuck="선이 홈에서 뜨면 바닥에 닿는 자리를 한 번 더 꺾어 줍니다. 그래도 뜨면 사진으로 보내 주세요.",
        adds=(WIRE_IN, WIRE_OUT0),
        uses=(Use(CABLE_KEY, note="서보에 꽂아 둔 그 선", count=False),),
        view=FRONT_LEFT,
        zoom=2.3,
        center=v(-48.0, 4.0, 14.0),
        labels=(
            Label(WIRE_IN, "따낸 자리로 넘깁니다", v(_NX, _NY, tw.RING_TOP + 1.0)),
            Label(WIRE_OUT0, "보드에 꽂을 끝", v(*OUT0)),
        ),
    ),
    Step(
        "set-screw",
        "서보 밀기",
        "앞쪽 작은 기둥의 볼트로 서보를 뒤로 밀기",
        do=(
            "앞쪽 작은 기둥의 가로 구멍에 M3 × 8을 넣습니다.",
            "렌치는 짧은 쪽을 꽂고, 긴 쪽을 위로 세워 조금씩 돌립니다.",
            "끝이 서보에 닿으면 반 바퀴만 더 돌립니다.",
        ),
        check=("서보를 앞뒤로 밀어도 흔들리지 않는다.",),
        stuck=PHOTO,
        adds=(SET, KEY),
        removes=(KEY,),
        uses=(Use("hexkey"),),
        moves=(Move((SET,), v(0.0, -9.0, 0.0)), Move((KEY,), v(0.0, -1.5, 40.0), 0.8)),
        view=View(UP, (0.55, 0.0, 1.0), 40, 0),
        zoom=2.4,
        center=v(0.0, -18.0, 18.0),
        labels=(Label(SET, "M3 × 8"),),
    ),
    Step(
        "strap",
        "누름쇠",
        "누름쇠를 서보 위에 얹고 M3 × 10 둘로 조이기",
        do=(
            "누름쇠를 서보 뒤쪽 위에 걸치고, 양 귀의 구멍을 양옆 기둥 구멍에 맞춥니다.",
            "M3 × 10 둘을 번갈아 조입니다. 귀가 처음엔 조금 떠 있다가 조이면 붙습니다.",
        ),
        check=("서보를 위로 당겨도 들리지 않는다.",),
        stuck=PHOTO,
        adds=(STRAP_ONLY, STRAP_BOLT),
        uses=(Use("hexkey"),),
        moves=(Move((STRAP_ONLY,), _down(16.0)), Move((STRAP_BOLT,), _down(24.0), 0.8)),
        view=FRONT,
        zoom=2.0,
        center=v(0.0, 8.0, 30.0),
        labels=(Label(STRAP_ONLY, "누름쇠"), Label(f"{STRAP_BOLT} 2", "M3 × 10")),
    ),
    Step(
        "board",
        "보드",
        "OpenRB-150을 상자 기둥 넷에 M2 × 6으로 달기",
        do=(
            "보드를 상자 기둥 넷에 얹습니다. USB-C가 뒤, 초록 전원 단자가 앞입니다.",
            "M2 × 6 넷을 조입니다. 닿은 뒤 살짝만 더 돌립니다.",
        ),
        check=("보드가 네 기둥에 평평하게 앉아 흔들리지 않는다.",),
        stuck=PHOTO,
        adds=(BOARD, BOARD_SCREW),
        removes=(WIRE_OUT0,),
        uses=(Use("hexkey_15"),),
        moves=(Move((BOARD,), _down(28.0)), Move((BOARD_SCREW,), _down(40.0), 0.8)),
        view=View(UP, (0.55, 0.0, 1.0), 45, 0),
        zoom=1.8,
        center=v(BX, BY, 24.0),
        labels=(
            Label(BOARD, "USB-C (뒤)", v(BX, BY + 31.0, BZ + 5.0)),
            Label(BOARD, "전원 단자 (앞)", v(BX, BY - 31.0, BZ + 10.0)),
            Label(f"{BOARD_SCREW} 1", "M2 × 6"),
        ),
    ),
    Step(
        "port",
        "보드에 꽂기",
        "선의 다른 끝을 보드 옆 단자에 꽂기",
        do=(
            "상자 쪽 플러그를 보드의 옆 단자에 꽂습니다. 돌림판을 보는 옆면에서 USB-C에 가까운 흰 단자이고, 상자 벽이 그 앞만 트여 있습니다.",
            "남는 선은 받침과 상자 사이 바닥에 모아 둡니다.",
        ),
        check=("플러그가 끝까지 들어갔다.", "남는 선이 받침과 상자 사이에만 있다."),
        stuck=PHOTO,
        adds=(PLUG_B, WIRE_OUT),
        uses=(Use(CABLE_KEY, note="벽을 넘긴 그 선의 다른 끝", count=False),),
        moves=(Move((PLUG_B,), v(14.0, 0.0, 0.0)),),
        view=View(UP, (1.0, 0.0, 0.5), 48, 0),
        zoom=2.4,
        center=v(-72.0, BY + 8.0, 14.0),
        labels=(Label(BOARD, "옆 단자", _PORT),),
    ),
    Step(
        "plate",
        "도는 판",
        "도는 판을 굴림대 위에 얹기 (나사는 아직)",
        do=(
            "도는 판을 뚜껑처럼 덮어, 가운데 둥근 자리가 서보 혼 위에 오게 내려놓습니다.",
            "나사는 아직 넣지 않습니다. 먼저 손으로 돌려 봅니다.",
        ),
        check=("판이 기울지 않고 굴림대 여섯에 얹혔다.",),
        stuck=PHOTO,
        adds=(PLATE,),
        moves=(Move((PLATE,), _down(45.0)),),
        view=FRONT,
        zoom=1.2,
        center=v(-12.0, 0.0, 30.0),
        tags=SIDES,
        labels=(Label(PLATE, "도는 판"),),
    ),
    Step(
        "spin",
        "손으로 돌리기",
        "판을 손으로 한 바퀴 돌려 보기",
        do=("판 가장자리를 잡고 천천히 한 바퀴 돌립니다. 나사를 안 조였으니 서보는 가만있습니다.",),
        check=("걸리거나 긁히는 데 없이 돈다.",),
        stuck="걸리면 판을 들어, 선이 따낸 자리와 홈에 낮게 누워 있는지 봅니다. 그래도 걸리면 사진으로 보내 주세요.",
        uses=(Use("ttw_plate", note="방금 얹은 판", count=False),),
        view=FRONT,
        zoom=1.2,
        center=v(-12.0, 0.0, 26.0),
        turn=(0.0, 360.0),
        labels=(Label(PLATE, "손으로 돌립니다"),),
    ),
    Step(
        "hub",
        "혼 나사",
        "판 가운데를 서보 혼에 M2 × 5 넷으로 조이기",
        do=(
            "판을 조금씩 돌려, 가운데 작은 구멍 넷 밑에 혼의 구멍 넷이 보이게 맞춥니다.",
            "M2 × 5 넷을 작은 십자 드라이버로 조입니다. 처음엔 뻑뻑하니 곧게 눌러 돌리고, 마주 보는 것끼리 번갈아 조입니다.",
        ),
        warn=(
            "M2 × 6은 쓰지 않습니다. 혼의 구멍보다 길어서 서보에 닿습니다.",
            "조인 다음부터는 판을 손으로 돌리지 않습니다. 서보가 돌립니다.",
        ),
        check=("나사 넷의 머리가 판에 닿았다 (가운데가 조금 내려앉는 것이 정상입니다).",),
        stuck="나사가 헛돌거나 끝까지 안 들어가면 알려 주세요.",
        adds=(HUB_SCREW,),
        uses=(Use("driver"),),
        moves=(Move((HUB_SCREW,), _down(14.0)),),
        view=HIGH,
        zoom=3.4,
        center=v(0.0, 0.0, tw.PLATE_TOP),
        labels=(Label(f"{HUB_SCREW} 4", "M2 × 5 (십자)"),),
    ),
    Step(
        "top",
        "검정 상판",
        "검정 상판을 M3 × 8 넷으로 달기",
        do=(
            "검정 상판을 판 위에 얹고 돌려, 가장자리 구멍 넷을 맞춥니다. 한 방향으로만 넷이 다 맞습니다.",
            "M3 × 8 넷을 조입니다.",
        ),
        check=(
            "상판이 흔들리지 않는다.",
            "얇은 누름판 여섯을 손톱으로 바깥쪽으로 밀면 휘었다가 돌아온다.",
        ),
        stuck="누름판이 바닥에 붙어 안 움직이면 사진으로 보내 주세요.",
        adds=(TOP, TOP_BOLT),
        uses=(Use("hexkey"),),
        moves=(Move((TOP,), _down(26.0)), Move((TOP_BOLT,), _down(40.0), 0.8)),
        view=View(UP, (-0.25, 0.0, 1.0), 48, 0),
        zoom=1.3,
        center=v(-6.0, 0.0, tw.TOWER_Z + 6.0),
        labels=(Label(f"{TOP_BOLT} 4", "M3 × 8"), Label(TOP, "검정 상판")),
    ),
    Step(
        "usb",
        "USB-C",
        "USB-C 선을 상자 뒤로 꽂고 hori3에 잇기",
        do=(
            "USB-C 선을 상자 뒤쪽 트인 곳으로 보드에 끝까지 꽂습니다.",
            "다른 끝을 hori3(파이)에 꽂습니다.",
        ),
        check=("보드의 초록 불이 켜졌다.",),
        stuck="불이 안 켜지면 보드 위쪽을 사진으로 보내 주세요 (전원 점퍼 자리를 보겠습니다).",
        adds=(USB,),
        uses=(Use(USB_KEY, 1),),
        moves=(Move((USB,), v(0.0, 26.0, 0.0)),),
        view=View(UP, (-0.6, 0.0, -1.0), 35, 0),
        zoom=1.5,
        center=v(BX + 14.0, BY + 30.0, 18.0),
        labels=(Label(USB, "USB-C (hori3으로)"),),
    ),
)

DONE = Step(
    "done",
    "끝",
    "돌림판 조립 끝",
    kind="end",
    do=(
        "돌림판을 조립했습니다. 이상한 것이 없었으면 알려 주실 것은 없습니다.",
        '서보로 돌려 보는 것은 Claude가 hori3에서 합니다. 곁에 계실 때 "시작"이라고 해 주세요.',
        "그때까지 탑은 얹지 않습니다.",
    ),
    view=FRONT,
)

STEPS: tuple[Step, ...] = (PREP, *STEPS_WORK, DONE)

GUIDE = Guide(
    id="turntable-wide",
    kind="assembly",
    title="젠가 돌림판 조립",
    sub="벽 꼭대기 따내기 · 굴림대 · 서보와 선 · 보드 · 도는 판 얹어 손으로 돌려 보기 · 혼 나사 · 검정 상판 · USB-C",
    scene=scene,
    steps=STEPS,
    items={**PRINTED, **OTHER},
    bundle="jenga-turntable-base-1",
)
