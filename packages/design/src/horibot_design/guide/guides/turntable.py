"""젠가 돌림판 조립 (jenga 갈래 006, 2026-12-13): 받침대에 OpenRB-150을 달고 서보 선을 꽂은 뒤 받침을 얹고, 서보, 통,
굴림대, 테, 누름쇠, 젠가 상판, 핀, 잠금을 차례로 단다. 핀을 빼고 손으로 돌려 본 뒤 다시 꽂고 USB-C를 꽂는다
(parts/turntable.py).

정한 것 (2026-12-13 밤):
- 차례는 밑에서 위로다. 선은 받침을 얹기 전에 보드에 꽂는다 (얹은 뒤에는 손이 안 들어간다). 서보는 받침을 얹은 뒤,
  구멍으로 올라온 선의 플러그를 꽂고 내린다. 그래서 받침을 책상에 놓을 때 플러그가 밑에 걸리지 않는다.
- 재야 할 것(parts/turntable.py의 PROVISIONAL)은 그 부품을 처음 쓰는 단계의 확인에 둔다 (사용자 12-13 밤: "내가 재야
  하는거 이런건 그 뭐야 조립가이드 거기에 적어주고").
- 핀 구멍 마개는 그리지 않는다: 탑을 얹고 손으로 돌려 볼 때 핀 대신 끼우는 것이라 끝 단계에서 말로만 알린다.
- 서보를 전기로 돌려 보는 것은 안내에 넣지 않는다: Claude가 hori3에서 돌리고, 사용자가 곁에서 시작 말을 한다.

장면 좌표는 돌림판 좌표를 x축 둘레로 -90° 돌린 것이다 (안내 틀은 y가 관절 축): 장면 (x, y, z) = 돌림판 (x, z, -y).
첫째 관절은 판의 축이고, 손으로 돌려 보는 단계에서 테와 상판만 돈다 (핀을 빼서 통은 서보와 함께 가만있다).
"""

from __future__ import annotations

import itertools
import math
from dataclasses import replace

from build123d import Compound, Location, Plane, RegularPolygon, Rot, extrude

from horibot_design.guide.catalog import printed_items
from horibot_design.guide.model import Guide, Item, Label, Move, ScenePart, Step, Tag, Use, View
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import box, cyl_x, cyl_y, cyl_z, rod, solid

Vec = tuple[float, float, float]
TO_SCENE = Rot(-90, 0, 0)  # 돌림판 좌표 → 장면 좌표


def v(x: float, y: float, z: float) -> Vec:
    """돌림판 좌표의 점이나 방향을 장면 좌표로."""
    return (x, z, -y)


def _s(shape: Compound) -> Compound:
    return solid(TO_SCENE * shape)


def _radial(az: float, d: float) -> Vec:
    a = math.radians(az)
    return v(d * math.cos(a), d * math.sin(a), 0.0)


def _down(h: float) -> Vec:
    """위에서 h만큼 내려오는 움직임."""
    return v(0.0, 0.0, h)


# ------------------------------------------------------------------------------------------------
# 부품 목록

_UPV = (0.0, 1.0, 0.0)
_THUMB = View(_UPV, (1.0, 0.0, 0.5), 35, 0)
_THUMBS = {
    "turntable_top": View(_UPV, (1.0, 0.0, 0.5), 60, 0),
    "turntable_pedestal": View(_UPV, (1.0, 0.0, 0.5), 50, 0),
    "turntable_clip": View(_UPV, (1.0, 0.0, 0.5), 50, 0),
}
PRINTED: dict[str, Item] = {
    k: replace(it, thumb=_THUMBS.get(k, _THUMB))
    for k, it in printed_items(
        tt.LABELS,
        {k: (None, None, "black" if k == "turntable_top" else "white") for k in tt.LABELS},
    ).items()
}


def _cap(key: str, name: str, length: int, meta: str = "유두 렌치볼트 (가진 것)") -> Item:
    return Item(key, name, "hardware", meta, draw={"t": "cap", "L": length})


ORB_ITEM = Item(
    "openrb150",
    "OpenRB-150",
    "bought",
    "가진 보드. 전원 점퍼가 +5V 쪽이면 USB만으로 켜진다 (12-13 hori3에서 옮겨 둠)",
    thumb=View(_UPV, (0.4, 0.0, 1.0), 50, 0),
)
SERVO_ITEM = Item(
    "xl330",
    "XL330-M288 서보",
    "bought",
    "가진 셋 가운데 12-13 hori3 시험에서 ID 1로 대답한 것",
    thumb=View(_UPV, (1.0, 0.0, 0.4), 25, 0),
)
CABLE_ITEM = Item(
    "xl330_cable",
    "서보 선 18 cm",
    "bought",
    "XL330에 딸려 온 로보티즈 선 (900 mm 5264 선은 XL330에 안 맞는다)",
    icon="wire",
)
BEARING_ITEM = Item(
    "bearing_625zz",
    "베어링 625ZZ",
    "bought",
    "안지름 5 · 바깥 지름 16 · 두께 5 mm",
    thumb=View(_UPV, (1.0, 0.0, 0.5), 30, 0),
)
USB_ITEM = Item("usb_c_cable", "USB-C 선", "bought", "OpenRB-150 → hori3", icon="wire")
OTHER: dict[str, Item] = {
    it.key: it
    for it in (
        ORB_ITEM,
        SERVO_ITEM,
        CABLE_ITEM,
        BEARING_ITEM,
        USB_ITEM,
        _cap("m2x6", "M2 × 6", 6),
        _cap("m2x8", "M2 × 8", 8),
        _cap("m3x8", "M3 × 8", 8),
        _cap("m3x12", "M3 × 12", 12),
        _cap("m3x20", "M3 × 20", 20),
        Item("hexkey", "육각렌치", "tool", "2.5 mm (유두 M3), 1.5 mm (유두 M2)", icon="hex"),
        Item("ruler", "자", "tool", "15 cm 자나 버니어캘리퍼스", icon="ruler"),
        Item("phone", "휴대폰", "tool", "사진을 찍어 대화창에 보낸다", icon="phone"),
    )
}

# ------------------------------------------------------------------------------------------------
# 장면 부품

PED, ORB, ORB_SCREW, CABLE = "받침대", "OpenRB-150", "OpenRB 나사", "18 cm 선"
BASE, SERVO, SET = "받침", "XL330 서보", "누르기 나사"
DRUM, DRUM_SCREW = "통", "통 나사"
SLEEVE, BEARING, ROLLER_BOLT = "굴림대 통", "굴림대 베어링", "굴림대 볼트"
RING, CLIP, CLIP_BOLT = "테", "누름쇠 판", "누름쇠 볼트"
TOP, PIN = "상판", "핀"
KNOB, LOCK_BOLT, LOCK_NUT = "잠금 손잡이", "잠금 볼트", "잠금 너트"
BASE_ONLY, DRUM_ONLY = f"{BASE}$", f"{DRUM}$"  # "받침대", "통 나사"까지 고르지 않게
M2_HEAD = (1.9, 2.0)  # 유두 M2 머리의 반지름, 높이


def _m2(x: float, y: float, z: float, length: float) -> Compound:
    """머리 밑면이 z인 M2 렌치볼트 (축이 z, 몸이 밑으로)."""
    r, h = M2_HEAD
    return solid(cyl_z(0.85, z - length, z + 0.01, x, y) + cyl_z(r, z, z + h, x, y))


def _orb_screws() -> list[Compound]:
    z = tt.ORB_BOARD_Z + tt.ORB[2]
    return [_m2(x, y, z, tt.ORB_SCREW) for x, y in tt.orb_holes()]


def _drum_screws() -> list[Compound]:
    """혼의 나사 구멍 넷 (통이 판에 대해 -15° 돈 자리)."""
    out = []
    for k in range(4):
        a = math.radians(90.0 * k - 15.0)
        r = tt.X330_HORN_PCD
        out.append(_m2(r * math.cos(a), r * math.sin(a), tt.DRUM_TOP, tt.HORN_SCREW))
    return out


def _set_screw() -> Compound:
    """서보를 먼 끝 벽 쪽으로 살짝 누르는 M3 × 8 (로봇 쪽 -y에서 들어온다)."""
    tip = -(tt.X330_NEAR + tt.SERVO_CLEAR)
    under = tip - 8.0
    z = tt.SET_SCREW_Z
    r, h = tt.BOLT_HEAD
    return solid(cyl_y(1.35, under, tip, 0.0, z) + cyl_y(r, under - h, under + 0.01, 0.0, z))


def _clip_bolt(az: float) -> Compound:
    length = tt.CLIP_LONG_BOLT if az in tt.CLIP_THROUGH else tt.CLIP_BOLT
    z = tt.CLIP_Z + tt.CLIP_T
    r, h = tt.BOLT_HEAD
    x = tt.CLIP_BOLT_R
    bolt = cyl_z(1.35, z - length, z + 0.01, x, 0.0) + cyl_z(r, z, z + h, x, 0.0)
    return tt._turn(solid(bolt), az)


def _lock_bolt() -> Compound:
    """잠금 손잡이에 씌운 M3 × 20 (끝이 치마에서 1 mm 물러난 자리, tt.lock_knob과 같다)."""
    tip = tt.PLATE_R + 1.0
    face = tip + tt.LOCK_BOLT
    r, h = tt.BOLT_HEAD
    z = tt.LOCK_Z
    bolt = cyl_x(1.35, tip, face + 0.01, 0.0, z) + cyl_x(r, face, face + h, 0.0, z)
    return tt._turn(solid(bolt), tt.LOCK_AZ)


def _lock_nut() -> Compound:
    """잠금 기둥의 너트 홈에 든 M3 너트 (맞변 5.5, 두께 2.4)."""
    hexagon = extrude(RegularPolygon(5.5 / 2, 6, major_radius=False), amount=1.2, both=True)
    plane = Plane(origin=(tt.LOCK_NUT_R, 0.0, tt.LOCK_Z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    nut = solid(hexagon.moved(Location(plane)))
    nut -= cyl_x(1.5, tt.LOCK_NUT_R - 2.0, tt.LOCK_NUT_R + 2.0, 0.0, tt.LOCK_Z)
    return tt._turn(solid(nut), tt.LOCK_AZ)


def _cable() -> Compound:
    """18 cm 선 (그림을 위한 어림): 보드의 다이나믹셀 플러그, 칸의 빈 쪽(+y)에 감은 고리, 받침의 구멍으로 올라가 서보
    -x 쪽 커넥터에 꽂히는 플러그."""
    dx, dy, _ = tt.dxl_port()
    zb = tt.ORB_BOARD_Z + tt.ORB[2]
    hw = tt.ORB_DXL[1] / 2
    shape = box(dx - hw, dx + hw, dy, dy + 6.0, zb, zb + 5.0)
    (px0, px1), (py0, py1) = tt.X330_PLUG
    shape += box(-px1, -px0, py0, py1, tt.SERVO_SEAT - 6.0, tt.SERVO_SEAT)
    sx, sy, zc = -(px0 + px1) / 2, (py0 + py1) / 2, zb + 2.5
    pts = [
        (dx, dy + 6.0, zc),
        (dx, dy + 18.0, zc),
        (0.0, 30.0, zc),
        (12.0, 18.0, zc),
        (sx, sy, zc + 2.0),
        (sx, sy, tt.SERVO_SEAT - 6.0),
    ]
    for a, b in itertools.pairwise(pts):
        shape += rod(a, b, 1.0)
    return solid(shape)


def scene() -> list[ScenePart]:
    parts = {p.name: p.shape for p in tt.assembly(0.0)}
    out = [
        ScenePart(PED, _s(parts["받침대"]), "turntable_pedestal", "body"),
        ScenePart(ORB, _s(parts["OpenRB-150"]), ORB_ITEM.key, "frame"),
    ]
    out += [
        ScenePart(f"{ORB_SCREW} {k + 1}", _s(s), "m2x6", "metal")
        for k, s in enumerate(_orb_screws())
    ]
    out += [
        ScenePart(CABLE, _s(_cable()), CABLE_ITEM.key, "wire"),
        ScenePart(BASE, _s(parts["받침"]), "turntable_base", "body"),
        ScenePart(SERVO, _s(parts["서보"]), SERVO_ITEM.key, "servo"),
        ScenePart(SET, _s(_set_screw()), "m3x8", "metal"),
        ScenePart(DRUM, _s(parts["통"]), "turntable_drum", "body"),
    ]
    out += [
        ScenePart(f"{DRUM_SCREW} {k + 1}", _s(s), "m2x8", "metal")
        for k, s in enumerate(_drum_screws())
    ]
    for az in tt.ROLLER_AZ:
        a = f"{az:.0f}"
        out += [
            ScenePart(f"{SLEEVE} {a}", _s(parts[f"굴림대 통 {a}"]), "turntable_sleeve", "body"),
            ScenePart(f"{BEARING} {a}", _s(parts[f"굴림대 {a}"]), BEARING_ITEM.key, "metal"),
            ScenePart(f"{ROLLER_BOLT} {a}", _s(parts[f"굴림대 볼트 {a}"]), "m3x12", "metal"),
        ]
    out.append(ScenePart(RING, _s(parts["테"]), "turntable_ring", "body", moving=True))
    for az in tt.CLIP_AZ:
        a = f"{az:.0f}"
        key = "m3x20" if az in tt.CLIP_THROUGH else "m3x8"
        out += [
            ScenePart(f"{CLIP} {a}", _s(parts[f"누름쇠 {a}"]), "turntable_clip", "body"),
            ScenePart(f"{CLIP_BOLT} {a}", _s(_clip_bolt(az)), key, "metal"),
        ]
    out += [
        ScenePart(TOP, _s(parts["상판"]), "turntable_top", "cap", moving=True),
        ScenePart(PIN, _s(parts["핀"]), "turntable_pin", "body", moving=True),
        ScenePart(KNOB, _s(parts["잠금 손잡이"]), "turntable_knob", "body"),
        ScenePart(LOCK_BOLT, _s(_lock_bolt()), "m3x20", "metal"),
        ScenePart(LOCK_NUT, _s(_lock_nut()), "nut_m3", "metal"),
    ]
    return out


# ------------------------------------------------------------------------------------------------
# 단계

PHOTO = "막히면 그 자리를 사진으로 보내 주세요."
UP = (0.0, 1.0, 0.0)
FRONT = View(UP, (1.0, 0.0, 0.4), 32, 0)  # 사람 쪽(앞)에서 조금 로봇 쪽으로
HIGH = View(UP, (1.0, 0.0, 0.4), 58, 0)
BOARD_VIEW = View(UP, (0.4, 0.0, 1.0), 55, 0)  # 로봇 쪽 위에서 (보드가 로봇 쪽 반에 있다)
LEFT = View(UP, (0.3, 0.0, -1.0), 45, 0)  # 왼쪽(+y, 선을 감는 빈 쪽)에서
PLUG_VIEW = View(UP, (-1.0, 0.0, -0.6), 45, 0)  # 책상 뒤쪽 왼쪽에서 (서보 -x 쪽 플러그)
ROBOT = View(UP, (0.3, 0.0, 1.0), 22, 0)  # 로봇 쪽(-y)에서
LOCK_VIEW = View(UP, (1.0, 0.0, -1.0), 25, 0)  # 잠금(45°) 바깥에서
LOCK_SIDE = View(UP, (0.2, 0.0, -1.0), 22, 0)  # 잠금 기둥 옆(왼쪽)에서: 너트 홈 입구가 보인다
BACK = View(UP, (-1.0, 0.0, 0.3), 25, 0)  # 책상 뒤쪽에서 (USB-C 창)
SIDES = (
    Tag(v(0.0, -tt.PED_R - 18.0, 2.0), "로봇 쪽"),
    Tag(v(tt.PED_R + 18.0, 0.0, 2.0), "사람 쪽 (앞)"),
)
_SERVO_PLUG = v(*tt.servo_plug())
_DXL = v(*tt.dxl_port())
_MID = v(0.0, 0.0, tt.BASE_Z + 12.0)
_BOARD = v(tt.ORB_AT[0], tt.ORB_AT[1] + 6.0, tt.ORB_BOARD_Z + 4.0)
_SET = v(0.0, tt.SET_BOSS_Y - 4.0, tt.SET_SCREW_Z)
_PIN_AT = v(tt.PIN_R, 0.0, tt.PLATE_TOP)
_LOCK = v(
    (tt.LOCK_POST[1] + 4.0) * math.cos(math.radians(tt.LOCK_AZ)),
    (tt.LOCK_POST[1] + 4.0) * math.sin(math.radians(tt.LOCK_AZ)),
    tt.LOCK_Z,
)
_USB = v(-tt.PED_R, tt.ORB_AT[1], tt.ORB_BOARD_Z + 4.0)

PREP = Step(
    "prep",
    "준비물",
    "준비물 꺼내 놓기",
    kind="prep",
    do=(
        "흰 판(turntable-white-1)과 검정 상판(turntable-black-1)을 프린터 판에서 떼어 둡니다. 실이 남은 곳은 걷어 냅니다.",
        "OpenRB-150, XL330 서보(ID 1), 서보에 딸려 온 18 cm 선, 베어링 625ZZ 넷, USB-C 선을 꺼내 둡니다.",
        "볼트: M3 × 12 넷, M3 × 20 셋, M3 × 8 셋(하나는 핀을 뺄 때 쓴다), M3 너트 하나, M2 × 8 넷, M2 × 6 넷.",
        "육각렌치(2.5 mm, 1.5 mm)와 자를 둡니다.",
    ),
    check=(
        "볼트 수가 맞다: 모자라는 볼트가 있으면 그 길이를 대화창에 알려 주세요.",
        "흰 부품 아홉 가지(굴림대 통 다섯, 누름쇠 셋 포함)와 검정 상판이 있다.",
    ),
    stuck="갈라지거나 덜 뽑힌 부품이 있으면 사진으로 보내 주세요.",
    uses=(Use("hexkey"), Use("ruler")),
)

STEPS_WORK: tuple[Step, ...] = (
    Step(
        "jumper",
        "보드 보기",
        "OpenRB-150의 전원 점퍼와 밑면 핀 보기",
        do=(
            "보드의 전원 점퍼가 +5V 쪽(오른쪽 두 핀)에 꽂혀 있는지 봅니다. 12-13에 hori3에서 옮겨 둔 그대로면 됩니다. "
            "VIN 쪽이면 USB로 켜지지 않습니다.",
            "보드를 뒤집어, 밑면으로 나온 핀(소켓 다리)의 길이를 자로 잽니다.",
        ),
        check=(
            "점퍼가 +5V 쪽이다.",
            "밑면 핀이 4 mm보다 짧다 (받침대에서 보드 밑은 바닥에서 4.2 mm 뜬다). 길면 잰 값을 알려 주세요.",
        ),
        stuck=PHOTO,
        adds=(ORB,),
        focus=(ORB,),
        uses=(Use("ruler"),),
        view=View(UP, (0.4, 0.0, 1.0), 50, 0),
        labels=(Label(ORB, "OpenRB-150"),),
    ),
    Step(
        "orb",
        "보드 달기",
        f"보드를 받침대 기둥 넷에 M2 × {tt.ORB_SCREW:.0f} 넷으로 달기",
        do=(
            "받침대를 그림처럼 둡니다: USB-C 창(옆벽의 트인 곳)이 책상 뒤쪽, 기둥 넷이 로봇 쪽 반에 옵니다.",
            "보드를 기둥 넷에 얹습니다. USB-C 단자가 창 쪽을 보고, 다이나믹셀 단자가 칸 가운데 쪽을 봅니다.",
            "M2 × 6 넷을 보드 구멍으로 기둥에 조입니다. 닿은 뒤 살짝만 더 돌립니다.",
            "USB-C 선의 플러그를 창으로 보드에 꽂아 봅니다. 끝까지 들어가면 다시 뺍니다 (마지막 단계에서 꽂습니다).",
        ),
        check=(
            "M2가 기둥에 물려 보드가 흔들리지 않는다 (헛돌면 알려 주세요: 구멍 1.7 mm는 잰 값이 아니다).",
            "USB-C 플러그 몸이 창(폭 14 mm)을 지나 단자에 끝까지 꽂힌다.",
        ),
        stuck=PHOTO,
        adds=(PED, ORB_SCREW),
        still=(PED,),
        mount=(PED, ORB, ORB_SCREW),
        uses=(Use("hexkey", note="1.5 mm"), Use(USB_ITEM.key, 1, "꽂아 보기만", count=False)),
        moves=(Move((ORB,), _down(25.0)), Move((ORB_SCREW,), _down(12.0), 0.8)),
        view=BOARD_VIEW,
        zoom=1.6,
        center=_BOARD,
        labels=(Label(PED, "USB-C 창", _USB), Label(f"{ORB_SCREW} 1", "M2 × 6")),
    ),
    Step(
        "cable",
        "선 꽂기",
        "18 cm 선을 보드의 다이나믹셀 단자에 꽂고 남는 선 감기",
        do=(
            "18 cm 선의 한쪽 플러그를 보드의 다이나믹셀 단자에 끝까지 꽂습니다 (칸 가운데 쪽에서 밀어 넣습니다).",
            "남는 선은 칸의 빈 쪽(보드 반대쪽)에 한 바퀴 감아 둡니다. 보드 위로 올리지 않습니다 (받침과 보드 사이가 "
            "0.6 mm뿐입니다).",
            "다른 쪽 플러그는 그림처럼 칸 가운데 위로 세워 둡니다. 다음 단계에서 받침의 구멍으로 올립니다.",
        ),
        check=(
            "플러그가 단자에 끝까지 꽂혔다 (OMX 모형으로 잡은 단자 자리라, 플러그가 받침대 벽이나 기둥에 걸리면 알려 "
            "주세요).",
            "선이 보드 위에 올라가 있지 않다.",
        ),
        stuck=PHOTO,
        adds=(CABLE,),
        moves=(Move((CABLE,), v(0.0, 12.0, 0.0)),),
        view=LEFT,
        zoom=1.8,
        center=v(-6.0, 4.0, 11.0),
        labels=(
            Label(
                CABLE, "다이나믹셀 단자에", v(tt.dxl_port()[0] - 4.0, tt.dxl_port()[1] + 3.0, 9.0)
            ),
        ),
    ),
    Step(
        "base",
        "받침 얹기",
        "받침을 받침대 위에 얹고 선을 구멍으로 올리기",
        do=(
            "받침을 그림처럼 돌려 듭니다: 누름쇠 기둥 둘(구멍이 뚫린 것)이 받침대 기둥 둘 위에 오고, 귀가 없는 쪽이 로봇 "
            "쪽입니다.",
            "세워 둔 선 플러그를 받침 바닥의 네모난 구멍(서보 자리 옆, 책상 뒤쪽 끝)으로 올리며 받침을 내려놓습니다.",
            "받침 바닥이 받침대 옆벽 위 깃 안에 평평하게 앉게 합니다.",
        ),
        check=(
            "받침이 깃 안으로 힘 없이 들어가 평평하다 (깃 틈 0.4 mm는 잰 값이 아니다. 끼면 받침 바닥 테두리를 칼로 "
            "살짝 다듬고 알려 주세요).",
            "누름쇠 기둥 둘의 구멍 밑으로 받침대 기둥의 구멍이 보인다.",
            "선 플러그가 구멍 위로 나와 있다.",
        ),
        stuck=PHOTO,
        adds=(BASE_ONLY,),
        moves=(Move((BASE_ONLY,), _down(40.0)),),
        view=FRONT,
        zoom=1.4,
        center=_MID,
        tags=SIDES,
        labels=(Label(CABLE, "선 플러그 (구멍으로)", _SERVO_PLUG),),
    ),
    Step(
        "servo",
        "서보",
        "선을 서보에 꽂고 서보를 자리에 내리기",
        do=(
            "구멍으로 올라온 선 플러그를 서보 뒷면(혼 반대쪽)의 커넥터 둘 가운데, 그림의 책상 뒤쪽 것에 끝까지 꽂습니다.",
            "혼이 위로, 커넥터 쪽 끝이 왼쪽(+y)으로 가게 들고, 플러그가 받침 구멍으로 들어가게 서보를 자리에 내립니다.",
        ),
        warn=(
            "플러그를 당기거나 비틀지 않습니다. 선이 구멍 가장자리에 눌리면 서보를 다시 들어 선을 곧게 폅니다.",
        ),
        check=(
            "서보 뒷면이 자리 바닥에 닿아 뜨지 않는다.",
            "서보가 자리에 힘 없이 들어간다 (서보 치수는 OMX 모형 값이다. 끼거나 많이 헐거우면 알려 주세요).",
        ),
        stuck=PHOTO,
        adds=(SERVO,),
        moves=(Move((SERVO,), _down(45.0)),),
        view=PLUG_VIEW,
        shell=(BASE_ONLY,),
        ghost=True,
        zoom=1.8,
        center=_SERVO_PLUG,
        labels=(Label(SERVO, "XL330 (ID 1)"), Label(CABLE, "선 플러그", _SERVO_PLUG)),
    ),
    Step(
        "set-screw",
        "서보 누르기",
        "로봇 쪽 기둥의 M3 × 8로 서보를 살짝 누르기",
        do=(
            "로봇 쪽 작은 기둥의 가로 구멍에 M3 × 8을 넣어 돌립니다.",
            "끝이 서보에 닿으면 반 바퀴만 더 돌립니다. 서보가 먼 끝 벽 쪽으로 밀려 흔들리지 않으면 됩니다.",
        ),
        check=("서보를 손으로 밀어도 흔들리지 않는다.",),
        stuck=PHOTO,
        adds=(SET,),
        uses=(Use("hexkey", note="2.5 mm"),),
        moves=(Move((SET,), v(0.0, -12.0, 0.0)),),
        view=ROBOT,
        zoom=2.2,
        center=_SET,
        labels=(Label(SET, "M3 × 8"),),
    ),
    Step(
        "drum",
        "통",
        f"통을 혼에 얹고 M2 × {tt.HORN_SCREW:.0f} 넷으로 조이기",
        do=(
            "통(구멍 열둘인 원판)을 혼 위에 얹습니다. 밑면의 테가 혼 둘레를 감쌉니다.",
            "통을 조금 돌려 작은 구멍 넷을 혼의 나사 구멍 넷에 맞추고, M2 × 8 넷을 조입니다.",
        ),
        check=(
            "M2 × 8 넷이 혼 구멍에 물려 통이 흔들리지 않는다 (가진 M2가 혼의 1.6 mm 구멍에 물리는지 잰 적이 없다. "
            "헛돌거나 끝까지 안 들어가면 알려 주세요).",
        ),
        stuck=PHOTO,
        adds=(DRUM_ONLY, DRUM_SCREW),
        uses=(Use("hexkey", note="1.5 mm"),),
        moves=(Move((DRUM_ONLY,), _down(20.0)), Move((DRUM_SCREW,), _down(12.0), 0.8)),
        view=HIGH,
        zoom=1.8,
        center=v(0.0, 0.0, tt.DRUM_TOP),
        labels=(Label(DRUM_ONLY, "통"), Label(f"{DRUM_SCREW} 1", "M2 × 8")),
    ),
    Step(
        "sleeves",
        "굴림대 통",
        "굴림대 통을 베어링 넷에 끼우기",
        do=(
            "굴림대 통(턱이 있는 작은 관) 넷을 베어링 625ZZ 넷의 구멍에 하나씩 밀어 넣습니다. 턱이 베어링 한쪽 면에 "
            "닿을 때까지 넣습니다. 남는 통 하나는 예비입니다.",
        ),
        check=(
            "통이 손으로 밀어 들어가고, 넣은 뒤 헐겁게 빠지지 않는다 (지름 5.0은 시험편 값이 없다. 안 들어가거나 "
            "덜렁거리면 알려 주세요).",
        ),
        stuck=PHOTO,
        adds=(SLEEVE, BEARING),
        focus=(SLEEVE, BEARING),
        moves=tuple(
            Move((f"{SLEEVE} {az:.0f}",), _radial(az, -8.0), 0.3 * k)
            for k, az in enumerate(tt.ROLLER_AZ)
        ),
        view=HIGH,
        labels=(Label(f"{SLEEVE} 45", "굴림대 통 (턱이 안쪽)"),),
    ),
    Step(
        "rollers",
        "굴림대",
        "굴림대 넷을 기둥에 M3 × 12로 달기",
        do=(
            "통을 끼운 베어링을 굴림대 기둥 바깥 면에 댑니다: 통의 턱이 기둥 쪽입니다.",
            "M3 × 12를 바깥에서 베어링과 통으로 넣어 기둥에 조입니다. 넷 다 같습니다.",
        ),
        check=("굴림대 넷이 손가락으로 굴리면 잘 돈다.",),
        stuck=PHOTO,
        adds=(ROLLER_BOLT,),
        mount=(SLEEVE, BEARING, ROLLER_BOLT),
        uses=(Use("hexkey", note="2.5 mm"),),
        moves=tuple(
            Move((f"{SLEEVE} {az:.0f}", f"{BEARING} {az:.0f}"), _radial(az, 14.0), 0.3 * k)
            for k, az in enumerate(tt.ROLLER_AZ)
        )
        + tuple(
            Move((f"{ROLLER_BOLT} {az:.0f}",), _radial(az, 22.0), 1.4 + 0.3 * k)
            for k, az in enumerate(tt.ROLLER_AZ)
        ),
        view=FRONT,
        zoom=1.4,
        center=v(0.0, 0.0, tt.ROLLER_Z),
        labels=(Label(f"{ROLLER_BOLT} 315", "M3 × 12"), Label(f"{BEARING} 315", "625ZZ")),
    ),
    Step(
        "ring",
        "테",
        "테를 굴림대 위에 얹기",
        do=(
            "테를 윗면이 위로 가게 들어 굴림대 넷 위에 내려놓습니다. 밑면의 둥근 홈이 굴림대를 뭅니다.",
            "치마(테 둘레)가 굴림대 볼트 머리 바깥으로 내려옵니다.",
        ),
        check=("테가 손으로 걸림 없이 돈다.",),
        stuck=PHOTO,
        adds=(RING,),
        moves=(Move((RING,), _down(25.0)),),
        view=FRONT,
        zoom=1.4,
        center=v(0.0, 0.0, tt.BASE_Z + 22.0),
        labels=(Label(RING, "테"),),
    ),
    Step(
        "clips",
        "누름쇠",
        "누름쇠 셋을 기둥에 얹고 볼트로 잠그기 (M3 × 20 둘, M3 × 8 하나)",
        do=(
            "누름쇠 셋을 기둥 위에 얹습니다. 안쪽 끝이 테 아래 테두리의 턱 위에 옵니다.",
            "앞(사람 쪽)과 왼쪽 기둥은 M3 × 20입니다: 받침 기둥을 지나 받침대 기둥까지 들어가 셋을 같이 묶습니다.",
            "책상 뒤쪽 기둥은 M3 × 8입니다 (밑에 USB-C 길이 있어 받침에만 듭니다).",
        ),
        check=(
            "테가 여전히 걸림 없이 돈다.",
            "테를 위로 들어 보면 조금만(0.4 mm쯤) 들리고 누름쇠에 걸린다.",
            "돌림판을 들면 받침대가 같이 들린다.",
        ),
        stuck=PHOTO,
        adds=(CLIP, CLIP_BOLT),
        uses=(Use("hexkey", note="2.5 mm"),),
        moves=(Move((CLIP,), _down(10.0)), Move((CLIP_BOLT,), _down(16.0), 0.8)),
        view=FRONT,
        zoom=1.4,
        center=v(0.0, 0.0, tt.BASE_Z + 15.0),
        labels=(
            Label(f"{CLIP_BOLT} 0", "M3 × 20"),
            Label(f"{CLIP_BOLT} 90", "M3 × 20"),
            Label(f"{CLIP_BOLT} 205", "M3 × 8"),
        ),
    ),
    Step(
        "top",
        "상판",
        "젠가 상판(검정)을 테 위에 얹기",
        do=(
            "상판 밑면의 혀(턱 옆의 작은 돌기)를 테 구멍 가장자리의 홈에 맞춥니다.",
            "상판을 내려놓습니다. 가운데 턱이 테 구멍에 들어가고, 상판 윗면이 테 위에 평평하게 얹힙니다.",
        ),
        check=(
            "상판이 힘 없이 내려앉고, 상판만 따로 돌지 않는다 (턱과 구멍, 혀와 홈의 틈 0.2 mm는 시험편 값이 없다. 끼거나 "
            "덜컥거리면 알려 주세요).",
        ),
        stuck=PHOTO,
        adds=(TOP,),
        moves=(Move((TOP,), _down(25.0)),),
        view=FRONT,
        zoom=1.4,
        center=v(0.0, 0.0, tt.BASE_Z + 28.0),
        labels=(Label(TOP, "젠가 상판 (검정)"),),
    ),
    Step(
        "pin",
        "핀",
        "테이퍼 핀을 상판 구멍으로 통에 꽂기",
        do=(
            "상판의 작은 구멍 밑에 통의 구멍이 보이게 판을 조금 돌립니다 (통 구멍은 30°마다 있습니다).",
            "테이퍼 핀을 가는 쪽부터 넣어 손가락으로 끝까지 누릅니다.",
        ),
        check=(
            "핀이 끝까지 들어가 윗면이 상판 윗면보다 1 mm쯤 낮다 (구멍 맞춤은 시험편 값이 없다. 안 들어가거나 위로 "
            "나오면 알려 주세요).",
            "판을 손으로 돌리면 서보째 뻑뻑하게 돈다 (서보가 버틴다).",
        ),
        stuck=PHOTO,
        adds=(PIN,),
        moves=(Move((PIN,), _down(15.0)),),
        view=HIGH,
        zoom=2.4,
        center=_PIN_AT,
        labels=(Label(PIN, "테이퍼 핀"),),
    ),
    Step(
        "knob",
        "손잡이",
        "잠금 볼트 M3 × 20을 손잡이에 끼우기",
        do=(
            "M3 × 20을 잠금 손잡이 가운데 구멍에 머리 쪽부터 넣어, 머리가 손잡이 끝의 둥근 자리에 쏙 들어가게 합니다.",
        ),
        check=("볼트가 손잡이 밖으로 곧게 나와 있다.",),
        stuck=PHOTO,
        adds=(KNOB, LOCK_BOLT),
        focus=(KNOB, LOCK_BOLT),
        moves=(Move((LOCK_BOLT,), _radial(tt.LOCK_AZ, 16.0)),),
        view=LOCK_VIEW,
        labels=(Label(KNOB, "잠금 손잡이"),),
    ),
    Step(
        "lock",
        "잠금",
        "너트를 잠금 기둥 홈에 넣고 손잡이 볼트를 돌려 넣기",
        do=(
            "M3 너트를 잠금 기둥(테 옆의 높은 기둥)의 옆 홈에 밀어 넣습니다. 끝까지 들어가면 너트가 가로 구멍 가운데에 "
            "섭니다.",
            "손잡이 볼트를 바깥에서 가로 구멍으로 넣어, 너트에 손으로 돌려 넣습니다.",
            "끝이 테 치마에 닿기 전에 멈춥니다. 손으로 돌려 볼 때만 끝까지 돌려 판을 잡습니다.",
        ),
        check=(
            "너트가 홈에 손으로 들어가고 저절로 빠지지 않는다 (흰색 너트 홈은 시험편 값이 없어 검정 값을 썼다. 안 "
            "들어가거나 헐거우면 알려 주세요).",
            "손잡이를 끝까지 돌리면 판이 잡히고, 풀면 다시 돈다.",
        ),
        stuck=PHOTO,
        adds=(LOCK_NUT,),
        mount=(LOCK_NUT, KNOB, LOCK_BOLT),
        moves=(
            Move(
                (LOCK_NUT,),
                v(
                    -10.0 * math.sin(math.radians(tt.LOCK_AZ)),
                    10.0 * math.cos(math.radians(tt.LOCK_AZ)),
                    0.0,
                ),
            ),
            Move((KNOB, LOCK_BOLT), _radial(tt.LOCK_AZ, 20.0), 0.8),
        ),
        view=LOCK_SIDE,
        zoom=2.2,
        center=_LOCK,
        labels=(Label(LOCK_NUT, "M3 너트"), Label(KNOB, "잠금 손잡이")),
    ),
    Step(
        "pin-out",
        "핀 빼기",
        "핀을 M3 볼트로 잡아 빼기",
        do=(
            "M3 × 8 하나를 핀 윗면의 구멍에 손으로 몇 바퀴 돌려 넣고, 볼트를 잡아 핀을 곧게 뽑습니다.",
            "뺀 핀에서 볼트를 풀어 둡니다. 핀은 다음 단계 뒤에 다시 꽂습니다.",
        ),
        check=("핀이 빠졌다.",),
        stuck=PHOTO,
        removes=(PIN,),
        uses=(Use("m3x8", note="핀 뽑기용 (꽂아 두지 않는다)", count=False),),
        view=HIGH,
        zoom=2.4,
        center=_PIN_AT,
        labels=(Label(PIN, "핀"),),
    ),
    Step(
        "hand-turn",
        "손으로 돌리기",
        "판을 손으로 한 바퀴 넘게 돌려 보기",
        do=(
            "잠금 손잡이가 풀려 있는지 봅니다.",
            "상판 가장자리를 잡고 판을 양쪽으로 한 바퀴 넘게 천천히 돌립니다. 통과 서보는 돌지 않고 가만있습니다.",
        ),
        warn=("걸리거나 긁히는 소리가 나면 더 돌리지 말고 그 자리를 사진으로 보내 주세요.",),
        check=("판이 걸림 없이 고르게 돈다.", "테가 누름쇠나 볼트 머리에 긁히지 않는다."),
        stuck="걸린 자리를 사진으로 보내 주세요.",
        uses=(Use("phone", note="걸리면 사진", count=False),),
        view=FRONT,
        turn=(0.0, 360.0),
        labels=(Label(TOP, "판 (손으로 돌린다)"),),
    ),
    Step(
        "pin-back",
        "핀 다시",
        "판을 맞춰 핀을 다시 꽂기",
        do=(
            "상판 구멍 밑에 통의 구멍이 보이게 판을 맞춥니다.",
            "핀을 가는 쪽부터 넣어 끝까지 누릅니다.",
        ),
        check=("핀 윗면이 상판 윗면보다 조금 낮다.",),
        stuck=PHOTO,
        mount=(PIN,),
        uses=(Use("turntable_pin", note="앞에서 뺀 핀", count=False),),
        moves=(Move((PIN,), _down(15.0)),),
        view=HIGH,
        zoom=2.4,
        center=_PIN_AT,
        labels=(Label(PIN, "테이퍼 핀"),),
    ),
    Step(
        "usb",
        "USB-C",
        "USB-C 선을 창으로 꽂고 hori3에 잇기",
        do=(
            "USB-C 선을 받침대 뒤쪽의 창으로 보드에 끝까지 꽂습니다.",
            "다른 끝을 hori3(파이)에 꽂습니다. 보드의 초록 불이 켜지면 됩니다.",
            "돌림판을 탑 자리에 놓습니다. 받침대에 물리지 않고 놓기만 합니다.",
        ),
        check=("보드의 초록 불(PWR)이 켜졌다 (창으로 보인다).",),
        stuck="불이 안 켜지면 점퍼 자리를 다시 보고 대화창에 알려 주세요.",
        uses=(Use(USB_ITEM.key, 1),),
        view=BACK,
        zoom=1.5,
        center=v(-20.0, -10.0, tt.BASE_Z),
        labels=(Label(PED, "USB-C 창", _USB),),
    ),
)

DONE = Step(
    "done",
    "끝",
    "돌림판 조립 끝",
    kind="end",
    do=(
        "돌림판을 조립했습니다: 받침대 속 OpenRB-150, 서보와 통, 굴림대, 테, 누름쇠, 젠가 상판, 핀, 잠금.",
        '서보로 돌려 보는 것은 Claude가 hori3에서 합니다. 곁에 계실 때 시작 말("시작")을 하시면 돌립니다.',
        "핀 구멍 마개는 핀을 빼고 탑을 얹어 손으로 돌려 볼 때 핀 대신 끼웁니다.",
        "확인에서 알려 달라는 것이 나왔으면 대화창에 적어 주세요. 헷갈렸던 단계는 그 단계의 메모에 적어 주세요.",
    ),
    view=FRONT,
)

STEPS: tuple[Step, ...] = (PREP, *STEPS_WORK, DONE)

GUIDE = Guide(
    id="turntable",
    kind="assembly",
    title="젠가 돌림판 조립",
    sub="받침대에 OpenRB-150 · 18 cm 선 · 받침과 서보 · 통과 굴림대 · 테와 누름쇠 · 젠가 상판과 핀 · 잠금 · 손으로 돌려 보기",
    scene=scene,
    steps=STEPS,
    items={**PRINTED, **OTHER},
    bundle="turntable-white-1",
)
