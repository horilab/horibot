"""젠가 돌림판 3D 페이지 (jenga 갈래 006): 책상 위의 돌림판과 판 위의 탑, 바꿔 끼우는 젠가 상판, OpenRB-150 케이스,
판 위 탑에서 나온 끝을 무는 팔.

틀은 젠가 페이지(jenga_page.html)를 같이 쓰고 DATA.page로 머리말과 숫자를 바꾼다. 부품 형상은 parts/turntable.py,
배치는 studies/turntable.py다. 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)다.

    uv run python -m horibot_design.pages.turntable_page      # build/pages/turntable.html
"""

from __future__ import annotations

import json

import numpy as np
from build123d import Compound, Pos, Rot

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.pages import jenga_page as jp
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import solid
from horibot_design.printcheck import printed_mass_g
from horibot_design.studies import jenga as jg
from horibot_design.studies import turntable as st
from horibot_design.studies.packaging import DEG

TITLE = "젠가 돌림판"
GRAB = (
    3,
    1,
)  # 나온 끝을 무는 블록 (층, 자리): 로봇이 빼는 가장 낮은 층. 자리 -1에서 밀고 판을 180° 돌린 자리다
WAIT = np.radians(jp.WAIT_DEG)
SEAT_LIFT = 40.0  # 상판 바꾸기 장면에서 상판을 들어 올린 높이
PRINT_AT_Y = 120.0  # 뽑는 자세의 상판을 놓은 자리 (돌림판 좌표 y)
CASE_AT = (
    -130.0,
    0.0,
)  # 그림에서 OpenRB 케이스를 놓은 자리 (돌림판 좌표 x, y). 실물 자리는 사용자가 정한다
LID_OUT = 45.0  # 케이스 장면에서 뚜껑을 빼낸 길이


def _color(name: str) -> str:
    if name == "서보":
        return "servo"
    if name == "OpenRB-150":
        return "camera"  # 기판
    if name.startswith("굴림대") and not name.startswith("굴림대 통"):
        return "steel"  # 625ZZ와 M3 볼트
    if name == "상판":
        return "cap"  # 검정으로 뽑는 것은 젠가 상판뿐이다
    return "white"  # 흰색 출력 부품


def _case_parts(lay: st.Layout, lid_out: float) -> list[tuple[str, Compound]]:
    """그림 자리(CASE_AT)에 놓은 케이스, 보드, 뚜껑 (베이스 좌표)."""
    at = Pos(CASE_AT[0], CASE_AT[1], 0.0)
    return [(p.name, lay.to_base(solid(at * p.shape))) for p in tt.case_assembly(lid_out)]


def extras(lay: st.Layout) -> dict[str, dict]:
    out = {
        f"tt-{name}": {**jp._mesh(shape), "c": _color(name)}
        for name, shape, _ in st.placed(0.0, lay)
    }
    lifted = solid(Pos(0.0, 0.0, SEAT_LIFT) * tt.top())
    out["seat-top"] = {**jp._mesh(lay.to_base(lifted)), "c": "cap"}
    # 뽑는 자세: 윗면을 책상에 두고 뒤집어 돌림판 왼쪽(+y)에 놓는다
    flipped = solid(Pos(0.0, PRINT_AT_Y, tt.PLATE_TOP) * (Rot(180, 0, 0) * tt.top()))
    out["seat-top-print"] = {**jp._mesh(lay.to_base(flipped)), "c": "cap"}
    for name, shape in _case_parts(lay, 0.0):
        out[f"case-{name}"] = {**jp._mesh(shape), "c": _color(name)}
    lid_out = dict(_case_parts(lay, LID_OUT))["케이스 뚜껑"]
    out["case-lid-out"] = {**jp._mesh(lid_out), "c": "white"}
    return out


def _at(lay: st.Layout, x: float, y: float, z: float) -> list[float]:
    return [round(lay.x + x, 1), round(lay.y + y, 1), round(z, 1)]


def _cam_view(pos: tuple[float, float, float], target: tuple[float, float, float]) -> dict:
    return {"pos": [round(v, 1) for v in pos], "target": [round(v, 1) for v in target]}


def masses() -> dict[str, float]:
    """뽑는 무게 [g] (어림): 색마다."""
    out = {"black": 0.0, "white": 0.0}
    for shape, up, color, preset, n in tt.printed().values():
        out[color] += printed_mass_g(shape, up, preset) * n
    return out


def scenes(lay: st.Layout, t: jg.Tower) -> list[dict]:
    names = [name for name, _, _ in st.placed(0.0, lay)]
    body = [f"tt-{name}" for name in names]
    case = ["case-케이스", "case-OpenRB-150", "case-케이스 뚜껑"]
    tower = jp._layers(jg.LAYERS)
    wait = [jp._step(WAIT, 16.0, None, False, "팔은 대기 자세")]
    cx, cy = CASE_AT

    def scene(key: str, group: str, title: str, text: str, extra: list[str], **kw: object) -> dict:
        return {
            "key": key,
            "group": group,
            "title": title,
            "text": text,
            "tower": kw.pop("tower", tower),
            "loose": [],
            "steps": kw.pop("steps", wait),
            "rel": kw.pop("rel", None),
            "view": "near",
            "extra": extra,
            **kw,
        }

    out = [
        scene(
            "layout",
            "배치",
            "책상 위 한 벌",
            "돌림판은 탑 자리(앞 170, 왼쪽 180)에 놓기만 해요. 책상에 물지 않고, 로봇이 닿기 전에 탑과 같이 자리를 "
            "재요. OpenRB-150 케이스는 놓을 자리를 정하지 않았어요 (그림의 자리는 보기용). 팔이 닿지 않는 곳에 두고, "
            "서보는 900 mm 선으로 이어요. 고정 카메라는 이 한 벌에서 뺐어요: 받침은 따로 정해요.",
            [*body, *case],
            tags=[
                {"p": _at(lay, 0.0, 60.0, 30.0), "t": "돌림판 (놓기만)"},
                {
                    "p": _at(lay, cx, cy, tt.CASE_TOP + 15.0),
                    "t": "OpenRB-150 케이스 (자리는 마음대로)",
                },
                {"p": [jg.DESK_X[1], 120.0, 0.0], "t": "사람 쪽 (앞)"},
            ],
            cam=_cam_view((lay.x + 380.0, lay.y - 420.0, 420.0), (lay.x - 50.0, lay.y, 110.0)),
        ),
        scene(
            "body",
            "돌림판",
            "돌림판 몸통",
            f"판(지름 {2 * tt.PLATE_R:.0f})은 탑보다 작아요. 판이 탑 면 안쪽에 있어야 그리퍼 몸통이 판 옆으로 내려가 "
            f"아래층의 나온 끝도 물어요. 판 윗면은 책상에서 {tt.PLATE_TOP:.0f} mm예요: 서보 뒷면 밑 선 자리 "
            f"{tt.SERVO_SEAT:g} + 서보와 혼 {tt.HORN_TOP - tt.SERVO_SEAT:g} + 통 {tt.DRUM_TOP - tt.HORN_TOP:g} + 틈 "
            f"{tt.CENTER_UNDER - tt.DRUM_TOP:.1f} + 상판 {tt.PLATE_TOP - tt.CENTER_UNDER:.1f}. 판은 흰 테와 그 위에 "
            "얹은 검정 젠가 상판이에요. 테 둘레의 치마가 굴림대와 서보 쪽으로 먼지가 떨어지는 것을 막고, 누름쇠 셋이 "
            "테가 들리는 것을 잡아요. 잠금 손잡이(나비나사)는 손으로 돌려 볼 때 판을 아무 각도에서나 잡아요. 서보 선은 "
            "받침 테의 홈으로 뒤(-x)에 나가요. 받침은 판 둘레 밖으로 귀만 나오고, 로봇 쪽(-y)에는 아무것도 없어요.",
            body,
            tower=[],
            tags=[
                {
                    "p": _at(lay, 0.0, 0.0, tt.PLATE_TOP + 4.0),
                    "t": f"젠가 상판 (지름 {2 * tt.PLATE_R:.0f})",
                },
                {"p": _at(lay, -tt.CABLE_OUT, 4.0, 8.0), "t": "서보 선 홈"},
                {"p": _at(lay, 40.0, 40.0, tt.LOCK_TOP + 4.0), "t": "잠금 손잡이"},
            ],
            cam=_cam_view((lay.x + 170.0, lay.y - 230.0, 190.0), (lay.x - 5.0, lay.y, 12.0)),
        ),
        scene(
            "inside",
            "돌림판",
            "판을 뗀 속",
            "상판, 테, 핀을 뗀 모습이에요. 서보(XL330-M288)가 가운데에 서고, 혼에 단 통이 핀 하나로 상판과 같이 "
            f"돌아요 (통의 핀 구멍은 {360 // tt.PIN_COUNT}°마다 {tt.PIN_COUNT}개). 테는 625ZZ 굴림대 넷 위에 얹히고, "
            "가운데는 테 밑면의 홈이 잡아요.",
            [k for k in body if k not in ("tt-상판", "tt-테", "tt-핀")],
            tower=[],
            tags=[
                {"p": _at(lay, 0.0, 0.0, tt.DRUM_TOP + 50.0), "t": "서보와 통 (핀 구멍)"},
                {
                    "p": _at(lay, tt.ROLLER_R * 0.7071, -tt.ROLLER_R * 0.7071, tt.TRACK_Z),
                    "t": "굴림대 (625ZZ)",
                },
            ],
            cam=_cam_view((lay.x + 150.0, lay.y - 200.0, 200.0), (lay.x, lay.y, 15.0)),
        ),
        scene(
            "seat",
            "돌림판",
            "상판 바꾸기",
            f"젠가 상판(검정, 지름 {2 * tt.PLATE_R:.0f}, 두께 {tt.PLATE_TOP - tt.RING_TOP:.1f})은 흰 테 위에 "
            f"얹혀요. 밑면의 턱(반지름 {tt.SPIGOT_R:g})이 테 구멍에 들어 가운데를 잡고, 혀 하나가 테의 홈에 들어 "
            "같이 돌아요. 혀가 하나라 한 방향으로만 얹혀요. 핀을 빼면(위에서 M3 볼트를 돌려 넣어 잡아 뽑아요) 상판을 "
            "들어내 다른 상판으로 바꿔요. 다른 상판도 같은 턱·혀·핀 구멍만 맞추면 돼요. 상판을 바꿔도 탑 밑 높이는 "
            f"{tt.PLATE_TOP:.0f} mm 그대로예요.",
            [k for k in body if k != "tt-상판"] + ["seat-top"],
            tower=[],
            tags=[
                {
                    "p": _at(lay, 0.0, 0.0, tt.PLATE_TOP + SEAT_LIFT + 8.0),
                    "t": "젠가 상판 (검정, 들어 올린 모습)",
                },
                {"p": _at(lay, -tt.KEY[0], 0.0, tt.RING_TOP + 4.0), "t": "테의 홈 (혀가 드는 곳)"},
            ],
            cam=_cam_view((lay.x + 170.0, lay.y - 190.0, 200.0), (lay.x, lay.y, 50.0)),
        ),
        scene(
            "seat-print",
            "돌림판",
            "상판 밑면 (뽑는 자세)",
            "상판을 뒤집어 뽑는 자세로 놓은 모습이에요 (윗면이 판에 닿아요, 받침 없음). 가운데 턱과 혀 하나, 핀 구멍 "
            "하나, 서보 혼 나사 머리가 드는 가운데 홈이 보여요.",
            ["seat-top-print"],
            tower=[],
            tags=[
                {"p": _at(lay, -tt.KEY[0] - 4.0, PRINT_AT_Y, 10.0), "t": "혀"},
                {"p": _at(lay, tt.PIN_R, PRINT_AT_Y, 10.0), "t": "핀 구멍"},
            ],
            cam=_cam_view(
                (lay.x + 80.0, lay.y + PRINT_AT_Y - 95.0, 105.0), (lay.x, lay.y + PRINT_AT_Y, 2.0)
            ),
        ),
        scene(
            "case",
            "OpenRB-150",
            "OpenRB-150 케이스",
            f"보드를 M2 × {tt.ORB_SCREW:.0f} 넷으로 바닥의 기둥에 달고, 뚜껑을 USB 쪽 끝에서 옆벽의 비탈 홈으로 밀어 "
            "넣어요 (끝 벽에 닿으면 다 들어간 거예요). USB-C는 뚜껑이 드나드는 끝의 틈으로, 서보 선은 옆의 창으로 "
            "꽂아요. 서보 전원은 USB에서 받아요 (보드의 전원 점퍼를 +5V 쪽에). 케이스는 바닥을 판에 두고 뽑고, 뚜껑은 "
            "넓은 밑면을 판에 두고 뽑아요.",
            ["case-케이스", "case-OpenRB-150", "case-lid-out"],
            tower=[],
            tags=[
                {
                    "p": _at(lay, cx - tt.ORB[1] / 2 - LID_OUT, cy, tt.CASE_TOP + 8.0),
                    "t": "뚜껑 (밀어 넣기)",
                },
                {
                    "p": _at(lay, cx - tt.ORB_DXL[0], cy + tt.CASE_OUT_HW + 4.0, tt.LID_Z),
                    "t": "서보 선 창",
                },
                {"p": _at(lay, cx - tt.ORB[1] / 2 - 6.0, cy, tt.ORB_BOARD_Z), "t": "USB-C 틈"},
            ],
            cam=_cam_view(
                (lay.x + cx + 60.0, lay.y + cy - 150.0, 150.0), (lay.x + cx - 15.0, lay.y + cy, 8.0)
            ),
        ),
    ]
    out.append(grab_scene(lay, t, body))
    return out


def grab_scene(lay: st.Layout, t: jg.Tower, body: list[str]) -> dict:
    """판 위 탑의 나온 끝을 로봇 쪽 면에서 무는 팔 (jenga 페이지의 잡아 빼기와 같은 걸음)."""
    layer, i = GRAB
    hs = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    before, grab, _pulled = jp._need(
        jg.side_grab_ok(jg.Scenes(t), layer, i, -1), f"판 위 탑 {layer}층 나온 끝 물기"
    )
    stub = jp.tower_block(t, layer, i, -jg.PUSH_DEPTH)
    at = t.block(layer, i)  # 블록 가운데 (보는 자리)
    rel = np.linalg.inv(jp._flange_mm(hs, grab)) @ stub
    return {
        "key": "grab",
        "group": "팔",
        "title": f"판 위 탑에서 {layer}층 나온 끝 물기",
        "text": "로봇은 탑의 로봇 쪽 면에서 밀고, 판을 180° 돌려 반대편으로 나온 끝을 로봇 쪽으로 가져와 옆에서 "
        f"위아래로 물어요. 로봇이 빼는 가장 낮은 층은 {layer}층이에요: 1·2층은 팔이 그 높이로 눕지 못해 밀지 "
        "못해요 (판 탓이 아님). 판이 탑 면 안쪽이라 그리퍼 몸통이 판 옆으로 내려가서 낮은 층의 나온 끝도 물어요. "
        "탑이 판 가운데에서 5 mm까지 벗어나도 2층부터는 물어요 (Fable 셈).",
        "tower": jp._layers(jg.LAYERS, skip=(layer, i)),
        "loose": [],
        "steps": [
            jp._step(before, jg.OPEN_SIDE, stub, False, "물기 전 (50 mm 뒤)"),
            jp._step(grab, jg.OPEN_SIDE, stub, False, "나온 끝을 사이에 둠"),
            jp._step(grab, jp.HOLD_OPEN, None, True, "위아래로 묾"),
        ],
        "rel": jp._r(rel),
        "view": "near",
        "extra": body,
        "cam": _cam_view(
            (at[0] - 120.0, lay.y - 330.0, at[2] + 15.0), (at[0] + 10.0, lay.y - 70.0, at[2])
        ),
    }


def page_info() -> dict:
    g = masses()
    return {
        "eyebrow": "HORIBOT · 젠가 · jenga 갈래 006 돌림판",
        "title": TITLE,
        "lede": "탑을 얹어 돌리는 돌림판과 OpenRB-150 케이스를 뽑아 놓은 모습이에요. 돌림판은 책상에 놓기만 하고, "
        "판이 탑을 돌려 미는 끝면을 로봇 쪽으로 가져와요. 젠가 상판은 바꿔 끼울 수 있어요.",
        "spec": [
            [
                "판",
                f"젠가 상판(검정) 지름 {2 * tt.PLATE_R:.0f} · 윗면이 책상에서 {tt.PLATE_TOP:.0f} mm · 흰 테 위에 "
                "얹어 바꿔 끼움 · 멈춤 홈 없이 360° 돎",
            ],
            ["굴림대", "625ZZ 넷 · 가운데는 테 밑면의 홈이 잡음 · 누름쇠 셋이 들림을 막음"],
            [
                "서보",
                f"XL330-M288, 판 밑 가운데 · 핀 하나로 상판과 이음 (통 구멍 {360 // tt.PIN_COUNT}°마다) · "
                "900 mm 선으로 OpenRB-150에",
            ],
            [
                "책상에 놓기",
                "물지 않음 · 로봇이 닿기 전에 탑과 같이 자리를 잼 · 받침이 판 위 탑보다 세게 눌려 탑이 먼저 밀림 (셈)",
            ],
            [
                "OpenRB-150",
                "상자와 밀어 넣는 뚜껑 · 놓는 자리는 마음대로 · 서보 전원은 USB (점퍼 +5V)",
            ],
            ["출력 (어림)", f"검정 {g['black']:.0f} g (상판) · 흰색 {g['white']:.0f} g"],
            [
                "팔 (Fable 셈)",
                "나온 끝 물기 1~12층 · 판을 돌려 뺄 수 있는 블록 36개 가운데 29개 (책상 위 26)",
            ],
            ["고정 카메라", "하나 · 받침은 따로 정함 (기둥에 달지, 기둥 없이 둘지)"],
            [
                "확인 필요",
                "XL330 혼 나사, 서보 뒷면 플러그, 굴림대 통과 핀 구멍의 맞춤, 상판 턱과 테 구멍의 맞춤, OpenRB 밑면 "
                "핀 길이와 USB 플러그 몸 (조립하며 잼)",
            ],
        ],
    }


def page_data(lay: st.Layout | None = None) -> dict:
    lay = lay or st.Layout()
    t = st.raised_tower(GRAB[0], lay=lay)  # 홀수 층의 끝면이 로봇 쪽을 본다
    return {
        "arm": jp.arm_data(),
        "desk": {"x": list(jg.DESK_X), "y": list(jg.DESK_Y), "wall": jg.WALL_X},
        "tower": {"x": t.x, "y": t.y, "yaw": round(t.yaw / DEG, 2), "half": jg.BLOCK_L / 2},
        "pick": {"x": list(jp.PICK_ZONE[0]), "y": list(jp.PICK_ZONE[1])},
        "block": jp.block_mesh(),
        "blocks": {
            f"{k},{i}": jp._r(jp.tower_block(t, k, i))
            for k in range(1, jg.LAYERS + 1)
            for i in (-1, 0, 1)
        },
        "extras": extras(lay),
        "scenes": scenes(lay, t),
        "page": page_info(),
    }


def render() -> str:
    template = (HERE / "jenga_page.html").read_text(encoding="utf-8")
    data = json.dumps(page_data(), ensure_ascii=False, separators=(",", ":"))
    page = template.replace("<title>젠가 탑과 자세</title>", f"<title>{TITLE}</title>", 1)
    return page.replace("__DATA__", data)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / "turntable.html"
    out.write_text(render(), encoding="utf-8", newline="\n")
    print(f"썼다: {out} ({out.stat().st_size / 1000:.0f} kB)")


if __name__ == "__main__":
    main()
