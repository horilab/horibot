"""젠가 돌림판 3D 페이지 (jenga 갈래 006): 책상 위의 돌림판과 판 위의 탑, 책상 뒤 가장자리에 무는 카메라 받침과 두 고정
카메라의 시야, 판 위 탑에서 나온 끝을 무는 팔.

틀은 젠가 페이지(jenga_page.html)를 같이 쓰고 DATA.page로 머리말과 숫자를 바꾼다. 부품 형상은 parts/turntable.py,
배치와 카메라 셈은 studies/turntable.py다. 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)다.

    uv run python -m horibot_design.pages.turntable_page      # build/pages/turntable.html
"""

from __future__ import annotations

import json

import numpy as np
from build123d import Pos, Rot

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.pages import jenga_page as jp
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import solid
from horibot_design.printcheck import printed_mass_g
from horibot_design.studies import jenga as jg
from horibot_design.studies import turntable as st
from horibot_design.studies.packaging import DEG

TITLE = "젠가 돌림판 배치"
GRAB = (
    3,
    1,
)  # 나온 끝을 무는 블록 (층, 자리): 로봇이 빼는 가장 낮은 층. 자리 -1에서 밀고 판을 180° 돌린 자리다
WAIT = np.radians(jp.WAIT_DEG)
# 카메라 이름 → 시야 뿔의 색 (카메라 1은 파랑, 카메라 2는 보라)
VIEW_COLOR = {"back": "view", "side": "view2"}
FAN = [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1, 1, 2, 3, 1, 3, 4]  # 렌즈와 네 모서리의 뿔


def cams(lay: st.Layout) -> dict[str, st.Cam]:
    """카메라 1 (탑 뒤)과 카메라 2 (왼쪽 70 mm)."""
    return {"back": st.cam1(lay), "side": st.cam2(lay)}


def _color(name: str) -> str:
    if name.startswith("클램프"):
        return "clamp"
    if name == "서보":
        return "servo"
    if name.endswith(" 카메라"):
        return "camera"  # 카메라 기판과 렌즈
    if name.startswith("굴림대") and not name.startswith("굴림대 통"):
        return "steel"  # 625ZZ와 M3 볼트
    if name == "상판":
        return "cap"  # 검정으로 뽑는 것은 젠가 상판뿐이다
    return "white"  # 흰색 출력 부품 (셀 카메라의 U자 받침과 판도 흰색이다)


def _is_stand(name: str) -> bool:
    return name.startswith(("카메라", "클램프"))


def _cone(cam: st.Cam, lay: st.Layout) -> dict:
    """시야 뿔: 렌즈에서 탑 가운데(담을 높이의 가운데)까지 (베이스 좌표)."""
    f, _, _ = cam.axes()
    mid = np.array([0.0, 0.0, (st.SEE_Z[0] + st.SEE_Z[1]) / 2])
    p = cam.frustum(float(f @ (mid - np.asarray(cam.pos)))) + np.array([lay.x, lay.y, 0.0])
    return {"v": [round(float(c), 2) for c in p.ravel()], "i": FAN}


SEAT_LIFT = 40.0  # 상판 바꾸기 장면에서 상판을 들어 올린 높이
PRINT_AT_Y = 120.0  # 뽑는 자세의 상판을 놓은 자리 (돌림판 좌표 y)


def extras(lay: st.Layout, cs: dict[str, st.Cam]) -> dict[str, dict]:
    out = {
        f"tt-{name}": {**jp._mesh(shape), "c": _color(name)}
        for name, shape, _ in st.placed(0.0, lay)
    }
    lifted = solid(Pos(0.0, 0.0, SEAT_LIFT) * tt.top())
    out["seat-top"] = {**jp._mesh(lay.to_base(lifted)), "c": "cap"}
    # 뽑는 자세: 윗면을 책상에 두고 뒤집어 돌림판 왼쪽(+y)에 놓는다
    flipped = solid(Pos(0.0, PRINT_AT_Y, tt.PLATE_TOP) * (Rot(180, 0, 0) * tt.top()))
    out["seat-top-print"] = {**jp._mesh(lay.to_base(flipped)), "c": "cap"}
    for k, cam in cs.items():
        out[f"fov-{k}"] = {**_cone(cam, lay), "c": VIEW_COLOR[k]}
    return out


def _at(lay: st.Layout, x: float, y: float, z: float) -> list[float]:
    return [round(lay.x + x, 1), round(lay.y + y, 1), round(z, 1)]


def _stand_at(lay: st.Layout, x: float, y: float, z: float) -> list[float]:
    return _at(lay, *lay.stand_point((x, y, z)))


def _cam_view(pos: tuple[float, float, float], target: tuple[float, float, float]) -> dict:
    return {"pos": [round(v, 1) for v in pos], "target": [round(v, 1) for v in target]}


def _numbers(cs: dict[str, st.Cam], lay: st.Layout) -> dict[str, dict[str, float]]:
    out = {}
    for k, cam in cs.items():
        e = st.exit_view(cam)
        nb = st.neighbor_view(cam)
        out[k] = {
            "out": st.overhang(cam, lay),
            "seen": e["끝면이 보이는 층 수"],
            "pushed": e["미는 층 수"],
            "angle": e["끝면을 비스듬히 보는 각 [°]"],
            "px": e["1 mm 나올 때 [화소]"],
            "nb_lo": min(nb.values()),
            "nb_hi": max(nb.values()),
        }
    return out


def masses() -> dict[str, float]:
    """뽑는 무게 [g] (어림): 돌림판 부품들과 카메라 받침."""
    made = tt.printed()
    total = {
        name: printed_mass_g(shape, up, preset) * n
        for name, (shape, up, _c, preset, n) in made.items()
    }
    stand = total.pop("turntable_cam_stand")
    return {"turntable": sum(total.values()), "stand": stand}


def scenes(lay: st.Layout, cs: dict[str, st.Cam], t: jg.Tower) -> list[dict]:
    n = _numbers(cs, lay)
    names = [name for name, _, _ in st.placed(0.0, lay)]
    body = [f"tt-{name}" for name in names if not _is_stand(name)]
    stand = [f"tt-{name}" for name in names if _is_stand(name)]
    tower = jp._layers(jg.LAYERS)
    wait = [jp._step(WAIT, 16.0, None, False, "팔은 대기 자세")]
    lo, hi = st.PUSHED
    top = tt.PLATE_TOP + jg.BLOCK_T * jg.LAYERS
    mid_z = (tt.PLATE_TOP + top) / 2
    lens = {k: _at(lay, *cam.pos) for k, cam in cs.items()}
    edge_x = jg.DESK_X[0]  # 책상 뒤 가장자리 (베이스 좌표 x)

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
            "재요. 파이와 OpenRB-150은 책상 밑에 두고 서보는 900 mm 선으로 이어요. 카메라 둘은 책상 뒤 가장자리의 받침 "
            "하나에 달고, 플라스틱 클램프 하나(주황, 치수는 가정)로 물어요. 카메라 1(셀 카메라, 파랑 시야)은 탑 바로 "
            "뒤에서, 카메라 2(HBVCAM, 보라 시야)는 왼쪽 70 mm에서 민 블록이 나오는 면을 봐요.",
            [*body, *stand, "fov-back", "fov-side"],
            tags=[
                {"p": _at(lay, 0.0, 60.0, 30.0), "t": "돌림판 (놓기만)"},
                {"p": _stand_at(lay, -40.0, -20.0, 60.0), "t": "카메라 받침 + 클램프 하나"},
                {"p": lens["back"], "t": "카메라 1 (셀 카메라)"},
                {"p": lens["side"], "t": "카메라 2 (HBVCAM)"},
                {"p": [jg.DESK_X[1], 120.0, 0.0], "t": "사람 쪽 (앞)"},
                {"p": [60.0, jg.DESK_Y[1], 0.0], "t": "책장 쪽 (클램프 못 묾)"},
            ],
            cam=_cam_view((760.0, 640.0, 640.0), (20.0, 170.0, 110.0)),
        ),
        scene(
            "body",
            "돌림판",
            "돌림판 몸통",
            f"판(지름 {2 * tt.PLATE_R:.0f})은 탑보다 작아요. 판이 탑 면 안쪽에 있어야 그리퍼 몸통이 판 옆으로 내려가 "
            f"아래층의 나온 끝도 물어요. 판 윗면은 책상에서 {tt.PLATE_TOP:.0f} mm예요: 서보 뒷면 밑 선 자리 "
            f"{tt.SERVO_SEAT:g} + 서보와 혼 {tt.HORN_TOP - tt.SERVO_SEAT:g} + 통 {tt.DRUM_TOP - tt.HORN_TOP:g} + 틈 "
            f"{tt.CENTER_UNDER - tt.DRUM_TOP:.1f} + 판 {tt.PLATE_TOP - tt.CENTER_UNDER:.1f}. 판 둘레의 치마가 굴림대와 "
            "서보 쪽으로 먼지가 떨어지는 것을 막고, 누름쇠 셋이 판이 들리는 것을 잡아요. 잠금 손잡이(나비나사)는 손으로 "
            "돌려 볼 때 판을 아무 각도에서나 잡아요. 서보 선은 받침 테의 홈으로 뒤(-x)에 나가요. 받침은 판 둘레 밖으로 "
            "귀만 나오고, 로봇 쪽(-y)에는 아무것도 없어요.",
            body,
            tower=[],
            tags=[
                {
                    "p": _at(lay, 0.0, 0.0, tt.PLATE_TOP + 4.0),
                    "t": f"판 (지름 {2 * tt.PLATE_R:.0f})",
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
            "판과 핀을 뗀 모습이에요. 서보(XL330-M288)가 가운데에 서고, 혼에 단 통이 핀 하나로 판과 같이 돌아요 "
            f"(통의 핀 구멍은 {360 // tt.PIN_COUNT}°마다 {tt.PIN_COUNT}개). 판은 625ZZ 굴림대 넷 위에 얹히고, "
            "가운데는 판 밑면의 홈이 잡아요.",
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
            "stand",
            "카메라 받침",
            "카메라 받침: 클램프 하나로",
            f"발을 책상 뒤 가장자리에 얹고 걸이가 가장자리 뒷면에 걸려, 다시 물어도 같은 자리에 와요. 클램프는 날개 "
            f"({tt.WING[0]:.0f} × {tt.WING[1] - tt.STAND_W / 2:.0f} mm)를 물어요. 버팀대가 가장자리 밖으로 비스듬히 "
            f"올라 팔을 받쳐요. 팔이 가장자리 밖으로 {-tt.ARM_X[0]:.0f} mm 나가요. 카메라는 12-02에 뽑은 셀 카메라의 U자 "
            f"받침(흰색)을 옮겨 M3 × {tt.PAN_BOLT:.0f} 하나로 달아요: 좌우로 돌려 맞추고 조여요. 카메라 2의 판은 "
            "HBVCAM 기판을 잰 뒤에 그려서, 여기에는 셀 카메라의 것을 자리만 보이게 두었어요. 버팀대와 팔은 두 카메라 "
            "화면 밖이에요 (셈).",
            [*stand, "tt-받침", "tt-테", "tt-상판"],
            tower=[],
            tags=[
                {"p": _stand_at(lay, tt.FOOT[0], 0.0, 8.0), "t": "발 (책상 위)"},
                {"p": _stand_at(lay, tt.CLAMP_AT[0], tt.CLAMP_AT[1], 24.0), "t": "날개 + 클램프"},
                {"p": _stand_at(lay, -30.0, -6.0, 70.0), "t": "버팀대"},
                {"p": _stand_at(lay, tt.PAN_X, 0.0, tt.LENS_Z + 30.0), "t": "카메라 1"},
                {
                    "p": _stand_at(lay, tt.PAN_X, tt.CAM2_Y[-1], tt.LENS_Z + 30.0),
                    "t": "카메라 2 자리",
                },
            ],
            cam=_cam_view(
                (edge_x + 230.0, lay.y + 300.0, 260.0), (edge_x - 50.0, lay.y + 30.0, 80.0)
            ),
        ),
        scene(
            "cam1",
            "카메라",
            "카메라 1: 탑 뒤에서 뒷면",
            "셀 카메라(긴 변 74°, 세워 닮)가 탑 뒷면을 정면으로 봐요. 미는 방향이 화면의 좌우라, 민 블록과 바로 "
            "위층, 받침과 책상이 한 장에 같이 들어요. 책상에서 16층 꼭대기까지 담으려면 렌즈가 탑 면에서 "
            f"{st.view_distance(st.CELL):.0f} mm라, 책상 뒤 가장자리 밖으로 {n['back']['out']:.0f} mm 나가요. "
            f"반대편으로 나온 끝은 옆모습으로 봐요 (1 mm 나올 때 {n['back']['px']:.1f}화소). 이웃이 1 mm 끌려 나오면 "
            f"{n['back']['nb_lo']:.1f} ~ {n['back']['nb_hi']:.1f}화소 움직여요.",
            [*body, *stand, "fov-back"],
            tags=[
                {"p": lens["back"], "t": f"렌즈: 책상 뒤 끝 밖 {n['back']['out']:.0f} mm"},
                {"p": _at(lay, -tt.TOWER_HALF, 0.0, mid_z), "t": "탑 뒷면"},
            ],
            cam=_cam_view((lay.x + 330.0, lay.y + 520.0, 420.0), (lay.x - 160.0, lay.y, 140.0)),
        ),
        scene(
            "cam2",
            "카메라",
            "카메라 2: 나오는 면을 뒤에서",
            f"HBVCAM(긴 변 54°)을 카메라 1의 왼쪽 {tt.CAM2_Y[-1]:.0f} mm에 달고 {abs(st.cam2_yaw(lay)):.0f}° 돌려, 민 "
            f"블록이 나오는 면(+y)을 뒤에서 봐요. 나오는 끝면은 {n['side']['angle']:.0f}°로 스쳐 봐서 무늬는 못 읽지만, "
            f"미는 {lo}~{hi}층이 다 들고 블록이 1 mm 나오면 화면에서 {n['side']['px']:.1f}화소 움직여요. 이웃이 1 mm "
            f"끌려 나오면 {n['side']['nb_lo']:.1f} ~ {n['side']['nb_hi']:.1f}화소예요. 책상 왼쪽 변은 책장 옆판이 막아 "
            "클램프를 못 물고, 앞 가장자리는 탑에서 72 mm라 미는 층이 한 장에 다 들지 않아서 뒤에 둬요.",
            [*body, *stand, "fov-side"],
            tags=[
                {"p": lens["side"], "t": "카메라 2 렌즈"},
                {"p": _at(lay, 0.0, tt.TOWER_HALF, mid_z), "t": "나오는 면 (+y)"},
            ],
            cam=_cam_view(
                (lay.x + 420.0, lay.y + 480.0, 460.0), (lay.x - 130.0, lay.y + 40.0, 130.0)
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


def page_info(lay: st.Layout, cs: dict[str, st.Cam]) -> dict:
    n = _numbers(cs, lay)
    g = masses()
    return {
        "eyebrow": "HORIBOT · 젠가 · jenga 갈래 006 돌림판",
        "title": TITLE,
        "lede": "돌림판과 고정 카메라 받침을 따로 뽑아 책상에 놓은 모습이에요. 돌림판은 놓기만 하고, 카메라 둘은 책상 "
        "뒤 가장자리의 받침 하나에 달아 클램프 하나로 물어요. 판이 탑을 돌려 미는 끝면을 로봇 쪽으로 가져오고, 고정 "
        "카메라 둘이 탑을 봐요.",
        "spec": [
            [
                "판",
                f"지름 {2 * tt.PLATE_R:.0f} · 윗면이 책상에서 {tt.PLATE_TOP:.0f} mm · 멈춤 홈 없이 360° 돎",
            ],
            ["굴림대", "625ZZ 넷 · 가운데는 판 밑면의 홈이 잡음 · 누름쇠 셋이 들림을 막음"],
            [
                "서보",
                f"XL330-M288, 판 밑 가운데 · 핀 하나로 판과 이음 (통 구멍 {360 // tt.PIN_COUNT}°마다) · "
                "900 mm 선으로 책상 밑 OpenRB-150에",
            ],
            [
                "책상에 놓기",
                "물지 않음 · 로봇이 닿기 전에 탑과 같이 자리를 잼 · 받침이 판 위 탑보다 세게 눌려 탑이 먼저 밀림 (셈)",
            ],
            [
                "카메라 받침",
                f"책상 뒤 가장자리에 걸고 플라스틱 클램프 하나 · 가장자리 밖으로 {-tt.ARM_X[0]:.0f} mm · "
                "셀 카메라 U자 받침을 옮겨 닮",
            ],
            [
                "화각 (12-13 실측)",
                f"셀 카메라 긴 변 {st.CELL.fov:g}° · HBVCAM {st.HBV.fov:g}° · 둘 다 세워 닮",
            ],
            [
                "카메라 1",
                f"셀 카메라 · 탑 뒷면 정면 · 책상 뒤 끝 밖 {n['back']['out']:.0f} mm · 책상에서 16층 꼭대기까지",
            ],
            [
                "카메라 2",
                f"HBVCAM · 왼쪽 {tt.CAM2_Y[-1]:.0f} mm · 나오는 면을 {n['side']['angle']:.0f}°로 스침 · 1 mm에 "
                f"{n['side']['px']:.1f}화소",
            ],
            [
                "출력 (검정, 어림)",
                f"모두 {g['turntable'] + g['stand']:.0f} g · 돌림판 {g['turntable']:.0f} g · 카메라 받침 {g['stand']:.0f} g",
            ],
            [
                "팔 (Fable 셈)",
                "나온 끝 물기 1~12층 · 판을 돌려 뺄 수 있는 블록 36개 가운데 29개 (책상 위 26)",
            ],
            [
                "확인 필요",
                "클램프, XL330 혼 나사, 서보 뒷면 플러그, 굴림대 통과 핀 구멍의 맞춤, HBVCAM 기판, 셀 카메라 렌즈 "
                "길이, 책상 뒤 가장자리에서 벽까지 (뽑기 전에 잼)",
            ],
        ],
    }


def page_data(lay: st.Layout | None = None) -> dict:
    lay = lay or st.Layout()
    cs = cams(lay)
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
        "extras": extras(lay, cs),
        "scenes": scenes(lay, cs, t),
        "page": page_info(lay, cs),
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
