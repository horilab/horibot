"""젠가 돌림판 3D 페이지 (jenga 갈래 006): 책상 위의 돌림판 한 벌과 판 위의 탑, 고정 카메라 자리 후보와 그 시야, 판
위 탑에서 나온 끝을 무는 팔.

틀은 젠가 페이지(jenga_page.html)를 같이 쓰고 DATA.page로 머리말과 숫자를 바꾼다. 부품 형상은 parts/turntable.py,
배치와 카메라 셈은 studies/turntable.py다. 카메라 기둥과 팔은 자리를 보는 모형(네모 기둥과 카메라 머리 덩어리)이고,
뽑을 형상은 자리를 고른 뒤에 그린다. 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)다.

    uv run python -m horibot_design.pages.turntable_page      # build/pages/turntable.html
"""

from __future__ import annotations

import json

import numpy as np

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.pages import jenga_page as jp
from horibot_design.parts import turntable as tt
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
VIEW_COLOR = {"back": "view", "exit": "view2", "high": "view2", "out": "view2"}
FAN = [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1, 1, 2, 3, 1, 3, 4]  # 렌즈와 네 모서리의 뿔


def cams(lay: st.Layout) -> dict[str, st.Cam]:
    """카메라 1 (뒤)과 카메라 2의 두 안 (가: 왼쪽 밖 비스듬히, 나: 왼쪽 끝 높은 기둥), 견준 것 (끝면 정면)."""
    return {
        "back": st.cam_back(st.CELL, lay),
        "exit": st.cam_exit(st.HBV, lay=lay),
        "high": st.cam_high(st.HBV, "left", lay=lay),
        "out": st.cam_out(st.HBV, "+y", lay=lay),
    }


def _color(name: str) -> str:
    if name.startswith("클램프"):
        return "clamp"
    if name == "서보":
        return "servo"
    if name == "OpenRB":
        return "camera"
    if name.startswith("굴림대") and not name.startswith("굴림대 통"):
        return "steel"  # 625ZZ와 M3 볼트
    return "cap"  # 검정 출력 부품


def _cone(cam: st.Cam, lay: st.Layout) -> dict:
    """시야 뿔: 렌즈에서 탑 가운데(담을 높이의 가운데)까지 (베이스 좌표)."""
    f, _, _ = cam.axes()
    mid = np.array([0.0, 0.0, (st.SEE_Z[0] + st.SEE_Z[1]) / 2])
    p = cam.frustum(float(f @ (mid - np.asarray(cam.pos)))) + np.array([lay.x, lay.y, 0.0])
    return {"v": [round(float(c), 2) for c in p.ravel()], "i": FAN}


def extras(lay: st.Layout, cs: dict[str, st.Cam]) -> dict[str, dict]:
    out = {
        f"tt-{name}": {**jp._mesh(shape), "c": _color(name)}
        for name, shape, _ in st.placed(0.0, lay)
    }
    for k, cam in cs.items():
        out[f"pillar-{k}"] = {**jp._mesh(lay.to_base(st.pillar(cam))), "c": "gauge"}
        out[f"fov-{k}"] = {**_cone(cam, lay), "c": VIEW_COLOR[k]}
    return out


def _at(lay: st.Layout, x: float, y: float, z: float) -> list[float]:
    return [round(lay.x + x, 1), round(lay.y + y, 1), round(z, 1)]


def _cam_view(pos: tuple[float, float, float], target: tuple[float, float, float]) -> dict:
    return {"pos": [round(v, 1) for v in pos], "target": [round(v, 1) for v in target]}


def _numbers(cs: dict[str, st.Cam], lay: st.Layout) -> dict[str, dict[str, float]]:
    out = {}
    for k, cam in cs.items():
        e = st.exit_view(cam)
        out[k] = {
            "out": st.overhang(cam, lay),
            "seen": e["끝면이 보이는 층 수"],
            "pushed": e["미는 층 수"],
            "angle": e["끝면을 비스듬히 보는 각 [°]"],
            "px": e["1 mm 나올 때 [화소]"],
            "z": cam.pos[2],
        }
    return out


def scenes(lay: st.Layout, cs: dict[str, st.Cam], t: jg.Tower) -> list[dict]:
    n = _numbers(cs, lay)
    body = [f"tt-{name}" for name, _, _ in st.placed(0.0, lay)]
    tower = jp._layers(jg.LAYERS)
    wait = [jp._step(WAIT, 16.0, None, False, "팔은 대기 자세")]
    lo, hi = st.PUSHED
    d_back = st.view_distance(st.CELL)
    top = tt.PLATE_TOP + jg.BLOCK_T * jg.LAYERS
    mid_z = (tt.PLATE_TOP + top) / 2
    lens = {k: _at(lay, *cam.pos) for k, cam in cs.items()}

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
            "돌림판은 지금 탑 자리(앞 170, 왼쪽 180)에 서요. 띠가 책상 뒤 가장자리까지 가서, 뒤 판의 턱을 걸고 "
            "플라스틱 클램프 둘(주황, 치수는 가정)로 물어요. 카메라 1(셀 카메라, 파랑 시야)은 뒤에서, 카메라 2(HBVCAM, "
            "보라 시야)는 (가) 안대로 책상 왼쪽 밖에서 봐요. 로봇은 탑의 로봇 쪽 면에서 밀고, 판을 180° 돌려 반대편으로 "
            "나온 끝을 로봇 쪽으로 가져와 물어요. 기둥과 팔은 자리를 보는 모형이에요.",
            [*body, "pillar-back", "fov-back", "pillar-exit", "fov-exit"],
            tags=[
                {"p": _at(lay, -lay.edge + 20.0, -40.0, 12.0), "t": "뒤 판 + 클램프 둘"},
                {"p": lens["back"], "t": "카메라 1 (셀 카메라)"},
                {"p": lens["exit"], "t": "카메라 2 (가) HBVCAM"},
                {"p": [jg.DESK_X[1], 120.0, 0.0], "t": "사람 쪽 (앞)"},
                {"p": [60.0, jg.DESK_Y[1], 0.0], "t": "책장 쪽 (클램프 못 묾)"},
            ],
            cam=_cam_view((760.0, 640.0, 640.0), (40.0, 170.0, 110.0)),
        ),
        scene(
            "body",
            "배치",
            "돌림판 몸통",
            f"판(지름 {2 * tt.PLATE_R:.0f})은 탑보다 작아요. 판이 탑 면 안쪽에 있어야 그리퍼 몸통이 판 옆으로 내려가 "
            f"아래층의 나온 끝도 물어요. 판 윗면은 책상에서 {tt.PLATE_TOP:.0f} mm예요: 서보 뒷면 밑 선 자리 "
            f"{tt.SERVO_SEAT:g} + 서보와 혼 {tt.HORN_TOP - tt.SERVO_SEAT:g} + 통 {tt.DRUM_TOP - tt.HORN_TOP:g} + 틈 "
            f"{tt.CENTER_UNDER - tt.DRUM_TOP:.1f} + 판 {tt.PLATE_TOP - tt.CENTER_UNDER:.1f}. 판 둘레의 치마가 굴림대와 "
            "서보 쪽으로 먼지가 떨어지는 것을 막고, 누름쇠 셋이 판이 들리는 것을 잡아요. 잠금 손잡이(나비나사)는 손으로 "
            "돌려 볼 때 판을 아무 각도에서나 잡아요. 돌림판 몸통의 부품은 다 검정으로 뽑아요.",
            body,
            tower=[],
            tags=[
                {
                    "p": _at(lay, 0.0, 0.0, tt.PLATE_TOP + 4.0),
                    "t": f"판 (지름 {2 * tt.PLATE_R:.0f})",
                },
                {"p": _at(lay, tt.ORB_X, 0.0, tt.TRAY_TOP + 2.0), "t": "OpenRB-150 통과 뚜껑"},
                {"p": _at(lay, -lay.edge + 30.0, 60.0, tt.REAR_T + 2.0), "t": "뒤 판"},
            ],
            cam=_cam_view((lay.x + 230.0, lay.y - 330.0, 260.0), (lay.x - 60.0, lay.y, 10.0)),
        ),
        scene(
            "inside",
            "배치",
            "판을 뗀 속",
            "판과 핀, 보드 뚜껑을 뗀 모습이에요. 서보(XL330-M288)가 가운데에 서고, 혼에 단 통이 핀 하나로 판과 같이 "
            f"돌아요 (통의 핀 구멍은 {360 // tt.PIN_COUNT}°마다 {tt.PIN_COUNT}개). 판은 625ZZ 굴림대 넷 위에 얹히고, "
            "가운데는 판 밑면의 홈이 잡아요. OpenRB-150은 띠 위의 통에 들고, 밀어 끼우는 뚜껑으로 덮어요.",
            [k for k in body if k not in ("tt-판", "tt-핀", "tt-뚜껑")],
            tower=[],
            tags=[
                {"p": _at(lay, 0.0, 0.0, tt.DRUM_TOP + 60.0), "t": "서보와 통 (핀 구멍)"},
                {
                    "p": _at(lay, tt.ROLLER_R * 0.7071, -tt.ROLLER_R * 0.7071, tt.TRACK_Z),
                    "t": "굴림대 (625ZZ)",
                },
                {"p": _at(lay, tt.ORB_X, 0.0, tt.ORB_BOARD_Z + 4.0), "t": "OpenRB-150"},
            ],
            cam=_cam_view((lay.x + 180.0, lay.y - 250.0, 300.0), (lay.x - 50.0, lay.y, 10.0)),
        ),
        scene(
            "cam1",
            "카메라",
            "카메라 1: 뒤에서 탑 뒷면",
            "셀 카메라(긴 변 74°, 세워 닮)를 뒤 판의 기둥에 달아 탑 뒷면을 정면으로 봐요. 미는 방향이 화면의 좌우라, "
            "민 블록과 바로 위층, 안 도는 받침과 책상이 한 장에 같이 들어요. 책상에서 16층 꼭대기까지 담으려면 렌즈가 "
            f"탑 면에서 {d_back:.0f} mm라, 책상 뒤 가장자리 밖으로 {n['back']['out']:.0f} mm 나가요. 반대편으로 나온 "
            f"끝은 옆모습만 보여요 (1 mm 나올 때 {n['back']['px']:.1f}화소).",
            [*body, "pillar-back", "fov-back"],
            tags=[
                {"p": lens["back"], "t": f"렌즈: 책상 뒤 끝 밖 {n['back']['out']:.0f} mm"},
                {"p": _at(lay, -tt.TOWER_HALF, 0.0, mid_z), "t": "탑 뒷면"},
            ],
            cam=_cam_view((lay.x + 330.0, lay.y + 520.0, 420.0), (lay.x - 160.0, lay.y, 140.0)),
        ),
        scene(
            "cam2a",
            "카메라 2 고르기",
            "(가) 왼쪽 밖에서 비스듬히",
            f"카메라 2(HBVCAM, 긴 변 54°)를 책상 왼쪽 끝 밖으로 {n['exit']['out']:.0f} mm, 뒤 판 옆에 선 기둥에 달아요. "
            f"민 블록이 나오는 면의 끝면을 {n['exit']['angle']:.0f}° 비스듬히 봐요. 미는 {lo}~{hi}층의 끝면이 "
            f"{n['exit']['seen']:.0f}층 다 들고, 블록이 1 mm 나오면 화면에서 {n['exit']['px']:.1f}화소 움직여요. "
            "끝면의 펜 무늬도 읽어요. 팔은 사람이 앉는 앞쪽이 아니라 왼쪽 뒤로 나가요. Fable이 추천한 안이에요.",
            [*body, "pillar-back", "pillar-exit", "fov-exit"],
            tags=[
                {"p": lens["exit"], "t": f"렌즈: 책상 왼쪽 밖 {n['exit']['out']:.0f} mm"},
                {"p": _at(lay, 0.0, tt.TOWER_HALF, mid_z), "t": "나오는 면"},
            ],
            cam=_cam_view(
                (lay.x + 480.0, lay.y + 420.0, 520.0), (lay.x - 90.0, lay.y + 90.0, 120.0)
            ),
        ),
        scene(
            "cam2b",
            "카메라 2 고르기",
            "(나) 왼쪽 끝 높은 기둥",
            f"카메라 2를 책상 왼쪽 끝 안에 세운 높은 기둥에 달아, 렌즈 {n['high']['z']:.0f} mm에서 내려다봐요. 책상 "
            "밖으로 나가지 않고, 탑 윗면도 다 봐요 (탑 방향, 맨 위층 놓기, 사람 손). 끝면은 "
            f"{n['high']['angle']:.0f}°로 스쳐 봐서 무늬는 못 읽고, 나온 끝의 윗모습으로 움직임을 봐요 (1 mm 나올 때 "
            f"{n['high']['px']:.1f}화소).",
            [*body, "pillar-back", "pillar-high", "fov-high"],
            tags=[
                {"p": lens["high"], "t": f"렌즈 높이 {n['high']['z']:.0f} mm"},
                {"p": _at(lay, 0.0, tt.TOWER_HALF, mid_z), "t": "나오는 면"},
            ],
            cam=_cam_view(
                (lay.x + 760.0, lay.y + 560.0, 760.0), (lay.x - 60.0, lay.y + 60.0, 250.0)
            ),
        ),
        scene(
            "cam2x",
            "카메라 2 고르기",
            "견줌: 끝면을 정면으로",
            f"끝면을 정면으로 보려면 책상 왼쪽 밖으로 {n['out']['out']:.0f} mm 내밀어야 탑 전체가 들어요. 그런데 블록이 "
            f"카메라 쪽으로 다가올 뿐이라, 1 mm 나와도 화면에서 {n['out']['px']:.1f}화소밖에 안 움직여요. 그래서 정면 "
            "대신 비스듬히((가))나 위에서((나)) 봐요.",
            [*body, "pillar-back", "pillar-out", "fov-out"],
            tags=[{"p": lens["out"], "t": f"렌즈: 책상 왼쪽 밖 {n['out']['out']:.0f} mm"}],
            cam=_cam_view(
                (lay.x + 640.0, lay.y + 520.0, 520.0), (lay.x - 20.0, lay.y + 200.0, 130.0)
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
    return {
        "eyebrow": "HORIBOT · 젠가 · jenga 갈래 006 돌림판",
        "title": TITLE,
        "lede": "돌림판과 고정 카메라 기둥 한 벌을 책상에 놓은 모습이에요. 판이 탑을 돌려 미는 끝면을 로봇 쪽으로 "
        "가져오고, 고정 카메라 둘이 탑을 봐요. 카메라 2의 자리 두 안 (가)와 (나)를 장면으로 견줘 보고 골라 주세요. "
        "카메라 기둥과 팔은 자리를 보는 모형이고, 고른 뒤에 뽑을 모양을 그려요.",
        "spec": [
            [
                "판",
                f"지름 {2 * tt.PLATE_R:.0f} · 윗면이 책상에서 {tt.PLATE_TOP:.0f} mm · 멈춤 홈 없이 360° 돎",
            ],
            ["굴림대", "625ZZ 넷 · 가운데는 판 밑면의 홈이 잡음 · 누름쇠 셋이 들림을 막음"],
            [
                "서보",
                f"XL330-M288, 판 밑 가운데 · 핀 하나로 판과 이음 (통 구멍 {360 // tt.PIN_COUNT}°마다)",
            ],
            ["책상에 붙이기", "뒤 판의 턱을 책상 뒤 가장자리에 걸고 플라스틱 클램프 둘로 묾"],
            [
                "화각 (12-13 실측)",
                f"셀 카메라 긴 변 {st.CELL.fov:g}° · HBVCAM {st.HBV.fov:g}° · 둘 다 세워 닮",
            ],
            [
                "카메라 1",
                f"셀 카메라 · 뒤에서 탑 뒷면 정면 · 책상 뒤 끝 밖 {n['back']['out']:.0f} mm",
            ],
            [
                "카메라 2 (가)",
                f"HBVCAM · 책상 왼쪽 밖 {n['exit']['out']:.0f} mm · 끝면을 {n['exit']['angle']:.0f}° 비스듬히 · "
                f"1 mm에 {n['exit']['px']:.1f}화소",
            ],
            [
                "카메라 2 (나)",
                f"HBVCAM · 왼쪽 끝 높은 기둥 (렌즈 {n['high']['z']:.0f} mm) · 끝면을 "
                f"{n['high']['angle']:.0f}°로 스침 · 1 mm에 {n['high']['px']:.1f}화소",
            ],
            [
                "팔 (Fable 셈)",
                "나온 끝 물기 1~12층 · 판을 돌려 뺄 수 있는 블록 36개 가운데 29개 (책상 위 26)",
            ],
            [
                "확인 필요",
                "클램프, XL330 혼 나사, 서보 뒷면 플러그, 굴림대 통과 핀 구멍의 맞춤 (뽑기 전에 잼)",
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
