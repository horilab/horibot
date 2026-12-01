"""셀 카메라 받침의 3D 페이지 (0018): 모니터 윗변에 얹은 받침을 좌우·위아래로 돌려 보고 펼쳐 본다.

부품 형상은 parts/cell_camera.py가 낸다. 받침과 카메라는 제 좌표의 메시로 넘기고, 화면이 좌우·위아래 축에 놓는다.

    uv run python -m horibot_design.pages.cell_camera_page
"""

from __future__ import annotations

import json

from build123d import Compound, Pos

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.parts import cell_camera as cc
from horibot_design.parts.shapes import box, cyl_z, solid
from horibot_design.printcheck import printed_mass_g


def _mesh(shape: Compound) -> dict:
    verts, tris = shape.tessellate(0.05, 0.25)
    return {
        "v": [round(c, 2) for v in verts for c in (v.X, v.Y, v.Z)],
        "i": [k for tri in tris for k in tri],
    }


def _camera_pieces() -> dict[str, Compound]:
    """카메라 모형을 색이 다른 조각으로 (판 좌표)."""
    p = cc.PCB / 2
    pcb = box(-p, p, -p, p, cc.PCB_Z, cc.PCB_Z + cc.PCB_T)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            pcb -= cyl_z(
                1.1,
                cc.PCB_Z - 0.01,
                cc.PCB_Z + cc.PCB_T + 0.01,
                x=sx * cc.HOLE_PITCH / 2,
                y=sy * cc.HOLE_PITCH / 2,
            )
    top = cc.PCB_Z + cc.PCB_T
    s = cc.LENS_SEAT / 2
    lens = box(-s, s, -s, s, top, top + cc.LENS_SEAT_H)
    lens += cyl_z(cc.LENS_D / 2, top + cc.LENS_SEAT_H, top + cc.LENS_SEAT_H + cc.LENS_L)
    return {"pcb": solid(pcb), "lens": solid(lens), "conn": cc.connector()}


def page_data() -> dict:
    pose = cc.Pose()
    leg_angle, _ = cc.back_leg_contact()
    masses = {
        name: round(printed_mass_g(shape, up, preset), 1)
        for name, (shape, up, _color, preset) in cc.printed().items()
    }
    lens_tip = cc.PCB_Z + cc.PCB_T + cc.LENS_SEAT_H + cc.LENS_L
    return {
        "meshes": {
            "monitor": _mesh(Pos(pose.x + 25.0, 0.0, 0.0) * cc.monitor()),
            "seat": _mesh(Pos(pose.x, 0.0, 0.0) * cc.seat()),
            "leg": _mesh(Pos(pose.x, 0.0, 0.0) * cc.back_leg(leg_angle)),
            "yoke": _mesh(cc.yoke()),
            "frame": _mesh(cc.frame()),
            **{k: _mesh(v) for k, v in _camera_pieces().items()},
            "nut_pan": _mesh(Pos(pose.x, 0.0, 0.0) * cc.nuts()["pan"]),
            "nut_hinge": _mesh(Pos(pose.x, 0.0, 0.0) * cc.nuts()["hinge"]),
            "nut_tilt": _mesh(cc.nuts()["tilt"]),
            "nut_m2": _mesh(cc.nuts()["m2"]),
        },
        "dims": {
            "x": pose.x,
            "panY": cc.PAN_Y,
            "plateT": cc.PLATE_T,
            "tiltZ": cc.TILT_Z,
            "tiltZf": cc.TILT_ZF,
            "camOff": cc.CAM_OFF,
            "lensTip": lens_tip,
            "bezel": cc.MON_BEZEL,
            "monTop": cc.MON_TOP_T,
            "lipDown": cc.LIP_DOWN,
            "axY": cc.AX_Y,
            "axZ": cc.AX_Z,
            "legAngle": leg_angle,
            "connGap": round(cc.connector().distance_to(cc.frame()), 2),
            "boltPast": {k: round(v, 1) for k, v in cc.bolt_past_nut().items()},
        },
        "pose": {"pan": pose.pan, "tilt": pose.tilt},
        "masses": masses,
        "labels": cc.LABELS,
    }


def render() -> str:
    template = (HERE / "cell_camera_page.html").read_text(encoding="utf-8")
    data = json.dumps(page_data(), ensure_ascii=False, separators=(",", ":"))
    return template.replace("__DATA__", data)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / "cell_camera.html"
    out.write_text(render(), encoding="utf-8", newline="\n")
    print(f"썼다: {out} ({out.stat().st_size / 1000:.0f} kB)")


if __name__ == "__main__":
    main()
