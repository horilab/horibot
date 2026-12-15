"""출력 준비 도구 (docs/decisions/0035-slicer-automation.md): 값 파일, 검사, 묶기, 실패하면 파일을 내지 않기.
스튜디오가 깔린 PC에서는 시험편 하나를 실제로 잘라 본다."""

from __future__ import annotations

import json
import math
import re
import subprocess
import zipfile
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest
from build123d import Box, Compound, Cylinder, Pos

from horibot_design import slicing as sl

CFG = sl.load_config()
NOZZLE_LINE = (
    "[2026-11-14 17:01:21.691221] [0x0000a730] [error]   3198: nozzle_volume_type not found, when different_extruder "
    "or multiple extruder, new_printer_name Bambu Lab P1S 0.4 nozzle, extruder_count 1"
)


def _write(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding="utf-8")


def _settings(preset: str) -> dict[str, Any]:
    """값 파일의 핵심 설정을 스튜디오가 3MF에 쓰는 모양으로 (어떤 칸은 목록, 속도는 노즐 종류마다)."""
    values: dict[str, Any] = dict(CFG.keys_for(preset))
    for key in (
        "filament_settings_id",
        "filament_density",
        "nozzle_diameter",
        "textured_plate_temp_initial_layer",
    ):
        values[key] = [values[key]]
    values["outer_wall_speed"] = [values["outer_wall_speed"], "350"]
    values["filament_colour"] = ["#FFFFFF"]
    return values


def _sliced(settings: dict[str, Any], gcode: str = "M140 S55\nM190 S55\n", **kw: Any) -> sl.Sliced:
    plates = kw.get("plates", (sl.PlateInfo(1, 600.0, 5.0, False, False, ("a.stl",)),))
    return sl.Sliced(plates, settings, gcode, None, kw.get("transforms", ()))


def test_config_holds_documented_values() -> None:
    strength = CFG.keys_for("strength")
    assert strength["wall_loops"] == "6" and strength["sparse_infill_density"] == "25%"
    assert strength["curr_bed_type"] == CFG.bed_type == "Textured PEI Plate"
    assert CFG.keys_for("standard")["wall_loops"] == "2"
    assert "filament_colour" in CFG.sha_ignore


def test_flatten_follows_inherits(tmp_path: Path) -> None:
    _write(
        tmp_path / "process" / "child.json",
        {"name": "Child", "inherits": "Base", "wall_loops": "6"},
    )
    _write(
        tmp_path / "process" / "sub" / "base.json",
        {
            "name": "Base",
            "inherits": "",
            "wall_loops": "2",
            "layer_height": "0.2",
            "instantiation": "false",
        },
    )
    flat = sl.flatten(tmp_path, "process", "Child")
    assert flat["wall_loops"] == "6" and flat["layer_height"] == "0.2"
    assert flat["inherits"] == "" and flat["from"] == "system" and "instantiation" not in flat
    with pytest.raises(KeyError):
        sl.flatten(tmp_path, "process", "Missing")


def test_flatten_pulls_in_include_files(tmp_path: Path) -> None:
    # 2.9의 프리셋 묶음은 G-code 틀과 일반 틀을 따로 둔 파일에서 끌어온다. 상위 < 끌어온 파일 < 자기 값
    _write(
        tmp_path / "machine" / "common.json",
        {"name": "Common", "inherits": "", "start_gcode": "short", "flow": "1"},
    )
    _write(
        tmp_path / "machine" / "template.json",
        {"name": "Template", "instantiation": "false", "start_gcode": "P1S", "flow": "0.95"},
    )
    _write(
        tmp_path / "machine" / "printer.json",
        {"name": "Printer", "inherits": "Common", "include": ["Template"], "flow": "0.98"},
    )
    _write(tmp_path / "machine" / "broken.json", {"name": "Broken", "include": ["Missing"]})
    flat = sl.flatten(tmp_path, "machine", "Printer")
    assert flat["start_gcode"] == "P1S" and flat["flow"] == "0.98"
    assert flat["name"] == "Printer" and "include" not in flat and "instantiation" not in flat
    with pytest.raises(KeyError):
        sl.flatten(tmp_path, "machine", "Broken")


def test_key_settings_compare_first_value() -> None:
    for preset in CFG.process:
        assert sl.setting_problems(_settings(preset), CFG.keys_for(preset)) == []
    wrong = sl.setting_problems(
        _settings("strength") | {"wall_loops": "4"}, CFG.keys_for("strength")
    )
    assert len(wrong) == 1 and "wall_loops" in wrong[0]
    missing = _settings("standard")
    del missing["enable_support"]
    assert any(
        "enable_support" in p for p in sl.setting_problems(missing, CFG.keys_for("standard"))
    )
    assert (
        sl.setting_problems(
            _settings("strength") | {"layer_height": "0.20"}, CFG.keys_for("strength")
        )
        == []
    )


def test_settings_fingerprint_ignores_colour_only() -> None:
    a = _settings("strength")
    b = a | {"filament_colour": ["#202020"]}
    c = a | {"wall_loops": "5"}
    assert sl.settings_sha(a, CFG.sha_ignore) == sl.settings_sha(b, CFG.sha_ignore)
    assert sl.settings_sha(a, CFG.sha_ignore) != sl.settings_sha(c, CFG.sha_ignore)
    empty = sl.PrintConfig(**{**CFG.__dict__, "settings_sha": {"strength": ""}})
    assert "기준 지문이 없다" in sl.fingerprint_problems(empty, "strength", a)[0]
    right = sl.PrintConfig(
        **{**CFG.__dict__, "settings_sha": {"strength": sl.settings_sha(a, CFG.sha_ignore)}}
    )
    assert sl.fingerprint_problems(right, "strength", b) == []
    assert "다르다" in sl.fingerprint_problems(right, "strength", c)[0]


def test_log_lets_only_exact_harmless_lines_through() -> None:
    nozzle = sl.TAG.search(NOZZLE_LINE).group(2)  # pyright: ignore[reportOptionalMemberAccess]
    cfg = replace(
        CFG,
        harmless=frozenset(
            {("error", nozzle), ("warning", "tree support default to organic support")}
        ),
    )
    harmless = (
        NOZZLE_LINE
        + "\n[trace] Initializing\n[2026] [0x1] [warning] tree support default to organic support\n"
    )
    assert sl.log_problems(cfg, 0, harmless) == []
    near = NOZZLE_LINE.replace("extruder_count 1", "extruder_count 2")
    assert sl.log_problems(cfg, 0, near)[0].startswith("스튜디오 오류")
    assert sl.log_problems(cfg, 0, "[warning] floating regions found")[0].startswith("검토 필요")
    floating = (
        "[2026] [0x1] [warning] plate 1: found NON_CRITICAL slicing warnings: It seems object "
        "carrier.stl has floating regions. Please re-orient the object or enable support generation."
    )
    assert "floating regions" in sl.log_problems(cfg, 0, floating)[0]
    assert sl.log_problems(cfg, 0, "[error] ZFiller: encounter idx from clip: 85") == [
        "스튜디오 오류: ZFiller: encounter idx from clip: 85"
    ]
    assert sl.log_problems(cfg, -1073741819, "") == ["스튜디오가 -1073741819로 끝났다"]


def test_result_file_failures_and_warnings_become_log_lines(tmp_path: Path) -> None:
    # 2.9의 명령 모드는 로그를 내보내지 않고, 실패와 화면에 뜨는 슬라이스 경고를 result.json에 쓴다
    path = tmp_path / "result.json"
    assert sl.result_lines(path) == ["[error] 스튜디오가 result.json을 쓰지 않았다"]
    floating = (
        "It seems object island.stl has floating regions. "
        "Please re-orient the object or enable support generation."
    )
    path.write_text(
        json.dumps({"return_code": 0, "sliced_plates": [{"warning_message": floating}]}),
        encoding="utf-8",
    )
    lines = sl.result_lines(path)
    assert lines == [f"[warning] {floating}"]
    assert sl.log_problems(CFG, 0, "\n".join(lines)) == [f"검토 필요 (처음 보는 경고): {floating}"]
    failed = {
        "return_code": -100,
        "error_string": "Failed slicing the model.",
        "sliced_plates": [{"warning_message": "Object can't be printed.\nObject: a.stl"}],
    }
    path.write_text(json.dumps(failed), encoding="utf-8")
    assert sl.result_lines(path) == [
        "[error] Failed slicing the model.",
        "[warning] Object can't be printed.",
        "[warning] Object: a.stl",
    ]
    path.write_text(
        json.dumps({"return_code": 0, "sliced_plates": [{"warning_message": ""}]}),
        encoding="utf-8",
    )
    assert sl.result_lines(path) == []


def test_bed_type_and_gcode_temperature() -> None:
    good = _settings("strength")
    assert sl.bed_problems(CFG, _sliced(good)) == []
    cool = good | {"curr_bed_type": "Cool Plate"}
    assert any("판 종류" in p for p in sl.bed_problems(CFG, _sliced(cool)))
    assert len(sl.bed_problems(CFG, _sliced(good, "M140 S35\nM190 S35\n"))) == 2
    assert len(sl.bed_problems(CFG, _sliced(good, ""))) == 2


# P1S 시작 G-code의 퍼지 선 (실제 판 파일에서 옮긴 줄, 속도는 뺐다)
PURGE = """G90
G1 X18.0 Y1.0 Z0.8 F18000
G1 Z0.2
G0 E2 F300
G0 X240 E15
G0 Y11 E0.700
G0 X239.5
G0 E0.2
G0 Y1.5 E0.700
G0 X18 E15
"""
AREA = {"printable_area": ["0x0", "256x0", "256x256", "0x256"]}


def _first_layer(*moves: str) -> str:
    return PURGE + "; CHANGE_LAYER\n" + "\n".join(moves) + "\n; CHANGE_LAYER\nG1 X0 Y0 E5\n"


def test_first_layer_paths_split_purge_from_the_first_layer() -> None:
    purge, first = sl.first_layer_paths(_first_layer("G1 X50 Y50", "G1 X60 Y50 E1"))
    assert purge[0] == ((18.0, 1.0), (18.0, 1.0))  # 시작점의 덩어리
    assert ((18.0, 1.0), (240.0, 1.0)) in purge and ((239.5, 1.5), (18.0, 1.5)) in purge
    assert first == [((50.0, 50.0), (60.0, 50.0))]  # 두 번째 층은 보지 않는다


def test_first_layer_must_keep_clear_of_the_purge_line() -> None:
    far = _sliced(AREA, _first_layer("G1 X50 Y5", "G1 X100 Y5 E1"))
    assert sl.first_layer_problems(CFG, far) == []  # 퍼지 선에서 3.5 mm
    near = _sliced(AREA, _first_layer("G1 X50 Y3", "G1 X100 Y3 E1"))
    assert any("퍼지 선에서 1.50 mm" in p for p in sl.first_layer_problems(CFG, near))
    # 2026-11-23 어깨 허브 판처럼 판 앞 끝을 넘으면 퍼지 선과 겹치고 출력 영역 밖이다
    over = _sliced(AREA, _first_layer("G1 X120 Y3", "G1 X120 Y-0.6 E1"))
    problems = sl.first_layer_problems(CFG, over)
    assert any("퍼지 선에서 0.00 mm" in p for p in problems)
    assert any("출력 영역" in p for p in problems)


def test_first_layer_arcs_are_followed_not_cut_short() -> None:
    # 끝점끼리 이은 줄은 y 7에 있지만, 반시계 방향(G3) 반원은 y 2까지 내려와 퍼지 선(y 1.5)에 0.5 mm로 다가간다
    arc = _sliced(AREA, _first_layer("G1 X50 Y7", "G3 X60 Y7 I5 J0 E1"))
    assert any("퍼지 선에서 0.50 mm" in p for p in sl.first_layer_problems(CFG, arc))
    # 시계 방향(G2) 반원은 위로 볼록해서 떨어져 있다
    away = _sliced(AREA, _first_layer("G1 X50 Y7", "G2 X60 Y7 I5 J0 E1"))
    assert sl.first_layer_problems(CFG, away) == []


def test_first_layer_check_needs_the_purge_line_and_the_area() -> None:
    no_purge = _sliced(AREA, "; CHANGE_LAYER\nG1 X50 Y50\nG1 X60 Y50 E1\n")
    assert any("퍼지 선" in p for p in sl.first_layer_problems(CFG, no_purge))
    no_area = _sliced({}, _first_layer("G1 X50 Y50", "G1 X60 Y50 E1"))
    assert any("printable_area" in p for p in sl.first_layer_problems(CFG, no_area))


def test_orientation_allows_only_turns_about_z() -> None:
    c, s = math.cos(0.7), math.sin(0.7)
    identity = (1, 0, 0, 0, 1, 0, 0, 0, 1, 10, 20, 0)
    about_z = (c, -s, 0, s, c, 0, 0, 0, 1, 128, 128, 25.4)
    about_x = (1, 0, 0, 0, c, -s, 0, s, c, 0, 0, 0)
    assert sl.orientation_problems([identity, about_z]) == []
    assert sl.orientation_problems([about_x]) != []
    assert sl.orientation_problems([(1, 0, 0)]) != []


def test_read_3mf(tmp_path: Path) -> None:
    info = """<?xml version="1.0" encoding="UTF-8"?>
<config><plate>
<metadata key="index" value="1"/><metadata key="prediction" value="1525"/><metadata key="weight" value="9.40"/>
<metadata key="outside" value="false"/><metadata key="support_used" value="false"/>
<object identify_id="15" name="a.stl" skipped="false" /><object identify_id="16" name="b.stl" skipped="false" />
</plate></config>"""
    model = '<model><build><item objectid="2" transform="1 0 0 0 1 0 0 0 1 97 101 0" printable="1"/></build></model>'
    path = tmp_path / "x.3mf"
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("Metadata/slice_info.config", info)
        z.writestr("Metadata/project_settings.config", json.dumps({"wall_loops": "6"}))
        z.writestr("Metadata/plate_1.gcode", "; head\nM140 S55\n")
        z.writestr("Metadata/plate_1.png", b"png")
        z.writestr("3D/3dmodel.model", model)
    got = sl.read_3mf(path)
    assert got.plates[0].seconds == 1525 and got.plates[0].grams == pytest.approx(9.4)
    assert got.plates[0].objects == ("a.stl", "b.stl") and not got.plates[0].support
    assert got.settings["wall_loops"] == "6" and "M140 S55" in got.gcode and got.png == b"png"
    assert got.transforms == ((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 97.0, 101.0, 0.0),)


def test_item_specs() -> None:
    items = sl.parse_items(
        ["coupons.fit3_6806_bores@white", "coupons.fit3_6806_bores:2@white"], CFG
    )
    assert [(i.name, i.count, i.color, i.preset) for i in items] == [
        ("fit3_6806_bores", 3, "white", "strength")
    ]
    with pytest.raises(ValueError, match="색을 붙인다"):
        sl.parse_items(["coupons.fit3_6806_bores"], CFG)
    with pytest.raises(ValueError, match="시험편에만"):
        sl.parse_items(["wrist@white"], CFG)
    with pytest.raises(ValueError, match="알아보지 못했다"):
        sl.parse_items(["wrist.wrist_body:0"], CFG)


@pytest.mark.shapes
def test_part_module_coupons_are_picked_by_name() -> None:
    """부품 모듈의 맞춤 시험편(coupons())은 이름으로 고르고, 모듈 이름만 주면 들지 않는다."""
    items = sl.parse_items(["turntable_wide.ttw_fit_box", "turntable_wide.ttw_fit_tray_a"], CFG)
    assert [(i.module, i.name, i.color, i.count) for i in items] == [
        ("turntable_wide", "ttw_fit_box", "white", 1),
        ("turntable_wide", "ttw_fit_tray_a", "black", 1),
    ]
    assert items[0].label.startswith("보드 상자 시험편")
    whole = {i.name for i in sl.parse_items(["turntable_wide"], CFG)}
    assert "ttw_base" in whole and not any(name.startswith("ttw_fit") for name in whole)
    with pytest.raises(ValueError, match="없다"):
        sl.parse_items(["turntable_wide.ttw_fit_nothing"], CFG)


@pytest.mark.parametrize(
    ("up", "height"),
    [
        ((0.0, -1.0, 0.0), 24.0),
        ((0.0, 1.0, 0.0), 24.0),
        ((0.0, 0.0, -1.0), 30.0),
        ((1.0, 0.0, 0.0), 10.0),
    ],
)
def test_oriented_puts_up_along_z(up: sl.Vec, height: float) -> None:
    # -Y 쪽에 혹이 난 상자: up이 -Y이면 혹이 위로 간다
    shape = Compound([Box(10, 20, 30), Pos(0, -12, 0) * Box(2, 4, 2)])
    placed = sl.oriented(shape, up)
    bb = placed.bounding_box()
    assert bb.size.Z == pytest.approx(height) and bb.min.Z == pytest.approx(0.0, abs=1e-6)
    assert bb.center().X == pytest.approx(0.0, abs=1e-6) and bb.center().Y == pytest.approx(
        0.0, abs=1e-6
    )
    if up == (0.0, -1.0, 0.0):
        assert placed.center().Z < 12.0  # 큰 상자가 바닥(0~20)에, 혹이 위(20~24)에
    if up == (0.0, 1.0, 0.0):
        assert placed.center().Z > 12.0  # 혹이 바닥에


def _item(name: str, shape: Compound, color: str = "white", preset: str = "strength") -> sl.Item:
    return sl.Item("t", name, name, shape, (0.0, 0.0, 1.0), color, preset, 1)


def test_faces_in_the_middle_of_a_layer_block_the_plan() -> None:
    # 높이 2.5 mm의 윗면은 13번째 층(2.4 ~ 2.6)의 한가운데라 뽑힐지가 정해지지 않는다
    step = Compound([Pos(0, 0, 1.25) * Box(20, 20, 2.5) + Pos(0, 0, 4.0) * Box(6, 6, 8.0)])
    assert "2.5" in sl.shape_problems(_item("step", step))[0]
    flat = Compound([Pos(0, 0, 1.2) * Box(20, 20, 2.4) + Pos(0, 0, 4.0) * Box(6, 6, 8.0)])
    assert sl.shape_problems(_item("flat", flat)) == []


def test_air_walls_block_parts_but_coupons_are_only_reported() -> None:
    # 나사 머리 자리(지름 6.6, 깊이 1.8)에 구멍이 뚫린 판: 구멍을 둘러싼 벽 고리가 공중에 뜬다
    plate = Pos(0, 0, 3) * Box(20, 20, 6) - Pos(0, 0, 0.9) * Cylinder(3.3, 1.8)
    plate = Compound([plate - Pos(0, 0, 3) * Cylinder(1.7, 6)])
    part = _item("plate", plate)
    _, geo = sl.geometry(part)
    assert [a.kind for a in geo.air] == ["ring"]
    assert any("구멍을 둘러싼 벽 고리" in p for p in sl.shape_problems(part, geo))
    coupon = replace(part, module="coupons")
    assert sl.shape_problems(coupon, geo) == []


def test_studio_is_asked_for_warning_level_logs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # 기본 로그 수준(오류만)에서는 화면에 뜨는 슬라이스 경고(떠 있는 영역 등)가 나오지 않는다
    seen: list[list[str]] = []

    class Done:
        returncode = 0
        stdout = ""
        stderr = ""

    def fake(args: list[str], **_kw: Any) -> Done:
        seen.append(args)
        return Done()

    monkeypatch.setattr(subprocess, "run", fake)
    presets = {k: tmp_path / f"{k}.json" for k in ("machine", "strength", "filament_white")}
    sl.run_studio(CFG, presets, "strength", "white", [tmp_path / "a.stl"], tmp_path / "w", "plate")
    args = seen[0]
    assert args[args.index("--debug") + 1] == "2"


def test_studio_run_reads_its_own_result_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    work = tmp_path / "w"
    work.mkdir()
    old = {"return_code": 0, "sliced_plates": [{"warning_message": "old"}]}
    (work / "result.json").write_text(json.dumps(old), encoding="utf-8")

    class Done:
        returncode = 0
        stdout = ""
        stderr = ""

    def fake(args: list[str], **_kw: Any) -> Done:
        out = Path(args[args.index("--outputdir") + 1])
        assert not (out / "result.json").exists()  # 지난번 결과는 지우고 자른다
        new = {"return_code": 0, "sliced_plates": [{"warning_message": "new"}]}
        (out / "result.json").write_text(json.dumps(new), encoding="utf-8")
        return Done()

    monkeypatch.setattr(subprocess, "run", fake)
    presets = {k: tmp_path / f"{k}.json" for k in ("machine", "strength", "filament_white")}
    _, code, log = sl.run_studio(
        CFG, presets, "strength", "white", [tmp_path / "a.stl"], work, "plate"
    )
    assert sl.log_problems(CFG, code, log) == ["검토 필요 (처음 보는 경고): new"]


def test_geometry_reports_base_area_and_slender_parts() -> None:
    _, flat = sl.geometry(_item("flat", Compound([Box(10, 20, 30)])))
    assert (
        flat.height == pytest.approx(30)
        and flat.base_area == pytest.approx(200)
        and not flat.slender
    )
    _, tall = sl.geometry(_item("tall", Compound([Box(5, 5, 40)])))
    assert tall.slender


def test_groups_keep_colours_together_in_listed_order() -> None:
    box = Compound([Box(1, 1, 1)])
    items = [
        _item("a", box, "white", "strength"),
        _item("b", box, "black", "strength"),
        _item("c", box, "white", "standard"),
        _item("d", box, "black", "strength"),
    ]
    order = [(key, [i.name for i in members]) for key, members in sl.groups(items)]
    assert order == [
        (("strength", "white"), ["a"]),
        (("standard", "white"), ["c"]),
        (("strength", "black"), ["b", "d"]),
    ]


def test_reference_compare_looks_at_what_is_printed_not_the_order() -> None:
    s = _settings("strength")
    layer = "; CHANGE_LAYER\n; FEATURE: Outer wall\n"
    a = _sliced(s, f"; made 10:00\nM104 S220\n{layer}G1 X1 Y2 E1\nG1 X5 Y5\nG1 X6 Y5 E2 ; b\n")
    # 섬을 뽑는 순서와 이동만 다르다
    b = _sliced(s, f"; made 11:00\nM104 S220\n{layer}G1 X6 Y5\nG1 X7 Y5 E2\nG1 X1 Y2 E1\n")
    assert sl.compare_reference(a, b, CFG.sha_ignore) == []
    more = _sliced(s | {"wall_loops": "5"}, f"M104 S230\n{layer}G1 X1 Y2 E1.5\nG1 X6 Y5 E2\n")
    diff = sl.compare_reference(a, more, CFG.sha_ignore)
    assert any("wall_loops" in d for d in diff)
    assert any("뽑는 양" in d for d in diff) and any("온도" in d for d in diff)
    slow = _sliced(s, a.gcode, plates=(sl.PlateInfo(1, 700.0, 5.0, False, False, ("a.stl",)),))
    assert any("예상 시간" in d for d in sl.compare_reference(a, slow, CFG.sha_ignore))


def test_reference_compares_the_nozzle_variant_in_use() -> None:
    # 화면은 일반·하이플로 노즐 값을 둘 다 적고, 명령 모드는 쓰는 종류(일반)만 적는다
    s = _settings("strength")
    gui = s | {
        "filament_extruder_variant": ["Direct Drive Standard", "Direct Drive High Flow"],
        "filament_max_volumetric_speed": ["21", "29"],
    }
    cli = s | {
        "filament_extruder_variant": ["Direct Drive Standard"],
        "filament_max_volumetric_speed": ["21"],
    }
    assert sl.compare_reference(_sliced(gui), _sliced(cli), CFG.sha_ignore) == []
    diff = sl.compare_reference(
        _sliced(gui), _sliced(cli | {"filament_max_volumetric_speed": ["29"]}), CFG.sha_ignore
    )
    assert any("filament_max_volumetric_speed" in d for d in diff)


def test_reference_skips_only_named_bookkeeping_fields() -> None:
    s = _settings("strength")
    ignore = (*CFG.sha_ignore, *CFG.reference_ignore, *CFG.reference_same_ignore)
    gui = _sliced(s | {"enable_prime_tower": "1"})
    assert (
        sl.compare_reference(
            gui, _sliced(s | {"enable_prime_tower": "0", "inherits_group": [""]}), ignore
        )
        == []
    )
    assert sl.compare_reference(gui, _sliced(s | {"enable_prime_tower": "0"}), CFG.sha_ignore) != []


def test_gui_result_reads_the_exported_sliced_file(tmp_path: Path) -> None:
    project, sliced = tmp_path / "ref.3mf", tmp_path / "ref.gcode.3mf"
    info = '<config><plate><metadata key="index" value="1"/><metadata key="prediction" value="600"/></plate></config>'
    with zipfile.ZipFile(project, "w") as z:  # 프로젝트 저장: 설정과 놓인 모양만 있다
        z.writestr("Metadata/project_settings.config", json.dumps({"wall_loops": "6"}))
        z.writestr("3D/3dmodel.model", '<item transform="1 0 0 0 1 0 0 0 1 5 6 0"/>')
    assert sl.gui_slices(project).gcode == ""
    with zipfile.ZipFile(sliced, "w") as z:  # 플레이트 슬라이스 파일: 결과와 G-code가 있다
        z.writestr("Metadata/project_settings.config", json.dumps({"wall_loops": "6"}))
        z.writestr("Metadata/slice_info.config", info)
        z.writestr("Metadata/plate_1.gcode", "G1 X1\n")
    got = sl.gui_slices(project)
    assert got.gcode == "G1 X1\n" and got.plates[0].seconds == 600
    assert got.transforms == ((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 5.0, 6.0, 0.0),)


def test_failed_plan_removes_old_files_but_keeps_the_plan_record(tmp_path: Path) -> None:
    old = tmp_path / "batch"
    old.mkdir()
    (old / "01-black-abcdef.3mf").write_bytes(b"old")
    record = tmp_path / "prints" / "batch"
    record.mkdir(parents=True)
    (record / "plan.json").write_text("{}", encoding="utf-8")  # 뽑은 판의 기록일 수 있다
    plan = sl.Plan("batch", [], {}, [], ["프리셋 내용이 바뀌었다"])
    where = sl.publish(plan, tmp_path, tmp_path / "prints")
    assert (
        not old.exists()
        and where.name == "report.txt"
        and "막힘" in where.read_text(encoding="utf-8")
    )
    assert (record / "plan.json").exists()


@pytest.mark.skipif(not sl.STUDIO.exists(), reason="뱀부랩 스튜디오가 없는 PC")
def test_studio_version_is_read_from_the_executable() -> None:
    # 2.9부터 --help가 아무것도 내보내지 않아서, 실행 파일에 적힌 파일 판을 읽는다
    assert re.fullmatch(r"\d{2}\.\d{2}\.\d{2}\.\d{2}", sl.studio_version())


@pytest.mark.skipif(not sl.STUDIO.exists(), reason="뱀부랩 스튜디오가 없는 PC")
def test_studio_slices_a_coupon_with_the_pinned_settings(tmp_path: Path) -> None:
    _, problems = sl.check_studio(CFG)
    if problems:
        pytest.skip("이 PC의 스튜디오나 프리셋이 값 파일과 다르다: " + "; ".join(problems))
    plan = sl.make_plan(["coupons.fit3_6806_bores@white"], "t", tmp_path)
    assert plan.problems == [] and len(plan.plates) == 1
    plate = plan.plates[0]
    assert plate.seconds > 0 and plate.grams > 0 and plate.png
    left = [p for p in plate.problems if "기준 지문이 없다" not in p]
    assert left == []  # 판 종류, 핵심 설정, 방향, 로그가 모두 통과
    assert plan.ok == bool(CFG.settings_sha.get("strength"))
