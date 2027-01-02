"""캘리브레이션 모듈의 보관함 (0054의 3): 첫 묶음, 지문, 짝으로 고르기, 시뮬레이션의 묶음."""

import json
from pathlib import Path

import numpy as np
import pytest
from horibot_bus import bus
from horibot_bus.calibration import pose_matrix

from horibot_camera_calibration.store import FIRST, Store, fingerprint, first_values

# 레포의 처음 값과 짝인 컨트롤러 값 (새로 캘리브레이션하면 같이 바뀐다)
REAL = bus.ValuesPair.model_validate(json.loads(FIRST.read_text(encoding="utf-8"))["pair"])


def test_the_first_bundle_comes_from_the_repo_values(tmp_path: Path) -> None:
    store = Store(tmp_path / "store")
    [first] = store.bundles("wrist")
    data = json.loads(FIRST.read_text(encoding="utf-8"))
    assert first.mount == "robot/horibot/link5" and first.pair == REAL
    assert np.abs(pose_matrix(first.hand_eye) - np.asarray(data["camera_in_link5"])).max() < 1e-9
    assert first.fingerprint == fingerprint(first) and len(first.fingerprint) == 8
    assert len(first.residuals or []) == len(data["residuals"])
    assert len(first.baseline or []) == len(data["baseline"])
    assert {(lens.mode, lens.stream) for lens in first.lenses} >= {("1280x720@5+ir", "color")}
    assert first == first_values("horibot"), "같은 처음 값이면 같은 묶음(같은 지문)이다"
    # 다시 열어도 하나다
    assert len(Store(tmp_path / "store").bundles("wrist")) == 1
    assert store.bundles("cell") == []


def test_choose_by_the_controller_pair(tmp_path: Path) -> None:
    store = Store(tmp_path / "store")
    real = store.choose("wrist", REAL, bus.Backend.real)
    assert real.usable and real.values is not None and real.values.usable
    other = REAL.model_copy(update={"calibration_hash": "deadbeef"})
    moved = store.choose("wrist", other, bus.Backend.real)
    assert not moved.usable and moved.values is not None and not moved.values.usable
    assert moved.reason is not None and "deadbeef" in moved.reason
    unknown = store.choose("wrist", None)
    assert not unknown.usable and unknown.reason is not None and "로봇 정보" in unknown.reason
    none = store.choose("cell", REAL, bus.Backend.real)
    assert none.values is None and not none.usable
    # 새 묶음을 더하면 같은 짝에서는 가장 새것을 고른다 (옛 묶음은 남는다)
    newer = real.values.model_copy(update={"hand_eye_std_mm": [0.5, 0.5, 0.5]})
    added = store.add(newer)
    assert store.choose("wrist", REAL, bus.Backend.real).values.fingerprint == added.fingerprint  # type: ignore[union-attr]
    assert len(store.bundles("wrist")) == 2


def test_new_repo_values_enter_a_store_already_in_use(tmp_path: Path) -> None:
    """새로 캘리브레이션해 레포의 처음 값이 바뀌면, 전부터 쓰던 보관함에도 새 묶음이 들어가 새 컨트롤러와 짝이 맞는다."""
    data = json.loads(FIRST.read_text(encoding="utf-8"))
    before = {**data, "pair": {"calibration_hash": "0ld0ld00", "kinematics_hash": "0ld0ld01"}}
    old_file = tmp_path / "before.json"
    old_file.write_text(json.dumps(before), encoding="utf-8")
    Store(tmp_path / "store", first=old_file)
    store = Store(tmp_path / "store")
    assert [b.pair for b in store.bundles("wrist")] == [
        bus.ValuesPair.model_validate(before["pair"]),
        REAL,
    ]
    assert store.choose("wrist", REAL, bus.Backend.real).usable
    # 다시 열어도 더 들어가지 않는다
    assert len(Store(tmp_path / "store").bundles("wrist")) == 2


def test_a_simulated_controller_gets_the_first_values_paired_with_it(tmp_path: Path) -> None:
    store = Store(tmp_path / "store")
    sim = bus.ValuesPair(calibration_hash="none", kinematics_hash="3f9a1c07")
    choice = store.choose("wrist", sim, bus.Backend.sim)
    assert choice.usable and choice.values is not None and choice.values.pair == sim
    assert choice.values.hand_eye == first_values("horibot").hand_eye
    assert len(store.bundles("wrist")) == 2
    # 실물 컨트롤러가 같은 지문을 내도 시뮬레이션의 묶음을 새로 만들지 않는다
    assert not store.choose(
        "wrist", bus.ValuesPair(calibration_hash="none", kinematics_hash="1"), bus.Backend.real
    ).usable


def test_a_hand_edited_bundle_is_refused(tmp_path: Path) -> None:
    store = Store(tmp_path / "store")
    [path] = (tmp_path / "store" / "wrist").glob("*.json")
    record = json.loads(path.read_text(encoding="utf-8"))
    record["values"]["hand_eye"]["xyz_mm"][0] += 1.0
    path.write_text(json.dumps(record), encoding="utf-8")
    with pytest.raises(ValueError, match="지문"):
        store.bundles("wrist")
