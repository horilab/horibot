"""캘리브레이션 모듈의 보관함 (docs/decisions/0054-camera-calibration-in-operation.md의 3): 카메라마다 값 묶음을 쌓고
로봇 정보의 짝으로 고른다.

- 묶음은 `<보관함>/<카메라>/<지문>.json`이다 (`{"order": 더한 차례, "made": 만든 때, "values": 묶음}`). 지우지 않는다.
- 보관함을 열 때 레포의 처음 값(`data/wrist-camera.json`)을 손목 카메라의 묶음으로 넣는다. 이미 있으면 그대로다:
  새로 캘리브레이션해 레포의 값이 바뀌면 전부터 쓰던 보관함에도 새 묶음이 쌓인다. 셀 카메라는 자리를 풀 때 생긴다
  (0054의 12).
- 고르기: 로봇 정보의 짝(관절 각 보정 지문, 기구학 지문)과 같은 묶음 가운데 가장 새것. 맞는 묶음이 없으면 가장 새
  묶음을 쓸 수 없다고 낸다. 시뮬레이션 컨트롤러면 처음 값의 묶음을 그 지문과 짝지어 만든다: 시뮬레이션은 관절 각
  보정이 없고, 리허설의 기록 재생 장은 실물 손-눈으로 찍은 것이다.
- 지문: 묶음 내용(`fingerprint`, `usable`, `reason`을 뺀 칸)을 JSON(키 차례, 빈칸 없이, UTF-8)으로 쓴 것의 SHA-256 앞
  8자리.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
from horibot_bus import bus
from horibot_bus.calibration import matrix_pose

ROOT = Path(__file__).resolve().parents[4]
FIRST = ROOT / "data" / "wrist-camera.json"
WRIST = "wrist"


def fingerprint(values: bus.CameraValues) -> str:
    content = values.model_dump(
        mode="json", by_alias=True, exclude={"fingerprint", "usable", "reason"}, exclude_none=True
    )
    text = json.dumps(content, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:8]


def sealed(values: bus.CameraValues) -> bus.CameraValues:
    """지문을 채운 묶음 (보관함에는 쓸 수 있는지를 적지 않는다)."""
    plain = values.model_copy(update={"usable": False, "reason": None})
    return plain.model_copy(update={"fingerprint": fingerprint(plain)})


def first_values(robot: str, first: Path = FIRST) -> bus.CameraValues:
    """레포의 처음 값으로 만든 손목 카메라의 첫 묶음."""
    data = json.loads(first.read_text(encoding="utf-8"))
    source = data["source"]
    note = (
        f"레포의 처음 값({first.name})으로 만든 첫 묶음. 손-눈: {source['fit']} ({source['date']}). "
        f"{data['values_note']}"
    )
    values = bus.CameraValues(
        camera=WRIST,
        fingerprint="",
        usable=False,
        mount=f"robot/{robot}/link5",
        hand_eye=matrix_pose(np.asarray(data["camera_in_link5"], dtype=np.float64)),
        hand_eye_std_mm=data["camera_in_link5_std_mm"],
        hand_eye_std_deg=data["camera_in_link5_std_deg"],
        lenses=[bus.ModeLens.model_validate(lens) for lens in data["lenses"]],
        residuals=[bus.Residual.model_validate(row) for row in data["residuals"]],
        baseline=[bus.Baseline.model_validate(row) for row in data["baseline"]],
        pair=bus.ValuesPair.model_validate(data["pair"]),
        source=bus.ValuesSource(note=note, records=source["records"], date=source["date"]),
    )
    return sealed(values)


@dataclass(frozen=True)
class Choice:
    """한 카메라에 낼 묶음과 쓸 수 있는지."""

    values: bus.CameraValues | None
    """낼 묶음 (`usable`, `reason`을 채웠다). 보관함에 그 카메라의 묶음이 없으면 없다"""
    reason: str | None
    """쓸 수 없는 까닭 (쓸 수 있으면 없다)"""

    @property
    def usable(self) -> bool:
        return self.values is not None and self.reason is None


class Store:
    """보관함 하나."""

    def __init__(self, folder: Path, *, robot: str = "horibot", first: Path = FIRST) -> None:
        self.folder = folder
        self.robot = robot
        self.first = first
        self.add(first_values(robot, first))

    def add(self, values: bus.CameraValues) -> bus.CameraValues:
        """묶음을 더한다 (같은 지문이 있으면 그대로 둔다). 지문을 채운 묶음을 돌려준다."""
        values = sealed(values)
        path = self.folder / values.camera / f"{values.fingerprint}.json"
        if not path.exists():
            order = len(self.bundles(values.camera)) + 1  # 지우지 않으므로 더한 차례다
            path.parent.mkdir(parents=True, exist_ok=True)
            record = {
                "order": order,
                "made": datetime.now().isoformat(timespec="seconds"),
                "values": values.model_dump(mode="json", by_alias=True, exclude_none=True),
            }
            path.write_text(
                json.dumps(record, ensure_ascii=False, indent=1) + "\n",
                encoding="utf-8",
                newline="\n",
            )
        return values

    def bundles(self, camera: str) -> list[bus.CameraValues]:
        """그 카메라의 묶음, 만든 차례로."""
        folder = self.folder / camera
        if not folder.is_dir():
            return []
        found: list[tuple[int, bus.CameraValues]] = []
        for path in folder.glob("*.json"):
            record = json.loads(path.read_text(encoding="utf-8"))
            values = bus.CameraValues.model_validate(record["values"])
            if fingerprint(values) != values.fingerprint or path.stem != values.fingerprint:
                raise ValueError(f"{path}: 지문이 내용과 다르다 (손으로 고쳤다)")
            found.append((int(record["order"]), values))
        return [values for _order, values in sorted(found, key=lambda item: item[0])]

    def choose(
        self, camera: str, pair: bus.ValuesPair | None, backend: bus.Backend | None = None
    ) -> Choice:
        """로봇 정보의 짝(`pair`, 모르면 None)에 맞는 묶음."""
        bundles = self.bundles(camera)
        if pair is not None:
            matching = [b for b in bundles if b.pair == pair]
            if matching:
                return Choice(_marked(matching[-1], None), None)
            if backend == bus.Backend.sim and camera == WRIST:
                simulated = first_values(self.robot, self.first)
                simulated = self.add(
                    simulated.model_copy(
                        update={
                            "pair": pair,
                            "source": simulated.source.model_copy(
                                update={
                                    "note": "시뮬레이션 컨트롤러와 짝지은 처음 값. "
                                    + simulated.source.note
                                }
                            ),
                        }
                    )
                )
                return Choice(_marked(simulated, None), None)
        if not bundles:
            return Choice(None, "보관함에 이 카메라의 묶음이 없다")
        newest = bundles[-1]
        if pair is None:
            reason = "로봇 정보를 모른다 (짝을 볼 수 없다)"
        else:
            reason = (
                f"짝이 맞는 묶음이 없다: 컨트롤러 ({pair.calibration_hash}, {pair.kinematics_hash}), 가장 새 묶음"
                f" ({newest.pair.calibration_hash}, {newest.pair.kinematics_hash})"
            )
        return Choice(_marked(newest, reason), reason)


def _marked(values: bus.CameraValues, reason: str | None) -> bus.CameraValues:
    return values.model_copy(update={"usable": reason is None, "reason": reason})
