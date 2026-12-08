"""손목 카메라의 첫 값 묶음에 들 처음 값을 data/wrist-camera.json에 쓴다 (docs/decisions/0054의 3).

    uv run tools/wrist_camera_first_values.py [--model build/robot-model.json]
        [--pose-table build/jenga-r1/camera-error/pose-table-2026-12-06.json]
        [--fits build/jenga-r1/camera-error/fits-2026-12-06.json] [--meta build/measure4/wrist-meta.json]

- `pair`: 로봇 모델 파일(`cargo run -p horibot-controller -- model`)의 관절 각 보정 지문과 기구학 지문. 2026-12-06·12-07
  판의 hori1(릴리스 64d8e1a)이 이 손-눈과 같이 쓴 컨트롤러 값과 같다 (보정 파일과 무게 모형이 지금과 같다).
- `lenses`: 카메라의 공장 렌즈 값 (D405가 낸 meta.json, 모드와 흐름마다).
- `residuals`: R1 도구의 자세 표 (2026-12-06 판 1, 집는 자리 보기 자세 12곳, camfix.py).
- `baseline`: 2026-12-06 판 1의 보기 100개(보기 자세 20곳 × 장면 다섯)에서 책상 평면으로 고친 기울기와 높이를 보기
  자세마다 가운데 값으로 (horibot_bus.calibration과 같은 셈). 팔이 셈한 카메라 자리는 그 판 기록의 것이다.
- 기록과 R1 도구는 git 밖이라 기록이 있는 PC에서만 돈다. 다시 돌리면 같은 값을 쓴다.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from horibot_bus import calibration as cal

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "wrist-camera.json"
CAMERA_ERROR = ROOT / "build" / "jenga-r1" / "camera-error"


def lenses(meta: dict) -> list[dict]:
    out = []
    for mode, values in sorted(meta["modes"].items()):
        for stream, lens in sorted(values["intrinsics"].items()):
            out.append(
                {
                    "mode": mode,
                    "stream": stream,
                    "width": lens["width"],
                    "height": lens["height"],
                    "lens": {k: lens[k] for k in ("fx", "fy", "cx", "cy", "model", "coeffs")},
                    "factory": True,
                }
            )
    return out


def baseline(fits: list[dict]) -> list[dict]:
    groups: dict[str, list[dict]] = {}
    for row in fits:
        if "plane" in row:
            groups.setdefault(row["note"].split("-", 1)[1], []).append(row)
    out = []
    for pose, rows in sorted(groups.items()):
        q = np.asarray([r["q_deg"] for r in rows], dtype=np.float64)
        spread = float((q.max(axis=0) - q.min(axis=0)).max())
        if spread >= 1.0:
            raise SystemExit(f"{pose}: 장면 사이 관절 각이 {spread:.2f}° 달라 같은 자세가 아니다")
        tilts, dzs = [], []
        for r in rows:
            arm = np.asarray(r["T_cam"], dtype=np.float64)
            tilt, _ = cal.tilt_of(arm, r["plane"]["n"])
            tilts.append(tilt)
            dzs.append((float(r["plane"]["d"]) - float(arm[2, 3])) * 1000.0)
        tilt = np.median(np.asarray(tilts), axis=0)
        out.append(
            {
                "pose": pose,
                "q_deg": [round(float(v), 4) for v in np.median(q, axis=0)],
                "tilt_deg": [round(float(v), 3) for v in tilt],
                "dz_mm": round(float(np.median(dzs)), 2),
                "count": len(rows),
            }
        )
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="손목 카메라 첫 값 묶음의 처음 값")
    parser.add_argument("--model", type=Path, default=ROOT / "build" / "robot-model.json")
    parser.add_argument(
        "--pose-table", type=Path, default=CAMERA_ERROR / "pose-table-2026-12-06.json"
    )
    parser.add_argument("--fits", type=Path, default=CAMERA_ERROR / "fits-2026-12-06.json")
    parser.add_argument(
        "--meta", type=Path, default=ROOT / "build" / "measure4" / "wrist-meta.json"
    )
    args = parser.parse_args(argv)
    model = json.loads(args.model.read_text(encoding="utf-8"))
    table = json.loads(args.pose_table.read_text(encoding="utf-8"))["poses"]
    data = json.loads(DATA.read_text(encoding="utf-8"))
    data["pair"] = {
        "calibration_hash": model["correction"]["fingerprint"],
        "kinematics_hash": model["kinematics_hash"],
    }
    data["lenses"] = lenses(json.loads(args.meta.read_text(encoding="utf-8")))
    data["residuals"] = [
        {k: e[k] for k in ("pose", "q_deg", "shift_mm", "turn_deg")} for e in table
    ]
    data["baseline"] = baseline(json.loads(args.fits.read_text(encoding="utf-8")))
    data["values_note"] = (
        "첫 값 묶음(docs/decisions/0054의 3)에 드는 처음 값 (tools/wrist_camera_first_values.py, 2026-12-08). pair: 이"
        " 손-눈과 같이 쓴 컨트롤러 값의 지문 (2026-12-06·12-07 판의 hori1과 같다). lenses: D405의 공장 값."
        " residuals: R1 도구의 자세 표 (2026-12-06 판 1, 집는 자리 보기 자세 12곳). baseline: 2026-12-06 판 1의 보기"
        " 100개에서 책상 평면으로 고친 기울기(셀 x, y축 성분)와 높이의 보기 자세마다 가운데 값"
    )
    DATA.write_text(
        json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8", newline="\n"
    )
    print(
        f"썼다: {DATA.relative_to(ROOT)} (짝 {data['pair']['calibration_hash']}/{data['pair']['kinematics_hash']},"
        f" 렌즈 {len(data['lenses'])}, 표 {len(data['residuals'])}, 바탕 값 {len(data['baseline'])})"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
