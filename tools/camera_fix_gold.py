"""캘리브레이션 도우미의 금 자료 (docs/decisions/0054의 만드는 순서 1): 실물 판 기록과 R1 도구의 셈을 시험 파일로 남긴다.

    uv run tools/camera_fix_gold.py [--out packages/bus/tests/data/camera-fix-gold.json]

- `states`: 2026-12-07 판(그리고 그 리허설)의 버티기. 버스 상태의 링크 5 자세와 관절 각, R1 도구가 로봇 모델 파일의
  link5(q) × 손-눈으로 셈한 카메라 자리 (`records/r1/<날짜>/holds/*.json`). 버티기 넷 가운데 하나를 남긴다.
- `fixes`: 2026-12-06 판 1의 보기 100개. 팔이 셈한 카메라 자리, 관절 각, 깊이의 책상 평면 (camera-error의
  fits-2026-12-06.json)과, R1 도구(camfix.py)가 그 값과 자세 표로 낸 고친 카메라 자리와 고친 양.
- 손-눈과 자세 표도 그때의 것을 같이 남긴다. 기록과 R1 도구는 git 밖(`records/`, `build/`)이라 이 도구는 기록이 있는
  PC에서만 돈다. 시험(packages/bus/tests/test_calibration.py)은 이 파일만 읽는다.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
R1 = ROOT / "build" / "jenga-r1"
FITS = R1 / "camera-error" / "fits-2026-12-06.json"
OUT = ROOT / "packages" / "bus" / "tests" / "data" / "camera-fix-gold.json"
SESSIONS = ("2026-12-07", "2026-12-07-rehearsal")
KEEP_EVERY = 4


def rounded(value: object, digits: int = 10) -> object:
    if isinstance(value, float):
        return round(value, digits)
    if isinstance(value, list):
        return [rounded(v, digits) for v in value]
    if isinstance(value, dict):
        return {k: rounded(v, digits) for k, v in value.items()}
    return value


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="캘리브레이션 도우미의 금 자료")
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args(argv)
    sys.path.insert(0, str(R1))
    import camfix  # pyright: ignore[reportMissingImports] (git 밖의 R1 도구)

    hand_eye = json.loads((ROOT / "data" / "wrist-camera.json").read_text(encoding="utf-8"))[
        "camera_in_link5"
    ]
    table = camfix.load_table()
    states = []
    for session in SESSIONS:
        for path in sorted((ROOT / "records" / "r1" / session / "holds").glob("*.json")):
            for hold in json.loads(path.read_text(encoding="utf-8"))["holds"]:
                if hold.get("link5_state"):
                    states.append(
                        {
                            "note": f"{session}/{hold['note']}",
                            "q_deg": hold["q_deg"],
                            "link5": hold["link5_state"],
                            "camera": hold["T_cam"],
                        }
                    )
    states = states[::KEEP_EVERY]
    fixes = []
    for row in json.loads(FITS.read_text(encoding="utf-8")):
        if "plane" not in row:
            continue
        arm = np.asarray(row["T_cam"], dtype=np.float64)
        n = np.asarray(row["plane"]["n"], dtype=np.float64)
        d = float(row["plane"]["d"])
        camera, info = camfix.fix(arm, row["q_deg"], n, d, table)
        fixes.append(
            {
                "note": row["note"],
                "q_deg": row["q_deg"],
                "arm": arm.tolist(),
                "normal": n.tolist(),
                "distance_m": d,
                "camera": camera.tolist(),
                "tilt_deg": info["tilt_deg"],
                "dz_mm": info["dz_mm"],
                "pose": info["pose"],
                "too_large": bool(info["warnings"]),
            }
        )
    gold = {
        "note": (
            "캘리브레이션 도우미의 금 자료 (tools/camera_fix_gold.py). states: 2026-12-07 판의 버스 상태 링크 5와 R1 도구의"
            " 카메라 자리. fixes: 2026-12-06 판 1의 보기와 R1 도구(camfix.py)의 책상 평면 고침"
        ),
        "hand_eye": hand_eye,
        "residuals": [{k: e[k] for k in ("pose", "q_deg", "shift_mm", "turn_deg")} for e in table],
        "states": states,
        "fixes": fixes,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        json.dumps(rounded(gold), ensure_ascii=False) + "\n", encoding="utf-8", newline="\n"
    )
    print(f"썼다: {args.out} (states {len(states)}, fixes {len(fixes)})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
