"""찍을 자세마다 사진에 보일 것을 한 장에 모아 그린다 (팔을 움직이기 전에 사람이 본다).

    uv run python -m horibot_camera_calibration.preview [--plan build/calibration/plan.json]
        [--script data/scripts/calibration/wrist-d405.toml] [--out build/calibration/preview.jpg]

계획(설계 코드의 `studies.calibration`이 쓴 plan.json)의 자세마다 사진 틀(1280 × 720)에 그린다:
- 회색: 그리퍼가 가리는 화면 왼쪽 (계획의 `occluded_px`, 2026-12-02 첫 판의 사진에서 잰 값)
- 초록 네모: 트인 창 (`window_px`). 보드 무늬가 이 안에 다 들어야 한다
- 흰 네모와 점: 설계 모형으로 예측한 보드 무늬의 테두리와 칸 모서리 24개 (`outline_px`, `corners_px`). 실물은 영점과
  카메라 기울기만큼 수십 화소 어긋난다 (창의 여유가 그 몫이다)
차례는 순서 파일의 `# 사진: 보드 NN …` 차례다 (순서 파일이 없으면 계획의 차례).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from horibot_camera_calibration.wrist import BOARD_NOTE, photo_steps

PLAN = Path("build/calibration/plan.json")
SCRIPT = Path("data/scripts/calibration/wrist-d405.toml")
OUT = Path("build/calibration/preview.jpg")
COLUMNS = 6
SCALE = 0.25
TITLE_H = 22


def ordered(plan: dict[str, Any], script: str | None) -> list[tuple[str, dict[str, Any]]]:
    """(이름, 자세)를 그릴 차례로: 순서 파일의 보드 사진 단계 차례 (이름은 `NN 이름표`), 없으면 계획의 차례."""
    by_label = {p["label"]: p for p in plan["poses"]}
    if script is None:
        return [(f"{k:02d} {p['label']}", p) for k, p in enumerate(plan["poses"], 1)]
    out = []
    for _step, note in sorted(photo_steps(script).items()):
        if not note.startswith(BOARD_NOTE):
            continue
        number, label = note[len(BOARD_NOTE) :].split(" ", 1)
        if label in by_label:
            out.append((f"{number} {label}", by_label[label]))
    return out


def frame(plan: dict[str, Any], pose: dict[str, Any]) -> np.ndarray:
    """자세 하나의 사진 틀 그림 (BGR)."""
    cam = plan["camera"]
    w, h = int(cam["width"]), int(cam["height"])
    img = np.full((h, w, 3), 235, np.uint8)
    cv2.rectangle(img, (0, 0), (round(float(cam.get("occluded_px", 0.0))), h), (120, 120, 120), -1)
    if "window_px" in cam:
        x0, y0, x1, y1 = (round(float(v)) for v in cam["window_px"])
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 160, 0), 4)
    outline = np.round(np.asarray(pose["outline_px"])).astype(np.int32)
    cv2.fillPoly(img, [outline], (255, 255, 255))
    cv2.polylines(img, [outline], True, (40, 40, 40), 5)
    for u, v in np.asarray(pose["corners_px"]):
        cv2.circle(img, (round(float(u)), round(float(v))), 9, (200, 60, 0), -1)
    return img


def sheet(plan: dict[str, Any], script: str | None) -> np.ndarray:
    """모든 자세를 한 장에 (BGR)."""
    items = ordered(plan, script)
    cam = plan["camera"]
    tw, th = round(int(cam["width"]) * SCALE), round(int(cam["height"]) * SCALE)
    rows = -(-len(items) // COLUMNS)
    out = np.full((max(rows, 1) * (th + TITLE_H), COLUMNS * tw, 3), 255, np.uint8)
    for k, (name, pose) in enumerate(items):
        small = cv2.resize(frame(plan, pose), (tw, th), interpolation=cv2.INTER_AREA)
        r, c = divmod(k, COLUMNS)
        top = r * (th + TITLE_H)
        out[top + TITLE_H : top + TITLE_H + th, c * tw : (c + 1) * tw] = small
        cv2.rectangle(
            out, (c * tw, top + TITLE_H), ((c + 1) * tw - 1, top + TITLE_H + th - 1), (0, 0, 0), 1
        )
        # OpenCV의 글꼴에는 한글이 없어 이름표를 영문 약어로 바꾼다 (el: 올려본 각, az: 방위)
        text = name.replace("올려본 각", "el").replace("방위", "az")
        cv2.putText(
            out,
            text,
            (c * tw + 4, top + 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 0, 0),
            1,
            cv2.LINE_AA,
        )
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="찍을 자세마다 사진에 보일 보드와 가림을 그린다")
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--script", type=Path, default=SCRIPT, help="차례를 읽을 순서 파일")
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args(argv)
    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    script = args.script.read_text(encoding="utf-8") if args.script.exists() else None
    picture = sheet(plan, script)
    ok, data = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        return 1
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(data.tobytes())  # 한글 경로에서도 쓴다 (cv2.imwrite는 못 쓴다)
    print(f"썼다: {args.out.as_posix()} (자세 {len(ordered(plan, script))}개)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
