"""순서가 도는 동안 D405 사진을 지켜본다 (재는 날, PC에서): 보드가 계획대로 보이는지 버티기마다 한 줄로 알리고,
아니면 세우라고 알린다. 사람은 누르지 않는다: 이 출력을 보고 순서를 세우는 것은 지켜보는 쪽(Claude)이다
(컨트롤러 파이의 실행을 SIGINT로 세운다: 감속해 서고 토크를 켠 채 끝난다).

    uv run python -m horibot_camera_calibration.watch <D405 기록 폴더>
        [--plan build/calibration/plan.json] [--script data/scripts/calibration/wrist-d405.toml] [--once]

D405 화면 보기(tools/d405_view.py)가 사진을 저장하는 폴더(records/camera/<…>_d405-view-<파이>)를 따라간다. 화면 보기를
띄운 뒤 순서를 시작하기 전에 띄운다. `--once`는 지난 기록을 끝까지 읽고 끝낸다.

2026-12-02 첫 판은 자세 24개를 다 돈 뒤에야 그리퍼가 보드의 반을 가린 것을 알았다. 그래서 첫 보드 자세에서 본다.

- 버티기 찾기: 사진의 트인 쪽(그리퍼가 가리지 않는 오른쪽)이 앞 장에서 크게(MOVE_DIFF) 바뀌면 팔이 움직인 장이다
  (카메라가 팔에 달려 화면 전체가 바뀐다. 뒤로 사람이 지나가는 것은 그보다 작다). 움직이지 않은 장이 HOLD_MIN_S 넘게
  이어지면 버티기로 본다. 팔이 START_S 넘게 이어 움직인 뒤(쉬는 자세에서 홈으로 가는 14초)부터 세고, 그 뒤 버티기를
  순서 파일의 `# 사진: …` 단계에 차례로 맞춘다 (홈 처음, 보드 01, 02, …, 홈 보드 뒤).
- 보드 버티기마다: 장마다 찾은 칸 모서리 수(가운데 값인 장), 계획이 예측한 화소(plan.json의 `corners_px`)와의 차의
  가운데 값. 모서리가 NEED_CORNERS개 이상이면 좋음이다. 차가 계획의 창 여유(MAX_OFFSET_PX)를 넘으면 알리기만 한다
  (그 자세는 다 보였지만 설계 모형이 여유보다 크게 틀렸다: 뒤의 자세에서 보드가 창을 벗어날 수 있다).
- 세워라: 첫 보드 버티기가 좋음이 아닐 때 / 보드 버티기 둘이 잇달아 좋음이 아닐 때 / 사진이 GAP_S 넘게 끊겼을 때 /
  사진 크기가 계획과 다를 때 (가림 끝 654화소는 1280 × 720에서 잰 값이다. 카메라 파이를 다시 켜면 640 × 480으로
  돌아간다). 판정은 버티기가 JUDGE_S만큼 이어졌을 때 한 번, 버티기가 끝났을 때 한 번 낸다.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.wrist import BOARD, BOARD_NOTE, photo_steps

PLAN = Path("build/calibration/plan.json")
SCRIPT = Path("data/scripts/calibration/wrist-d405.toml")
MOVE_DIFF = (
    4.0  # 줄인 그림(트인 쪽)의 화소 밝기가 앞 장과 평균 이만큼 넘게 다르면 팔이 움직인 장이다
)
# 팔이 이만큼 이어 움직이면 순서가 시작된 것이다. 쉬는 자세에서 홈으로 가는 첫 움직임은 14초다. 1초로 두었던
# 2026-12-02 둘째 판은 사진 저장을 띄운 뒤 시작을 누르기 전 사이에 화면이 1초 넘게 바뀌어(카메라를 켤 때의 밝기
# 맞추기나 앞을 지나간 손) 쉬는 자세의 40초를 첫 버티기로 셌고, 홈 자세를 첫 보드 자세로 보고 세우라고 했다
START_S = 5.0
HOLD_MIN_S = 1.5  # 선 장이 이만큼 이어지면 버티기다 (움직이기 사이에 잠깐 서는 것은 뺀다)
JUDGE_S = 2.0  # 버티기가 이만큼 이어지면 먼저 한 번 판정한다
NEED_CORNERS = 20  # 칸 모서리 24개 가운데 이만큼은 보여야 좋음이다
MAX_OFFSET_PX = 60.0  # 예측 화소와의 차가 이보다 크면 알린다 (계획의 창 여유와 같다)
GAP_S = 2.0  # 사진이 이만큼 끊기면 알린다
STOP = "세워라"


@dataclass
class Hold:
    """버티기 하나: 선 장들의 찍은 때와 장마다 찾은 칸 모서리 (번호 → 화소)."""

    index: int  # 처음 움직인 뒤 몇 번째 버티기인가 (0부터)
    times: list[float] = field(default_factory=list)
    found: list[dict[int, np.ndarray]] = field(default_factory=list)
    judged: bool = False

    @property
    def seconds(self) -> float:
        return self.times[-1] - self.times[0] if self.times else 0.0


@dataclass(frozen=True)
class Verdict:
    note: str  # 순서 파일의 사진 단계 주석 (없으면 "")
    corners: int  # 칸 모서리 수 (버티기의 장 가운데 가운데 값인 장)
    offset_px: float | None  # 예측 화소와의 차의 가운데 값 (보드 단계가 아니거나 못 찾았으면 None)
    good: bool
    board: bool  # 보드 사진 단계인가


class Watcher:
    """사진을 한 장씩 받아 버티기를 찾고 판정한다. 알릴 줄은 feed가 돌려준다."""

    def __init__(self, plan: dict[str, Any], script: str, board: Board = BOARD) -> None:
        self.plan = plan
        self.board = board
        self.notes = [note for _step, note in sorted(photo_steps(script).items())]
        self.expected = {
            p["label"]: np.asarray(p["corners_px"], dtype=np.float64)
            for p in plan["poses"]
            if "corners_px" in p
        }
        cam = plan["camera"]
        self.size = (int(cam["width"]), int(cam["height"]))
        self.left = round(float(cam.get("occluded_px", 0.0)))
        self.small: np.ndarray | None = None
        self.moved = False  # 순서가 시작됐나: 팔이 START_S 넘게 이어 움직였다 (그 전의 선 구간은 쉬는 자세다)
        self.moving_since: float | None = None
        self.hold: Hold | None = None
        self.count = 0  # 처음 움직인 뒤 끝난 버티기 수
        self.bad_run = 0  # 잇달아 좋음이 아닌 보드 버티기 수
        self.last_time: float | None = None
        self.size_checked = False
        self.stopped = False

    def _judge(self, hold: Hold) -> Verdict:
        note = self.notes[hold.index] if hold.index < len(self.notes) else ""
        is_board = note.startswith(BOARD_NOTE)
        # 가운데 장: 버티기의 처음과 끝에는 팔이 아직 천천히 움직이는 장이 섞여, 가장 많이 찾은 장은 다른 자리일 수 있다
        ranked = sorted(hold.found, key=len)
        best = ranked[len(ranked) // 2] if ranked else {}
        offset = None
        if is_board and best:
            label = note[len(BOARD_NOTE) :].split(" ", 1)[1]
            want = self.expected.get(label)
            if want is not None:
                ids = np.array(sorted(best))
                got = np.array([best[int(i)] for i in ids])
                offset = float(np.median(np.linalg.norm(got - want[ids], axis=1)))
        good = len(best) >= NEED_CORNERS if is_board else True
        return Verdict(note, len(best), offset, good, is_board)

    def _line(self, hold: Hold, verdict: Verdict, done: bool) -> list[str]:
        name = verdict.note or f"버티기 {hold.index + 1} (순서 파일에 없는 버티기)"
        if not verdict.board:
            return [
                f"[{hold.index + 1:02d}] {name}: {hold.seconds:.1f}초, 칸 모서리 {verdict.corners}개"
            ]
        offset = (
            "예측과의 차 모름"
            if verdict.offset_px is None
            else f"예측과 {verdict.offset_px:.0f}화소"
        )
        state = "좋음" if verdict.good else "모자람"
        if verdict.offset_px is not None and verdict.offset_px > MAX_OFFSET_PX:
            state += f" (예측과의 차가 여유 {MAX_OFFSET_PX:g}화소를 넘는다)"
        total = len(self.board.corners())
        out = [
            f"[{hold.index + 1:02d}] {name}: {hold.seconds:.1f}초{'' if done else ' 지남'}, "
            f"칸 모서리 {verdict.corners}/{total}, {offset} → {state}"
        ]
        if not verdict.good and not self.stopped:
            first = sum(n.startswith(BOARD_NOTE) for n in self.notes[: hold.index]) == 0
            if first or self.bad_run >= 1:
                why = (
                    "첫 보드 자세에서 보드가 다 보이지 않는다"
                    if first
                    else "보드 자세 둘이 잇달아 모자란다"
                )
                out.append(f"{STOP}: {why}")
                self.stopped = True
        return out

    def _close(self) -> list[str]:
        hold, self.hold = self.hold, None
        if hold is None or hold.seconds < HOLD_MIN_S:
            return []
        verdict = self._judge(hold)
        out = self._line(hold, verdict, done=True)
        if verdict.board:
            self.bad_run = 0 if verdict.good else self.bad_run + 1
        self.count += 1
        return out

    def feed(self, when: float, image: np.ndarray) -> list[str]:
        """사진 한 장 (찍은 때 [s], BGR). 알릴 줄들을 돌려준다."""
        out: list[str] = []
        h, w = image.shape[:2]
        if not self.size_checked:
            self.size_checked = True
            if (w, h) != self.size:
                out.append(
                    f"{STOP}: 사진이 {w}×{h}다 (계획은 {self.size[0]}×{self.size[1]}). 카메라 모드를 바꾼다"
                )
                self.stopped = True
        if self.last_time is not None and when - self.last_time > GAP_S and self.moved:
            out.append(f"{STOP}: 사진이 {when - self.last_time:.1f}초 끊겼다")
        self.last_time = when
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        left = self.left * w // self.size[0] if self.size[0] else 0
        small = cv2.resize(gray[:, left:], (80, 90), interpolation=cv2.INTER_AREA).astype(
            np.float32
        )
        moving = self.small is not None and float(np.mean(np.abs(small - self.small))) >= MOVE_DIFF
        self.small = small
        if moving:
            if self.moving_since is None:
                self.moving_since = when
            if when - self.moving_since >= START_S:
                self.moved = True
            if self.hold is not None:
                out += self._close()
            return out
        self.moving_since = None
        if not self.moved:
            return out
        if self.hold is None:
            self.hold = Hold(self.count)
        ids, pixels = self.board.detect(np.asarray(gray, dtype=np.uint8))
        self.hold.times.append(when)
        self.hold.found.append({int(i): p for i, p in zip(ids, pixels, strict=True)})
        if not self.hold.judged and self.hold.seconds >= JUDGE_S:
            self.hold.judged = True
            verdict = self._judge(self.hold)
            if verdict.board:
                out += self._line(self.hold, verdict, done=False)
        return out

    def finish(self) -> list[str]:
        """사진이 끝났을 때 (지난 기록): 열려 있는 버티기를 닫는다."""
        return self._close()


def frames(folder: Path, seen: set[str]) -> list[tuple[float, Path]]:
    """폴더에서 아직 안 본 컬러 사진 (찍은 때 [s], 파일). 파일 이름이 찍은 때 [ms]다."""
    out = []
    for path in folder.glob("*_color.jpg"):
        if path.name not in seen:
            seen.add(path.name)
            out.append((int(path.name.split("_", 1)[0]) / 1000.0, path))
    return sorted(out)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="순서가 도는 동안 D405 사진에서 보드가 보이는지 지켜본다"
    )
    parser.add_argument("camera", type=Path, help="D405 기록 폴더 (화면 보기가 저장하는 곳)")
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--script", type=Path, default=SCRIPT)
    parser.add_argument("--once", action="store_true", help="지난 기록을 끝까지 읽고 끝낸다")
    args = parser.parse_args(argv)
    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    watcher = Watcher(plan, args.script.read_text(encoding="utf-8"))
    print(
        f"## 지켜보기: {args.camera.name}, 사진 단계 {len(watcher.notes)}개 "
        f"(보드 {sum(n.startswith(BOARD_NOTE) for n in watcher.notes)}), 기준: 칸 모서리 {NEED_CORNERS}개 이상 "
        f"(예측과 {MAX_OFFSET_PX:g}화소 넘게 다르면 알린다)",
        flush=True,
    )
    seen: set[str] = set()
    stop = False
    quiet_since = time.monotonic()
    while True:
        new = frames(args.camera, seen)
        for when, path in new:
            data = np.frombuffer(path.read_bytes(), dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR) if len(data) else None
            if image is None:  # 아직 쓰는 중인 파일: 다음에 다시 본다
                seen.discard(path.name)
                continue
            for line in watcher.feed(when, np.asarray(image, dtype=np.uint8)):
                stop = stop or line.startswith(STOP)
                print(line, flush=True)
        if args.once:
            for line in watcher.finish():
                stop = stop or line.startswith(STOP)
                print(line, flush=True)
            break
        if new:
            quiet_since = time.monotonic()
        elif watcher.moved and time.monotonic() - quiet_since > GAP_S:
            print(f"{STOP}: 새 사진이 {GAP_S:g}초 넘게 오지 않는다", flush=True)
            stop = True
            quiet_since = time.monotonic() + 10.0  # 10초 뒤에 다시 알린다
        time.sleep(0.05)
    return 1 if stop else 0


if __name__ == "__main__":
    sys.exit(main())
