"""D405 화면 보기 (docs/decisions/0039-camera-stream.md, 0031의 D405 선).

카메라 파이가 보내는 영상을 받아 창에 컬러와 뎁스를 나란히 띄우고, 정한 간격(1초)마다 한 장씩 기록 폴더에
저장한다. 처음 전원 날 관절을 돌릴 때 D405 고리가 화면에 들어오는지 본다. 카메라 파이의 서비스
(pi/camera/serve.py, 유닛 horilab-camera)가 늘 돌고, 이 프로그램이 붙으면 카메라를 켠다.

uv run tools/d405_view.py [--host hori2.local] [--port 5555] [--every 1.0 | --all] [--lossless] [--seconds 0]
                          [--no-window] [--stop-file <파일>] [--quality 90] [--note 이름=값 ...]

- 창: 왼쪽 컬러, 오른쪽 뎁스(가까울수록 붉다, 0 ~ 0.5 m. 값이 없는 곳은 검정). 위 줄은 초당 장 수, 찍은 때부터
  받기까지의 늦음, 빠진 장(파이 → PC, 카메라 → 파이의 뎁스·컬러), 저장한 장 수다. q나 Esc, 창 닫기로 끝내고,
  s는 지금 장을 하나 더 저장한다.
- 저장: records/camera/<날짜>_<시각>_d405-view-<host>/에 <찍은 때 ms>_color.jpg와 _depth.png(16비트, 한 칸이
  depth_scale m), frames.csv(장마다 찍은 때, 장 번호, 모드, 노출, 시차 옮기기), meta.json(받은 장, 빠진 장, 시계 오차 한도, 모드마다
  카메라가 낸 렌즈 값과 흐름 사이 외부 값, --note로 준 것).
  - --all은 받은 장을 모두 저장한다 (버티기마다 잇단 장이 필요할 때). --lossless는 컬러를 PNG로 저장한다 (뎁스는
    늘 16비트 PNG). 카메라 파이가 왼쪽 눈 영상(라이브러리 이름 infrared)을 같이 보내면 _infrared.png(또는 .jpg)도
    쓴다.
  - 파일은 뒤 스레드가 쓴다. 디스크가 못 따라가 쌓인 장이 WRITE_QUEUE를 넘으면 버리고 meta.json의
    dropped_writes에 센다.
  찍은 때는 파이 시계의 유닉스 시각이라 컨트롤러의 실행 기록(meta.json의 t0_unix_s에 samples.csv의 t_s를 더한
  시각)과 바로 견준다 (두 파이 모두 시각 서버에 맞춘다).
"""

from __future__ import annotations

import argparse
import csv
import json
import queue
import sys
import threading
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from horibot_camera.control import mode_name
from horibot_camera.message import Frame
from horibot_camera.receiver import PORT, Receiver

ROOT = Path(__file__).resolve().parents[1]
WINDOW = "D405"
FAR_M = 0.5  # 뎁스 색을 매기는 끝 (D405가 잘 재는 거리 7 ~ 50 cm)
FAR_LEVEL = 40  # 먼 곳의 색표 자리 (0 ~ 255, TURBO에서 밝은 파랑)
WAIT_NOTE_S = 5.0
WRITE_QUEUE = 120  # 쓰기를 기다리는 장 (1280×720이면 장마다 컬러·뎁스 4.6 MB쯤)
PNG_LEVEL = 1  # PNG 압축 (빠른 쪽: 640×480 30장도 따라간다)
FRAME_COLUMNS = [
    "captured",
    "received",
    "depth_no",
    "color_no",
    "seq",
    "color",
    "depth",
    "mode",
    "exposure_us",
    "gain",
    "auto_exposure",
    "white_balance",
    "infrared",
    "disparity_shift",
]


def view_folder(started: datetime, host: str, root: Path | None = None) -> Path:
    """저장 폴더: <root, 기본 records/camera>/<날짜>_<시각>_d405-view-<파이>. 파이가 알리는 이름의 .local은 뺀다."""
    label = host.removesuffix(".local")
    base = ROOT / "records" / "camera" if root is None else root
    return base / f"{started:%Y-%m-%d_%H%M%S}_d405-view-{label}"


def to_bgr(color_yuyv: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(color_yuyv, cv2.COLOR_YUV2BGR_YUYV)


def colorize_depth(depth: np.ndarray, scale: float, far_m: float = FAR_M) -> np.ndarray:
    """뎁스를 색으로: 가까울수록 붉고(0 m) 멀수록 푸르다(far_m 넘으면 같은 색). 값이 없는 곳(0)은 검정."""
    meters = depth.astype(np.float32) * scale
    near = np.clip(1.0 - meters / far_m, 0.0, 1.0)
    # 색표의 맨 아래(거의 검정)는 쓰지 않는다: 먼 곳이 값이 없는 곳(검정)과 헷갈린다
    level = (FAR_LEVEL + (255 - FAR_LEVEL) * near).astype(np.uint8)
    image = cv2.applyColorMap(level, cv2.COLORMAP_TURBO)
    image[depth == 0] = 0
    return image


def snapshot_stem(frame: Frame) -> str:
    """저장 파일 이름의 앞: 찍은 때 [ms] (메타데이터가 없으면 파이가 받은 때)."""
    when = frame.header.captured if frame.header.captured is not None else frame.header.received
    return f"{round(when * 1000)}"


def frame_mode(frame: Frame) -> str:
    h = frame.header
    return mode_name(h.width, h.height, h.fps, frame.infrared_uyvy is not None)


class Snapshots:
    """기록 폴더에 장을 저장한다. 파일은 뒤 스레드가 쓰고(PNG가 늦어도 받기를 막지 않는다), frames.csv는 쓴 차례로
    한 줄씩 바로 남긴다 (도중에 끊겨도 쓴 장까지 남는다)."""

    def __init__(self, folder: Path, quality: int = 90, lossless: bool = False) -> None:
        self.folder = folder
        self.quality = quality
        self.lossless = lossless
        folder.mkdir(parents=True, exist_ok=True)
        self._csv = (folder / "frames.csv").open("w", newline="", encoding="utf-8")
        self._rows = csv.writer(self._csv)
        self._rows.writerow(FRAME_COLUMNS)
        self.saved = 0
        self.dropped = 0  # 쓰기가 못 따라가 버린 장
        self.modes: dict[str, dict[str, Any]] = {}  # 모드마다 렌즈 값, 외부 값, 처음 찍은 때
        self._queue: queue.Queue[tuple[Frame, np.ndarray] | None] = queue.Queue(WRITE_QUEUE)
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()

    def save(self, frame: Frame, color_bgr: np.ndarray) -> None:
        mode = frame_mode(frame)
        if mode not in self.modes:
            h = frame.header
            self.modes[mode] = {
                "first_captured": h.captured,
                "intrinsics": h.intrinsics,
                "extrinsics": h.extrinsics,
            }
        try:
            self._queue.put_nowait((frame, color_bgr))
        except queue.Full:
            self.dropped += 1

    def _image(self, stem: str, kind: str, image: np.ndarray) -> str:
        if self.lossless:
            name = f"{stem}_{kind}.png"
            cv2.imwrite(str(self.folder / name), image, [cv2.IMWRITE_PNG_COMPRESSION, PNG_LEVEL])
        else:
            name = f"{stem}_{kind}.jpg"
            cv2.imwrite(str(self.folder / name), image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return name

    def _write_loop(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                return
            frame, color_bgr = item
            stem = snapshot_stem(frame)
            color_file = self._image(stem, "color", color_bgr)
            depth_file = f"{stem}_depth.png"
            cv2.imwrite(
                str(self.folder / depth_file), frame.depth, [cv2.IMWRITE_PNG_COMPRESSION, PNG_LEVEL]
            )
            infrared_file = ""
            if frame.infrared_uyvy is not None:
                ir = cv2.cvtColor(frame.infrared_uyvy, cv2.COLOR_YUV2BGR_UYVY)
                infrared_file = self._image(stem, "infrared", ir)
            h = frame.header
            e = h.exposure or {}
            self._rows.writerow(
                [
                    h.captured,
                    h.received,
                    h.depth_no,
                    h.color_no,
                    h.seq,
                    color_file,
                    depth_file,
                    frame_mode(frame),
                    e.get("exposure_us"),
                    e.get("gain"),
                    e.get("auto_exposure"),
                    e.get("white_balance"),
                    infrared_file,
                    h.disparity_shift,
                ]
            )
            self._csv.flush()
            self.saved += 1

    def write_meta(self, meta: dict[str, Any]) -> None:
        (self.folder / "meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8"
        )

    def close(self, meta: dict[str, Any]) -> None:
        self._queue.put(None)
        self._writer.join()
        self._csv.close()
        self.write_meta({**meta, "saved": self.saved, "dropped_writes": self.dropped})


def overlay(image: np.ndarray, text: str) -> None:
    cv2.putText(image, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(
        image, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA
    )


def window_closed() -> bool:
    try:
        return cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="D405 화면 보기")
    parser.add_argument(
        "--host",
        default="hori2.local",
        help="카메라 파이 (이름이나 주소. 파이는 집 랜에 <이름>.local을 알린다)",
    )
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument(
        "--every", type=float, default=1.0, help="저장 간격 [s], 0이면 저장하지 않는다"
    )
    parser.add_argument("--all", action="store_true", help="받은 장을 모두 저장한다 (--every 대신)")
    parser.add_argument(
        "--lossless", action="store_true", help="컬러(와 왼쪽 눈 영상)도 PNG로 저장한다 (손실 없음)"
    )
    parser.add_argument(
        "--note",
        action="append",
        default=[],
        metavar="이름=값",
        help="meta.json의 notes에 남길 것 (예: fan=on). 여러 번 준다",
    )
    parser.add_argument(
        "--seconds", type=float, default=0.0, help="이만큼 받고 끝낸다, 0이면 끝내기 전까지"
    )
    parser.add_argument("--no-window", action="store_true", help="창 없이 받고 저장만 한다")
    parser.add_argument(
        "--out-root",
        type=Path,
        default=None,
        help="저장 폴더를 만들 곳 (기본 records/camera). 무손실 모두 저장은 1280x720 · 5장/s에 초당 10 MB쯤이라"
        " 레포 드라이브가 모자라면 다른 드라이브로 (2026-12-09 밤 D 드라이브가 찼다)",
    )
    parser.add_argument(
        "--stop-file",
        type=Path,
        default=None,
        help="이 파일이 생기면 끝낸다 (창 없이 뒤에서 돌릴 때 남은 장을 다 쓰고 meta.json을 남기며 끝낸다)",
    )
    parser.add_argument(
        "--quality",
        type=int,
        default=90,
        help="컬러 JPEG 품질 (캘리브레이션 날은 95: 칸 모서리를 찾는 화소가 덜 뭉개진다)",
    )
    args = parser.parse_args(argv)
    notes = {}
    for item in args.note:
        key, sep, value = item.partition("=")
        if not sep or not key:
            parser.error(f"--note는 이름=값으로 준다: {item}")
        notes[key] = value

    started = datetime.now()
    folder = view_folder(started, args.host, args.out_root)
    saving = args.all or args.every > 0
    snapshots = Snapshots(folder, args.quality, args.lossless) if saving else None
    print(
        f"받는다: {args.host}:{args.port}" + (f", 저장: {folder}" if snapshots else ""), flush=True
    )

    first: Frame | None = None
    rate_at, rate_frames, fps = time.monotonic(), 0, 0.0
    last_frame = save_at = note_at = time.monotonic()
    end_at = time.monotonic() + args.seconds if args.seconds > 0 else None
    latency_ms: float | None = None
    shown = False  # 창에 한 번이라도 띄웠는지 (그 전에는 창이 닫혔는지 묻지 않는다)
    with Receiver(args.host, args.port) as receiver:
        if not args.no_window:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        stop_check = time.monotonic()
        while end_at is None or time.monotonic() < end_at:
            got = receiver.receive(0.2)
            now = time.monotonic()
            if args.stop_file is not None and now - stop_check >= 1.0:
                stop_check = now
                if args.stop_file.exists():
                    print(f"멈춤 파일이 생겨 끝낸다: {args.stop_file}", flush=True)
                    break
            if got is None:
                if receiver.end is not None and now - note_at > WAIT_NOTE_S:
                    print(f"보내는 쪽이 멈췄다: {receiver.end.summary}", flush=True)
                    note_at = now
                elif now - last_frame > WAIT_NOTE_S and now - note_at > WAIT_NOTE_S:
                    print(
                        "영상이 오지 않는다: 카메라 파이에서 보내는 프로그램이 도는지 본다",
                        flush=True,
                    )
                    note_at = now
                if not args.no_window:
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27) or (shown and window_closed()):
                        break
                continue
            frame = got.frame
            if first is None and snapshots is not None:
                # 첫 장의 크기와 렌즈 값을 바로 남긴다: 도는 중에도 기록을 풀 수 있다 (끝나면 다시 쓴다)
                snapshots.write_meta(
                    {
                        "host": args.host,
                        "started": started.isoformat(timespec="seconds"),
                        "width": frame.header.width,
                        "height": frame.header.height,
                        "depth_scale": frame.header.depth_scale,
                        "intrinsics": frame.header.intrinsics,
                        "extrinsics": frame.header.extrinsics,
                        "save_every_s": 0.0 if args.all else args.every,
                        "save_all": args.all,
                        "lossless": args.lossless,
                        "jpeg_quality": args.quality,
                        "notes": notes,
                    }
                )
            first = first or frame
            last_frame = now
            rate_frames += 1
            if now - rate_at >= 1.0:
                fps, rate_at, rate_frames = rate_frames / (now - rate_at), now, 0
            pi_now = receiver.pi_time(got.pc_time)
            if pi_now is not None and frame.header.captured is not None:
                latency_ms = (pi_now - frame.header.captured) * 1000
            color = to_bgr(frame.color_yuyv)
            save_now = snapshots is not None and (args.all or now - save_at >= args.every)
            key = -1
            if not args.no_window:
                counts = receiver.tracker.counts
                view = np.hstack([color, colorize_depth(frame.depth, frame.header.depth_scale)])
                overlay(
                    view,
                    f"{fps:4.1f} fps  latency {latency_ms or 0:5.0f} ms  "
                    f"drop pc {counts.sent_gaps} d {counts.depth_gaps} c {counts.color_gaps}  "
                    f"saved {snapshots.saved if snapshots else 0}",
                )
                cv2.imshow(WINDOW, view)
                shown = True
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27) or window_closed():
                    break
            if snapshots is not None and (save_now or key == ord("s")):
                snapshots.save(frame, color)
                save_at = now if save_now else save_at
        counts = asdict(receiver.tracker.counts)
        bound = receiver.clock_bound(time.perf_counter())
        end = receiver.end.summary if receiver.end is not None else None
    if not args.no_window:
        cv2.destroyAllWindows()
    meta = {
        "host": args.host,
        "port": args.port,
        "started": started.isoformat(timespec="seconds"),
        "ended": datetime.now().isoformat(timespec="seconds"),
        "width": first.header.width if first else None,
        "height": first.header.height if first else None,
        "depth_scale": first.header.depth_scale if first else None,
        # 카메라가 낸 공장 렌즈 값 (첫 장 모드의 컬러와 뎁스): 캘리브레이션 풀이가 읽는다 (0049)
        "intrinsics": first.header.intrinsics if first else None,
        "extrinsics": first.header.extrinsics if first else None,
        # 받은 모드마다 렌즈 값과 외부 값 (판 중에 모드를 바꾸면 여럿)
        "modes": snapshots.modes if snapshots else {},
        "save_every_s": 0.0 if args.all else args.every,
        "save_all": args.all,
        "lossless": args.lossless,
        "jpeg_quality": args.quality,
        "notes": notes,
        "counts": counts,
        "saved": snapshots.saved if snapshots else 0,
        "last_latency_ms": None if latency_ms is None else round(latency_ms, 1),
        "clock_bound_ms": None if bound is None else round(bound * 1000, 3),
        "sender_end": end,
    }
    if snapshots is not None:
        snapshots.close(meta)
    saved = snapshots.saved if snapshots else 0
    dropped = (
        f", 쓰지 못하고 버린 장 {snapshots.dropped}" if snapshots and snapshots.dropped else ""
    )
    print(f"끝: 받은 장 {counts['frames']}, 빠진 장 {counts}, 저장 {saved}장{dropped}", flush=True)
    return 0 if counts["frames"] > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
