"""카메라 모듈의 영상 흘림을 JPEG 파일로 남긴다: 젠가 판 밖의 시험에서 쓴다 (이동 확인 판의 셀 영상, 0032의 8).

    uv run tools/video_record.py cell --url "wss://hori3.local/preview?fps=30" --insecure --fps 30 --out <폴더>
        [--seconds 600] [--zenohd <zenohd 실행 파일>]
    uv run tools/video_record.py wrist --host hori2.local --fps 5 --out <폴더>

- 시험 라우터(zenohd)와 카메라 모듈을 새 프로세스 묶음으로 띄우고, `camera/<카메라>/video`를 받아 장마다
  `<찍은 때 ms>_<장 번호>.jpg`로 쓴다. `frames.csv`에 장 번호, 찍은 때(버스 시각 ms), 받은 때(PC 벽시계 ms), 바이트,
  크기를 적는다. 셀 카메라의 장 수는 미리보기 주소의 `fps`가 정한다 (30까지, hori3).
- 로봇 모듈이 없는 시험이라 카메라 모듈의 기록 멈춤 규칙(팔이 꺼졌으면 쓰지 않는다)을 끈다 (`--no-pause`).
- 젠가 판에서는 젠가의 기록기가 같은 흘림을 판 폴더의 bus/video.mcap에 쓴다 (jenga 0003의 6).
- `--seconds`가 지나거나 Ctrl+C(윈도에서는 Ctrl+Break도)면 카메라 모듈을 곱게 끄고 끝낸다. 끝에 받은 장 수와 장 사이
  간격을 알린다.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import os
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import zenoh
from horibot_bus import bus
from horibot_bus.camera import keys, unpack
from horibot_bus.session import config

ROOT = Path(__file__).resolve().parents[1]
ZENOHD = ROOT.parent / "jenga" / ".tools" / "zenohd" / "bin" / "zenohd.exe"
READY_S = 30.0


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def stop_module(module: subprocess.Popen[bytes], seconds: float = 60.0) -> None:
    """곱게 끈다: 윈도는 Ctrl+Break (새 프로세스 묶음으로 띄웠다), 그 밖은 SIGINT. 시간이 지나면 죽인다."""
    if module.poll() is not None:
        return
    module.send_signal(signal.CTRL_BREAK_EVENT if sys.platform == "win32" else signal.SIGINT)
    try:
        module.wait(seconds)
    except subprocess.TimeoutExpired:
        module.kill()
        module.wait()


class Writer:
    """영상 장을 파일로 쓴다 (받는 스레드에서 바로: 장마다 수십 kB라 디스크가 따라간다)."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self._csv = (folder / "frames.csv").open("w", encoding="utf-8", newline="")
        self._rows = csv.writer(self._csv)
        self._rows.writerow(
            ["frame", "captured_ms", "received_ms", "bytes", "width", "height", "file"]
        )
        self._lock = threading.Lock()
        self.captured: list[float] = []

    def on_sample(self, sample: zenoh.Sample) -> None:
        received = time.time() * 1000
        head, data = unpack(sample.payload.to_bytes())
        if not isinstance(head, bus.PictureMsg):
            return
        picture = head.body
        name = f"{round(picture.captured_ms)}_{picture.frame}.jpg"
        (self.folder / name).write_bytes(bytes(data))
        with self._lock:
            self._rows.writerow(
                [
                    picture.frame,
                    f"{picture.captured_ms:.1f}",
                    f"{received:.1f}",
                    picture.bytes,
                    picture.width,
                    picture.height,
                    name,
                ]
            )
            self.captured.append(picture.captured_ms)

    def close(self) -> None:
        with self._lock:
            self._csv.close()


def wait_info(router: str, camera: str) -> dict[str, Any] | None:
    deadline = time.monotonic() + READY_S
    with zenoh.open(config(connect=router)) as s:
        while time.monotonic() < deadline:
            for reply in s.get(keys(camera)["camera_info"], timeout=1.0):
                if reply.ok is not None:
                    info = json.loads(reply.ok.payload.to_bytes())["body"]
                    if info.get("streams"):
                        return info
            time.sleep(0.5)
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="카메라 모듈의 영상 흘림을 JPEG 파일로")
    parser.add_argument("camera", choices=("cell", "wrist"))
    parser.add_argument(
        "--url", default=None, help="셀 카메라 파이 미리보기 주소 (cell, ?fps=로 장 수)"
    )
    parser.add_argument("--insecure", action="store_true", help="미리보기 인증서를 확인하지 않는다")
    parser.add_argument("--host", default="hori2.local", help="손목 카메라 파이 (wrist)")
    parser.add_argument("--fps", type=float, default=10.0, help="영상 흘림의 장 수 한도")
    parser.add_argument(
        "--seconds", type=float, default=None, help="이만큼 남기고 끝낸다 (없으면 Ctrl+C까지)"
    )
    parser.add_argument("--zenohd", type=Path, default=ZENOHD)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.camera == "cell" and args.url is None:
        raise SystemExit("cell에는 --url이 있어야 한다")
    if (args.out / "frames.csv").exists():
        raise SystemExit(f"{args.out}에 이미 기록이 있다")
    stop = threading.Event()

    def on_signal(*_: object) -> None:
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    if sys.platform == "win32":
        signal.signal(signal.SIGBREAK, on_signal)
    router = f"tcp/127.0.0.1:{free_port()}"
    group = subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform == "win32" else 0
    zenohd = subprocess.Popen(
        [str(args.zenohd), "--listen", router, "--no-multicast-scouting"],
        env={**os.environ, "RUST_LOG": "warn"},
        creationflags=group,
    )
    command = [sys.executable, "-m", "horibot_camera_module", "--camera", args.camera]
    command += ["--router", router, "--no-pause", "--video-fps", f"{args.fps:g}"]
    if args.camera == "cell":
        command += ["--source", "preview", "--url", args.url]
        if args.insecure:
            command.append("--insecure")
    else:
        command += ["--source", "pi", "--host", args.host]
    module = subprocess.Popen(command, creationflags=group)
    writer = Writer(args.out)
    started = time.monotonic()
    try:
        info = wait_info(router, args.camera)
        if info is None:
            raise SystemExit(f"카메라 모듈이 {READY_S:g} s 안에 장을 받지 못했다")
        print(f"카메라 {args.camera}: {info.get('source_detail')} → {args.out}", flush=True)
        with zenoh.open(config(connect=router)) as session:
            subscriber = session.declare_subscriber(
                keys(args.camera)["camera_video"], writer.on_sample
            )
            while not stop.wait(1.0):
                if args.seconds is not None and time.monotonic() - started >= args.seconds:
                    break
                if module.poll() is not None:
                    print("카메라 모듈이 끝났다", flush=True)
                    break
            subscriber.undeclare()
    finally:
        stop_module(module)
        writer.close()
        zenohd.terminate()
        zenohd.wait(10)
    captured = writer.captured
    gaps = [b - a for a, b in itertools.pairwise(captured)]
    if gaps:
        print(
            f"장 {len(captured)}개, 간격 가운데 {statistics.median(gaps):.1f} ms, 가장 긴 {max(gaps):.1f} ms",
            flush=True,
        )
    else:
        print(f"장 {len(captured)}개", flush=True)
    return 0 if captured else 1


if __name__ == "__main__":
    sys.exit(main())
