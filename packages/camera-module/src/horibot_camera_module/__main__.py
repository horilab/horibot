"""카메라 모듈 띄우기 (docs/decisions/0053-camera-module.md). 카메라마다 하나를 띄운다.

    python -m horibot_camera_module --camera wrist --source pi --host hori2.local [--port 5555]
    python -m horibot_camera_module --camera wrist --source fake [--fps 5] [--size 1280x720]
    python -m horibot_camera_module --camera wrist --source replay --replay <기록 폴더>
    python -m horibot_camera_module --camera cell --source preview --url wss://hori3.<집 안 이름 영역>/preview
        [--robot horibot] [--router tcp/127.0.0.1:7447] [--namespace <이름 공간>]
        [--record <판 폴더의 camera/wrist>] [--lossless asked|all|off]
        [--no-video] [--video-fps 5] [--no-pause]

- `--record`를 주면 무손실 장을 그 폴더에 쓴다 (`--lossless`, 기본 asked: 물음에 답한 장만). 판 폴더는 띄우개가
  넘긴다.
- `--no-pause`는 팔이 꺼졌거나 잠금일 때 기록을 멈추는 규칙을 끈다 (시험과 재기).
- 셀 카메라(`--source preview`)는 카메라 파이 미리보기에 손님으로 붙는다: 물음이 오거나 영상을 남기는 동안만 붙고,
  카메라가 낸 JPEG를 그대로 낸다. 영상은 `--video-fps 10`으로 남긴다.
- Ctrl+C나 SIGTERM(윈도에서는 Ctrl+Break도)으로 멈춘다: 남은 무손실 장을 쓰고 meta.json을 쓴 뒤 끝낸다.
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
from pathlib import Path

from horibot_bus import bus
from horibot_bus.session import DEFAULT_ROUTER, open_session

from horibot_camera.control import parse_mode
from horibot_camera.receiver import PORT
from horibot_camera_module.module import CameraModule
from horibot_camera_module.preview_source import PreviewSource
from horibot_camera_module.source import FakeSource, PiSource, ReplaySource, Source


def build_source(args: argparse.Namespace) -> Source:
    if args.source == "pi":
        if not args.host:
            raise SystemExit("--source pi에는 --host가 있어야 한다 (예: hori2.local)")
        return PiSource(args.host, args.port, model=args.model)
    if args.source == "fake":
        size = parse_mode(f"{args.size}@{round(args.fps)}")
        return FakeSource(fps=args.fps, width=size["width"], height=size["height"])
    if args.source == "preview":
        if not args.url:
            raise SystemExit(
                "--source preview에는 --url이 있어야 한다 (예: wss://hori3.<영역>/preview)"
            )
        return PreviewSource(args.url, insecure=args.insecure)
    if args.replay is None:
        raise SystemExit("--source replay에는 --replay <기록 폴더>가 있어야 한다")
    return ReplaySource(args.replay)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="카메라 모듈 (0053)")
    parser.add_argument("--camera", required=True, help="셀 안의 자리 이름 (wrist, cell)")
    parser.add_argument("--source", choices=("pi", "preview", "fake", "replay"), required=True)
    parser.add_argument("--host", default=None, help="카메라 파이 (pi)")
    parser.add_argument("--port", type=int, default=PORT, help="카메라 파이의 원본 포트 (pi)")
    parser.add_argument("--model", default="D405", help="카메라 모델 (pi)")
    parser.add_argument("--fps", type=float, default=5.0, help="장 수 (fake)")
    parser.add_argument("--size", default="1280x720", help="크기 (fake)")
    parser.add_argument("--replay", type=Path, default=None, help="기록 폴더 (replay)")
    parser.add_argument("--url", default=None, help="카메라 파이 미리보기 주소 (preview)")
    parser.add_argument(
        "--insecure", action="store_true", help="미리보기 인증서를 확인하지 않는다 (preview, 시험)"
    )
    parser.add_argument("--robot", default="horibot", help="기록을 멈출지 볼 로봇 이름")
    parser.add_argument("--router", default=DEFAULT_ROUTER)
    parser.add_argument("--namespace", default=None)
    parser.add_argument("--record", type=Path, default=None, help="무손실 장을 쓸 폴더")
    parser.add_argument(
        "--lossless", choices=[p.value for p in bus.LosslessPolicy], default="asked"
    )
    parser.add_argument("--no-video", action="store_true", help="영상 흘림을 끈다")
    parser.add_argument("--video-fps", type=float, default=5.0)
    parser.add_argument("--no-pause", action="store_true", help="기록 멈춤 규칙을 끈다")
    args = parser.parse_args(argv)
    stop = threading.Event()

    def on_signal(*_: object) -> None:
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if sys.platform == "win32":
        # 윈도에서 띄운 쪽이 곱게 끄는 길: 새 프로세스 묶음으로 띄우고 Ctrl+Break를 보낸다 (terminate는 바로 죽여
        # 남은 무손실 장과 meta.json을 쓰지 못한다)
        signal.signal(signal.SIGBREAK, on_signal)
    source = build_source(args)
    with open_session(args.router, namespace=args.namespace) as session:
        module = CameraModule(
            session,
            args.camera,
            source,
            robot=args.robot,
            lossless=bus.LosslessPolicy(args.lossless),
            record=args.record,
            video=not args.no_video,
            video_fps=args.video_fps,
            pause_when_idle=not args.no_pause,
        )
        with module:
            print(
                f"카메라 모듈 {args.camera}: {source.kind} {source.detail}, 키 camera/{args.camera}/…",
                flush=True,
            )
            while not stop.wait(0.5):
                pass
    print(f"카메라 모듈 {args.camera}: 멈췄다", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
