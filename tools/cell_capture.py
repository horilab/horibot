"""셀 카메라 사진 남기기 (docs/decisions/0012의 정밀도 재기, 0048의 5의 미리보기 길).

카메라 파이(hori3)의 미리보기에 펜던트 카메라 칸과 같은 길로 붙어, 오는 장(카메라가 낸 JPEG 그대로)을 정한 간격으로
기록 폴더에 저장한다. 파이 쪽은 바꾸지 않는다: 이 프로그램이 붙으면 파이가 카메라를 켜고, 떠나면 10초 뒤 끈다.
정밀도 재기 날 Claude가 순서를 시작하기 전에 켜고 끝나면 끈다. 팔이 언제 멈췄는지는 맞추지 않는다: 읽는 도구
(tools/dial_read.py)가 실행 기록의 단계 시각으로 재기 버티기 동안의 사진을 고른다.

    uv run tools/cell_capture.py [--host hori3.local] [--fps 5] [--seconds 0]

- 저장: records/camera/<날짜>_<시각>_cell-<파이>/에 <찍은 때 ms>.jpg, frames.csv(장마다 찍은 때, 받은 때, 장 번호),
  meta.json(카메라, 크기, 받은 장, 저장한 장). 찍은 때는 카메라 파이 시계의 유닉스 시각이라 컨트롤러 기록과 바로
  견준다 (두 파이 모두 시각 서버에 맞춘다).
- 연결: wss://<파이>/preview. 집 랜 안에서 .local 이름으로 붙으므로 인증서가 믿을 만한 곳에서 나왔는지는 확인하고,
  이름은 견주지 않는다 (인증서는 집 안 이름 영역의 것이다). Origin을 보내지 않는 명령 줄 손님이다.
- 미리보기는 보는 쪽마다 초당 10장까지 보낸다 (horibot_camera.preview). 그 가운데 --fps만큼 저장한다.
- 끊기면 2초 뒤 다시 붙는다. Ctrl+C나 --seconds로 끝낸다.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import csv
import json
import ssl
import struct
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from horibot_bus import api
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed, InvalidStatus

ROOT = Path(__file__).resolve().parents[1]
PATH = "/preview"
RETRY_S = 2.0
REPORT_S = 10.0
FRAME_COLUMNS = ["captured_ms", "received_ms", "seq", "file"]


def capture_folder(started: datetime, host: str) -> Path:
    """저장 폴더: records/camera/<날짜>_<시각>_cell-<파이>. 파이가 알리는 이름의 .local은 뺀다."""
    label = host.removesuffix(".local")
    return ROOT / "records" / "camera" / f"{started:%Y-%m-%d_%H%M%S}_cell-{label}"


def tls_context() -> ssl.SSLContext:
    """인증서 사슬은 확인하고 이름은 견주지 않는다 (.local로 붙는다)."""
    context = ssl.create_default_context()
    context.check_hostname = False
    return context


def split_frame(data: bytes) -> tuple[api.CameraFrameMsg, bytes]:
    """장 메시지 [머리 길이 4바이트 (빅 엔디언)][머리 JSON][JPEG]를 머리와 JPEG로."""
    (size,) = struct.unpack(">I", data[:4])
    head = api.CameraFrameMsg.model_validate_json(data[4 : 4 + size])
    return head, data[4 + size :]


def drawn_message(seq: int, frame: int) -> str:
    """그렸다는 알림: 이것을 보내야 다음 장이 온다 (보낸 장 둘이 알림 없이 밀리면 기다린다)."""
    message = api.CameraDrawnMsg(
        seq=seq, t=int(time.time() * 1000), body=api.CameraDrawn(frame=frame)
    )
    return message.model_dump_json(exclude_none=True)


class Saver:
    """찍은 때가 정한 간격 넘게 벌어진 장만 저장한다 (초당 10장에서 5장이면 한 장 건너 하나)."""

    def __init__(self, folder: Path, fps: float) -> None:
        self.folder = folder
        # 들어오는 장의 간격이 조금 흔들려도 건너뛰지 않게, 정한 간격의 3/4 넘게 벌어지면 저장한다
        self.gap_ms = 750.0 / fps
        self.last_ms = -1e18
        self.received = 0
        self.saved = 0
        self.size: tuple[int, int] | None = None
        folder.mkdir(parents=True, exist_ok=True)
        self._file = (folder / "frames.csv").open("w", newline="", encoding="utf-8")
        self._rows = csv.writer(self._file)
        self._rows.writerow(FRAME_COLUMNS)

    def offer(self, head: api.CameraFrameMsg, jpeg: bytes) -> bool:
        self.received += 1
        captured = head.body.captured_ms
        if captured - self.last_ms < self.gap_ms:
            return False
        self.last_ms = captured
        self.size = (head.body.width, head.body.height)
        name = f"{round(captured)}.jpg"
        (self.folder / name).write_bytes(jpeg)
        self._rows.writerow([round(captured, 1), round(time.time() * 1000, 1), head.seq, name])
        self._file.flush()
        self.saved += 1
        return True

    def close(self, meta: dict[str, Any]) -> None:
        self._file.close()
        (self.folder / "meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8"
        )


async def capture(host: str, port: int, saver: Saver, seconds: float, info: dict[str, Any]) -> str:
    """끝날 때까지 받는다. 끝난 까닭을 돌려준다."""
    url = f"wss://{host}{PATH}" if port == 443 else f"wss://{host}:{port}{PATH}"
    context = tls_context()
    deadline = time.monotonic() + seconds if seconds > 0 else None
    last_report = time.monotonic()
    while True:
        try:
            async with connect(
                url, ssl=context, max_size=8 * 1024 * 1024, compression=None, open_timeout=10
            ) as ws:
                print(f"붙었다: {url}", flush=True)
                out = 0  # 이 연결에서 보낸 메시지의 차례 번호
                async for message in ws:
                    now = time.monotonic()
                    if deadline is not None and now >= deadline:
                        return f"{seconds:g}초가 지났다"
                    if isinstance(message, str):
                        status = json.loads(message).get("body", {})
                        info["camera"] = status.get("camera")
                        if not status.get("streaming"):
                            print(f"카메라: {status.get('detail') or '장을 기다린다'}", flush=True)
                        continue
                    head, jpeg = split_frame(message)
                    saver.offer(head, jpeg)
                    await ws.send(drawn_message(out, head.seq))
                    out += 1
                    if now - last_report >= REPORT_S:
                        last_report = now
                        late = time.time() * 1000 - head.body.captured_ms
                        print(
                            f"받은 장 {saver.received}, 저장 {saver.saved}, 찍고 받기까지 {late:.0f} ms",
                            flush=True,
                        )
        except (OSError, ConnectionClosed, InvalidStatus, TimeoutError) as error:
            print(f"끊겼다 ({error}): {RETRY_S:g}초 뒤 다시 붙는다", flush=True)
            if deadline is not None and time.monotonic() >= deadline:
                return f"{seconds:g}초가 지났다"
            await asyncio.sleep(RETRY_S)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="셀 카메라 사진 남기기")
    parser.add_argument("--host", default="hori3.local", help="카메라 파이 (집 랜의 <이름>.local)")
    parser.add_argument("--port", type=int, default=443)
    parser.add_argument(
        "--fps", type=float, default=5.0, help="초당 저장할 장 (미리보기는 10장까지)"
    )
    parser.add_argument(
        "--seconds", type=float, default=0.0, help="이만큼 받고 끝낸다 (0이면 Ctrl+C까지)"
    )
    args = parser.parse_args(argv)
    started = datetime.now()
    folder = capture_folder(started, args.host)
    saver = Saver(folder, args.fps)
    info: dict[str, Any] = {"camera": None}
    reason = "Ctrl+C"
    print(f"저장: {folder}", flush=True)
    try:
        with contextlib.suppress(KeyboardInterrupt):
            reason = asyncio.run(capture(args.host, args.port, saver, args.seconds, info))
    finally:
        saver.close(
            {
                "host": args.host,
                "camera": info["camera"],
                "size": saver.size,
                "fps": args.fps,
                "started": started.isoformat(timespec="seconds"),
                "ended": datetime.now().isoformat(timespec="seconds"),
                "received": saver.received,
                "saved": saver.saved,
                "reason": reason,
            }
        )
        print(f"끝: {reason}, 받은 장 {saver.received}, 저장 {saver.saved}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
