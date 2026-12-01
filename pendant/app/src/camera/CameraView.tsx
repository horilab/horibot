// 카메라 칸 (0048의 5): 카메라 파이의 미리보기에 바로 붙어 가장 새 장을 그리고, 그릴 때마다 그렸다고 알린다
// (카메라 파이는 그 알림만큼만 새 장을 보낸다). 얼마나 늦었는지는 컨트롤러와 주고받은 핑으로 어림한 컨트롤러 시계에서
// 장의 찍은 때를 뺀다 (두 파이 시계는 같은 시각 서버에 맞는다). 2초 넘게 새 장이 없으면 그림을 흐리게 하고
// "멈춤 (4초 전)"을 크게 쓴다. 늦거나 멈춰도 움직임은 막지 않는다 (사용자, 2026-12-01). 끊기면 3초 뒤 다시 붙고,
// 화면이 가려지면 끊어 둔다: 보는 쪽이 없으면 카메라 파이가 카메라를 끈다.
//
// 끝에서 끝까지 시험이 보는 표시: data-state(nourl, connecting, waiting, live, stalled, closed), data-frames(그린 장 수).

import {
  cameraDrawn,
  cameraUrl,
  decodeCameraFrame,
  decodeCameraStatus,
  type CameraFrameData,
  type CameraInfo,
  type CameraStatus,
} from "@horibot/contract";
import { useEffect, useRef, useState } from "react";

import { usePendant } from "../store/store";
import { ageText, openSocket, paintJpeg, type Painter, type SocketFactory } from "./paint";

/** 이보다 오래 새 장이 없으면 멈춤이다 [ms] (0048의 12, 가정) */
export const STALL_MS = 2000;
/** 끊긴 뒤 다시 붙기까지 [ms] */
export const RETRY_MS = 3000;
/** 늦음과 멈춤의 글을 고치는 간격 [ms] */
const TICK_MS = 250;

/** 웹소켓이 열린 상태 (WebSocket.OPEN) */
const OPEN = 1;

type Phase = "nourl" | "connecting" | "waiting" | "live" | "stalled" | "closed";

function isVisible(): boolean {
  return document.visibilityState === "visible";
}

export function CameraView({
  camera,
  className = "",
  painter = paintJpeg,
  socket = openSocket,
}: {
  camera: CameraInfo;
  className?: string;
  painter?: Painter;
  socket?: SocketFactory;
}) {
  const url = cameraUrl(camera, window.location);
  const canvas = useRef<HTMLCanvasElement>(null);
  const [shown, setShown] = useState(isVisible);
  const [phase, setPhase] = useState<Phase>(url ? "connecting" : "nourl");
  const [status, setStatus] = useState<CameraStatus | undefined>(undefined);
  const [frames, setFrames] = useState(0);
  const [age, setAge] = useState(0);

  // 화면이 가려지면 끊는다
  useEffect(() => {
    const changed = () => setShown(isVisible());
    document.addEventListener("visibilitychange", changed);
    return () => document.removeEventListener("visibilitychange", changed);
  }, []);

  useEffect(() => {
    if (!url || !shown) return;
    let ws: WebSocket | undefined;
    let retry: ReturnType<typeof setTimeout> | undefined;
    let ended = false;
    let seq = 0;
    let drawing = false;
    let pending: CameraFrameData | undefined;
    let live = false;
    let arrived = 0; // 마지막 장을 그린 때 (performance.now)
    let captured = 0; // 마지막 장의 찍은 때 (카메라 파이 시계 [ms])

    const ageNow = () => Date.now() + (usePendant.getState().clockOffsetMs ?? 0) - captured;

    const draw = async (frame: CameraFrameData) => {
      drawing = true;
      const { width, height, captured_ms } = frame.head.body;
      if (canvas.current) await painter(frame.jpeg, canvas.current, width, height).catch(() => {});
      if (ended) return;
      arrived = performance.now();
      captured = captured_ms;
      live = true;
      setFrames((n) => n + 1);
      setPhase("live");
      if (ws?.readyState === OPEN) ws.send(cameraDrawn(seq++, frame.head.seq));
      drawing = false;
      const next = pending;
      pending = undefined;
      if (next) void draw(next);
    };

    const open = () => {
      setPhase("connecting");
      seq = 0;
      live = false;
      const next = socket(url);
      ws = next;
      next.binaryType = "arraybuffer";
      next.onopen = () => setPhase((now) => (now === "connecting" ? "waiting" : now));
      next.onmessage = (event: MessageEvent<unknown>) => {
        if (typeof event.data === "string") {
          const message = decodeCameraStatus(event.data);
          if (message) setStatus(message.body);
          return;
        }
        if (!(event.data instanceof ArrayBuffer)) return;
        const frame = decodeCameraFrame(event.data);
        if (!frame) return;
        if (drawing) pending = frame;
        else void draw(frame);
      };
      next.onclose = () => {
        if (ended) return;
        live = false;
        setPhase("closed");
        retry = setTimeout(open, RETRY_MS);
      };
    };
    open();
    const ticker = setInterval(() => {
      if (!live) return;
      setAge(ageNow());
      setPhase(performance.now() - arrived > STALL_MS ? "stalled" : "live");
    }, TICK_MS);
    return () => {
      ended = true;
      clearTimeout(retry);
      clearInterval(ticker);
      if (ws) {
        ws.onclose = null;
        ws.close();
      }
    };
  }, [url, shown, painter, socket]);

  const stalled = phase === "stalled";
  const notice =
    phase === "nourl"
      ? "집 안 이름의 https 주소로 열면 보인다"
      : phase === "connecting"
        ? `${camera.name} 카메라에 붙는 중`
        : phase === "closed"
          ? `${camera.name} 카메라에 닿지 않는다 (다시 붙는 중)`
          : phase === "waiting"
            ? (status?.detail ?? "카메라를 켜는 중")
            : undefined;

  return (
    <div
      data-testid={`camera-${camera.kind}`}
      data-state={phase}
      data-frames={frames}
      className={`relative overflow-hidden rounded-xl bg-black ${className}`}
    >
      <canvas
        ref={canvas}
        className={`h-full w-full object-contain transition-opacity ${stalled ? "opacity-40" : ""}`}
      />
      <p className="absolute top-1.5 left-2 rounded bg-black/55 px-1.5 py-0.5 text-[12px] text-white">
        {camera.name}
        {phase === "live" ? ` · ${ageText(age)}` : ""}
      </p>
      {stalled ? (
        <p className="absolute inset-0 flex items-center justify-center text-[20px] font-extrabold text-white">
          멈춤 ({ageText(age)})
        </p>
      ) : null}
      {notice ? (
        <p className="absolute inset-0 flex items-center justify-center px-3 text-center text-[13px] text-white/85">
          {notice}
        </p>
      ) : null}
    </div>
  );
}
