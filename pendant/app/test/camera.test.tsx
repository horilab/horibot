// 카메라 칸 (0048의 5): 붙고, 상태를 보이고, 장을 그린 뒤 그렸다고 알리고, 2초 넘게 장이 없으면 멈춤, 끊기면 다시
// 붙기, 좁은 배치의 보는 칸 바꾸기. 실제 그림 풀기와 카메라 파이는 끝에서 끝까지 시험이 본다 (가짜 카메라 서버).

import type { CameraInfo } from "@horibot/contract";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";

import { CameraView, RETRY_MS, STALL_MS } from "../src/camera/CameraView";
import { ageText } from "../src/camera/paint";
import { usePendant } from "../src/store/store";
import { ViewPanel } from "../src/view/ViewPanel";
import { welcome } from "./examples";

/** 가짜 연결: 화면이 보낸 것을 모으고, 시험이 열기·메시지·닫기를 일으킨다 */
class FakeSocket {
  static made: FakeSocket[] = [];
  readyState = 0;
  binaryType = "blob";
  sent: string[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((event: { data: unknown }) => void) | null = null;
  onclose: (() => void) | null = null;
  closed = false;
  constructor(readonly url: string) {
    FakeSocket.made.push(this);
  }
  send(text: string) {
    this.sent.push(text);
  }
  close() {
    this.closed = true;
  }
  open() {
    this.readyState = 1;
    this.onopen?.();
  }
  push(data: unknown) {
    this.onmessage?.({ data });
  }
  drop() {
    this.readyState = 3;
    this.onclose?.();
  }
}

const WRIST: CameraInfo = { name: "손목", kind: "wrist", host: "hori2", url: "ws://test/preview" };

function frame(seq: number, capturedMs: number): ArrayBuffer {
  const head = new TextEncoder().encode(
    JSON.stringify({
      type: "camera_frame",
      seq,
      t: capturedMs + 30,
      body: { captured_ms: capturedMs, width: 640, height: 480 },
    }),
  );
  const out = new Uint8Array(4 + head.length + 2);
  new DataView(out.buffer).setUint32(0, head.length, false);
  out.set(head, 4);
  out.set([0xff, 0xd8], 4 + head.length);
  return out.buffer;
}

const painted: number[] = [];
const painter = async (jpeg: Uint8Array) => {
  painted.push(jpeg.length);
  await Promise.resolve();
};
const socket = (url: string) => new FakeSocket(url) as unknown as WebSocket;

beforeEach(() => {
  FakeSocket.made = [];
  painted.length = 0;
  vi.useFakeTimers({ toFake: ["setTimeout", "setInterval", "Date", "performance"] });
  usePendant.setState({ clockOffsetMs: 0, seen: "3d", welcome: undefined });
});

afterEach(() => {
  cleanup();
  vi.useRealTimers();
});

test("늦음의 글: 10초 안은 소수 한 자리, 넘으면 초", () => {
  expect(ageText(312)).toBe("0.3초 전");
  expect(ageText(-40)).toBe("0.0초 전");
  expect(ageText(12_400)).toBe("12초 전");
});

test("붙어서 상태를 보이고, 장을 그린 뒤 그 장을 그렸다고 알린다", async () => {
  render(<CameraView camera={WRIST} painter={painter} socket={socket} />);
  const view = screen.getByTestId("camera-wrist");
  expect(view.dataset.state).toBe("connecting");
  const [ws] = FakeSocket.made;
  expect(ws?.url).toBe("ws://test/preview");
  expect(ws?.binaryType).toBe("arraybuffer");
  act(() => ws?.open());
  act(() =>
    ws?.push(
      JSON.stringify({
        type: "camera_status",
        seq: 0,
        t: 0,
        body: { camera: "D405", streaming: false, detail: "카메라를 켜는 중" },
      }),
    ),
  );
  expect(view.dataset.state).toBe("waiting");
  expect(view.textContent).toContain("카메라를 켜는 중");
  await act(async () => {
    ws?.push(frame(3, Date.now() - 300));
    await vi.advanceTimersByTimeAsync(0);
  });
  expect(painted).toEqual([2]);
  expect(view.dataset.state).toBe("live");
  expect(view.dataset.frames).toBe("1");
  const drawn = JSON.parse(ws?.sent[0] ?? "{}") as { type: string; body: { frame: number } };
  expect(drawn.type).toBe("camera_drawn");
  expect(drawn.body.frame).toBe(3);
  await act(() => vi.advanceTimersByTimeAsync(300));
  expect(view.textContent).toContain("손목 · 0.6초 전");
});

test("2초 넘게 새 장이 없으면 흐리게 멈춤을 쓰고, 끊기면 3초 뒤 다시 붙는다", async () => {
  render(<CameraView camera={WRIST} painter={painter} socket={socket} />);
  const view = screen.getByTestId("camera-wrist");
  const [ws] = FakeSocket.made;
  act(() => ws?.open());
  await act(async () => {
    ws?.push(frame(0, Date.now()));
    await vi.advanceTimersByTimeAsync(0);
  });
  await act(() => vi.advanceTimersByTimeAsync(STALL_MS + 300));
  expect(view.dataset.state).toBe("stalled");
  expect(view.textContent).toContain("멈춤 (2.");
  // 늦거나 멈춰도 연결은 그대로 둔다 (움직임을 막지 않는다)
  expect(ws?.closed).toBe(false);
  act(() => ws?.drop());
  expect(view.dataset.state).toBe("closed");
  expect(view.textContent).toContain("닿지 않는다");
  await act(() => vi.advanceTimersByTimeAsync(RETRY_MS));
  expect(FakeSocket.made).toHaveLength(2);
});

test("주소를 모르면 붙지 않고 https 주소를 알린다", () => {
  render(
    <CameraView
      camera={{ name: "셀", kind: "cell", host: "hori3" }}
      painter={painter}
      socket={socket}
    />,
  );
  const view = screen.getByTestId("camera-cell");
  expect(view.dataset.state).toBe("nourl");
  expect(view.textContent).toContain("https 주소로 열면 보인다");
  expect(FakeSocket.made).toHaveLength(0);
});

test("좁은 배치의 보는 칸: 카메라가 있으면 3D, 손목, 셀을 단추로 바꾼다", () => {
  vi.useRealTimers();
  const { rerender } = render(<ViewPanel arrows={false} />);
  // 인사 전에는 카메라를 모른다: 단추 없이 3D
  expect(screen.queryByTestId("seen-wrist")).toBeNull();
  act(() => usePendant.setState({ welcome: welcome() }));
  rerender(<ViewPanel arrows={false} />);
  expect(screen.getByTestId("seen-3d").dataset.on).toBe("true");
  fireEvent.keyDown(screen.getByTestId("seen-wrist"), { key: "Enter" });
  expect(usePendant.getState().seen).toBe("손목");
  expect(screen.getByTestId("seen-wrist").dataset.on).toBe("true");
  // 이 화면 주소(시험은 집 안 이름이 아니다)로는 카메라 파이 주소를 모른다
  expect(screen.getByTestId("camera-wrist").dataset.state).toBe("nourl");
  fireEvent.keyDown(screen.getByTestId("seen-3d"), { key: "Enter" });
  expect(screen.queryByTestId("camera-wrist")).toBeNull();
});
