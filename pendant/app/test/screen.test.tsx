// 허용 버튼과 흐름 칸 (0048의 2, 3): 화면이 스스로 떼는 때, 누른 손가락 하나만 따르기, 두 손가락 규칙.

import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";

import type { Command, Reply, State } from "@horibot/contract";

import { FlowCard } from "../src/features/FlowCard";
import { ENABLE_PERIOD_MS } from "../src/hold/enable";
import { EnableButton } from "../src/hold/EnableButton";
import { useEnableSignal } from "../src/hold/useEnableSignal";
import type { Commander } from "../src/link/link";
import { usePendant } from "../src/store/store";
import { ME, example, welcome } from "./examples";

class FakeCommander implements Commander {
  posted: Command[] = [];
  requested: Command[] = [];
  answer: Reply = { code: "ok" };
  post(command: Command) {
    this.posted.push(command);
    return true;
  }
  request(command: Command) {
    this.requested.push(command);
    return Promise.resolve(this.answer);
  }
  enables(): boolean[] {
    return this.posted.flatMap((c) => (c.type === "enable" ? [c.body.held] : []));
  }
}

function Harness({ commander }: { commander: Commander }) {
  const signal = useEnableSignal(commander);
  return (
    <>
      <EnableButton signal={signal} />
      <FlowCard commander={commander} />
    </>
  );
}

function setState(state: State) {
  usePendant.setState({ state, stateAt: performance.now() });
}

beforeEach(() => {
  vi.useFakeTimers();
  vi.spyOn(document, "hasFocus").mockReturnValue(true);
  usePendant.setState({
    link: "open",
    lost: false,
    welcome: welcome(),
    state: example<State>("24_state_off.json"),
    stateAt: performance.now(),
    holding: false,
    note: undefined,
    poweredOff: undefined,
  });
});
afterEach(() => {
  cleanup();
  vi.useRealTimers();
  vi.restoreAllMocks();
});

test("누른 손가락이 버튼 밖으로 나가면 뗀다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const button = screen.getByTestId("enable");
  fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
  act(() => vi.advanceTimersByTime(ENABLE_PERIOD_MS * 2));
  expect(commander.enables()).toEqual([true, true, true]);
  fireEvent.pointerLeave(button, { pointerId: 1, pointerType: "touch" });
  expect(commander.enables()).toEqual([true, true, true, false]);
  expect(button.dataset.holding).toBe("false");
});

test("다른 손가락은 상관없고, 누른 손가락을 떼거나 취소되면 뗀다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const button = screen.getByTestId("enable");
  fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
  fireEvent.pointerDown(button, { pointerId: 2, pointerType: "touch" });
  fireEvent.pointerUp(button, { pointerId: 2, pointerType: "touch" });
  expect(commander.enables()).toEqual([true]);
  fireEvent.pointerCancel(button, { pointerId: 1, pointerType: "touch" });
  expect(commander.enables()).toEqual([true, false]);
});

test("화면이 가려지거나 창이 포커스를 잃으면 뗀다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const button = screen.getByTestId("enable");
  fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
  act(() => {
    window.dispatchEvent(new Event("blur"));
  });
  expect(commander.enables()).toEqual([true, false]);
  // 떼었다 다시 눌러야 한다
  fireEvent.pointerUp(button, { pointerId: 1, pointerType: "touch" });
  fireEvent.pointerDown(button, { pointerId: 3, pointerType: "touch" });
  vi.spyOn(document, "visibilityState", "get").mockReturnValue("hidden");
  act(() => {
    document.dispatchEvent(new Event("visibilitychange"));
  });
  expect(commander.enables()).toEqual([true, false, true, false]);
});

test("연결이 끊기면 떼고, 끊긴 동안은 누르지 못한다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const button = screen.getByTestId("enable");
  fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
  act(() => usePendant.setState({ lost: true }));
  expect(commander.enables()).toEqual([true, false]);
  fireEvent.pointerUp(button, { pointerId: 1, pointerType: "touch" });
  fireEvent.pointerDown(button, { pointerId: 2, pointerType: "touch" });
  expect(commander.enables()).toEqual([true, false]);
});

test("PC는 Space를 누르는 동안이 허용이다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  fireEvent.keyDown(window, { code: "Space", key: " " });
  fireEvent.keyDown(window, { code: "Space", key: " ", repeat: true });
  act(() => vi.advanceTimersByTime(ENABLE_PERIOD_MS));
  fireEvent.keyUp(window, { code: "Space", key: " " });
  expect(commander.enables()).toEqual([true, true, false]);
});

test("일어나기는 허용을 누르고 컨트롤러가 받았을 때만 눌린다", async () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const action = screen.getByTestId("flow-action");
  expect(action.textContent).toBe("일어나기");
  expect(action).toHaveProperty("disabled", true);

  fireEvent.pointerDown(screen.getByTestId("enable"), { pointerId: 1, pointerType: "touch" });
  expect(action).toHaveProperty("disabled", true);
  const off = example<State>("24_state_off.json");
  act(() => setState({ ...off, enable: { kind: "pendant", name: "폰", session: ME } }));
  expect(action).toHaveProperty("disabled", false);

  commander.answer = { code: "bad_state", detail: "서보가 답하지 않는다" };
  // 허용을 쥔 손가락(1)과 다른 손가락(2)으로 누른다: click이 아니라 누름과 뗌으로 받는다
  await act(async () => {
    fireEvent.pointerDown(action, { pointerId: 2, pointerType: "touch" });
    fireEvent.pointerUp(action, { pointerId: 2, pointerType: "touch" });
  });
  expect(commander.requested).toEqual([{ type: "wake" }]);
  expect(screen.getByTestId("flow-note").textContent).toBe("일어나기: 서보가 답하지 않는다");
});

test("손가락이 버튼 밖으로 나갔다 떼면 누르지 않은 것이다", async () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  fireEvent.pointerDown(screen.getByTestId("enable"), { pointerId: 1, pointerType: "touch" });
  const off = example<State>("24_state_off.json");
  act(() => setState({ ...off, enable: { kind: "pendant", name: "폰", session: ME } }));
  const action = screen.getByTestId("flow-action");
  await act(async () => {
    fireEvent.pointerDown(action, { pointerId: 2, pointerType: "touch" });
    fireEvent.pointerLeave(action, { pointerId: 2, pointerType: "touch" });
    fireEvent.pointerUp(action, { pointerId: 2, pointerType: "touch" });
    fireEvent.click(action);
  });
  expect(commander.requested).toEqual([]);
});

test("허용을 놓아 길 위에 서면 같은 명령으로 이어 간다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  const paused = example<State>("30_state_paused_enable.json");
  act(() => setState(paused));
  const action = screen.getByTestId("flow-action");
  expect(action.textContent).toMatch(/이어 가기$/);
});
