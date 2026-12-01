// 허용 신호 (0048의 2): 누르는 동안 50 ms마다 누름, 뗄 때 한 번 뗌, 눌러도 되지 않게 되면 스스로 뗀다.

import { afterEach, beforeEach, expect, test, vi } from "vitest";

import { ENABLE_PERIOD_MS, EnableSignal } from "../src/hold/enable";

beforeEach(() => vi.useFakeTimers());
afterEach(() => vi.useRealTimers());

test("누르는 동안 50 ms마다 보내고 뗄 때 한 번 뗌을 보낸다", () => {
  const sent: boolean[] = [];
  const signal = new EnableSignal(
    (held) => sent.push(held),
    () => true,
  );
  expect(signal.press()).toBe(true);
  expect(sent).toEqual([true]);
  vi.advanceTimersByTime(ENABLE_PERIOD_MS * 3);
  expect(sent).toEqual([true, true, true, true]);
  signal.release("up");
  signal.release("up");
  vi.advanceTimersByTime(ENABLE_PERIOD_MS * 3);
  expect(sent).toEqual([true, true, true, true, false]);
  expect(signal.held).toBe(false);
});

test("눌러도 되지 않으면 누르지 못하고, 누르는 중에 그렇게 되면 스스로 뗀다", () => {
  const sent: boolean[] = [];
  const changes: [boolean, string | undefined][] = [];
  let may = false;
  const signal = new EnableSignal(
    (held) => sent.push(held),
    () => may,
    (held, cause) => changes.push([held, cause]),
  );
  expect(signal.press()).toBe(false);
  expect(sent).toEqual([]);
  may = true;
  signal.press();
  vi.advanceTimersByTime(ENABLE_PERIOD_MS);
  may = false;
  vi.advanceTimersByTime(ENABLE_PERIOD_MS);
  expect(sent).toEqual([true, true, false]);
  expect(changes).toEqual([
    [true, undefined],
    [false, "hidden"],
  ]);
});

test("이미 누르고 있으면 다시 눌러도 신호가 겹치지 않는다", () => {
  const sent: boolean[] = [];
  const signal = new EnableSignal(
    (held) => sent.push(held),
    () => true,
  );
  signal.press();
  signal.press();
  vi.advanceTimersByTime(ENABLE_PERIOD_MS);
  expect(sent).toEqual([true, true]);
  signal.release("up");
});
