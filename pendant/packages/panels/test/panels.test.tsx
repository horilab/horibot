// 보여 주기 조각에 예 메시지(schema/examples/)를 넣어 본다: 약속이 바뀌었는데 조각이 못 따라가면 여기서 걸린다.

import { readFileSync, readdirSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, test, vi } from "vitest";

import type { FromControllerEnvelope, ReasonKind, State, Welcome } from "@horibot/contract";

import { HoldButton, REASON_TITLE, ReasonCard, StatusBand, statusPill } from "../src";

// happy-dom이 URL을 바꿔 두어 경로는 글로 만든다
const EXAMPLES = join(dirname(fileURLToPath(import.meta.url)), "../../../../schema/examples");

function messages(): [string, FromControllerEnvelope][] {
  return readdirSync(EXAMPLES)
    .filter((name) => name.endsWith(".json") && !name.startsWith("bad_"))
    .map((name) => [name, JSON.parse(readFileSync(join(EXAMPLES, name), "utf8"))]);
}

function states(): [string, State][] {
  return messages().flatMap(([name, message]) =>
    message.type === "state" ? [[name, message.body] as [string, State]] : [],
  );
}

function welcome(): Welcome {
  const reply = messages().find(([, message]) => message.type === "reply")?.[1];
  if (reply?.type !== "reply" || reply.body.result?.kind !== "welcome") {
    throw new Error("인사의 답 예가 없다");
  }
  return reply.body.result;
}

afterEach(cleanup);

describe("상태 띠", () => {
  test.each(states())("%s", (_, state) => {
    render(<StatusBand state={state} welcome={welcome()} connection="open" />);
    expect(screen.getByTestId("status-pill").textContent).toBe(
      statusPill(state.phase, state.safety).label,
    );
    expect(screen.getByTestId("status-band").textContent).toContain(
      state.control ? "조종: " : "조종: 없음",
    );
  });

  test("안전이 흐름보다 앞선다", () => {
    expect(statusPill("ready", "stopped")).toEqual({ label: "멈춤", tone: "warn" });
    expect(statusPill("waking", "fault")).toEqual({ label: "고장", tone: "bad" });
    expect(statusPill("resting", "normal")).toEqual({ label: "쉬러 가는 중", tone: "go" });
  });

  test("이 연결이 조종하면 이 기기라고 쓴다", () => {
    const [, state] = states().find(([, s]) => s.control?.session != null) ?? [];
    if (!state?.control?.session) throw new Error("조종하는 연결이 있는 상태 예가 없다");
    render(
      <StatusBand
        state={state}
        welcome={{ ...welcome(), session: state.control.session }}
        connection="open"
      />,
    );
    expect(screen.getByTestId("status-band").textContent).toContain("이 기기");
  });
});

describe("까닭 카드", () => {
  test.each(states().filter(([, state]) => state.reason))("%s", (_, state) => {
    const reason = state.reason!;
    render(<ReasonCard reason={reason} />);
    expect(screen.getByTestId("reason-card").textContent).toContain(REASON_TITLE[reason.kind]);
    expect(screen.getByTestId("reason-card").textContent).toContain(reason.detail);
  });

  test("모든 종류에 제목이 있다", () => {
    const kinds: ReasonKind[] = ["no_servo_power", "enable_released", "protective_stop", "other"];
    for (const kind of kinds) expect(REASON_TITLE[kind]).not.toBe("");
  });
});

describe("길게 누르는 버튼", () => {
  test("정한 시간을 다 누르면 한 번 부른다", () => {
    vi.useFakeTimers();
    const confirm = vi.fn();
    render(<HoldButton onConfirm={confirm}>확인</HoldButton>);
    const button = screen.getByRole("button");
    fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
    act(() => vi.advanceTimersByTime(999));
    expect(confirm).not.toHaveBeenCalled();
    act(() => vi.advanceTimersByTime(1));
    expect(confirm).toHaveBeenCalledTimes(1);
    vi.useRealTimers();
  });

  test("다 누르기 전에 떼거나 손가락이 나가면 없던 일이다", () => {
    vi.useFakeTimers();
    const confirm = vi.fn();
    render(<HoldButton onConfirm={confirm}>확인</HoldButton>);
    const button = screen.getByRole("button");
    fireEvent.pointerDown(button, { pointerId: 1, pointerType: "touch" });
    act(() => vi.advanceTimersByTime(500));
    fireEvent.pointerLeave(button, { pointerId: 1, pointerType: "touch" });
    fireEvent.pointerDown(button, { pointerId: 2, pointerType: "touch" });
    act(() => vi.advanceTimersByTime(500));
    fireEvent.pointerUp(button, { pointerId: 2, pointerType: "touch" });
    act(() => vi.advanceTimersByTime(2000));
    expect(confirm).not.toHaveBeenCalled();
    vi.useRealTimers();
  });
});
