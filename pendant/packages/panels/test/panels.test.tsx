// 보여 주기 조각에 예 메시지(schema/examples/)를 넣어 본다: 약속이 바뀌었는데 조각이 못 따라가면 여기서 걸린다.

import { readFileSync, readdirSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, test, vi } from "vitest";

import type { FromControllerEnvelope, ReasonKind, State, Welcome } from "@horibot/contract";

import {
  GripperGauge,
  HoldButton,
  JointTable,
  REASON_TITLE,
  ReasonCard,
  StatusBand,
  decimal,
  jogRows,
  levelText,
  statusPill,
  temperatureTone,
} from "../src";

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

  test("왕복 시간을 보이고, 150 ms를 넘으면 주황이다", () => {
    const [, state] = states()[0]!;
    const { rerender } = render(
      <StatusBand state={state} welcome={welcome()} connection="open" rttMs={23.4} />,
    );
    expect(screen.getByTestId("link-chip").textContent).toBe("연결됨 23 ms");
    expect(screen.getByTestId("link-chip").dataset.warn).toBe("false");
    rerender(<StatusBand state={state} welcome={welcome()} connection="open" rttMs={151} />);
    expect(screen.getByTestId("link-chip").dataset.warn).toBe("true");
  });

  test("앱이 준 로고를 왼쪽 끝에 둔다", () => {
    const [, state] = states()[0]!;
    render(
      <StatusBand
        state={state}
        welcome={welcome()}
        connection="open"
        lead={<img data-testid="logo" alt="horibot" />}
      />,
    );
    const band = screen.getByTestId("status-band");
    expect(band.querySelector("div")?.firstElementChild).toBe(screen.getByTestId("logo"));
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

describe("관절 값 표", () => {
  test.each(states())("%s", (_, state) => {
    render(<JointTable state={state} limits={welcome().limits} />);
    const table = screen.getByTestId("joint-table");
    for (let k = 1; k <= 6; k++) expect(table.textContent).toContain(`J${k}`);
    expect(table.textContent?.includes("그리퍼")).toBe(state.gripper != null);
  });

  test("온도는 알림 기준부터 주황, 쉬는 기준부터 빨강이다", () => {
    const limits = welcome().limits;
    expect(temperatureTone(limits.temp_warn_c - 1, limits)).toBe("ok");
    expect(temperatureTone(limits.temp_warn_c, limits)).toBe("warn");
    expect(temperatureTone(limits.temp_rest_c, limits)).toBe("bad");
    expect(temperatureTone(null, limits)).toBe("ok");
    const [, state] = states().find(([, s]) => s.temp_c.every((t) => t != null))!;
    const hot: State = {
      ...state,
      temp_c: [30, limits.temp_warn_c, limits.temp_rest_c, 30, 30, 30],
    };
    render(<JointTable state={hot} limits={limits} />);
    expect(screen.getByTestId("temp-J1").dataset.tone).toBe("ok");
    expect(screen.getByTestId("temp-J2").dataset.tone).toBe("warn");
    expect(screen.getByTestId("temp-J3").dataset.tone).toBe("bad");
  });
});

describe("그리퍼 폭", () => {
  test("폭과 잡았는지를 보이고, 그리퍼가 없거나 토크가 꺼졌으면 그렇게 쓴다", () => {
    const limits = welcome().limits;
    const [, state] = states().find(([, s]) => s.gripper != null)!;
    const { rerender } = render(<GripperGauge gripper={state.gripper} limits={limits} />);
    expect(screen.getByTestId("gripper-width").textContent).toBe(
      state.gripper!.width_mm.toFixed(1),
    );
    rerender(<GripperGauge gripper={undefined} limits={limits} />);
    expect(screen.getByText(/토크가 꺼져/)).toBeTruthy();
    rerender(
      <GripperGauge gripper={undefined} limits={{ ...limits, gripper_max_width_mm: null }} />,
    );
    expect(screen.getByText(/그리퍼가 없다/)).toBeTruthy();
  });
});

describe("조그 이름표", () => {
  test("관절은 J1 ~ J6, 직교는 사람이 선 자리에서 본 쪽이다", () => {
    expect(jogRows("joint").map((row) => row.label)).toEqual(["J1", "J2", "J3", "J4", "J5", "J6"]);
    expect(jogRows("cartesian")[0]).toEqual({ label: "좌우", minus: "왼쪽", plus: "오른쪽" });
    expect(jogRows("cartesian")[2]).toEqual({ label: "위아래", minus: "아래", plus: "위" });
  });

  test("0 둘레의 작은 음수는 -0.0으로 쓰지 않는다", () => {
    expect(decimal(-0.04, 1)).toBe("0.0");
    expect(decimal(-0.06, 1)).toBe("-0.1");
    expect(decimal(-0.4, 0)).toBe("0");
    expect(decimal(12.345, 2)).toBe("12.35");
  });

  test("단 옆에 로봇 설정의 값을 쓴다", () => {
    const limits = welcome().limits;
    expect(levelText("cartesian", "move", "normal", "small", limits)).toBe("보통 30 mm/s · 15°/s");
    expect(levelText("joint", "move", "fast", "small", limits)).toBe("빠름 20°/s");
    expect(levelText("joint", "step", "slow", "small", limits)).toBe("작게 0.1°");
    expect(levelText("cartesian", "step", "slow", "large", limits)).toBe("크게 10 mm · 5°");
    expect(levelText("joint", "move", "slow", "small")).toBe("느림");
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
