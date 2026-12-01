// 조그 칸 (0048의 4): 관절·직교, 베이스·도구, 이동·정밀, 단(옆에 값)을 고르고, 여섯 줄마다 −와 +를 누른다.
//
// - −와 +는 허용을 누르고 컨트롤러가 받았을 때만 눌린다 (두 손가락 규칙). 이동은 누르는 동안 가고, 정밀은 누를
//   때마다 한 걸음이다 (조그 입력은 jog/drive.ts). 첫 판은 한 번에 한 줄만 누른다.
// - 게임패드가 조종하면 게임패드의 고름을 보이기만 한다.
// - 부딪힘 지킴이의 창 안에 든 짝이 있으면 가장 가까운 짝과 거리, 느려진 몫을 보인다 (떨지 않는다, 0048의 2).
// - 넓은 배치(PC)는 줄마다 키를 같이 보인다 (jog/keys.ts).
// - 줄마다 앞에 색 점이 있고 3D의 방향 화살표가 같은 색이다 (jog/colors.ts, 0048의 4).

import { useRef, type PointerEvent, type ReactNode } from "react";

import {
  Button,
  JOG_FRAME_LABEL,
  JOG_KIND_LABEL,
  JOG_MODE_LABEL,
  SPEEDS,
  SPEED_LABEL,
  STEPS,
  STEP_LABEL,
  decimal,
  jogRows,
  levelText,
} from "@horibot/panels";

import { ROW_COLORS } from "../jog/colors";
import type { JogDriver, Push } from "../jog/drive";
import { ROW_KEY_NAMES } from "../jog/keys";
import { choosable } from "../jog/useJog";
import { armed, update, usePendant, type JogChoice } from "../store/store";
import { DeskWarning, Section } from "./Section";

export function JogPanel({
  driver,
  keys = false,
  className = "",
}: {
  driver: JogDriver;
  /** 줄마다 PC 키를 보인다 */
  keys?: boolean;
  className?: string;
}) {
  const state = usePendant((store) => store.state);
  const limits = usePendant((store) => store.welcome?.limits);
  const local = usePendant((store) => store.jog);
  const pushing = usePendant((store) => store.pushing);
  const canMove = usePendant(armed);
  const mine = usePendant(choosable);

  const choice: JogChoice =
    !mine && state
      ? {
          kind: state.jog.kind,
          frame: state.jog.frame,
          mode: state.jog.mode,
          speed: state.jog.speed,
          step: state.jog.step,
        }
      : local;
  const changeable = mine && pushing === undefined;
  const ready = state?.phase === "ready" && state.safety === "normal";
  const rows = jogRows(choice.kind);
  const near = state?.jog.near;
  const pick = (change: Partial<JogChoice>) => () => update.jog(change);

  return (
    <Section
      title="조그"
      testId="jog-panel"
      className={className}
      aside={
        <span data-testid="jog-level" className="text-[12px] text-mute">
          {levelText(choice.kind, choice.mode, choice.speed, choice.step, limits)}
        </span>
      }
    >
      <div className="flex flex-wrap gap-1.5">
        <Toggle
          testId="jog-kind"
          value={choice.kind}
          options={["joint", "cartesian"] as const}
          label={(kind) => JOG_KIND_LABEL[kind]}
          disabled={!changeable}
          pick={(kind) => pick({ kind })()}
        />
        <Toggle
          testId="jog-frame"
          value={choice.frame}
          options={["base", "tool"] as const}
          label={(frame) => JOG_FRAME_LABEL[frame]}
          disabled={!changeable || choice.kind === "joint"}
          pick={(frame) => pick({ frame })()}
        />
        <Toggle
          testId="jog-mode"
          value={choice.mode}
          options={["move", "step"] as const}
          label={(mode) => JOG_MODE_LABEL[mode]}
          disabled={!changeable}
          pick={(mode) => pick({ mode })()}
        />
        {choice.mode === "move" ? (
          <Toggle
            testId="jog-speed"
            value={choice.speed}
            options={SPEEDS}
            label={(speed) => SPEED_LABEL[speed]}
            disabled={!changeable}
            pick={(speed) => pick({ speed })()}
          />
        ) : (
          <Toggle
            testId="jog-step"
            value={choice.step}
            options={STEPS}
            label={(step) => STEP_LABEL[step]}
            disabled={!changeable}
            pick={(step) => pick({ step })()}
          />
        )}
      </div>
      {mine ? null : (
        <p className="mt-1 text-[12px] text-mute">게임패드가 조종한다: 게임패드의 고름이다.</p>
      )}
      <div className="mt-2 flex flex-col gap-1">
        {rows.map((row, k) => {
          const pushedMinus = pushing?.row === k && pushing.sign === -1;
          const pushedPlus = pushing?.row === k && pushing.sign === 1;
          const disabled = !canMove || !ready || !mine;
          const value = choice.kind === "joint" ? formatAngle(state?.q_deg[k]) : undefined;
          return (
            <div key={row.label} className="grid grid-cols-[1fr_64px_64px] items-center gap-1.5">
              <span className="flex min-w-0 items-baseline gap-1.5">
                <span
                  data-testid={`jog-dot-${k}`}
                  aria-hidden
                  className="inline-block size-2.5 flex-none self-center rounded-full"
                  style={{ background: ROW_COLORS[k] }}
                />
                <b className="whitespace-nowrap">{row.label}</b>
                {value === undefined ? null : (
                  <span data-testid={`jog-value-${k}`} className="tabular-nums text-mute">
                    {value}
                  </span>
                )}
              </span>
              <PushButton
                testId={`jog-${k}-minus`}
                push={{ row: k, sign: -1 }}
                driver={driver}
                disabled={disabled}
                pushed={pushedMinus}
                hint={keys ? ROW_KEY_NAMES[k]?.[0] : undefined}
              >
                {row.minus}
              </PushButton>
              <PushButton
                testId={`jog-${k}-plus`}
                push={{ row: k, sign: 1 }}
                driver={driver}
                disabled={disabled}
                pushed={pushedPlus}
                hint={keys ? ROW_KEY_NAMES[k]?.[1] : undefined}
              >
                {row.plus}
              </PushButton>
            </div>
          );
        })}
      </div>
      {choice.kind === "cartesian" && state?.tcp ? (
        <p className="mt-1.5 text-[12px] tabular-nums text-mute">
          끝점 x {decimal(state.tcp.xyz_mm[0], 1)}, y {decimal(state.tcp.xyz_mm[1], 1)}, z{" "}
          {decimal(state.tcp.xyz_mm[2], 1)} mm
          {choice.frame === "tool" ? " · 도구 기준: 도구의 축으로 간다" : ""}
        </p>
      ) : null}
      {near ? (
        <p data-testid="jog-near" className="mt-1.5 text-[12px] font-bold text-warn">
          가까움: {near.part} ↔ {near.other} {decimal(near.distance_mm, 1)} mm
          {near.scale < 1 ? ` · 느려짐 ${Math.round(near.scale * 100)}%` : ""}
        </p>
      ) : null}
      <DeskWarning />
      {keys ? (
        <p className="mt-1 text-[11px] text-mute">
          Space 허용 · Y 관절/직교 · X 베이스/도구 · − 이동/정밀 · [ ] 단 · G 그리퍼 · Esc 정지
        </p>
      ) : null}
    </Section>
  );
}

function formatAngle(value: number | null | undefined): string {
  return value == null ? "—" : `${decimal(value, 1)}°`;
}

/** 고르기 한 묶음: 고른 것이 채워진다 */
function Toggle<T extends string>({
  testId,
  value,
  options,
  label,
  disabled,
  pick,
}: {
  testId: string;
  value: T;
  options: readonly T[];
  label: (option: T) => string;
  disabled: boolean;
  pick: (option: T) => void;
}) {
  return (
    <span data-testid={testId} data-value={value} className="inline-flex">
      {options.map((option, k) => (
        <Button
          key={option}
          data-testid={`${testId}-${option}`}
          aria-pressed={option === value}
          variant={option === value ? "primary" : "plain"}
          disabled={disabled}
          className={`${k > 0 ? "-ml-px rounded-l-none" : ""} ${k < options.length - 1 ? "rounded-r-none" : ""}`}
          onTap={() => pick(option)}
        >
          {label(option)}
        </Button>
      ))}
    </span>
  );
}

/**
 * 방향 버튼: 누르는 동안 간다 (정밀은 누를 때 한 걸음). 허용을 누른 채 다른 손가락으로 누르므로 click이 아니라
 * 누름과 뗌으로 받고, 누를 때 붙잡기를 풀어 손가락이 밖으로 나가면 뗀 것으로 본다 (0048의 2, 조사 1).
 */
function PushButton({
  testId,
  push,
  driver,
  disabled,
  pushed,
  hint,
  children,
}: {
  testId: string;
  push: Push;
  driver: JogDriver;
  disabled: boolean;
  pushed: boolean;
  hint?: string;
  children: ReactNode;
}) {
  const pointer = useRef<number | undefined>(undefined);
  const down = (event: PointerEvent<HTMLButtonElement>) => {
    if (disabled || pointer.current !== undefined) return;
    if (event.pointerType === "mouse" && event.button !== 0) return;
    if (event.currentTarget.hasPointerCapture?.(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    if (driver.press(push)) pointer.current = event.pointerId;
  };
  const up = (event: PointerEvent<HTMLButtonElement>) => {
    if (event.pointerId !== pointer.current) return;
    pointer.current = undefined;
    driver.release(push);
  };
  return (
    <button
      type="button"
      data-testid={testId}
      data-pushed={pushed}
      disabled={disabled}
      className={`flex h-11 touch-none select-none flex-col items-center justify-center rounded-lg border text-[14px] leading-tight font-bold whitespace-nowrap [-webkit-touch-callout:none] disabled:opacity-40 ${pushed ? "border-hold bg-hold text-on-color" : "border-line-strong bg-panel text-ink"}`}
      onPointerDown={down}
      onPointerUp={up}
      onPointerCancel={up}
      onPointerLeave={up}
      onContextMenu={(event) => event.preventDefault()}
    >
      <span>{children}</span>
      {hint ? <span className="text-[10px] font-medium opacity-70">{hint}</span> : null}
    </button>
  );
}
