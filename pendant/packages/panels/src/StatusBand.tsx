// 상태 띠 (0048의 4): 흐름과 안전(색 알약 하나), 모드, 살필 것 수, 연결과 왕복 시간(늦으면 주황), 누가 조종하나
// (허용을 쥐었으면 점), 실물과 시뮬레이션(시뮬레이션이면 띠 색이 다르다), 도구. 눌러 펴면 판과 커밋, 설치 설정 지문,
// 연결 번호. 왼쪽 끝에는 앱이 준 것(로고)을 둔다.

import { useState, type ReactNode } from "react";

import type { State, Welcome } from "@horibot/contract";

import { MODE_LABEL, SLOW_RTT_MS, clientLabel, statusPill, type Tone } from "./labels";

/** 연결 상태 (화면이 정한다): 열림, 붙는 중, 끊김(상태가 오지 않는다) */
export type Connection = "open" | "connecting" | "lost";

const PILL: Record<Tone, string> = {
  off: "bg-off",
  go: "bg-go",
  ok: "bg-ok",
  warn: "bg-warn",
  bad: "bg-bad",
};

export interface StatusBandProps {
  /** 받은 상태. 아직 없으면 연결만 보인다 */
  state?: State;
  /** 인사의 답 */
  welcome?: Welcome;
  connection: Connection;
  /** 마지막으로 잰 왕복 시간 [ms] (화면의 핑). 아직 모르면 없다 */
  rttMs?: number;
  /** 띠 왼쪽 끝에 둘 것 (앱의 로고) */
  lead?: ReactNode;
  /** 띠 오른쪽 끝에 둘 것 (넓은 배치의 정지 버튼) */
  aside?: ReactNode;
  /** 펴면 더 보일 것 (화면 모드 고르기처럼 앱이 준다) */
  details?: ReactNode;
}

export function StatusBand({
  state,
  welcome,
  connection,
  rttMs,
  lead,
  aside,
  details,
}: StatusBandProps) {
  const [open, setOpen] = useState(false);
  const sim = welcome?.backend === "sim";
  const pill = state ? statusPill(state.phase, state.safety) : undefined;
  const me = welcome?.session;
  const owner = state?.control ? clientLabel(state.control, me) : "없음";
  const notices = state?.notices.length ?? 0;
  const slow = rttMs != null && rttMs > SLOW_RTT_MS;

  return (
    <header
      data-testid="status-band"
      className={`border-b border-line px-3 py-2 ${sim ? "bg-sim" : "bg-band"}`}
    >
      <div className="flex items-center gap-2">
        {lead}
        <button
          type="button"
          className="flex min-w-0 flex-1 flex-col gap-1 text-left"
          aria-expanded={open}
          onClick={() => setOpen(!open)}
        >
          <span className="flex items-center gap-1.5">
            {pill ? (
              <span
                data-testid="status-pill"
                className={`rounded-full px-2.5 py-0.5 text-[13px] font-bold whitespace-nowrap text-on-color ${PILL[pill.tone]}`}
              >
                {pill.label}
              </span>
            ) : null}
            {state ? <Chip warn={state.mode === "auto"}>{MODE_LABEL[state.mode]}</Chip> : null}
            {notices > 0 ? <Chip warn>살필 것 {notices}</Chip> : null}
            <span className="flex-1" />
            <Chip warn={connection !== "open" || slow} testId="link-chip">
              {connection === "open"
                ? rttMs == null
                  ? "연결됨"
                  : `연결됨 ${Math.round(rttMs)} ms`
                : connection === "connecting"
                  ? "붙는 중"
                  : "끊김"}
            </Chip>
          </span>
          <span className="flex items-center gap-1.5 text-[12px] text-mute">
            <span
              data-testid="enable-dot"
              className={`inline-block size-2 rounded-full ${state?.enable ? "bg-hold ring-3 ring-hold/25" : "bg-line"}`}
            />
            <span className="truncate">
              조종: <b className="text-ink">{owner}</b>
            </span>
            <span className="flex-1" />
            {welcome ? (
              <span className="whitespace-nowrap">
                {sim ? "시뮬레이션" : "실물"} · {welcome.tool}
              </span>
            ) : null}
          </span>
        </button>
        {aside}
      </div>
      {open ? (
        <div className="mt-2 grid grid-cols-[auto_1fr] gap-x-3 gap-y-0.5 text-[12px]">
          {welcome ? (
            <>
              <span className="text-mute">로봇</span>
              <span>{welcome.robot}</span>
              <span className="text-mute">컨트롤러</span>
              <span className="break-all">{welcome.controller}</span>
              <span className="text-mute">API 판</span>
              <span>{welcome.api_version}</span>
              <span className="text-mute">설치 설정 지문</span>
              <span>{welcome.installation_hash}</span>
              <span className="text-mute">연결 번호</span>
              <span>{welcome.session}</span>
            </>
          ) : null}
          {details}
        </div>
      ) : null}
    </header>
  );
}

function Chip({
  warn = false,
  testId,
  children,
}: {
  warn?: boolean;
  testId?: string;
  children: ReactNode;
}) {
  return (
    <span
      data-testid={testId}
      data-warn={warn}
      className={`rounded-md border px-1.5 py-px text-[12px] whitespace-nowrap ${warn ? "border-warn font-bold text-warn" : "border-line bg-panel text-mute"}`}
    >
      {children}
    </span>
  );
}
