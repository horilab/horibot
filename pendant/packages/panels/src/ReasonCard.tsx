// 까닭 카드 (0048의 3): 섰거나, 받지 않았거나, 기다리는 까닭이 있을 때만 상태 띠 밑에 뜬다. 무슨 일인지 한 줄,
// 컨트롤러가 준 글(할 일이 든다), 누를 것 하나. 누를 것은 앱이 준다 (조각은 명령을 만들지 않는다).

import type { ReactNode } from "react";

import type { Reason } from "@horibot/contract";

import { REASON_TITLE, REASON_TONE, clientLabel, jointLabel } from "./labels";

const TONE = {
  info: "border-info-line bg-info-soft",
  warn: "border-warn-line bg-warn-soft",
  bad: "border-bad-line bg-bad-soft",
} as const;

export interface ReasonCardProps {
  reason: Reason;
  /** 이 연결의 번호 ("이 기기"를 가린다) */
  mySession?: number;
  /** 누를 것 (없으면 글만) */
  action?: ReactNode;
}

export function ReasonCard({ reason, mySession, action }: ReasonCardProps) {
  return (
    <section
      data-testid="reason-card"
      data-kind={reason.kind}
      className={`rounded-xl border px-3 py-2 text-[13px] ${TONE[REASON_TONE[reason.kind]]}`}
    >
      <div className="flex items-baseline gap-2">
        <h2 className="text-[14px] font-bold">{REASON_TITLE[reason.kind]}</h2>
        {reason.joint != null ? (
          <span className="text-[12px] font-bold">{jointLabel(reason.joint)}</span>
        ) : null}
        <span className="flex-1" />
        {reason.by ? (
          <span className="text-[12px] text-mute">{clientLabel(reason.by, mySession)}</span>
        ) : null}
      </div>
      <p className="mt-0.5">{reason.detail}</p>
      {action ? <div className="mt-2 flex flex-wrap items-center gap-2">{action}</div> : null}
    </section>
  );
}
