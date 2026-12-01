// 흐름 칸 (0048의 3): 켜고 끄는 흐름의 지금 자리와 그 자리에서 누를 것(일어나기, 쉬러 가기, 이어 가기).
// 팔을 움직이는 버튼은 허용을 누르고 있고 컨트롤러가 그것을 받았을 때만 눌린다 (두 손가락 규칙, 0048의 2).
// 길 위에 서서 기다리면 같은 명령이 이어서다 (컨트롤러가 그렇게 받는다, 0048의 8).
// 끄기를 마쳐 "꺼도 된다"를 받으면 그 글을 크게 남긴다: 컨트롤러가 꺼져 연결이 닫혀도 남는다 (0048의 3).

import type { ReactNode } from "react";

import type { Command } from "@horibot/contract";
import { Button, PHASE_LABEL } from "@horibot/panels";

import type { Commander } from "../link/link";
import { enableEffective, usePendant } from "../store/store";
import { waitingOnPath } from "./flow";
import { send } from "./send";

/** 받지 않은 답을 보이는 시간 [ms] */
const NOTE_MS = 6000;

export function FlowCard({ commander }: { commander: Commander }) {
  const state = usePendant((store) => store.state);
  const armed = usePendant((store) => store.holding && enableEffective(store) && !store.lost);
  const note = usePendant((store) => store.note);
  const stateAt = usePendant((store) => store.stateAt);
  const poweredOff = usePendant((store) => store.poweredOff);

  if (poweredOff !== undefined) {
    return (
      <Card title="끄기를 마쳤다">
        <p data-testid="power-off" className="text-[17px] font-bold">
          {poweredOff}
        </p>
      </Card>
    );
  }
  if (!state) {
    return (
      <Card title="상태를 기다린다">
        <p className="text-mute">컨트롤러에 붙으면 팔의 상태가 보인다.</p>
      </Card>
    );
  }

  const go = (command: Command, what: string) => () => void send(commander, command, what);
  const hint = armed ? undefined : "허용을 누른 채 누른다";
  let text: string;
  let action: { label: string; command: Command; what: string; primary?: boolean } | undefined;

  if (state.safety !== "normal") {
    text = "확인 전에는 움직이지 않는다: 위의 까닭 카드를 본다.";
  } else {
    switch (state.phase) {
      case "off":
        text = "쉬는 자세에서 토크가 꺼져 있다. 일어나면 점검하고 홈 자세로 간다.";
        action = { label: "일어나기", command: { type: "wake" }, what: "일어나기", primary: true };
        break;
      case "waking":
        if (waitingOnPath(state)) {
          text = "홈 자세로 가다 섰다.";
          action = {
            label: "일어나기 이어 가기",
            command: { type: "wake" },
            what: "일어나기",
            primary: true,
          };
        } else {
          text = "홈 자세로 가는 중. 허용을 놓으면 그 자리에 선다.";
        }
        break;
      case "ready":
        text = "준비: 토크를 켜고 명령을 받는다.";
        action = { label: "쉬러 가기", command: { type: "rest" }, what: "쉬러 가기" };
        break;
      case "resting":
        if (waitingOnPath(state)) {
          text = "쉬는 자세로 가다 섰다.";
          action = {
            label: "쉬러 가기 이어 가기",
            command: { type: "rest" },
            what: "쉬러 가기",
            primary: true,
          };
        } else {
          text = "쉬는 자세로 가는 중. 허용을 놓으면 그 자리에 선다.";
        }
        break;
      case "shutting_down":
        text = "끄는 중.";
        break;
    }
  }

  const showNote = note !== undefined && stateAt - note.at < NOTE_MS;
  return (
    <Card title={PHASE_LABEL[state.phase]}>
      <p data-testid="flow-text">{text}</p>
      {action ? (
        <div className="mt-2 flex flex-col gap-1">
          <Button
            big
            data-testid="flow-action"
            variant={action.primary ? "primary" : "plain"}
            disabled={!armed}
            onTap={go(action.command, action.what)}
          >
            {action.label}
          </Button>
          {hint ? <span className="text-[12px] text-mute">{hint}</span> : null}
        </div>
      ) : null}
      {showNote ? (
        <p data-testid="flow-note" className="mt-2 text-[12px] font-bold text-warn">
          {note.text}
        </p>
      ) : null}
    </Card>
  );
}

function Card({ title, children }: { title: string; children: ReactNode }) {
  return (
    <section
      data-testid="flow-card"
      className="rounded-xl border border-line px-3 py-2 text-[13px]"
    >
      <h2 className="mb-1 text-[13px] font-bold">{title}</h2>
      {children}
    </section>
  );
}
