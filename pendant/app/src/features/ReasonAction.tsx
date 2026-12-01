// 까닭 카드의 누를 것 (0048의 3의 표). 흐름 칸에 같은 버튼이 있으면 여기는 말만 한다 (누를 곳은 하나다).

import type { ReactNode } from "react";

import type { Phase, Reason } from "@horibot/contract";
import { Button, HoldButton } from "@horibot/panels";

import type { Commander } from "../link/link";
import { enableEffective, usePendant } from "../store/store";
import { send } from "./send";

export function ReasonAction({
  reason,
  phase,
  commander,
}: {
  reason: Reason;
  phase: Phase;
  commander: Commander;
}) {
  const armed = usePendant((store) => store.holding && enableEffective(store) && !store.lost);
  const confirm = (
    <HoldButton onConfirm={() => void send(commander, { type: "recover" }, "확인")}>
      확인 (1초 누르기)
    </HoldButton>
  );

  switch (reason.kind) {
    case "protective_stop":
    case "fault":
      return confirm;
    case "overheat":
      return (
        <>
          <Button
            disabled={!armed}
            onTap={() => void send(commander, { type: "rest" }, "쉬러 가기")}
          >
            쉬러 보내기
          </Button>
          {confirm}
          <Hint>확인은 식은 뒤에 받는다</Hint>
        </>
      );
    case "enable_released":
    case "enable_lost":
      if (phase === "waking" || phase === "resting") {
        return <Hint>허용을 누른 채 아래의 이어 가기를 누른다</Hint>;
      }
      return (
        <>
          <Button
            variant="primary"
            disabled={!armed}
            onTap={() => void send(commander, { type: "resume" }, "이어 가기")}
          >
            이어 가기
          </Button>
          {armed ? null : <Hint>허용을 누른 채</Hint>}
        </>
      );
    case "no_servo_power":
      return <Hint>꽂으면 이 카드는 사라진다</Hint>;
    default:
      return null;
  }
}

function Hint({ children }: { children: ReactNode }) {
  return <span className="text-[12px] text-mute">{children}</span>;
}
