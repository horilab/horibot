// 그리퍼 칸 (0048의 4): 폭(막대와 숫자), 잡기와 펴기(허용을 누른 채), 잡았는지, 온도와 부하. 컨트롤러는 받을 때만
// 허용을 보고, 시작한 뒤에는 끝까지 간다 (게임패드의 RT와 같다, 0048의 8).

import { Button, GripperGauge } from "@horibot/panels";

import type { Commander } from "../link/link";
import { armed, usePendant } from "../store/store";
import { Section } from "./Section";
import { send } from "./send";

export function GripperPanel({
  commander,
  className = "",
}: {
  commander: Commander;
  className?: string;
}) {
  const state = usePendant((store) => store.state);
  const limits = usePendant((store) => store.welcome?.limits);
  const canMove = usePendant(armed);
  const usable =
    canMove && state?.phase === "ready" && state.safety === "normal" && state.gripper != null;

  return (
    <Section title="그리퍼" testId="gripper-panel" className={className}>
      <GripperGauge gripper={state?.gripper} limits={limits} />
      <div className="mt-2 grid grid-cols-2 gap-1.5">
        <Button
          data-testid="gripper-grasp"
          disabled={!usable}
          onTap={() =>
            void send(
              commander,
              { type: "gripper_grasp", body: { width_mm: 0, queued: false } },
              "잡기",
            )
          }
        >
          잡기
        </Button>
        <Button
          data-testid="gripper-open"
          disabled={!usable}
          onTap={() =>
            void send(commander, { type: "gripper_open", body: { queued: false } }, "펴기")
          }
        >
          펴기
        </Button>
      </div>
      {canMove ? null : <p className="mt-1 text-[12px] text-mute">허용을 누른 채 누른다.</p>}
    </Section>
  );
}
