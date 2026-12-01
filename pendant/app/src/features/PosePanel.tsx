// 자세 칸 (0048의 4): 컨트롤러가 인사에서 준 이름 붙은 자세마다 "가기"(허용을 누른 채), "지금 자세 적어 두기".
//
// - 가는 중에 허용을 놓으면 그 길 위에 서고, 까닭 카드의 이어 가기로 간다 (0048의 2).
// - 쉬는 자세는 목록에 두지 않는다: 쉬러 가기(흐름 칸)가 선반에 앉는 길로 간다.
// - 적어 두기는 움직이지 않아 허용 없이 누른다. 컨트롤러가 기록에 남기고 모두에게 알린다.
//   그 값을 설치 설정 파일의 자세에 옮겨 적는다 (자세 저장은 티칭과 같이 나중에, 0048의 10).

import type { Event } from "@horibot/contract";
import { Button, decimal, poseLabel } from "@horibot/panels";

import type { Commander } from "../link/link";
import { armed, usePendant } from "../store/store";
import { goablePoses } from "./flow";
import { DeskWarning, Section } from "./Section";
import { send } from "./send";

type Noted = Extract<Event, { kind: "noted" }>;

export function PosePanel({
  commander,
  className = "",
}: {
  commander: Commander;
  className?: string;
}) {
  const welcome = usePendant((store) => store.welcome);
  const state = usePendant((store) => store.state);
  const canMove = usePendant(armed);
  const lost = usePendant((store) => store.lost);
  const lastNoted = usePendant((store) =>
    store.recent.find((recent) => recent.event.kind === "noted"),
  );
  const ready = state?.phase === "ready" && state.safety === "normal";
  const noted = lastNoted?.event as Noted | undefined;

  return (
    <Section title="자세" testId="pose-panel" className={className}>
      <div className="flex flex-col gap-1">
        {goablePoses(welcome).map((name) => (
          <div key={name} className="flex items-center gap-2">
            <span className="flex-1 font-bold">{poseLabel(name)}</span>
            <Button
              data-testid={`pose-go-${name}`}
              disabled={!canMove || !ready}
              onTap={() =>
                void send(
                  commander,
                  { type: "move_joint", body: { to: { kind: "named", name } } },
                  `${poseLabel(name)}로 가기`,
                )
              }
            >
              가기
            </Button>
          </div>
        ))}
      </div>
      {canMove ? null : <p className="mt-1 text-[12px] text-mute">가기는 허용을 누른 채 누른다.</p>}
      <div className="mt-2 border-t border-line pt-2">
        <Button
          data-testid="pose-note"
          disabled={!state || lost}
          onTap={() => void send(commander, { type: "note_pose" }, "적어 두기")}
        >
          지금 자세 적어 두기
        </Button>
        {noted && lastNoted ? (
          <p data-testid="pose-noted" className="mt-1.5 text-[12px] tabular-nums">
            <span className="text-mute">
              {new Date(lastNoted.at).toLocaleTimeString("ko-KR", { hour12: false })} ·{" "}
              {noted.by.name}
            </span>
            <br />
            J1~J6 {noted.q_deg.map((angle) => decimal(angle, 1)).join(" ")} °
            <br />
            끝점 x {decimal(noted.tcp.xyz_mm[0], 1)}, y {decimal(noted.tcp.xyz_mm[1], 1)}, z{" "}
            {decimal(noted.tcp.xyz_mm[2], 1)} mm
          </p>
        ) : (
          <p className="mt-1 text-[12px] text-mute">
            관절 각과 끝점을 기록에 남긴다. 그 값을 설치 설정 파일의 자세에 옮겨 적는다.
          </p>
        )}
      </div>
      <DeskWarning />
    </Section>
  );
}
