// 배치 둘 (0048의 1): 기기 종류가 아니라 창 너비로 고른다 (어림 900 px). 칸은 한 벌이고 두 배치가 다르게 놓는다.
//
// - 좁은 배치 (폰, 세로): 위에서 아래로 늘 같은 다섯 층. 상태 띠, 까닭 카드, 보는 칸, 하는 칸, 바닥 띠(왼쪽 허용,
//   오른쪽 정지). 허용 버튼은 화면 가장자리(뒤로 가기와 홈 몸짓 자리)에서 띄운다.
// - 넓은 배치 (PC): 위에 상태 띠와 정지, 왼쪽에 까닭 카드와 흐름과 허용, 가운데에 3D, 오른쪽에 카메라와 조그.

import { ReasonCard, StatusBand, type Connection } from "@horibot/panels";

import { ReasonAction } from "../features/ReasonAction";
import { FlowCard } from "../features/FlowCard";
import { LostBar } from "../features/LostBar";
import { StopButton } from "../features/StopButton";
import { ThemePicker } from "../features/ThemePicker";
import type { EnableSignal } from "../hold/enable";
import { EnableButton } from "../hold/EnableButton";
import type { Commander } from "../link/link";
import { usePendant } from "../store/store";
import { Later } from "./Later";

interface LayoutProps {
  commander: Commander;
  signal: EnableSignal;
}

function Band({ commander, wide }: { commander: Commander; wide: boolean }) {
  const state = usePendant((store) => store.state);
  const welcome = usePendant((store) => store.welcome);
  const link = usePendant((store) => store.link);
  const lost = usePendant((store) => store.lost);
  const connection: Connection = lost
    ? link === "open" || link === "refused" || welcome
      ? "lost"
      : "connecting"
    : "open";
  return (
    <StatusBand
      state={state}
      welcome={welcome}
      connection={connection}
      details={<ThemePicker />}
      aside={wide ? <StopButton commander={commander} wide /> : undefined}
    />
  );
}

function Reason({ commander }: { commander: Commander }) {
  const reason = usePendant((store) => store.state?.reason);
  const phase = usePendant((store) => store.state?.phase);
  const me = usePendant((store) => store.welcome?.session);
  if (!reason || !phase) return null;
  return (
    <ReasonCard
      reason={reason}
      mySession={me}
      action={<ReasonAction reason={reason} phase={phase} commander={commander} />}
    />
  );
}

export function Narrow({ commander, signal }: LayoutProps) {
  return (
    <div className="flex h-dvh flex-col bg-panel">
      <Band commander={commander} wide={false} />
      <LostBar />
      <div className="flex min-h-0 flex-1 flex-col gap-2 overflow-y-auto px-2.5 pt-2 pb-2">
        <Reason commander={commander} />
        <Later label="3D" className="h-[172px] flex-none" />
        <FlowCard commander={commander} />
      </div>
      <footer className="grid flex-none grid-cols-[1fr_104px] gap-2 border-t border-line bg-band px-4 pt-2 pb-[max(14px,env(safe-area-inset-bottom))]">
        <EnableButton signal={signal} />
        <StopButton commander={commander} />
      </footer>
    </div>
  );
}

export function Wide({ commander, signal }: LayoutProps) {
  return (
    <div className="flex h-dvh flex-col bg-panel">
      <Band commander={commander} wide />
      <LostBar />
      <div className="grid min-h-0 flex-1 grid-cols-[288px_1fr_372px]">
        <aside className="flex min-h-0 flex-col gap-2 overflow-y-auto border-r border-line p-2.5">
          <Reason commander={commander} />
          <FlowCard commander={commander} />
          <div className="mt-auto flex flex-col gap-1">
            <EnableButton signal={signal} />
            <span className="text-[12px] text-mute">
              Space를 누르고 있는 동안도 허용이다. Esc는 정지.
            </span>
          </div>
        </aside>
        <main className="flex min-h-0 flex-col p-2.5">
          <Later label="3D" className="flex-1" />
        </main>
        <aside className="flex min-h-0 flex-col gap-2 border-l border-line p-2.5">
          <Later label="손목 카메라" className="h-[200px]" />
          <Later label="조그" className="flex-1" />
        </aside>
      </div>
    </div>
  );
}
