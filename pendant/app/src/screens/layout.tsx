// 배치 둘 (0048의 1): 기기 종류가 아니라 창 너비로 고른다 (어림 900 px). 칸은 한 벌이고 두 배치가 다르게 놓는다.
//
// - 좁은 배치 (폰, 세로): 위에서 아래로 늘 같은 다섯 층. 상태 띠, 까닭 카드, 보는 칸(3D, 손목 카메라, 셀 카메라
//   가운데 하나), 하는 칸(흐름과, 조그·자세·그리퍼·상태 가운데 하나), 바닥 띠(왼쪽 허용, 오른쪽 정지). 허용 버튼은
//   화면 가장자리(뒤로 가기와 홈 몸짓 자리)에서 띄운다.
// - 넓은 배치 (PC): 위에 상태 띠와 정지, 왼쪽에 까닭 카드·흐름·자세·그리퍼와 허용, 가운데에 3D와 그 밑의 관절 값
//   표, 오른쪽에 카메라와 조그(키 안내와 같이).
// - 3D(view/Viewer.tsx)의 조그 화살표는 조그 칸이 보일 때만 그린다 (좁은 배치는 조그 칸을 골랐을 때).

import { ReasonCard, StatusBand, type Connection } from "@horibot/panels";

import { FlowCard } from "../features/FlowCard";
import { GripperPanel } from "../features/GripperPanel";
import { JogPanel } from "../features/JogPanel";
import { LostBar } from "../features/LostBar";
import { PosePanel } from "../features/PosePanel";
import { ReasonAction } from "../features/ReasonAction";
import { StatusPanel } from "../features/StatusPanel";
import { StopButton } from "../features/StopButton";
import { Tabs } from "../features/Tabs";
import { ThemePicker } from "../features/ThemePicker";
import type { EnableSignal } from "../hold/enable";
import { EnableButton } from "../hold/EnableButton";
import type { JogDriver } from "../jog/drive";
import { CameraView } from "../camera/CameraView";
import type { Commander } from "../link/link";
import { usePendant } from "../store/store";
import { ViewerSlot } from "../view/ViewerSlot";
import { ViewPanel } from "../view/ViewPanel";

import logo from "./logo.svg?raw";

interface LayoutProps {
  commander: Commander;
  signal: EnableSignal;
  jog: JogDriver;
}

function Band({ commander, wide }: { commander: Commander; wide: boolean }) {
  const state = usePendant((store) => store.state);
  const welcome = usePendant((store) => store.welcome);
  const link = usePendant((store) => store.link);
  const lost = usePendant((store) => store.lost);
  const rttMs = usePendant((store) => store.rttMs);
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
      rttMs={rttMs}
      lead={<Logo />}
      details={<ThemePicker />}
      aside={wide ? <StopButton commander={commander} wide /> : undefined}
    />
  );
}

/**
 * 호리봇 로고: 홈 자세 그림 (탭 아이콘과 같은 그림, `uv run tools/logo.py`가 쓴다). 팔 둘레 테의 색을 화면 모드의
 * 색 변수(`--logo-contour`)가 정하도록 SVG를 화면에 바로 넣는다 (img로 넣으면 기기 설정만 따른다).
 */
function Logo() {
  return (
    <span
      role="img"
      aria-label="horibot"
      data-testid="logo"
      className="block size-9 flex-none [&>svg]:block [&>svg]:size-full"
      dangerouslySetInnerHTML={{ __html: logo }}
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

/** 좁은 배치에서 고른 하는 칸 */
function Doing({ commander, jog }: { commander: Commander; jog: JogDriver }) {
  const tab = usePendant((store) => store.tab);
  switch (tab) {
    case "jog":
      return <JogPanel driver={jog} />;
    case "poses":
      return <PosePanel commander={commander} />;
    case "gripper":
      return <GripperPanel commander={commander} />;
    case "status":
      return <StatusPanel />;
  }
}

export function Narrow({ commander, signal, jog }: LayoutProps) {
  // 조그 칸을 볼 때만 3D에 조그 화살표를 그린다
  const tab = usePendant((store) => store.tab);
  return (
    <div className="flex h-dvh flex-col bg-panel">
      <Band commander={commander} wide={false} />
      <LostBar />
      <div className="flex min-h-0 flex-1 flex-col gap-2 overflow-y-auto px-2.5 pt-2 pb-2">
        <Reason commander={commander} />
        <ViewPanel className="h-[210px] flex-none" arrows={tab === "jog"} />
        <FlowCard commander={commander} />
        <Tabs />
        <Doing commander={commander} jog={jog} />
      </div>
      <footer className="grid flex-none grid-cols-[1fr_104px] gap-2 border-t border-line bg-band px-4 pt-2 pb-[max(14px,env(safe-area-inset-bottom))]">
        <EnableButton signal={signal} />
        <StopButton commander={commander} />
      </footer>
    </div>
  );
}

export function Wide({ commander, signal, jog }: LayoutProps) {
  const cameras = usePendant((store) => store.welcome?.cameras);
  return (
    <div className="flex h-dvh flex-col bg-panel">
      <Band commander={commander} wide />
      <LostBar />
      <div className="grid min-h-0 flex-1 grid-cols-[288px_1fr_372px]">
        <aside className="flex min-h-0 flex-col border-r border-line">
          <div className="flex min-h-0 flex-1 flex-col gap-2 overflow-y-auto p-2.5">
            <Reason commander={commander} />
            <FlowCard commander={commander} />
            <PosePanel commander={commander} />
            <GripperPanel commander={commander} />
          </div>
          {/* 허용 버튼은 칸이 길어져도 늘 보이는 바닥에 둔다 */}
          <div className="flex flex-none flex-col gap-1 border-t border-line bg-band p-2.5">
            <EnableButton signal={signal} />
            <span className="text-[12px] text-mute">
              Space를 누르고 있는 동안도 허용이다. Esc는 정지.
            </span>
          </div>
        </aside>
        <main className="flex min-h-0 flex-col gap-2 overflow-y-auto p-2.5">
          <ViewerSlot className="min-h-[240px] flex-1" arrows />
          <StatusPanel className="flex-none" />
        </main>
        <aside className="flex min-h-0 flex-col gap-2 overflow-y-auto border-l border-line p-2.5">
          {cameras?.map((camera) => (
            <CameraView key={camera.name} camera={camera} className="h-[200px] flex-none" />
          ))}
          <JogPanel driver={jog} keys />
        </aside>
      </div>
    </div>
  );
}
