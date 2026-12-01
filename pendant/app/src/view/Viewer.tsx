// 3D 칸 (0048의 5, 보기만): 팔(모양 파일을 상태의 링크 자리에), 안전 평면, 사람 자리, 조그 방향 화살표, 끝점 축,
// 가까운 짝을 잇는 선. 손가락으로 돌리고, 정해 둔 보는 방향 넷이 있다. 화면 틀(<Canvas>)과 보는 방향 조작은 앱이
// 갖고, 그리는 조각은 @horibot/scene이다.
//
// - 그리기는 그릴 것이 바뀐 때만 한다 (frameloop="demand"): 상태의 링크 자리, 그리퍼 폭, 조그, 손으로 돌리기.
// - 상태가 0.5초 넘게 오지 않으면 팔을 흐리게, 관절 각을 다 읽지 못하면 마지막 자세를 흐리게 그린다.
// - WebGL이 없는 브라우저는 글로 알리고 나머지 화면은 그대로 쓴다.
// - 끝에서 끝까지 시험이 보는 표시: data-model(읽는 중, 다 읽음, 못 읽음), data-shapes(읽은 모양 수), data-arrows
//   (그리는 조그 화살표: 관절·직교/베이스·도구, 없으면 none), data-dim(흐리게), data-drawn-j1과 data-drawn-view(마지막으로
//   그린 장의 J1 각과 보는 방향, 손으로 돌렸으면 free).

import type { State } from "@horibot/contract";
import { Button } from "@horibot/panels";
import {
  Arm,
  JogArrows,
  Lights,
  NearLine,
  OperatorMark,
  SafetyPlanes,
  TcpAxes,
  type FrameSource,
} from "@horibot/scene";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { useEffect, useMemo, useRef, useState, type RefObject } from "react";

import { ROW_COLORS } from "../jog/colors";
import { choosable } from "../jog/useJog";
import { usePendant, type PendantStore } from "../store/store";
import { CameraRig } from "./CameraRig";
import { frameOf, pushedRow, sceneKey } from "./frame";
import { useArmModel } from "./useArmModel";
import { VIEW_LABEL, VIEWS, type ViewName } from "./views";

const source: FrameSource = () => frameOf(usePendant.getState().state);

let webgl: boolean | undefined;
/** 이 브라우저가 WebGL을 그리는가 (한 번만 본다) */
function hasWebGL(): boolean {
  if (webgl === undefined) {
    try {
      const canvas = document.createElement("canvas");
      webgl = Boolean(canvas.getContext("webgl2") ?? canvas.getContext("webgl"));
    } catch {
      webgl = false;
    }
  }
  return webgl;
}

/** 화살표의 고름: 조그 칸이 보이는 것과 같다 (게임패드가 조종하면 상태의 고름) */
function shownJog(store: PendantStore): string {
  const jog = !choosable(store) && store.state ? store.state.jog : store.jog;
  return `${jog.kind}/${jog.frame}`;
}

/** 진하게 할 줄 (글로: 바뀔 때만 다시 그린다) */
function pushedKey(store: PendantStore): string {
  const push = pushedRow(store.pushing, store.state);
  return push ? `${push.row}/${push.sign}` : "";
}

export function Viewer({
  className = "",
  arrows = false,
}: {
  className?: string;
  arrows?: boolean;
}) {
  if (!hasWebGL()) {
    return (
      <div
        data-testid="viewer"
        data-model="no-webgl"
        className={`flex items-center justify-center rounded-xl bg-view px-3 text-center text-[13px] text-view-ink ${className}`}
      >
        이 브라우저는 3D를 그리지 못한다 (WebGL 없음)
      </div>
    );
  }
  return <Scene className={className} arrows={arrows} />;
}

function Scene({ className, arrows }: { className: string; arrows: boolean }) {
  const { model, error } = useArmModel();
  const geometry = usePendant((store) => store.welcome?.geometry);
  const gripper = usePendant((store) => store.welcome?.limits.gripper_max_width_mm != null);
  const lost = usePendant((store) => store.lost);
  const ready = usePendant((store) => store.state?.phase === "ready");
  const unread = usePendant((store) => store.state !== undefined && !store.state.links);
  const jog = usePendant(shownJog);
  const pushed = usePendant(pushedKey);
  const [view, setView] = useState<ViewName | undefined>("person");
  const box = useRef<HTMLDivElement>(null);

  const [kind, frame] = jog.split("/") as [State["jog"]["kind"], State["jog"]["frame"]];
  const push = useMemo(() => {
    if (!pushed) return undefined;
    const [row, sign] = pushed.split("/").map(Number);
    return { row: row ?? 0, sign: sign === -1 ? (-1 as const) : (1 as const) };
  }, [pushed]);
  const showArrows = arrows && ready && geometry !== undefined;
  const status = error ? "error" : model ? "ready" : "loading";

  return (
    <div
      ref={box}
      data-testid="viewer"
      data-model={status}
      data-shapes={model?.shapes.length ?? 0}
      data-arrows={showArrows ? jog : "none"}
      data-dim={lost}
      className={`relative overflow-hidden rounded-xl bg-linear-to-b from-scene-top to-scene-bottom ${className}`}
    >
      <Canvas
        frameloop="demand"
        dpr={[1, 2]}
        gl={{ antialias: true, alpha: true }}
        camera={{ up: [0, 0, 1], fov: 40, near: 5, far: 20000, position: [1000, 0, 600] }}
      >
        <Lights />
        {model ? <Arm model={model} frame={source} dim={lost} tool={gripper} /> : null}
        {geometry ? <SafetyPlanes planes={geometry.planes} /> : null}
        {geometry ? <OperatorMark forward={geometry.jog_base_axes[1]} /> : null}
        {showArrows ? (
          <JogArrows
            kind={kind}
            frame={frame}
            geometry={geometry}
            source={source}
            colors={ROW_COLORS}
            pushed={push}
          />
        ) : null}
        {showArrows && kind === "cartesian" ? null : <TcpAxes source={source} />}
        <NearLine source={source} />
        {geometry ? (
          <CameraRig
            view={view}
            axes={geometry.jog_base_axes}
            camera={model?.manifest.camera}
            source={source}
            onFree={() => setView(undefined)}
          />
        ) : null}
        <Redraw box={box} view={view} />
      </Canvas>
      {/* 보는 방향 넷: 팔 윗부분을 가리지 않게 아래에 둔다. 허용을 누른 채 둘째 손가락으로도 눌리게
          Button(onTap)이다 (둘째 손가락의 탭에는 click이 오지 않는다) */}
      <div className="absolute right-1.5 bottom-1.5 flex gap-1">
        {VIEWS.map((name) => (
          <Button
            key={name}
            data-testid={`view-${name}`}
            data-on={view === name}
            variant={view === name ? "primary" : "plain"}
            className="shadow-sm"
            onTap={() => setView(name)}
          >
            {VIEW_LABEL[name]}
          </Button>
        ))}
      </div>
      {error || !model || unread ? (
        <p
          data-testid="viewer-note"
          className="absolute top-1.5 left-2 rounded bg-panel/80 px-1.5 py-0.5 text-[12px] text-ink"
        >
          {error
            ? `3D 모양 파일을 읽지 못했다: ${error}`
            : !model
              ? "3D 모양을 읽는 중"
              : "관절 각을 다 읽지 못했다: 마지막 자세를 흐리게 보인다"}
        </p>
      ) : null}
    </div>
  );
}

/** 그릴 것이 바뀌면 한 장 그리고, 그린 장의 J1 각과 보는 방향을 남긴다 (끝에서 끝까지 시험이 본다) */
function Redraw({
  box,
  view,
}: {
  box: RefObject<HTMLDivElement | null>;
  view: ViewName | undefined;
}) {
  const invalidate = useThree((three) => three.invalidate);
  useEffect(() => {
    let key = sceneKey(usePendant.getState().state);
    return usePendant.subscribe((store) => {
      const next = sceneKey(store.state);
      if (next !== key) {
        key = next;
        invalidate();
      }
    });
  }, [invalidate]);
  useFrame(() => {
    if (!box.current) return;
    box.current.dataset.drawnView = view ?? "free";
    const j1 = usePendant.getState().state?.q_deg[0];
    if (j1 != null) box.current.dataset.drawnJ1 = j1.toFixed(1);
  });
  return null;
}
