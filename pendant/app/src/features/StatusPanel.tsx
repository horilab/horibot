// 상태 칸 (0048의 4): 관절마다 각, 목표, 온도, 부하, 전압, 오류 (색의 기준은 인사의 한계).

import { JointTable } from "@horibot/panels";

import { usePendant } from "../store/store";
import { Section } from "./Section";

export function StatusPanel({ className = "" }: { className?: string }) {
  const state = usePendant((store) => store.state);
  const limits = usePendant((store) => store.welcome?.limits);
  return (
    <Section
      title="관절 값"
      testId="status-panel"
      className={className}
      aside={
        limits ? (
          <span className="text-[11px] text-mute">
            온도 {limits.temp_warn_c} °C부터 주황, {limits.temp_rest_c} °C부터 빨강
          </span>
        ) : null
      }
    >
      {state ? (
        <JointTable state={state} limits={limits} />
      ) : (
        <p className="text-mute">상태를 기다린다.</p>
      )}
    </Section>
  );
}
