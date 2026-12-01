// 그리퍼 폭 (0048의 4의 그리퍼 칸): 0 ~ 다 벌린 폭의 막대에 지금 폭을 채우고 가려는 폭을 눈금으로 둔다. 잡았는지,
// 온도와 부하를 같이 보인다. 토크가 꺼져 있으면 그리퍼 서보를 읽지 않아 값이 없다.

import type { GripperState, Limits } from "@horibot/contract";

import { GRIP_LABEL, decimal, temperatureTone } from "./labels";

const TONE = { ok: "", warn: "font-bold text-warn", bad: "font-bold text-bad" } as const;

export interface GripperGaugeProps {
  /** 상태의 그리퍼. 토크가 꺼졌거나 그리퍼가 없으면 없다 */
  gripper?: GripperState | null;
  limits?: Limits;
}

export function GripperGauge({ gripper, limits }: GripperGaugeProps) {
  const max = limits?.gripper_max_width_mm;
  if (max == null) {
    return <p className="text-[13px] text-mute">이 도구에는 그리퍼가 없다.</p>;
  }
  if (!gripper) {
    return <p className="text-[13px] text-mute">토크가 꺼져 있어 그리퍼를 읽지 않는다.</p>;
  }
  const share = (width: number) => `${Math.min(100, Math.max(0, (width / max) * 100))}%`;
  const tone = temperatureTone(gripper.temp_c, limits);
  return (
    <div data-testid="gripper-gauge" className="flex flex-col gap-1.5">
      <div className="flex items-baseline gap-2">
        <span data-testid="gripper-width" className="text-[22px] font-bold tabular-nums">
          {decimal(gripper.width_mm, 1)}
        </span>
        <span className="text-mute">/ {max} mm</span>
        <span className="flex-1" />
        <span
          data-testid="gripper-grip"
          className={`rounded-md border px-1.5 text-[12px] ${gripper.grip === "grasped" ? "border-ok font-bold text-ok" : "border-line text-mute"}`}
        >
          {GRIP_LABEL[gripper.grip]}
        </span>
      </div>
      <div className="relative h-3 rounded-full bg-line">
        <div
          className="absolute inset-y-0 left-0 rounded-full bg-go"
          style={{ width: share(gripper.width_mm) }}
        />
        <div
          aria-hidden
          className="absolute -inset-y-1 w-0.5 bg-ink"
          style={{ left: share(gripper.target_mm) }}
        />
      </div>
      <div className="flex gap-3 text-[12px] text-mute">
        <span>가려는 폭 {decimal(gripper.target_mm, 1)} mm</span>
        <span className={TONE[tone]}>{gripper.temp_c ?? "—"} °C</span>
        <span>부하 {gripper.load_percent == null ? "—" : decimal(gripper.load_percent, 1)} %</span>
      </div>
    </div>
  );
}
