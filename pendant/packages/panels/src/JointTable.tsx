// 관절 값 표 (0048의 4의 상태 칸): 관절마다 각, 목표, 온도, 부하, 전압, 오류. 온도는 로봇 설정의 알림 기준부터
// 주황, 쉬는 기준부터 빨강이고, 전압은 알림 기준보다 낮으면 주황이다 (기준은 인사에서 받는다). 읽지 못한 값은 "—"다.

import type { Limits, State } from "@horibot/contract";

import { decimal, temperatureTone } from "./labels";

const TONE = { ok: "", warn: "font-bold text-warn", bad: "font-bold text-bad" } as const;

export interface JointTableProps {
  state: State;
  /** 색의 기준 (인사의 한계). 없으면 색을 칠하지 않는다 */
  limits?: Limits;
}

function fixed(value: number | null | undefined, digits: number): string {
  return value == null ? "—" : decimal(value, digits);
}

export function JointTable({ state, limits }: JointTableProps) {
  const rows = [0, 1, 2, 3, 4, 5].map((k) => ({
    name: `J${k + 1}`,
    angle: fixed(state.q_deg[k], 1),
    target: fixed(state.target_deg?.[k], 1),
    temp: state.temp_c[k],
    load: fixed(state.load_percent[k], 1),
    voltage: state.voltage_v[k],
    error: state.servo_errors[k],
  }));
  const gripper = state.gripper;
  const lowVoltage = (volts: number | null | undefined) =>
    volts != null && limits != null && volts < limits.voltage_warn_v;

  return (
    <table data-testid="joint-table" className="w-full text-right text-[12px] tabular-nums">
      <thead className="text-mute">
        <tr>
          <th className="py-0.5 text-left font-medium">관절</th>
          <th className="font-medium">각 °</th>
          <th className="font-medium">목표 °</th>
          <th className="font-medium">온도 °C</th>
          <th className="font-medium">부하 %</th>
          <th className="font-medium">전압 V</th>
          <th className="font-medium">오류</th>
        </tr>
      </thead>
      <tbody>
        {rows.map((row) => (
          <tr key={row.name} className="border-t border-line">
            <td className="py-1 text-left font-bold">{row.name}</td>
            <td>{row.angle}</td>
            <td className="text-mute">{row.target}</td>
            <td
              data-testid={`temp-${row.name}`}
              data-tone={temperatureTone(row.temp, limits)}
              className={TONE[temperatureTone(row.temp, limits)]}
            >
              {row.temp ?? "—"}
            </td>
            <td>{row.load}</td>
            <td className={lowVoltage(row.voltage) ? TONE.warn : ""}>{fixed(row.voltage, 1)}</td>
            <td className={row.error ? TONE.bad : "text-mute"}>
              {row.error == null ? "—" : row.error === 0 ? "없음" : row.error}
            </td>
          </tr>
        ))}
        {gripper ? (
          <tr className="border-t border-line">
            <td className="py-1 text-left font-bold">그리퍼</td>
            <td colSpan={2}>{decimal(gripper.width_mm, 1)} mm</td>
            <td className={TONE[temperatureTone(gripper.temp_c, limits)]}>
              {gripper.temp_c ?? "—"}
            </td>
            <td>{fixed(gripper.load_percent, 1)}</td>
            <td colSpan={2} />
          </tr>
        ) : null}
      </tbody>
    </table>
  );
}
