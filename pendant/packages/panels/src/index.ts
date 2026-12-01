// 보여 주기 조각 (0048의 9): API 타입의 값을 받아 그리기만 한다. 연결, 기억, 상태 저장, 명령 만들기,
// 펜던트의 것(허용 버튼, 조그 입력, 모드, 조종권)은 앱이 한다. 모양은 Tailwind 낱말과 색 변수로 내서, 쓰는 쪽에
// 같은 색 변수가 있어야 한다 (앱의 index.css).

export { Button, type ButtonProps, type ButtonVariant } from "./Button";
export { GripperGauge, type GripperGaugeProps } from "./GripperGauge";
export { HoldButton, type HoldButtonProps } from "./HoldButton";
export { JointTable, type JointTableProps } from "./JointTable";
export {
  GRIP_LABEL,
  JOG_FRAME_LABEL,
  JOG_KIND_LABEL,
  JOG_MODE_LABEL,
  MODE_LABEL,
  PHASE_LABEL,
  REASON_TITLE,
  REASON_TONE,
  SLOW_RTT_MS,
  SPEEDS,
  SPEED_LABEL,
  STEPS,
  STEP_LABEL,
  clientLabel,
  decimal,
  jogRows,
  jointLabel,
  levelText,
  poseLabel,
  statusPill,
  temperatureTone,
  type JogRow,
  type Tone,
} from "./labels";
export { ReasonCard, type ReasonCardProps } from "./ReasonCard";
export { StatusBand, type Connection, type StatusBandProps } from "./StatusBand";
