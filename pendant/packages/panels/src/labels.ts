// 상태 값을 사람이 읽는 말과 색으로 (0048의 3, 4).

import type {
  Client,
  ClientKind,
  Grip,
  JogFrame,
  JogKind,
  JogMode,
  JogSpeed,
  Limits,
  Mode,
  Phase,
  ReasonKind,
  Safety,
  StepSize,
} from "@horibot/contract";

/** 색의 뜻: 꺼짐 회색, 가는 중 파랑, 준비 초록, 멈춤 주황, 고장 빨강 */
export type Tone = "off" | "go" | "ok" | "warn" | "bad";

export const PHASE_LABEL: Record<Phase, string> = {
  off: "꺼짐",
  waking: "일어나는 중",
  ready: "준비",
  resting: "쉬러 가는 중",
  shutting_down: "끄는 중",
};

export const MODE_LABEL: Record<Mode, string> = { manual: "수동", auto: "자동" };

const KIND_LABEL: Record<ClientKind, string> = {
  pendant: "펜던트",
  gamepad: "게임패드",
  robot_module: "응용",
  script: "순서 파일",
  tool: "명령 줄 도구",
  test: "시험",
};

/** 상태 띠의 알약: 흐름과 안전을 색 하나로 보인다. 안전이 정상이 아니면 안전이 앞선다 */
export function statusPill(phase: Phase, safety: Safety): { label: string; tone: Tone } {
  if (safety === "fault") return { label: "고장", tone: "bad" };
  if (safety === "stopped") return { label: "멈춤", tone: "warn" };
  switch (phase) {
    case "waking":
    case "resting":
      return { label: PHASE_LABEL[phase], tone: "go" };
    case "ready":
      return { label: PHASE_LABEL[phase], tone: "ok" };
    case "off":
    case "shutting_down":
      return { label: PHASE_LABEL[phase], tone: "off" };
  }
}

/** 손님을 사람이 읽는 말로. 이 연결이면 "이 기기"다 */
export function clientLabel(client: Client, mySession?: number): string {
  if (client.session != null && client.session === mySession) return "이 기기";
  if (client.kind === "gamepad") return KIND_LABEL.gamepad;
  return `${KIND_LABEL[client.kind]} (${client.name})`;
}

/** 관절 번호를 이름으로 (그리퍼는 7) */
export function jointLabel(joint: number): string {
  return joint === 7 ? "그리퍼" : `J${joint}`;
}

/** 까닭 카드의 제목: 무슨 일인지 한 줄 (자세한 글은 컨트롤러가 준다) */
export const REASON_TITLE: Record<ReasonKind, string> = {
  no_servo_power: "서보가 답하지 않는다",
  check_failed: "일어나지 않았다",
  enable_released: "놓아서 섰다",
  enable_lost: "허용 신호가 끊겨 섰다",
  blocked: "길이 막혔다",
  jog_stopped: "조그가 섰다",
  seated: "쉬는 자리에 앉아 있다",
  holding_object: "물건을 쥐고 있다",
  protective_stop: "보호 정지",
  overheat: "식히는 중",
  fault: "고장",
  client_action: "알림",
  other: "알림",
};

/** 소수 자리를 정해 쓴다: 0 둘레의 작은 음수를 "-0.0"으로 쓰지 않는다 */
export function decimal(value: number, digits: number): string {
  const text = value.toFixed(digits);
  return /^-0(\.0*)?$/.test(text) ? text.slice(1) : text;
}

/** 왕복 시간이 이보다 길면 늦다고 보인다 [ms] (0048의 4, 12의 가정) */
export const SLOW_RTT_MS = 150;

export const JOG_KIND_LABEL: Record<JogKind, string> = { joint: "관절", cartesian: "직교" };
export const JOG_FRAME_LABEL: Record<JogFrame, string> = { base: "베이스", tool: "도구" };
export const JOG_MODE_LABEL: Record<JogMode, string> = { move: "이동", step: "정밀" };
export const SPEED_LABEL: Record<JogSpeed, string> = { slow: "느림", normal: "보통", fast: "빠름" };
export const STEP_LABEL: Record<StepSize, string> = {
  small: "작게",
  medium: "중간",
  large: "크게",
};
export const SPEEDS: readonly JogSpeed[] = ["slow", "normal", "fast"];
export const STEPS: readonly StepSize[] = ["small", "medium", "large"];

/** 조그 한 줄의 이름과 −, + 쪽 (축은 조그 명령의 차례: 관절은 J1 ~ J6, 직교는 오른쪽·멀리·위와 그 둘레 돌림) */
export interface JogRow {
  label: string;
  minus: string;
  plus: string;
}

const CARTESIAN_ROWS: readonly JogRow[] = [
  { label: "좌우", minus: "왼쪽", plus: "오른쪽" },
  { label: "앞뒤", minus: "가까이", plus: "멀리" },
  { label: "위아래", minus: "아래", plus: "위" },
  { label: "앞뒤 기울이기", minus: "−", plus: "+" },
  { label: "좌우 기울이기", minus: "−", plus: "+" },
  { label: "수직축 돌리기", minus: "−", plus: "+" },
];

/** 조그 여섯 줄 (0048의 4). 직교 조그의 쪽은 사람이 선 자리에서 보고, 도구 기준은 도구의 축이다 (0043) */
export function jogRows(kind: JogKind): readonly JogRow[] {
  if (kind === "cartesian") return CARTESIAN_ROWS;
  return [1, 2, 3, 4, 5, 6].map((k) => ({ label: `J${k}`, minus: "−", plus: "+" }));
}

/** 단 옆의 값: "보통 30 mm/s · 15°/s" (직교), "보통 10°/s" (관절), 정밀은 한 걸음의 크기 */
export function levelText(
  kind: JogKind,
  mode: JogMode,
  speed: JogSpeed,
  step: StepSize,
  limits?: Limits,
): string {
  if (mode === "move") {
    const name = SPEED_LABEL[speed];
    const value = limits?.jog_speeds[speed];
    if (!value) return name;
    return kind === "joint"
      ? `${name} ${value.joint_deg_s}°/s`
      : `${name} ${value.linear_mm_s} mm/s · ${value.rotation_deg_s}°/s`;
  }
  const name = STEP_LABEL[step];
  const value = limits?.jog_steps[step];
  if (!value) return name;
  return kind === "joint"
    ? `${name} ${value.joint_deg}°`
    : `${name} ${value.linear_mm} mm · ${value.rotation_deg}°`;
}

/** 이름 붙은 자세의 말 (설정의 이름 그대로인 것은 그대로) */
export function poseLabel(name: string): string {
  switch (name) {
    case "home":
      return "홈 자세";
    case "rest":
      return "쉬는 자세";
    case "rest_above":
      return "쉬는 자세 위";
    default:
      return name;
  }
}

export const GRIP_LABEL: Record<Grip, string> = {
  idle: "기다림",
  moving: "가는 중",
  reached: "닿았다",
  grasped: "잡았다",
};

/** 서보 온도의 색: 알림 기준부터 주황, 쉬는 기준부터 빨강 (로봇 설정의 값, 0048의 4) */
export function temperatureTone(
  temp: number | null | undefined,
  limits?: Limits,
): "ok" | "warn" | "bad" {
  if (temp == null || !limits) return "ok";
  if (temp >= limits.temp_rest_c) return "bad";
  if (temp >= limits.temp_warn_c) return "warn";
  return "ok";
}

/** 까닭 카드의 색: 알림 파랑, 손볼 일 주황, 확인을 기다리는 정지 빨강 */
export const REASON_TONE: Record<ReasonKind, "info" | "warn" | "bad"> = {
  no_servo_power: "info",
  check_failed: "warn",
  enable_released: "info",
  enable_lost: "info",
  blocked: "warn",
  jog_stopped: "warn",
  seated: "info",
  holding_object: "info",
  protective_stop: "bad",
  overheat: "warn",
  fault: "bad",
  client_action: "info",
  other: "info",
};
