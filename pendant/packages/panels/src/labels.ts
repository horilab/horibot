// 상태 값을 사람이 읽는 말과 색으로 (0048의 3, 4).

import type { Client, ClientKind, Mode, Phase, ReasonKind, Safety } from "@horibot/contract";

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
  seated: "선반에 앉아 있다",
  holding_object: "물건을 쥐고 있다",
  protective_stop: "보호 정지",
  overheat: "식히는 중",
  fault: "고장",
  client_action: "알림",
  other: "알림",
};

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
