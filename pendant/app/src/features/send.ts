// 번호를 주고 명령을 보낸다: 받지 않았으면 그 답을 흐름 칸에 잠깐 보인다.

import type { Command, ReplyCode } from "@horibot/contract";

import type { Commander } from "../link/link";
import { update } from "../store/store";

/** 컨트롤러가 까닭 글을 주지 않았을 때의 말 */
const REPLY_TEXT: Record<Exclude<ReplyCode, "ok">, string> = {
  no_control: "조종권이 없다",
  bad_state: "지금은 받지 않는다",
  bad_value: "값이 틀렸다",
  blocked: "갈 수 없다",
  // 응용 쪽에만 오는 답이다: 펜던트(사람 쪽)는 잠금이 걸려도 움직인다
  locked: "사람 확인 잠금이 걸려 있다",
  failed: "되지 않았다",
};

/** 받았으면 참 */
export async function send(commander: Commander, command: Command, what: string): Promise<boolean> {
  try {
    const reply = await commander.request(command);
    if (reply.code === "ok") return true;
    update.note(`${what}: ${reply.detail ?? REPLY_TEXT[reply.code]}`);
  } catch {
    update.note(`${what}: 보내지 못했다 (연결이 끊겼다)`);
  }
  return false;
}
