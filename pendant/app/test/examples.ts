// 시험이 같이 쓰는 예 메시지 (schema/examples): 컨트롤러가 보내는 모양 그대로다.

import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import type { Reply, Welcome } from "@horibot/contract";

// happy-dom이 URL을 바꿔 두어 경로는 글로 만든다
const EXAMPLES = join(dirname(fileURLToPath(import.meta.url)), "../../../schema/examples");

export function example<T>(name: string): T {
  return (JSON.parse(readFileSync(join(EXAMPLES, name), "utf8")) as { body: T }).body;
}

/** 이 화면의 연결 번호 */
export const ME = 7;

export function welcome(): Welcome {
  const reply = example<Reply>("02_reply_welcome.json");
  if (reply.result?.kind !== "welcome") throw new Error("인사의 답 예가 아니다");
  return { ...reply.result, session: ME };
}
