// 정의 파일(schema/horibot-api.json)에서 TypeScript 타입을 뽑는다. 원본은 crates/api이고, 파일은
// `uv run tools/api_types.py`가 이 스크립트를 불러 쓴다. contract의 시험이 쓴 파일과 다시 뽑은 것이 같은지 본다.
// 설정은 0046의 11 재기 5 결과다: additionalProperties를 막아 칸 이름 오타가 타입 검사에 걸린다.
//
//     node scripts/api-types.mjs <정의 파일>     뽑은 타입을 표준 출력에 쓴다

import { readFileSync } from "node:fs";
import { argv, stdout } from "node:process";
import { pathToFileURL } from "node:url";

import { compile } from "json-schema-to-typescript";

const BANNER =
  "// 뽑은 파일이다. 고치지 않는다: 원본은 crates/api이고, `uv run tools/api_types.py`로 다시 만든다.\n" +
  "// 타입만 있다. 받은 메시지의 실행 중 검사는 받는 쪽(컨트롤러)이 한다.";

/** 정의 파일의 글에서 TypeScript 타입 파일의 글을 만든다. */
export async function apiTypes(schemaText) {
  const schema = JSON.parse(schemaText);
  const version = schema["x-api-version"];
  const types = await compile(schema, "Message", {
    additionalProperties: false,
    bannerComment: BANNER,
    format: true,
    style: { printWidth: 100 },
  });
  return (
    types +
    `\n/** 이 타입을 뽑은 API 판 (crates/api의 API_VERSION) */\nexport const API_VERSION = "${version}";\n`
  );
}

if (import.meta.url === pathToFileURL(argv[1]).href) {
  stdout.write(await apiTypes(readFileSync(argv[2], "utf8")));
}
