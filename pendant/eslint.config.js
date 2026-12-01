// 펜던트 화면의 ESLint 설정 (docs/decisions/0048-pendant-screen.md의 9).
//
// 경계: 보여 주기 조각(packages/panels), 3D 조각(packages/scene), 데이터 약속(packages/contract)은 연결, 기억,
// 상태 저장, 화면 틀을 갖지 않는다 (3D 조각은 받은 주소에서 모양 파일만 읽는다). 이름으로 막는 규칙이라 주석에
// 헛걸리지 않고 `globalThis.fetch` 같은 우회도 잡는다. 꾸러미는 제 package.json에 적은 것만 가져온다 (무엇을 적어도
// 되는지는 tests/test_structure.py가 본다).

import { join } from "node:path";

import js from "@eslint/js";
import { defineConfig } from "eslint/config";
import { createTypeScriptImportResolver } from "eslint-import-resolver-typescript";
import { createNodeResolver, importX } from "eslint-plugin-import-x";
import reactHooks from "eslint-plugin-react-hooks";
import reactRefresh from "eslint-plugin-react-refresh";
import globals from "globals";
import tseslint from "typescript-eslint";

const DATA_ONLY =
  "조각은 받은 값으로 그리기만 한다: 연결, 기억, 상태 저장은 앱(app/)이 한다 (0048의 9)";
const BANNED = ["WebSocket", "fetch", "localStorage", "sessionStorage", "indexedDB"];
/** 시험과 설정 파일만 개발용 꾸러미(워크스페이스 뿌리의 도구 포함)를 쓴다 */
const DEV_FILES = [
  "**/test/**",
  "**/*.test.*",
  "**/vitest.config.*",
  "**/vite.config.*",
  "**/scripts/**",
  "**/e2e/**",
  "eslint.config.js",
];
const ROOT = import.meta.dirname;

/** 꾸러미의 파일은 제 package.json에 적은 것만 가져온다 (시험 도구는 뿌리의 것도) */
function ownDependencies(folder) {
  return {
    files: [`${folder}/**`],
    rules: {
      "import-x/no-extraneous-dependencies": [
        "error",
        { packageDir: [join(ROOT, folder), ROOT], devDependencies: DEV_FILES },
      ],
    },
  };
}

export default defineConfig(
  { ignores: ["**/node_modules/", "**/dist/", "packages/contract/src/api.ts"] },
  js.configs.recommended,
  tseslint.configs.recommended,
  importX.flatConfigs.recommended,
  importX.flatConfigs.typescript,
  {
    languageOptions: { globals: { ...globals.browser } },
    settings: {
      "import-x/resolver-next": [
        createTypeScriptImportResolver({
          alwaysTryTypes: true,
          project: ["app/tsconfig.json", "packages/*/tsconfig.json"],
          noWarnOnMultipleProjects: true,
        }),
        createNodeResolver(),
      ],
    },
    rules: {
      "import-x/no-extraneous-dependencies": [
        "error",
        { packageDir: [ROOT], devDependencies: DEV_FILES },
      ],
    },
  },
  ownDependencies("packages/contract"),
  ownDependencies("packages/panels"),
  ownDependencies("packages/scene"),
  ownDependencies("app"),
  reactHooks.configs.flat.recommended,
  {
    // 3D 조각과 3D 칸은 three의 장면(메시, 행렬, 카메라, 보는 방향 조작)을 장마다 고쳐 그린다 (R3F의 방식). React가
    // 그리는 값이 아니라서, 훅이 준 값을 바꾸지 말라는 규칙을 이 두 곳에서만 끈다
    files: ["packages/scene/src/**", "app/src/view/**"],
    rules: { "react-hooks/immutability": "off" },
  },
  { files: ["app/src/**/*.tsx"], ...reactRefresh.configs.vite },
  {
    files: ["packages/panels/src/**", "packages/contract/src/**", "packages/scene/src/**"],
    rules: {
      "no-restricted-globals": ["error", ...BANNED.map((name) => ({ name, message: DATA_ONLY }))],
      "no-restricted-properties": [
        "error",
        ...["window", "globalThis", "self"].flatMap((object) =>
          BANNED.map((property) => ({ object, property, message: DATA_ONLY })),
        ),
      ],
      "no-restricted-syntax": [
        "error",
        {
          selector: "JSXOpeningElement[name.name='Canvas']",
          message: "조각은 <Canvas>를 만들지 않는다: 쓰는 쪽의 Canvas 안에 놓인다 (0048의 9)",
        },
      ],
      "no-restricted-imports": [
        "error",
        {
          patterns: [
            { group: ["zustand", "zustand/*"], message: DATA_ONLY },
            {
              group: ["@react-three/drei", "@react-three/drei/*"],
              message: "drei는 앱만 쓴다 (0048의 9)",
            },
            {
              group: ["@horibot/pendant-app", "**/app/**"],
              message: "조각은 앱을 가리키지 않는다 (0048의 9)",
            },
          ],
        },
      ],
    },
  },
  {
    files: ["**/*.mjs", "**/e2e/**", "**/scripts/**", "**/*.config.*", "eslint.config.js"],
    languageOptions: { globals: { ...globals.node } },
  },
  {
    // 플러그인들이 기본 내보내기와 같은 이름의 이름 내보내기를 같이 둔다 (이 파일에서는 헷갈릴 일이 없다)
    files: ["eslint.config.js"],
    rules: {
      "import-x/no-named-as-default": "off",
      "import-x/no-named-as-default-member": "off",
    },
  },
);
