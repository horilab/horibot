import { useState } from "react";

import { applyTheme, savedTheme, type ThemeChoice } from "./theme";

const CHOICES: [ThemeChoice, string][] = [
  ["auto", "기기 설정"],
  ["light", "밝게"],
  ["dark", "어둡게"],
];

/** 상태 띠를 펴면 보이는 화면 모드 고르기 */
export function ThemePicker() {
  const [choice, setChoice] = useState(savedTheme);
  return (
    <>
      <span className="text-mute">화면 모드</span>
      <span className="flex gap-1">
        {CHOICES.map(([value, label]) => (
          <button
            key={value}
            type="button"
            aria-pressed={choice === value}
            className={`rounded-md border px-1.5 py-px ${choice === value ? "border-ink bg-ink text-panel" : "border-line text-mute"}`}
            onClick={() => {
              applyTheme(value);
              setChoice(value);
            }}
          >
            {label}
          </button>
        ))}
      </span>
    </>
  );
}
