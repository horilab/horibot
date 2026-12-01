// 좁은 배치의 하는 칸 고르기 (0048의 1): 조그, 자세, 그리퍼, 상태. 허용을 누른 채 다른 손가락으로도 고르므로
// 누름과 뗌으로 받는다 (Button).

import { Button } from "@horibot/panels";

import { update, usePendant, type Tab } from "../store/store";

const TABS: readonly { tab: Tab; label: string }[] = [
  { tab: "jog", label: "조그" },
  { tab: "poses", label: "자세" },
  { tab: "gripper", label: "그리퍼" },
  { tab: "status", label: "상태" },
];

export function Tabs() {
  const current = usePendant((store) => store.tab);
  return (
    <nav className="grid grid-cols-4 gap-1" aria-label="하는 칸">
      {TABS.map(({ tab, label }) => (
        <Button
          key={tab}
          data-testid={`tab-${tab}`}
          aria-pressed={tab === current}
          variant={tab === current ? "primary" : "plain"}
          onTap={() => update.tab(tab)}
        >
          {label}
        </Button>
      ))}
    </nav>
  );
}
