// 칸 하나의 틀: 테두리, 제목, 제목 줄 오른쪽에 둘 것.

import type { ReactNode } from "react";

export function Section({
  title,
  testId,
  aside,
  className = "",
  children,
}: {
  title: string;
  testId?: string;
  aside?: ReactNode;
  className?: string;
  children: ReactNode;
}) {
  return (
    <section
      data-testid={testId}
      className={`rounded-xl border border-line px-3 py-2 text-[13px] ${className}`}
    >
      <div className="mb-1.5 flex items-center gap-2">
        <h2 className="text-[13px] font-bold">{title}</h2>
        <span className="flex-1" />
        {aside}
      </div>
      {children}
    </section>
  );
}

/** 조그와 자세 칸에 늘 두는 한 줄 (0048의 3): 부딪힘 검사는 책상 위 물건을 모른다 (0023의 1) */
export function DeskWarning() {
  return (
    <p className="mt-1.5 text-[12px] text-mute">
      책상 위 물건은 보고 피한다 (부딪힘 검사가 모른다).
    </p>
  );
}
