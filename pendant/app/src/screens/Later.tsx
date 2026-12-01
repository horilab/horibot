// 아직 만들지 않은 칸의 자리 (0048의 11의 차례대로 채운다).

export function Later({ label, className = "" }: { label: string; className?: string }) {
  return (
    <div
      className={`flex items-center justify-center rounded-xl bg-view text-[13px] text-view-ink ${className}`}
    >
      {label} · 아직 없다
    </div>
  );
}
