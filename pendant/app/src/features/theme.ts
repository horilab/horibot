// 화면 모드 (0048의 1): 처음에는 기기 설정을 따르고, 고르면 그 브라우저에 기억한다. 색 값은 index.css에 두 벌
// 있고 <html data-theme>가 고른다. 브라우저 기억은 주소마다 따로라 집 안 주소와 출입구 주소에서 따로 고른다.

export type ThemeChoice = "auto" | "light" | "dark";

const KEY = "horibot.pendant.theme";

export function savedTheme(): ThemeChoice {
  try {
    const value = localStorage.getItem(KEY);
    return value === "light" || value === "dark" ? value : "auto";
  } catch {
    return "auto";
  }
}

export function applyTheme(choice: ThemeChoice): void {
  const root = document.documentElement;
  if (choice === "auto") delete root.dataset.theme;
  else root.dataset.theme = choice;
  try {
    if (choice === "auto") localStorage.removeItem(KEY);
    else localStorage.setItem(KEY, choice);
  } catch {
    // 기억하지 못해도 이번에는 고른 대로 보인다
  }
}
