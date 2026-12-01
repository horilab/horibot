#!/bin/sh
# 카메라 파이의 설정: 끄기 때 컨트롤러 파이가 이 파이를 끈다 (docs/decisions/0026-pi-runtime-deploy-records.md의 7).
# PC의 배포 명령이 이 파일과 컨트롤러 파이의 공개 키를 파이의 임시 폴더에 올려 root로 돌린다:
# uv run tools/deploy.py camera <카메라 파이> --controller <컨트롤러 파이>
#
#     sh setup.sh check <공개 키 파일>   바꾸지 않고 지금 상태만 본다 (할 것이 있으면 끝 코드 1)
#     sh setup.sh apply <공개 키 파일>   빠진 것을 넣는다. 여러 번 돌려도 같다
#
# - 끄기만 하는 사용자(horilab-poweroff)를 둔다. 비밀번호가 없어 그 열쇠로만 들어온다. 강제 명령을 돌리므로 셸은
#   /bin/sh다. authorized_keys에는 컨트롤러 파이의 열쇠 한 줄만 두고, restrict(넘기기·터미널 없음)와 강제 명령
#   (파이 끄기)으로 묶는다. 무엇을 보내든 그 명령만 돈다.
# - sudo 규칙은 그 사용자에게 파이 끄기 하나만 준다.
set -eu

MODE=${1:-}
PUB=${2:-}
USER_NAME=horilab-poweroff
HOME_DIR=/var/lib/horilab-poweroff
SUDOERS=/etc/sudoers.d/horilab-poweroff
COMMAND='sudo -n /usr/bin/systemctl poweroff'

case "$MODE" in
  check | apply) ;;
  *)
    sed -n '6,7p' "$0"
    exit 2
    ;;
esac
[ "$(id -u)" -eq 0 ] || {
  echo "root로 돌린다: sudo sh $0 $MODE <공개 키 파일>" >&2
  exit 2
}
[ -f "$PUB" ] && grep -q '^ssh-ed25519 ' "$PUB" || {
  echo "컨트롤러 파이의 공개 키 파일이 아니다: '$PUB'" >&2
  exit 2
}

TODO=0
ok() { printf '통과 %s: %s\n' "$1" "$2"; }
need() {
  TODO=$((TODO + 1))
  printf '할 것 %s: %s\n' "$1" "$2"
}
did() { printf '바꿈 %s: %s\n' "$1" "$2"; }

# 파일 하나를 정한 내용(표준 입력)으로 둔다 (pi/controller/setup.sh와 같다)
want_file() {
  name=$1
  path=$2
  mode=$3
  owner=$4
  tmp=$(mktemp)
  cat >"$tmp"
  if [ -f "$path" ] && cmp -s "$tmp" "$path" && [ "$(stat -c '%a %U' "$path")" = "$mode ${owner%%:*}" ]; then
    ok "$name" "$path"
    rm -f "$tmp"
    return
  fi
  if [ "$MODE" = check ]; then
    need "$name" "$path"
    rm -f "$tmp"
    return
  fi
  mkdir -p "$(dirname "$path")"
  install -m "$mode" -o "${owner%%:*}" -g "${owner##*:}" "$tmp" "$path"
  rm -f "$tmp"
  did "$name" "$path"
}

# 1. 끄기만 하는 사용자
if id "$USER_NAME" >/dev/null 2>&1; then
  ok 사용자 "$USER_NAME"
elif [ "$MODE" = check ]; then
  need 사용자 "$USER_NAME가 없다"
else
  useradd --system --user-group --home-dir "$HOME_DIR" --create-home --shell /bin/sh "$USER_NAME"
  passwd -l "$USER_NAME" >/dev/null
  did 사용자 "$USER_NAME (비밀번호 없음)"
fi

# 2. 컨트롤러 파이의 열쇠: 이 열쇠로 들어오면 파이 끄기만 돈다
if id "$USER_NAME" >/dev/null 2>&1 || [ "$MODE" = apply ]; then
  if [ "$MODE" = apply ] && [ ! -d "$HOME_DIR/.ssh" ]; then
    install -d -m 700 -o "$USER_NAME" -g "$USER_NAME" "$HOME_DIR/.ssh"
  fi
  key=$(awk '{print $1" "$2}' "$PUB")
  # 파이프로 넘기면 want_file이 하위 셸에서 돌아 할 것 수를 잃는다
  line=$(mktemp)
  printf 'restrict,command="%s" %s horibot-controller\n' "$COMMAND" "$key" >"$line"
  want_file "컨트롤러 파이 열쇠" "$HOME_DIR/.ssh/authorized_keys" 600 "$USER_NAME:$USER_NAME" <"$line"
  rm -f "$line"
fi

# 3. sudo 규칙: 그 사용자에게 파이 끄기 하나만
tmp=$(mktemp)
cat >"$tmp" <<EOF
# horilab: 컨트롤러 파이가 끄기 때 이 파이를 끈다 (docs/decisions/0026의 7). pi/camera/setup.sh가 쓴다
$USER_NAME ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff
EOF
visudo -cqf "$tmp" || {
  echo "sudo 규칙이 틀렸다" >&2
  exit 1
}
want_file "sudo 규칙" "$SUDOERS" 440 root:root <"$tmp"
rm -f "$tmp"

if [ "$MODE" = check ] && [ "$TODO" -gt 0 ]; then
  echo "할 것 ${TODO}개"
  exit 1
fi
exit 0
