#!/bin/sh
# 카메라 파이의 설정 (docs/decisions/0048-pendant-screen.md의 5, 0044의 5, 0026-pi-runtime-deploy-records.md의 7).
# PC의 배포 명령이 이 폴더의 파일과 컨트롤러 파이의 공개 키를 파이의 임시 폴더에 올려 root로 돌린다:
# uv run tools/deploy.py camera <카메라 파이> --controller <컨트롤러 파이>
#
#     sh setup.sh check <로그인 사용자> <공개 키 파일>   바꾸지 않고 지금 상태만 본다 (할 것이 있으면 끝 코드 1)
#     sh setup.sh apply <로그인 사용자> <공개 키 파일>   빠진 것을 넣는다. 여러 번 돌려도 같다
#
# 같은 폴더에 배포 명령이 만든 horilab-tls.service(rclone 인자를 채운 것), horilab-tls.timer, horilab-camera.service,
# rclone(공식 배포의 linux-arm64 실행 파일, 해시를 맞춘 것)이 있어야 한다.
#
# - 카메라 서비스(horilab-camera.service)는 로그인하지 않는 서비스 사용자(horilab-camera)로 늘 돈다. 이 사용자는
#   horilab 그룹(인증서 읽기)이고 USB 카메라(video)와 RealSense(plugdev)를 연다. 판 폴더(/opt/horilab/camera)는
#   로그인 사용자가 쓴다: 배포 명령이 그 사용자로 판을 올리고 uv로 환경을 만든다. 443을 열 권한은 유닛이 준다.
# - 집 안 이름의 인증서 (0048의 7): 컨트롤러 파이와 같이, 업로드 사용자(horilab-upload)가 켤 때와 6시간마다 NAS에서
#   받아(horilab-tls.timer) /var/lib/horilab/tls/에 둔다. 폴더는 업로드 사용자가 쓰고 horilab 그룹만 읽는다
#   (setgid). NAS 열쇠는 배포 명령의 login이 만든다 (공개 키는 NAS 관리자가 넣는다).
# - 끄기만 하는 사용자(horilab-poweroff): 컨트롤러 파이가 끄기 때 이 파이를 끈다. 비밀번호가 없어 그 열쇠로만
#   들어온다. 강제 명령을 돌리므로 셸은 /bin/sh다. authorized_keys에는 컨트롤러 파이의 열쇠 한 줄만 두고,
#   restrict(넘기기·터미널 없음)와 강제 명령(파이 끄기)으로 묶는다. sudo 규칙은 그 사용자에게 파이 끄기 하나만 준다.
# - 이 파이의 이름을 집 네트워크에 알린다 (mDNS, avahi-daemon): 컨트롤러 파이가 끄기 때 <이름>.local로 붙는다.
set -eu

MODE=${1:-}
LOGIN=${2:-}
PUB=${3:-}
HERE=$(cd "$(dirname "$0")" && pwd)

GROUP=horilab
CAMERA=horilab-camera
CAMERA_DIR=/opt/horilab/camera
UPLOADER=horilab-upload
UPLOAD_HOME=/var/lib/horilab-upload
TLS_DIR=/var/lib/horilab/tls
POWEROFF=horilab-poweroff
POWEROFF_HOME=/var/lib/horilab-poweroff
SUDOERS=/etc/sudoers.d/horilab-poweroff
COMMAND='sudo -n /usr/bin/systemctl poweroff'
UNITS=/etc/systemd/system
RCLONE=/usr/local/bin/rclone

case "$MODE" in
  check | apply) ;;
  *)
    sed -n '6,7p' "$0"
    exit 2
    ;;
esac
[ "$(id -u)" -eq 0 ] || {
  echo "root로 돌린다: sudo sh $0 $MODE <로그인 사용자> <공개 키 파일>" >&2
  exit 2
}
[ -n "$LOGIN" ] && [ "$LOGIN" != root ] && id "$LOGIN" >/dev/null 2>&1 || {
  echo "로그인 사용자가 없다: '$LOGIN'" >&2
  exit 2
}
[ -f "$PUB" ] && grep -q '^ssh-ed25519 ' "$PUB" || {
  echo "컨트롤러 파이의 공개 키 파일이 아니다: '$PUB'" >&2
  exit 2
}

TODO=0
RELOAD=0
RESTART=0
ok() { printf '통과 %s: %s\n' "$1" "$2"; }
need() {
  TODO=$((TODO + 1))
  printf '할 것 %s: %s\n' "$1" "$2"
}
did() { printf '바꿈 %s: %s\n' "$1" "$2"; }

in_group() { id -nG "$1" 2>/dev/null | tr ' ' '\n' | grep -qx "$2"; }

# 파일 하나를 정한 내용(표준 입력), 권한, 주인으로 둔다. 바꿨으면 0, 그대로거나 check면 1.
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
    return 1
  fi
  if [ "$MODE" = check ]; then
    need "$name" "$path"
    rm -f "$tmp"
    return 1
  fi
  mkdir -p "$(dirname "$path")"
  install -m "$mode" -o "${owner%%:*}" -g "${owner##*:}" "$tmp" "$path"
  rm -f "$tmp"
  did "$name" "$path"
  return 0
}

want_dir() {
  path=$1
  mode=$2
  owner=$3
  if [ -d "$path" ] && [ "$(stat -c '%a %U:%G' "$path")" = "$mode $owner" ]; then
    ok 폴더 "$path"
    return
  fi
  if [ "$MODE" = check ]; then
    need 폴더 "$path ($mode $owner)"
    return
  fi
  mkdir -p "$path"
  chown "$owner" "$path"
  chmod "$mode" "$path"
  did 폴더 "$path ($mode $owner)"
}

# 1. 그룹과 카메라 서비스 사용자
if getent group "$GROUP" >/dev/null; then
  ok 그룹 "$GROUP"
elif [ "$MODE" = check ]; then
  need 그룹 "$GROUP 그룹이 없다"
else
  groupadd --system "$GROUP"
  did 그룹 "$GROUP"
fi
if id "$CAMERA" >/dev/null 2>&1; then
  ok "서비스 사용자" "$CAMERA"
elif [ "$MODE" = check ]; then
  need "서비스 사용자" "$CAMERA가 없다"
else
  useradd --system --gid "$GROUP" --no-create-home --home-dir /nonexistent --shell /usr/sbin/nologin "$CAMERA"
  did "서비스 사용자" "$CAMERA"
fi
if id "$CAMERA" >/dev/null 2>&1; then
  for g in video plugdev; do
    if in_group "$CAMERA" "$g"; then
      ok "서비스 사용자" "$CAMERA은 $g 그룹이다"
    elif [ "$MODE" = check ]; then
      need "서비스 사용자" "$CAMERA을 $g 그룹에 넣는다"
    else
      usermod -aG "$g" "$CAMERA"
      did "서비스 사용자" "$CAMERA을 $g 그룹에 넣었다"
    fi
  done
fi

# 2. 업로드 사용자 (인증서를 받아 온다)
if id "$UPLOADER" >/dev/null 2>&1; then
  ok "업로드 사용자" "$UPLOADER"
elif [ "$MODE" = check ]; then
  need "업로드 사용자" "$UPLOADER가 없다"
else
  useradd --system --user-group --home-dir "$UPLOAD_HOME" --shell /usr/sbin/nologin "$UPLOADER"
  did "업로드 사용자" "$UPLOADER"
fi
if id "$UPLOADER" >/dev/null 2>&1 || [ "$MODE" = apply ]; then
  want_dir "$UPLOAD_HOME" 700 "$UPLOADER:$UPLOADER"
fi

# 3. 판 폴더(로그인 사용자가 쓴다)와 인증서 폴더(업로드 사용자가 쓰고 horilab 그룹만 읽는다)
want_dir /opt/horilab 755 root:root
want_dir "$CAMERA_DIR" 755 "$LOGIN:$GROUP"
want_dir "$CAMERA_DIR/releases" 755 "$LOGIN:$GROUP"
want_dir /var/lib/horilab 755 root:root
if id "$UPLOADER" >/dev/null 2>&1 || [ "$MODE" = apply ]; then
  want_dir "$TLS_DIR" 2750 "$UPLOADER:$GROUP"
fi
LOGIN_HOME=$(getent passwd "$LOGIN" | cut -d: -f6)
if [ -x "$LOGIN_HOME/.local/bin/uv" ]; then
  ok uv "$LOGIN_HOME/.local/bin/uv (판의 환경을 만든다)"
else
  need uv "로그인 사용자에게 uv가 없다 (docs/setup.md의 카메라 파이)"
fi

# 4. rclone
if [ ! -f "$HERE/rclone" ]; then
  need rclone "올린 rclone이 없다 (배포 명령으로 돌린다)"
elif [ -x "$RCLONE" ] && cmp -s "$HERE/rclone" "$RCLONE"; then
  ok rclone "$RCLONE"
elif [ "$MODE" = check ]; then
  need rclone "$RCLONE을 올린 판으로 둔다"
else
  install -m 755 "$HERE/rclone" "$RCLONE"
  did rclone "$RCLONE"
fi

# 5. 유닛: 인증서 받아 오기(켤 때와 6시간마다), 카메라 서비스(늘 돈다)
if want_file "인증서 유닛" "$UNITS/horilab-tls.service" 644 root:root <"$HERE/horilab-tls.service"; then
  RELOAD=1
fi
if want_file "인증서 타이머" "$UNITS/horilab-tls.timer" 644 root:root <"$HERE/horilab-tls.timer"; then
  RELOAD=1
fi
if want_file "카메라 유닛" "$UNITS/horilab-camera.service" 644 root:root <"$HERE/horilab-camera.service"; then
  RELOAD=1
  RESTART=1
fi
if [ "$RELOAD" -eq 1 ]; then
  systemctl daemon-reload
fi
for unit in horilab-tls.timer horilab-camera.service; do
  if [ "$(systemctl is-enabled "$unit" 2>/dev/null || true)" = enabled ]; then
    ok 유닛 "$unit 켜짐"
  elif [ "$MODE" = check ]; then
    need 유닛 "$unit을 켠다"
  else
    systemctl enable --now "$unit" >/dev/null 2>&1
    did 유닛 "$unit을 켰다"
  fi
done
if [ "$RESTART" -eq 1 ] && systemctl is-active --quiet horilab-camera.service; then
  systemctl restart horilab-camera.service
  did 유닛 "바뀐 카메라 유닛으로 서비스를 다시 띄웠다"
fi

# 6. 이름 알리기 (mDNS, 0026의 4): 컨트롤러 파이가 끄기 때 <이름>.local로 붙는다
NAME=$(hostname)
if dpkg-query -W -f='${Status}' avahi-daemon 2>/dev/null | grep -q 'ok installed' &&
  systemctl is-active --quiet avahi-daemon; then
  ok "이름 알리기" "$NAME.local (avahi-daemon)"
elif [ "$MODE" = check ]; then
  need "이름 알리기" "avahi-daemon을 깔아 $NAME.local을 알린다"
else
  apt-get -q -o DPkg::Lock::Timeout=300 update >/dev/null
  DEBIAN_FRONTEND=noninteractive apt-get -q -y -o DPkg::Lock::Timeout=300 install avahi-daemon >/dev/null
  systemctl enable --now avahi-daemon >/dev/null 2>&1
  did "이름 알리기" "avahi-daemon을 깔아 $NAME.local을 알린다"
fi

# 7. 끄기만 하는 사용자: 컨트롤러 파이의 열쇠로 들어오면 파이 끄기만 돈다
if id "$POWEROFF" >/dev/null 2>&1; then
  ok "끄기 사용자" "$POWEROFF"
elif [ "$MODE" = check ]; then
  need "끄기 사용자" "$POWEROFF가 없다"
else
  useradd --system --user-group --home-dir "$POWEROFF_HOME" --create-home --shell /bin/sh "$POWEROFF"
  passwd -l "$POWEROFF" >/dev/null
  did "끄기 사용자" "$POWEROFF (비밀번호 없음)"
fi
if id "$POWEROFF" >/dev/null 2>&1 || [ "$MODE" = apply ]; then
  if [ "$MODE" = apply ] && [ ! -d "$POWEROFF_HOME/.ssh" ]; then
    install -d -m 700 -o "$POWEROFF" -g "$POWEROFF" "$POWEROFF_HOME/.ssh"
  fi
  key=$(awk '{print $1" "$2}' "$PUB")
  # 파이프로 넘기면 want_file이 하위 셸에서 돌아 할 것 수를 잃는다
  line=$(mktemp)
  printf 'restrict,command="%s" %s horibot-controller\n' "$COMMAND" "$key" >"$line"
  want_file "컨트롤러 파이 열쇠" "$POWEROFF_HOME/.ssh/authorized_keys" 600 "$POWEROFF:$POWEROFF" <"$line" || true
  rm -f "$line"
fi
tmp=$(mktemp)
cat >"$tmp" <<EOF
# horilab: 컨트롤러 파이가 끄기 때 이 파이를 끈다 (docs/decisions/0026의 7). pi/camera/setup.sh가 쓴다
$POWEROFF ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff
EOF
visudo -cqf "$tmp" || {
  echo "sudo 규칙이 틀렸다" >&2
  exit 1
}
want_file "sudo 규칙" "$SUDOERS" 440 root:root <"$tmp" || true
rm -f "$tmp"

# 8. NAS 연결 (파이마다 한 번: uv run tools/deploy.py login <파이>. 공개 키는 NAS 관리자가 넣는다)
if [ -f "$UPLOAD_HOME/rclone.conf" ] && grep -qx 'type = sftp' "$UPLOAD_HOME/rclone.conf"; then
  ok "NAS 연결" "$UPLOAD_HOME/rclone.conf"
else
  need "NAS 연결" "아직이다: uv run tools/deploy.py login <파이>"
fi
if [ -f "$TLS_DIR/home.pem" ]; then
  ok 인증서 "$TLS_DIR/home.pem"
else
  need 인증서 "아직 받지 않았다 (NAS 연결 뒤 타이머가 받는다)"
fi

if [ "$MODE" = check ] && [ "$TODO" -gt 0 ]; then
  echo "할 것 ${TODO}개"
  exit 1
fi
exit 0
