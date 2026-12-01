#!/bin/sh
# 집 안 이름의 인증서 (docs/decisions/0048-pendant-screen.md의 9, docs/setup.md의 10): NAS가 Let's Encrypt에서
# *.home.<도메인> 인증서를 DNS-01(Route 53)로 받고 갱신해, 파이의 NAS 사용자(horilab-pi) 홈에 둔다. 컨트롤러 파이는
# 켤 때 그것을 받아 와서(pi/controller/horilab-tls.service) 펜던트 화면을 HTTPS로 낸다.
#
#     sh tls-renew.sh once   한 번: 처음이면 받고, 갱신할 때가 됐으면 갱신하고, 파이 몫을 맞춘다
#     sh tls-renew.sh loop   NAS가 켜질 때 작업 스케줄러가 부른다: 하루에 한 번 once (이미 돌고 있으면 그냥 끝난다)
#
# - NAS 관리자 홈에서 돈다: ~/bin/lego(공식 배포), ~/bin/tls-renew.sh(이 파일), ~/tls/(관리자만 읽는다: lego의 계정과
#   인증서, 설정 lego.env, 기록 renew.log).
# - lego.env: Route 53 열쇠(그 영역의 _acme-challenge.home TXT만 바꾸는 IAM 사용자), 영역, TLS_NAME(home.<도메인>).
#   레포에는 적지 않는다.
# - 갱신할 때는 lego가 정한다: Let's Encrypt가 알려 주는 때(ARI)나, 남은 기간이 인증서 기간의 1/3쯤일 때.
# - 파이 몫: 열쇠와 인증서 사슬을 묶은 한 파일(lego의 .pem)을 horilab-pi 홈의 tls/home.pem에 둔다. 그 폴더는 홈의
#   ACL을 물려받아 horilab-pi와 관리자만 읽는다 (PC의 NAS 사용자는 못 읽는다). 한 파일이라 파이가 열쇠와 인증서를
#   어긋난 채로 받아 가는 일이 없고, 같은 폴더에 쓴 뒤 이름을 바꿔 반쯤 쓴 파일도 보이지 않는다.
# - 계정은 메일 없이 만든다 (--account-id).
# - 시험할 때는 TLS_SERVER=letsencrypt-staging으로 돌린다: ~/tls/lego-letsencrypt-staging/에 받고 파이 몫은 두지 않는다.
set -eu
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH

# 작업 스케줄러는 HOME을 주지 않아서, 폴더는 이 파일의 자리(~/bin)에서 찾는다
BIN=$(cd "$(dirname "$0")" && pwd)
DATA=$(dirname "$BIN")/tls
ENV=$DATA/lego.env
LOG=$DATA/renew.log
OUT=/var/services/homes/horilab-pi/tls
SERVER=${TLS_SERVER:-letsencrypt}
if [ "$SERVER" = letsencrypt ]; then
  STORE=$DATA/lego
else
  STORE=$DATA/lego-$SERVER
fi

once() {
  name=$(sed -n 's/^TLS_NAME=//p' "$ENV")
  [ -n "$name" ] || {
    echo "$ENV에 TLS_NAME이 없다" >&2
    return 1
  }
  echo "=== $(date '+%F %T') ($SERVER)"
  (
    umask 077
    "$BIN/lego" --log.format text run --accept-tos --account-id horilab \
      --server "$SERVER" --dns route53 --env-file "$ENV" --path "$STORE" --cert.name home \
      --domains "*.$name" --pem
  )
  pem=$STORE/certificates/home.pem
  [ -s "$pem" ] || {
    echo "$pem이 없다" >&2
    return 1
  }
  echo "인증서: $(openssl x509 -in "$STORE/certificates/home.crt" -noout -enddate)"
  if [ "$SERVER" != letsencrypt ]; then
    echo "시험 CA라 파이 몫은 두지 않는다"
  elif [ -f "$OUT/home.pem" ] && cmp -s "$pem" "$OUT/home.pem"; then
    echo "파이 몫은 그대로다"
  else
    mkdir -p "$OUT"
    cp "$pem" "$OUT/.home.pem.new"
    mv "$OUT/.home.pem.new" "$OUT/home.pem"
    echo "파이 몫을 바꿨다: $OUT/home.pem"
  fi
}

case "${1:-}" in
  once)
    exec 9>"$DATA/.once.lock"
    flock 9
    once
    ;;
  loop)
    # NAS가 막 켜졌으면 망이 설 때까지 기다린다. 실패해도 다음 날 다시 돈다 (파이는 남은 날을 살필 것으로 알린다)
    nohup setsid flock -n "$DATA/.loop.lock" sh -c "
      sleep 120
      while true; do
        sh '$BIN/tls-renew.sh' once >> '$LOG' 2>&1 || echo \"\$(date '+%F %T') 실패\" >> '$LOG'
        tail -n 2000 '$LOG' > '$LOG.tmp' && mv '$LOG.tmp' '$LOG'
        sleep 86400
      done" >/dev/null 2>&1 </dev/null &
    ;;
  *)
    sed -n '5,6p' "$0"
    exit 2
    ;;
esac
