# 새 PC 준비

Windows PC에서 이 레포로 작업을 시작하는 순서다. 고른 도구와 이유는 [0008](decisions/0008-environment-and-packages.md)과 [software.md](software.md#개발-환경)에 있다.

## 1. 프로그램 설치

PowerShell에서:

```powershell
winget install --id Git.Git -e
winget install --id astral-sh.uv -e
winget install --id OpenJS.NodeJS.LTS -e
winget install --id Microsoft.VisualStudioCode -e
```

- Node는 펜던트 화면(`pendant/`)을 만들고 시험하는 데 쓴다. 22.12 이상이다.

VS Code 확장:

```powershell
code --install-extension ms-python.python
code --install-extension ms-python.vscode-pylance
code --install-extension charliermarsh.ruff
code --install-extension bernhard-42.ocp-cad-viewer@4.2.0
```

- OCP CAD Viewer 확장은 `uv.lock`의 ocp-vscode와 major.minor 버전을 맞춘다 (지금 4.2).
- 뷰어가 "Quickstart"로 라이브러리를 설치하겠냐고 물으면 하지 않는다. 라이브러리는 uv가 버전을 고정해서 설치한다.
- Claude Code는 VS Code 확장으로 쓴다.

## 2. PC 설정

- Python UTF-8 모드를 켠다. Windows의 기본 인코딩이 cp949라서다.

  ```powershell
  [Environment]::SetEnvironmentVariable('PYTHONUTF8', '1', 'User')
  ```

- VS Code 사용자 설정에 `"python-envs.terminal.autoActivationType": "shellStartup"`을 넣는다. Python Environments 확장이 OCP CAD Viewer를 멈추게 하는 문제를 피한다. PC 단위 설정이라 레포의 `.vscode/settings.json`에는 넣을 수 없다.

## 3. 레포 받기

```powershell
mkdir <작업 폴더>\horilab
cd <작업 폴더>\horilab
git clone https://github.com/horilab/horibot.git
cd horibot
git log -1 --format="%an <%ae>"
git config user.name "<위에서 본 이름>"
git config user.email "<위에서 본 이메일>"
uv sync
cd pendant
corepack pnpm install
```

- 작업 폴더 아래 `horilab/`에 레포 이름대로 받는다. 응용 레포도 그 옆에 받는다 ([0040](decisions/0040-github-organization.md)).
- 커밋 작성자는 기존 커밋과 같게, 이 레포에만 설정한다 (`--global` 아님).
- `uv sync`가 Python 3.12와 모든 패키지를 `.venv`에 맞춘다. VS Code는 이 `.venv`를 인터프리터로 쓴다 (`.vscode/settings.json`).
- `corepack pnpm install`이 펜던트 화면의 꾸러미를 `pendant/node_modules`에 맞춘다. pnpm은 늘 corepack으로 부른다: `pendant/package.json`에 묶은 판을 받아 쓴다 (처음 한 번 받을지 물으면 Y). PC에 따로 깐 pnpm은 그 판으로 바꿔 띄우는 길이 Windows에서 깨진다 ([0048](decisions/0048-pendant-screen.md)의 9).

## 4. 확인

[CLAUDE.md](../CLAUDE.md)의 "자주 쓰는 명령"에 있는 커밋 전 검사를 돌려서 모두 통과하는지 본다.

## 5. Claude Code 권한

`.claude/settings.local.json`은 PC마다 두고 git에 넣지 않는다. 이 레포에서 쓰는 설정:

```json
{
  "permissions": {
    "defaultMode": "acceptEdits",
    "allow": ["Bash", "PowerShell", "WebSearch", "WebFetch", "Skill"],
    "ask": [
      "Bash(git push *)", "PowerShell(git push *)",
      "Bash(git reset --hard *)", "PowerShell(git reset --hard *)",
      "Bash(git clean *)", "PowerShell(git clean *)",
      "Bash(git checkout -- *)", "PowerShell(git checkout -- *)",
      "Bash(git restore *)", "PowerShell(git restore *)",
      "Bash(git branch -D *)", "PowerShell(git branch -D *)",
      "Bash(git stash drop *)", "PowerShell(git stash drop *)",
      "Bash(git stash clear *)", "PowerShell(git stash clear *)",
      "Bash(git config --global *)", "PowerShell(git config --global *)",
      "Bash(gh *)", "PowerShell(gh *)",
      "Bash(rm *)", "Bash(rmdir *)",
      "PowerShell(Remove-Item *)", "PowerShell(rm *)", "PowerShell(del *)",
      "PowerShell(erase *)", "PowerShell(rmdir *)", "PowerShell(rd *)", "PowerShell(ri *)",
      "Bash(winget *)", "PowerShell(winget *)",
      "Bash(choco *)", "PowerShell(choco *)",
      "Bash(scoop *)", "PowerShell(scoop *)"
    ]
  }
}
```

- 확인을 받는 것은 push, 되돌리기 어려운 git 명령, 전역 git 설정, 파일 삭제, 패키지 관리자다.
- 웹 검색과 조사는 도구로는 허용돼 있지만, 작업 규칙상 허락을 받은 뒤에만 한다 ([CLAUDE.md](../CLAUDE.md)).

## 6. 개인 자료

`docs-local/`은 git에 없다. 있으면 다른 PC에서 손으로 옮긴다. 없어도 작업은 이어진다.

## 7. 시험 기록 올리고 받기

git에서 뺀 시험 기록은 집 NAS에 레포와 같은 경로로 넘긴다 ([0022](decisions/0022-records-and-sync.md)). NAS에는 SFTP로, 기기마다 자기 SSH 키로 붙는다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 6). PC마다 한 번 연결을 설정한다.

```powershell
uv run tools/sync.py login --host <NAS 주소>
```

- 주소는 집 PC면 NAS의 집 랜 주소, 밖의 PC면 NAS의 Tailscale 이름이다. 레포에는 적지 않는다.
- 처음 쓸 때 rclone을 `tools/local/`에 받는다. PC에 설치하지 않는다. 이 PC의 SSH 키(`tools/local/nas_ed25519`)와 연결 설정도 여기 두고 git에 넣지 않는다.
- 처음 붙을 때 NAS의 호스트 키(ed25519)를 설정에 박고, 그 지문을 보인다. 그 뒤로는 다른 키를 내는 서버를 거절한다. 집 랜이나 Tailscale로만 붙으므로 처음 붙는 길을 믿는다.
- 공개 키가 NAS에 아직 없으면 넣을 줄을 보인다. NAS 관리자가 아래 "NAS에 공개 키 넣기"대로 넣은 뒤 `login`을 다시 돌린다. 주소를 바꿀 때도 `login --host`를 다시 한다.

NAS에 공개 키 넣기 (NAS 관리자). PC는 `horilab-pc`, 파이는 `horilab-pi` 사용자의 홈에 `login`이 보인 줄(`restrict ssh-ed25519 …`)을 더한다. 관리자 계정으로 NAS에 SSH로 들어가 돌린다:

```sh
u=<사용자>; h=/var/services/homes/$u
sudo mkdir -p $h/.ssh && echo '<login이 보인 줄>' | sudo tee -a $h/.ssh/authorized_keys >/dev/null
sudo chown -R $u:users $h/.ssh && sudo chmod 700 $h/.ssh && sudo chmod 600 $h/.ssh/authorized_keys
```

- 기기를 잃으면 그 줄을 지운다. 줄 끝의 이름(`horibot-<기기 이름>`)으로 어느 기기인지 안다.
- NAS의 SFTP는 이 두 사용자만 쓸 수 있다. 새 사용자를 만들어도 SFTP는 열리지 않는다.

## 8. Rust

컨트롤러는 Rust다 ([0025](decisions/0025-controller-on-pi.md)). 개발은 Windows에서 한다 ([0008](decisions/0008-environment-and-packages.md)).

```powershell
winget install --id Rustlang.Rustup -e
code --install-extension rust-lang.rust-analyzer
```

- rustup과 최신 안정판 도구 모음이 함께 깔린다. 새 터미널에서 `cargo --version`으로 확인한다. 이미 깔린 PC는 `rustup update`로 올린다.
- Windows의 기본 도구 모음(MSVC)은 Visual Studio C++ 빌드 도구의 링커가 있어야 한다. 없으면 rustup 설치 때 안내가 나온다.
- 도구 모음 판은 레포의 `rust-toolchain.toml`이 정한다. 레포에서 cargo를 처음 쓰면 rustup이 그 판과 파이용 대상(aarch64 리눅스)을 받는다. 받지 않으면 레포 폴더에서 `rustup toolchain install`을 한다.
- 파이용 빌드 도구(cargo-zigbuild, zig)는 `uv sync`가 레포 환경에 깐다 ([0026](decisions/0026-pi-runtime-deploy-records.md)).
- WSL 안의 Rust는 쓰지 않는다. 파이용 실행 파일도 Windows에서 교차 컴파일한다 ([0026](decisions/0026-pi-runtime-deploy-records.md)).
- 시험은 cargo-nextest로 돌린다 (시험 묶음을 한꺼번에 돌린다, 설정은 레포의 `.config/nextest.toml`). GitHub 릴리스의 Windows 판(`cargo-nextest-<판>-x86_64-pc-windows-msvc.zip`)을 받아 GitHub이 보이는 SHA-256과 맞춘 뒤 `cargo-nextest.exe`를 `%USERPROFILE%\.cargo\bin`에 둔다. 올린 지 일주일이 안 된 판은 받지 않는다 (2026-12-06에 0.9.152).

## 9. 컨트롤러 파이

컨트롤러 파이(hori1)는 PC의 배포 명령으로 처음 설정하고, 판을 올린다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 4, 5). 파이에는 Ubuntu와 SSH 키, 비밀번호 없는 sudo가 들어 있어야 한다 (OS를 깔 때 넣었다). 서보 전원은 없어도 된다. 아래 `hori1`은 ssh에 주는 이름이다. 처음 설정이 파이 이름을 집 랜에 알려서(mDNS), 명령 줄 도구와 펜던트는 `hori1.local`로 붙는다 (`ws://hori1.local:5700/api`). 윈도우에서 이 이름으로 붙는 데 20초쯤 걸리다 실패하면 공유기의 DNS를 본다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 4).

1. 처음 설정: `uv run tools/deploy.py setup hori1`로 지금 상태를 보고("할 것"), `--yes`를 붙여 넣는다. 여러 번 돌려도 같다. 컨트롤러 서비스의 유닛과 서비스 사용자, 설치 설정(`/var/lib/horilab/settings/installation.toml`, 없을 때만 처음 값)도 이때 넣는다 ([0047](decisions/0047-controller-service.md)의 8).
2. 파이를 다시 켠다 (`ssh hori1 sudo reboot`). 부팅 인자와 그룹이 이때 걸린다.
3. NAS 연결: `uv run tools/deploy.py login hori1`. 파이의 업로드 사용자 몫으로 SSH 키를 파이에서 만들고(키는 파이 밖으로 나가지 않는다), 이 PC의 NAS 설정(7)에서 주소와 박아 둔 호스트 키를 가져와 쓴다. 공개 키가 NAS에 없으면 넣을 줄을 보이니, 7의 "NAS에 공개 키 넣기"대로 `horilab-pi`에 넣고 `login`을 다시 돌린다. 파이마다 한 번이다. 밖의 PC에서 돌리면 `--nas-host`로 집 랜 주소를 준다.
4. 카메라 파이 끄기: 카메라 파이의 처음 설정(11의 2)이 넣는다. 끄기(+ 3초) 때 컨트롤러 서비스가 처음 설정이 만든 열쇠로 카메라 파이들을 같이 끈다. 카메라 파이에는 그 열쇠로 끄기만 하는 사용자를 두고, 컨트롤러 파이에는 카메라 파이의 호스트 키를 박는다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 7).
5. `uv run tools/deploy.py setup hori1`을 다시 돌려 "할 것"이 없는지 본다.
6. 판 올리기: `uv run tools/deploy.py deploy hori1 --yes`. 컨트롤러를 파이용으로 빌드하고 펜던트 화면을 만들어(`corepack pnpm build`) 실행 파일, `data/robot.toml`, `data/scripts/`, 화면 파일(`pendant/`)을 올리고, 새 판의 자가 점검을 보인다. 컨트롤러 서비스가 돌고 있으면 꺼짐일 때만 멈췄다가 새 판으로 다시 띄운다. 되돌리기는 `rollback hori1 --yes`, 상태는 `status hori1`이다.
7. 컨트롤러 서비스는 켤 때마다 뜬다. 처음에는 `uv run tools/deploy.py start hori1`로 띄운다. 로그는 `ssh hori1 journalctl -u horilab-controller`다.

펜던트 화면은 폰에서 `https://hori1.home.<도메인>/`으로 연다 (인증서는 10). 처음 설정이 인증서를 받아 오는 타이머를 넣고, 컨트롤러 서비스는 443에서 화면과 API를 HTTPS로 낸다. PC는 `http://hori1.local:5700/`으로도 연다 (화면 켜 두기만 안 된다).

파이에서 서보 포트를 쓰는 명령(`run`, `zero`, `apply`, `check`, `timing`)은 서비스를 멈춘 뒤 돌린다: 팔이 꺼짐(쉬는 자세, 토크 꺼짐)일 때 `uv run tools/deploy.py stop hori1`, 끝나면 `start hori1`이다. 판 폴더에서, 어댑터는 고정 경로로, 기록은 기록 폴더로 준다. Enter로 멈추는 명령은 `ssh -t`로 사용자가 보는 창에서 띄운다:

```sh
ssh -t hori1 'cd /opt/horilab/current && ./horibot-controller run --script data/scripts/<순서>.toml --port /dev/serial/by-id/<어댑터> --records /var/lib/horilab/records'
```

- 어댑터 경로는 `./horibot-controller ports`나 `selfcheck`가 보인다.
- 기록은 파이의 타이머가 NAS로 올린다 (몇 분마다, 2분 넘게 안 바뀐 파일). 서비스로 끄면 끄기 전에 남은 기록을 2분까지 올린다. 바로 올리려면 `ssh hori1 sudo systemctl start horilab-upload.service`, PC에서 받을 때는 `uv run tools/sync.py pull`이다. 30일 지난 기록은 NAS에 같은 파일이 있게 한 뒤 파이에서 지운다. 마지막으로 올린 때는 `status hori1`이 보인다.
- 커널을 올린 뒤에는 `setup hori1`을 다시 돌려 부팅 인자가 남았는지 본다. 실행 명령도 빠진 것을 "알림"으로 보인다.

## 10. 집 안 이름의 인증서 (NAS)

폰의 펜던트 화면은 HTTPS로 연다 ([0048](decisions/0048-pendant-screen.md)의 8). NAS가 Let's Encrypt에서 `*.home.<도메인>` 인증서를 DNS-01로 받고 갱신해 파이의 NAS 사용자(`horilab-pi`) 홈에 두면, 컨트롤러 파이가 받아 온다 (9의 처음 설정이 넣은 타이머). 도메인은 Route 53에 있고 레포에는 적지 않는다. NAS 쪽은 관리자 계정으로 한 번 한다.

1. Route 53: 파이마다 `<파이>.home.<도메인>` A 레코드에 그 파이의 집 랜 주소를 둔다. IAM 사용자(`horilab-nas-acme`)를 두고, 인라인 정책으로 그 영역의 `_acme-challenge.home.<도메인>` TXT만 바꾸게 하고(`route53:ChangeResourceRecordSets`에 `route53:ChangeResourceRecordSetsNormalizedRecordNames`와 `route53:ChangeResourceRecordSetsRecordTypes` 조건), 그 영역의 레코드 읽기(`ListResourceRecordSets`)와 바뀜 확인(`GetChange`)만 준다. 열쇠는 화면에 띄우지 않고 NAS의 설정 파일에만 둔다.
2. NAS 관리자 홈에 둔다:
   - `~/bin/lego`: [lego](https://github.com/go-acme/lego) 공식 배포의 linux_amd64 실행 파일. 지금은 v5.7.0이다 (배포의 checksums 파일과 SHA-256을 맞췄다). 판을 올릴 때는 나온 지 일주일 넘은 판을 쓴다.
   - `~/bin/tls-renew.sh`: 레포의 `tools/nas/tls-renew.sh` (권한 700).
   - `~/tls/lego.env` (`~/tls`는 700, 파일은 600): `AWS_ACCESS_KEY_ID`, `AWS_SECRET_ACCESS_KEY`, `AWS_REGION=us-east-1`, `AWS_HOSTED_ZONE_ID`, `TLS_NAME=home.<도메인>`.
3. 처음 받기: 시험 서버에서 먼저 `TLS_SERVER=letsencrypt-staging sh ~/bin/tls-renew.sh once`, 되면 `sh ~/bin/tls-renew.sh once`. 받은 것은 `/var/services/homes/horilab-pi/tls/home.pem`(열쇠와 인증서 사슬)에 놓인다. ACME 계정은 메일 없이 만든다.
4. 작업 스케줄러에 부팅 작업 "인증서 갱신"을 관리자 계정으로 둔다: `/bin/sh <관리자 홈>/bin/tls-renew.sh loop`. 하루에 한 번 갱신을 보고, 기록은 `~/tls/renew.log`에 남는다.
5. 파이에서 받아 왔는지는 `uv run tools/deploy.py status hori1`의 "인증서" 줄(끝나는 날)로 본다.

- lego의 계정과 인증서(`~/tls/lego/`)는 NAS에만 있다. 잃으면 3부터 다시 한다.
- 갱신이 늦어지거나 만료되면 컨트롤러가 살필 것에 올린다 (0048의 6).

## 11. 카메라 파이

카메라 파이(손목 D405의 hori2, 셀 카메라의 hori3)는 미리보기를 펜던트 화면에 HTTPS로 직접 내고, hori2는 PC로 가는 D405 원본도 낸다 ([0048](decisions/0048-pendant-screen.md)의 5, [0039](decisions/0039-camera-stream.md)). 같은 프로그램(`pi/camera/serve.py`, 유닛 `horilab-camera`)이 켤 때 꽂힌 카메라를 고른다. 파이에는 Ubuntu와 SSH 키, 비밀번호 없는 sudo, 로그인 사용자의 uv(`~/.local/bin/uv`)가 있어야 한다. 아래 `hori2`는 ssh에 주는 이름이다.

1. Route 53: 10의 1대로 `<파이>.home.<도메인>` A 레코드를 둔다 (화면이 그 이름으로 붙는다).
2. 처음 설정: `uv run tools/deploy.py camera hori2 --controller hori1`로 보고 `--yes`로 넣는다. 카메라 서비스 사용자와 유닛, 인증서를 받아 오는 타이머(컨트롤러 파이와 같다), 이름 알리기(avahi), 끄기 때 컨트롤러 파이가 이 파이를 끄는 열쇠를 넣고, 컨트롤러 파이에 이 파이의 호스트 키를 박는다 (파이마다 한 줄).
3. NAS 연결: `uv run tools/deploy.py login hori2` (9의 3과 같다). 닿으면 인증서를 바로 받아 온다.
4. 판 올리기: `uv run tools/deploy.py camera-deploy hori2 --yes`. 레포의 `pi/camera`와 그것이 쓰는 꾸러미를 `/opt/horilab/camera/releases/<날짜시각>-<커밋>/`에 풀고 uv로 환경을 만든 뒤(Python은 `/opt/horilab/camera/python`에 받는다), 서비스를 다시 띄운다. 카메라를 보는 화면이 있어도 바꾼다 (화면은 다시 붙는다).
5. 컨트롤러 파이: 파이의 설치 설정(`/var/lib/horilab/settings/installation.toml`)에 카메라를 적는다 (레포의 `data/installation.toml`의 `[[cameras]]`와 같은 꼴. 배포는 이 파일을 덮지 않는다). 끄기 때 끌 카메라 파이는 컨트롤러 유닛의 `--camera-off`가 정한다: 유닛을 고쳤으면 `setup hori1 --yes`로 넣고 팔이 꺼짐일 때 서비스를 다시 띄운다.

- 서비스의 로그는 `ssh hori2 journalctl -u horilab-camera`다. 인증서가 아직 없으면 생길 때까지 기다린다.
- PC에서 D405 원본을 볼 때(`tools/d405_view.py`)는 서비스가 늘 돌고 있으니 따로 띄울 것이 없다.
