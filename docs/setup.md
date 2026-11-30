# 새 PC 준비

Windows PC에서 이 레포로 작업을 시작하는 순서다. 고른 도구와 이유는 [0008](decisions/0008-environment-and-packages.md)과 [software.md](software.md#개발-환경)에 있다.

## 1. 프로그램 설치

PowerShell에서:

```powershell
winget install --id Git.Git -e
winget install --id astral-sh.uv -e
winget install --id Microsoft.VisualStudioCode -e
```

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
```

- 작업 폴더 아래 `horilab/`에 레포 이름대로 받는다. 응용 레포도 그 옆에 받는다 ([0040](decisions/0040-github-organization.md)).
- 커밋 작성자는 기존 커밋과 같게, 이 레포에만 설정한다 (`--global` 아님).
- `uv sync`가 Python 3.12와 모든 패키지를 `.venv`에 맞춘다. VS Code는 이 `.venv`를 인터프리터로 쓴다 (`.vscode/settings.json`).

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

git에서 뺀 시험 기록은 구글 드라이브로 넘긴다 ([0022](decisions/0022-records-and-sync.md)). PC마다 한 번 로그인한다.

```powershell
uv run tools/sync.py login --client <앱 파일>
```

- 앱 파일은 구글 클라우드에서 만든 OAuth 클라이언트(데스크톱 앱)의 JSON이다. 다른 PC에서 쓴 파일을 옮겨 오거나, 같은 프로젝트에서 클라이언트를 하나 더 만들어 받는다.
- 처음 쓸 때 rclone을 `tools/local/`에 받는다. PC에 설치하지 않는다.
- 브라우저가 열리면 데이터를 둘 구글 계정으로 로그인하고 허용한다. 직접 만든 앱이라 "확인되지 않은 앱" 경고가 나오면 고급 → 이동을 누른다.
- 로그인이 풀리면(권한을 끊었거나 오래 쓰지 않았을 때) `--client` 없이 `login`만 다시 한다.

구글 앱이 아직 없으면 데이터를 둘 계정으로 구글 클라우드 콘솔에서 한 번 만든다 ([rclone 문서](https://rclone.org/drive/#making-your-own-client-id)).

1. 새 프로젝트를 만들고 Google Drive API를 사용 설정한다.
2. Google 인증 플랫폼을 시작한다. 대상은 외부다.
3. 데이터 액세스에 범위 세 개를 넣는다: `https://www.googleapis.com/auth/docs`, `https://www.googleapis.com/auth/drive`, `https://www.googleapis.com/auth/drive.metadata.readonly`.
4. 대상에서 자기 계정을 테스트 사용자로 넣는다.
5. 클라이언트에서 데스크톱 앱 유형으로 만들고, 만들 때 나오는 창에서 JSON을 받는다.
6. 브랜딩에 홈페이지와 개인정보처리방침 주소를 넣고, 그 도메인을 승인된 도메인에 넣는다. 게시하려면 둘 다 있어야 한다. GitHub Pages 같은 무료 페이지면 된다.
7. 대상에서 앱을 게시한다. 테스트 상태로 두면 로그인이 7일마다 풀린다.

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

## 9. 컨트롤러 파이

컨트롤러 파이(hori1)는 PC의 배포 명령으로 처음 설정하고, 판을 올린다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 4, 5). 파이에는 Ubuntu와 SSH 키, 비밀번호 없는 sudo가 들어 있어야 한다 (OS를 깔 때 넣었다). 서보 전원은 없어도 된다. 아래 `hori1`은 ssh에 주는 이름이다 (`사용자@192.168.0.101`도 된다). 처음 설정이 파이 이름을 집 랜에 알려서(mDNS), 명령 줄 도구와 펜던트는 `hori1.local`로 붙는다 (`ws://hori1.local:5700/api`). 윈도우에서 이 이름으로 붙는 데 20초쯤 걸리다 실패하면 공유기의 DNS를 본다 ([0026](decisions/0026-pi-runtime-deploy-records.md)의 4).

1. 처음 설정: `uv run tools/deploy.py setup hori1`로 지금 상태를 보고("할 것"), `--yes`를 붙여 넣는다. 여러 번 돌려도 같다. 컨트롤러 서비스의 유닛과 서비스 사용자, 설치 설정(`/var/lib/horilab/settings/installation.toml`, 없을 때만 처음 값)도 이때 넣는다 ([0047](decisions/0047-controller-service.md)의 8).
2. 파이를 다시 켠다 (`ssh hori1 sudo reboot`). 부팅 인자와 그룹이 이때 걸린다.
3. 드라이브 로그인: `uv run tools/deploy.py login hori1`. PC의 브라우저가 열리면 데이터를 둘 구글 계정으로 로그인한다 (이 PC가 먼저 `tools/sync.py login`을 해 둬야 한다, 7). 파이마다 한 번이다.
4. `uv run tools/deploy.py setup hori1`을 다시 돌려 "할 것"이 없는지 본다.
5. 판 올리기: `uv run tools/deploy.py deploy hori1 --yes`. 컨트롤러를 파이용으로 빌드해 실행 파일, `data/robot.toml`, `data/scripts/`를 올리고, 새 판의 자가 점검을 보인다. 컨트롤러 서비스가 돌고 있으면 꺼짐일 때만 멈췄다가 새 판으로 다시 띄운다. 되돌리기는 `rollback hori1 --yes`, 상태는 `status hori1`이다.
6. 컨트롤러 서비스는 켤 때마다 뜬다. 처음에는 `uv run tools/deploy.py start hori1`로 띄운다. 로그는 `ssh hori1 journalctl -u horilab-controller`다.

파이에서 서보 포트를 쓰는 명령(`run`, `zero`, `apply`, `check`, `timing`)은 서비스를 멈춘 뒤 돌린다: 팔이 꺼짐(쉬는 자세, 토크 꺼짐)일 때 `uv run tools/deploy.py stop hori1`, 끝나면 `start hori1`이다. 판 폴더에서, 어댑터는 고정 경로로, 기록은 기록 폴더로 준다. Enter로 멈추는 명령은 `ssh -t`로 사용자가 보는 창에서 띄운다:

```sh
ssh -t hori1 'cd /opt/horilab/current && ./horibot-controller run --script data/scripts/<순서>.toml --port /dev/serial/by-id/<어댑터> --records /var/lib/horilab/records'
```

- 어댑터 경로는 `./horibot-controller ports`나 `selfcheck`가 보인다.
- 기록은 파이의 타이머가 드라이브로 올린다 (몇 분마다, 2분 넘게 안 바뀐 파일). 서비스로 끄면 끄기 전에 남은 기록을 2분까지 올린다. 바로 올리려면 `ssh hori1 sudo systemctl start horilab-upload.service`, PC에서 받을 때는 `uv run tools/sync.py pull`이다.
- 커널을 올린 뒤에는 `setup hori1`을 다시 돌려 부팅 인자가 남았는지 본다. 실행 명령도 빠진 것을 "알림"으로 보인다.
