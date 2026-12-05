# 0051. 구조 지도: 자료는 레포마다 두고, architecture 레포가 모아 그려 올린다

- 상태: 채택
- 날짜: 2026-12-05

## 배경

- 이 결정은 horibot과 jenga(그리고 나중의 응용 레포)가 같이 따른다. 문서는 여기 한 곳에만 두고, 다른 레포는 이 문서를 링크한다.
- 구조 지도는 기기와 네트워크, 기기마다 도는 프로그램, 코드, 데이터 흐름을 한 장에 두고 확대해 보는 페이지다 (2026-12-01). 원본은 horibot의 `docs/architecture-map.html`이고, claude.ai 아티팩트로 올려 둔다.
  - 상자마다 좌표를 손으로 놓은 한 파일(108 KB)이다.
  - 젠가 부분도 이 horibot 파일에 젠가 결정을 옮겨 적는다.
  - 고칠 때마다 세션이 아티팩트를 손으로 다시 올린다. 올리지 못하고 넘어간 적이 있다 (status.md의 "집에서 다시 올린다").
- 레포는 로봇(horibot)과 응용(jenga, 나중에 palletizing)으로 나뉘었다 (horibot [0040](0040-github-organization.md)). 이 결정을 내릴 때는 세션도 레포마다 따로였다. 2026-12-06부터는 jenga 세션 하나가 두 레포를 고치고, 커밋은 레포마다 한다 ([jenga CLAUDE.md](https://github.com/horilab/jenga/blob/main/CLAUDE.md)의 "두 레포를 한 세션에서"). 아래 결정은 세션 나눔이 아니라 자료를 코드와 같은 커밋에서 고치는 것에 기대어 그대로다.
- 바라는 것 (사용자, 2026-12-05):
  - 한 장에 다 들어와야 한다.
  - horibot도 젠가 응용도 자세히 볼 수 있어야 한다.
- 지금 방식으로는 젠가를 horibot만큼 자세히 넣지 못한다. 상자가 몇 배로 늘어 손 좌표로는 버티지 못하고, 다른 레포에 옮겨 적은 젠가 부분은 늦거나 틀린다.

## 검토한 대안

| 갈래 | 대안 | 장점 | 단점 |
|---|---|---|---|
| 자료를 누가 갖나 | 지금처럼 horibot의 한 파일 | 할 일이 없다 | 젠가를 다른 레포에 옮겨 적는다. 손 좌표 |
| | 그리는 레포에 다 모은다 | 한 곳에 있다 | 코드와 다른 레포라 코드를 바꾸는 커밋에서 같이 고쳐지지 않아 낡는다 |
| | **레포마다 자기 자료** | 코드나 결정을 바꾸는 같은 커밋에서 같이 고친다 | 자료의 꼴을 레포 셋이 같이 지켜야 한다 |
| 그림을 어디서 그리나 | horibot 안 | 레포가 늘지 않는다 | 로봇 쪽이 응용의 자료를 읽는다. 다음 응용도 horibot에 매인다 |
| | **새 레포** | 어느 쪽 것도 아닌 자리라, 응용이 늘어도 자리가 그대로다 | 레포가 하나 는다 (그리는 코드를 고칠 때만 바뀐다) |
| 새 레포의 이름 | **`architecture`** | 무엇이 든 레포인지 바로 읽힌다 | 주소가 조직 한 칸 아래(`horilab.github.io/architecture`)다 |
| | `horilab.github.io` | 주소가 조직 바로 밑이다 | 레포 이름이 뜻이 아니라 주소다 (GitHub이 정한 꼴) |
| | `map` | 짧다 | 로봇 분야에서 map은 주행 지도로 읽힌다 |
| | `landscape` | 한눈에 보는 큰 그림이라는 뜻이다 (CNCF가 업계를 한 장에 놓은 큰 지도 `cncf/landscape`) | 무엇이 든 레포인지 덜 바로 읽힌다 |
| | `atlas` | 지도책이라는 뜻이다 | 로봇 분야에서 보스턴 다이내믹스 로봇의 이름이다 |
| | `website`에 자기 도메인 (큰 프로젝트의 꼴) | 주소가 깔끔하다 | 가진 도메인에 집 주소 알리기가 걸려 있어 공개하지 않는다 |
| 그리는 법 | **지금 화면을 옮겨 쓴다** | 확대 단계, 누르면 나오는 설명, 흐름 따라가기, 상태 표시가 이미 있다 | 그리는 코드를 우리가 지킨다 |
| | D2 같은 글 → 그림 도구 | 배치가 자동이다 | 정적 그림이라 누르기, 흐름, 단계 확대를 잃는다 |
| | Structurizr (C4 모델) | 단계별 구조 그림의 표준이다 | 단계마다 따로 된 그림이라 한 장이 아니다 |
| 배치 | 상자마다 손 좌표 (지금) | 보기 좋게 맞춘다 | 상자가 늘면 버티지 못한다 |
| | 다 자동 (ELK 같은 배치 라이브러리) | 손이 가지 않는다 | 자료가 바뀔 때마다 자리가 움직여 지도처럼 익숙해지지 않는다 |
| | **큰 자리는 고정, 틀 안은 자동으로 쌓기** | 구역과 기기 자리는 그대로이고, 상자가 늘어도 손이 가지 않는다 | 틀이 넘치면 배치 파일에서 틀을 키운다 |
| 올리는 곳 | claude.ai 아티팩트 (지금) | 비공개다 | 세션이 손으로 올려야 하고, 자동으로 올릴 길이 없다 |
| | **GitHub Pages** | 무료 조직의 공개 레포에서 쓸 수 있다 ([Pages 한도](https://docs.github.com/en/pages/getting-started-with-github-pages/github-pages-limits)). GitHub 작업의 기본 실행기는 공개 레포에서 무료이고 한도가 없다 ([작업 요금](https://docs.github.com/en/billing/concepts/product-billing/github-actions)). 푸시를 따라 자동으로 올린다 | 누구나 본다 (아래 7). 사이트는 1 GB까지, 전송은 한 달 100 GB의 느슨한 한도다 |
| 다시 그리는 때 | architecture 레포가 정해진 시각마다 | 열쇠가 필요 없다 | 공개 레포에 60일 동안 활동이 없으면 정해진 실행이 저절로 꺼진다 ([작업을 부르는 일](https://docs.github.com/en/actions/reference/workflows-and-actions/events-that-trigger-workflows)). 이 레포는 거의 바뀌지 않아 꺼진다 |
| | **두 레포에 푸시하면 architecture 레포를 부른다** | 바로 그리고, 꺼지지 않는다 | 다른 레포를 부를 열쇠가 든다. 작업이 저절로 받는 열쇠(`GITHUB_TOKEN`)는 제 레포만 다룬다 ([GitHub App으로 부르기](https://docs.github.com/en/apps/creating-github-apps/authenticating-with-a-github-app/making-authenticated-api-requests-with-a-github-app-in-a-github-actions-workflow)) |
| | 고친 세션이 손으로 그려 올린다 | 장치가 없다 | 잊는다 (지금의 문제) |
| 부르는 열쇠 | 개인 접근 열쇠 (fine-grained) | 만들기 쉽다 | 사용자 계정에 묶인다. 조직이 열쇠의 수명을 정할 수 있고, 기한을 두면 때마다 갈아야 한다. 기한 없는 열쇠는 오래 살아 있다 ([열쇠 정책](https://docs.github.com/en/organizations/managing-programmatic-access-to-your-organization/setting-a-personal-access-token-policy-for-your-organization)) |
| | **조직의 GitHub App** | 기한이 없고, 실행마다 짧게 사는 열쇠를 받는다. 사람 계정에 묶이지 않는다. GitHub 문서가 다른 레포를 다룰 때 드는 길이다 | 처음에 앱을 만들어 설치하는 일이 한 번 든다 (사용자가 웹 화면에서) |
| 자료의 꼴 | **TOML** | 레포의 설정 파일과 같은 꼴이고, 주석을 단다. Python과 Rust가 바로 읽는다 | 깊이 겹친 목록이 길어진다 |
| | YAML | 겹친 목록이 짧다 | 들여쓰기 실수가 잦다. 레포에 없는 꼴이다 |
| | JSON | 어디서나 읽는다 | 주석이 없다 |

## 결정

1. **보이는 것**은 지금 지도와 같다: 기기와 네트워크, 기기마다 도는 프로그램, 코드, 데이터 흐름, 흐름 따라가기. 한 장이고, 확대하면 속(파일, 메시지)까지 보인다. horibot과 응용(jenga, 나중에 palletizing)을 같은 깊이로 그린다.
2. **자료는 레포마다** `docs/architecture.toml`에 둔다.
   - 자기 결정이나 코드를 바꾸는 커밋에서 같이 고친다. 레포의 자료는 그 레포의 커밋에서만 고친다.
   - 코드에서 뽑을 수 있는 것은 적지 않는다: horibot의 버스 메시지 목록(`schema/horibot-bus.json`), 결정 문서의 제목, 코드 폴더. 응용의 자료에는 받는 메시지의 이름만 적는다.
   - 사람이 적는 것: 무엇이 어디서 돌고, 무엇과 이어지고, 어디까지 됐나(있음, 일부 있음, 만드는 중, 다음 차례, 정함·아직 없음)와 누르면 나오는 설명 글.
   - 기기(PC, 파이, NAS, 공유기, 폰)와 구역은 모두가 같이 쓰는 땅이라 architecture 레포의 배치 파일이 갖는다. 레포의 자료는 "이 프로그램은 hori1에서 돈다"처럼 기기 이름으로 가리킨다.
3. **architecture 레포** (`github.com/horilab/architecture`)에는 자료의 꼴(JSON Schema), 배치 파일, 그리는 코드(지금 화면을 옮긴 것), 모아 그리는 도구, Pages 올리기를 둔다.
   - 지도 주소는 `https://horilab.github.io/architecture/`다 (프로젝트 사이트의 꼴 `<조직>.github.io/<레포>`, [Pages란](https://docs.github.com/en/pages/getting-started-with-github-pages/what-is-github-pages)).
   - PC에서는 다른 레포 옆 `horilab/architecture`에 받는다 ([0040](0040-github-organization.md)의 꼴).
4. **그리기**
   - 구역과 기기 틀은 배치 파일대로 고정한다. 틀 안의 프로그램 상자와 코드 폴더 줄은 자동으로 쌓는다.
   - 틀이 넘치면 그리기가 실패하고, 어느 틀을 얼마나 키울지 알린다.
   - 확대 단계 셋(전체 → 기기와 프로그램 → 속), 누르면 나오는 설명, 흐름 따라가기는 지금 그대로 둔다.
5. **다시 그려 올리기**
   - horibot이나 jenga의 main에 `docs/architecture.toml`이나 뽑는 원본(버스 정의 등)이 바뀐 푸시가 오면, 그 레포의 작은 GitHub 작업이 architecture 레포의 그리기를 부른다.
   - architecture 레포는 두 레포의 지금 main을 받아 그려 Pages에 올린다. 손으로 부르는 단추도 둔다.
   - 두 레포의 첫 GitHub 작업이다 (지금 검사는 PC에서만 돈다). 부르기만 하고 다른 일은 하지 않는다. 두 레포의 작업 파일은 같은 글로 둔다.
   - 열쇠: 조직 소유의 GitHub App을 하나 두고, architecture 레포에만 설치해 작업 부르기 권한(Actions 쓰기)만 준다. 코드를 올리는 권한(Contents 쓰기)이 드는 `repository_dispatch` 대신, 작업만 부르는 `workflow_dispatch`를 쓴다 ([열쇠마다 드는 권한](https://docs.github.com/en/rest/authentication/permissions-required-for-fine-grained-personal-access-tokens)). 두 레포의 작업은 실행마다 그 앱으로 짧은 열쇠를 받아(`actions/create-github-app-token`) 부른다.
   - 앱은 사용자가 웹 화면에서 만들고, 앱의 ID와 개인 키를 두 레포의 비밀에 넣는 일은 Claude가 `gh`로 한다 (키 값은 보이지 않게).
6. **어긋남 검사**
   - 레포마다 시험(pytest)이 본다: 자기 자료가 꼴에 맞는지, 적은 코드 폴더·문서·버스 메시지가 실제로 있는지.
   - 모아 그릴 때 응용이 받는다고 적은 메시지를 horibot이 내지 않으면, 그 선을 빨갛게 그리고 그리기 기록에 남긴다.
   - 꼴이 틀린 자료는 그리지 않고 그 레포의 지난 그림을 둔다.
7. **공개 지도에 넣지 않는 것**
   - IP, MAC, 도메인, 계정 이름, 열쇠 (지금 레포 규칙 그대로)
   - 기기 모델 이름 (NAS, 공유기). 주소를 알게 된 사람이 알려진 약점을 고르는 데 쓸 수 있다.
   - 짜임(밖 → 출입구 → 컨트롤러, 여는 포트)은 넣는다. 집을 지키는 것은 설정이지 숨기기가 아니고, 이미 공개 레포에 있던 내용이다.
8. **옮기는 순서**
   1. 이 결정을 승인받는다.
   2. 확인하지 않은 기억을 확인한다: Pages와 GitHub 작업이 공개 레포에서 무료인지, 정해진 실행이 꺼지는 규칙, 다른 레포를 부르는 열쇠에 드는 권한과 기한, Pages 주소의 꼴. 조사는 허락을 받은 뒤에 한다.
   3. architecture 레포를 만들고 Pages를 켠다 (사용자 확인 뒤).
   4. 지금 지도에서 꼴, 배치 파일, horibot 자료를 뽑고 그리는 코드를 옮긴다.
      - 젠가 자료는 지금 지도의 젠가 부분을 첫 판으로 만들어 jenga 레포에 따로 커밋한다.
      - PC에서 미리 보고 지금 지도와 나란히 견준다.
   5. horibot의 자료 시험과 부르기 작업, architecture 레포의 그리기 작업을 만든다.
   6. 젠가 자료를 자세히 채우고, 젠가의 자료 시험과 부르기 작업(horibot 것과 같은 글)을 더한다.
   7. Pages 지도에 두 레포가 다 그려지면 마무리한다.
      - horibot의 `docs/architecture-map.html`을 지우고, 그 자리를 Pages 주소로 바꾼다.
      - 아티팩트 "구조 지도"를 내린다 (사용자 확인 뒤).
      - 두 레포의 CLAUDE.md에 아래 9의 규칙을 넣고, README와 status.md의 구조 지도 줄을 고친다.
   - 옮기기 전까지: 젠가 쪽에서 바뀐 것도 horibot의 `docs/architecture-map.html`에 고쳐 다시 올린다.
9. **레포마다 같이 지킬 규칙** (각 레포의 CLAUDE.md에 같은 글로 넣는다):
   - 구조 지도의 이 레포 몫은 `docs/architecture.toml`이다 ([horibot 0051](https://github.com/horilab/horibot/blob/main/docs/decisions/0051-architecture-map.md)). 기기·프로그램·연결·상태를 바꾸는 결정이나 코드는 같은 커밋에서 이 파일을 고친다. 다른 레포의 자료는 그 레포의 커밋에서 고친다.
   - 지도는 손으로 올리지 않는다. main에 푸시하면 architecture 레포(`horilab/architecture`)가 다시 그려 Pages에 올린다.
   - 자료의 꼴, 기기 자리, 그리는 코드를 바꾸는 일은 architecture 레포에서, 사용자 확인 뒤에 한다.
   - 공개 지도에는 IP, MAC, 도메인, 계정 이름, 열쇠, 기기 모델 이름을 넣지 않는다.
10. **나중의 응용 레포**도 8의 6과 같은 일을 하고 9의 규칙을 넣는다.

## 근거

- 레포마다 자료: 자료가 코드 옆에 있어야 같은 커밋에서 같이 고쳐져 낡지 않고, 다른 레포의 결정을 옮겨 적지 않는다. 레포마다 자기 설명 파일을 두고 한 곳이 모아 보이는 것은 여러 레포를 둔 곳에서 흔한 방식이다 (예: Spotify의 Backstage. 기억이고 원문은 확인하지 않았다).
- 새 레포: 로봇 쪽이 응용을 모르게 나눈 경계([0040](0040-github-organization.md), [0046](0046-software-foundation.md))를 지도에서도 지킨다. 응용이 늘어도 지도의 자리는 그대로다.
- 이름 `architecture`: 조직 페이지에서 horibot, jenga, palletizing 옆에 놓여도 무엇이 든 레포인지 바로 읽힌다. 레포 이름을 바꾸면 레포 주소와 git은 새 이름으로 넘어가지만, Pages 주소는 넘어가지 않는다 ([레포 이름 바꾸기](https://docs.github.com/en/repositories/creating-and-managing-repositories/renaming-a-repository)). 그래서 이름은 처음에 굳히고, 바꾸게 되면 지도 주소를 적은 곳을 같이 고친다.
- 고정 자리와 자동 쌓기: 지도는 자리가 익숙해야 한눈에 읽힌다. 자동으로 하는 것은 상자가 늘어나는 것뿐이다.
- Pages와 부르기: 사람이 다시 올리기를 기억하지 않아도 지도가 늘 main과 같다. 정해진 시각에 그리는 길은 60일 규칙으로 저절로 꺼져 버렸다.
- GitHub App: 열쇠를 갈 날짜를 챙길 일이 없고, 앱이 가진 권한은 architecture 레포의 작업 부르기 하나뿐이라 새어도 할 수 있는 일이 작다.
- 바깥 사실은 GitHub 문서를 검색해, 검색 결과에 인용된 원문 문장으로 확인했다 (2026-12-05).
- 공개: 공격에 필요한 집 주소(공인 IP, 도메인)는 레포 규칙으로 이미 빠져 있다. 인증서도 와일드카드라 공개 인증서 기록에 기기 이름이 남지 않는다 ([0048](0048-pendant-screen.md)). 모델 이름은 보일 까닭이 없어 뺀다.

## 영향

- horibot: `docs/architecture.toml`과 그 시험이 생기고, `docs/architecture-map.html`은 옮긴 뒤 지운다. CLAUDE.md의 "구조 지도를 고쳐 같은 주소에 다시 올린다"는 9의 규칙으로 바뀐다. 올려 두는 페이지 둘(구조 지도, 작업 안내) 가운데 구조 지도는 Pages 주소가 된다.
- jenga: `docs/architecture.toml`, 그 시험, 부르기 작업, CLAUDE.md 규칙이 생긴다. 이 결정은 jenga 문서에 옮기지 않고 링크한다.
- 두 레포에 첫 GitHub 작업(architecture 레포 부르기)과 비밀 둘(앱의 ID와 개인 키)이 생긴다. 조직에 GitHub App 하나가 생긴다.
