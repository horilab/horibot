# 0007. 레포 구조: 패키지 경계와 폴더

- 상태: 채택
- 날짜: 2026-11-07

## 배경

- 이 레포는 로봇을 만든다: 부품 설계, 컨트롤러, 펜던트 화면, 시뮬레이션, 응용이 쓰는 모듈과 버스 패키지. 응용(첫 응용은 젠가, 다음은 팔레타이징)은 GitHub 조직 horilab의 응용 레포에 있고, horibot의 모듈과 Zenoh로 말한다 ([0040](0040-github-organization.md), [0046](0046-software-foundation.md)).
- 컨트롤러는 Rust로 짜서 로봇 옆 컨트롤러 파이(ARM, 리눅스)에서 돌린다. 개발할 때는 같은 컨트롤러가 PC에서도 돈다 (맨 서보 확인, 시뮬레이션). 카메라 파이에서는 카메라 프로그램(Python)이 돈다. PC(Windows, x86_64)에서는 설계, 시뮬레이션, 응용, 영상 처리가 돈다 ([0025](0025-controller-on-pi.md)).
- 파이에 올라가는 것은 무거운 의존성(build123d, OCP, MuJoCo) 없이 만들어져야 한다.
- 파이의 pyrealsense2는 설치가 특수하다. PyPI의 공식 ARM 휠은 Python 3.9/3.10/3.12용 Jetson 빌드이고, 파이 4에서 되는지는 확인되지 않았다. 이전 프로젝트에서 소스 빌드한 것은 Python 3.11용이다 (2026-11 조사).
- uv 워크스페이스는 잠금 파일 하나를 쓰고 멤버 하나만 골라 설치할 수 있다. requires-python은 모든 멤버의 교집합이고, 플랫폼 전용 로컬 휠을 쓰려면 그 파일을 레포에 커밋해야 한다.

## 검토한 대안

### Python 패키지 나누기

| 대안 | 장점 | 단점 |
|---|---|---|
| A. 패키지 하나 + 역할별 선택 설치(extras) | 가장 단순하다 | 경계가 관례에만 기댄다. 파이에 설치할 때 무거운 의존성을 따로 걸러야 한다 |
| B. PC용 uv 워크스페이스(역할별 패키지) + 파이 카메라 프로그램은 별도 uv 프로젝트 | 패키지마다 의존성이 분명해서 경계가 강제된다. 파이의 Python 버전과 pyrealsense2 설치 방법이 PC 쪽에 영향을 주지 않는다 | pyproject 파일이 여러 개다 |
| C. 파이 카메라까지 한 워크스페이스 | 잠금 파일이 하나다 | 파이 때문에 PC 쪽도 Python 3.11을 지원해야 하거나, ARM용 휠을 레포에 커밋해야 한다 |

### 맨 위 나누기와 이름

| 정할 것 | 대안 | 판단 |
|---|---|---|
| 맨 위 나누기 | 도는 기계별 (`pc/`, `pi/`) / 언어 도구별 (`crates/`는 Cargo, `packages/`는 uv, `pendant/`는 웹) | 언어 도구별. 같은 컨트롤러가 PC와 파이에서 돌아서 기계별로는 자리가 둘이 된다. Cargo, uv, 편집기 도구가 레포 뿌리에서 바로 돈다. 파이에만 올리는 설정과 프로그램은 `pi/`에 모은다 |
| 이름 | 처음 구조의 이름 (motor, control) / 하는 일의 이름 | 하는 일. motor와 control은 [0009](0009-control-architecture.md)의 "모터 프로세스"와 "상위 제어"에서 왔는데, 둘은 파이의 컨트롤러 하나가 됐다. motor 패키지에는 서보에 직접 명령하는 기준 구현과 컨트롤러를 거치는 클라이언트라는 반대 성격 둘이 들어가게 됐다 |

## 결정

Python은 B로 하고, 맨 위는 언어 도구별로 나눈다. 이름은 하는 일을 따른다.

```
horibot/
├── README.md, CLAUDE.md, .gitignore
├── Cargo.toml, rust-toolchain.toml   Rust 워크스페이스 (로봇 쪽 프로그램)
├── crates/
│   ├── servo/        서보 버스: 메모리 표, 동기 읽기·쓰기, EEPROM 절차, 가짜 서보 (0024), 시뮬레이션 버스 (0033)
│   ├── api/          명령·상태·이벤트·버스 메시지 타입. 정의의 원본 (0044, 0046)
│   ├── client/       컨트롤러 API(WSS)의 클라이언트와 명령 줄 도구(horibot-remote). 로봇 모듈, 통합 시험이 쓴다
│   ├── kinematics/   컨트롤러에서 떼어 낸 기구학 (정기구학, IK). 컨트롤러와 로봇 모듈이 같이 쓴다
│   ├── collision/    컨트롤러에서 떼어 낸 부딪힘 검사 (0041). 컨트롤러와 로봇 모듈이 같이 쓴다
│   ├── collision-reference/  얼린 옛 부딪힘 검사: 빠르게 고친 collision이 비트까지 같은 답을 내는지 견주는 시험과 예제만 쓴다
│   ├── robot-module/ 로봇 모듈: Zenoh와 컨트롤러 API를 잇는다. 명령 임대, 장면과 물체 검사 (0046)
│   ├── controller/   컨트롤러: 실행 루프, 안전 검사, 경로 계획(궤적, 0033), 조종권, API 서버(펜던트 화면, WSS), 기록, 서보 준비·맨 서보 확인 명령
│   └── bench/        파이에서 미리 재는 시험 프로그램: 교차 빌드 확인, 실행 루프 부하 시험 (0026)
├── schema/           crates/api에서 뽑은 정의 파일 (JSON Schema, 커밋한다)
├── pendant/          펜던트 화면 (pnpm 워크스페이스: packages/의 contract·panels·scene과 app/). 컨트롤러가 내보낸다 (0023, 0048의 9)
├── pyproject.toml, uv.lock, .python-version   Python 워크스페이스 (PC)
├── packages/
│   ├── design/       치수 값 → 부품·조립 → 출력 파일·URDF·MJCF·부품표 → 검사. 응용이 쓰는 설계 라이브러리 허용 목록, 팔 모델 입구, 모델 묶음 내기 (0040, 0046)
│   ├── servo/        서보 버스의 Python 기준 구현, 첫 연결 명령(찾기, 덤프, 통신 시간, ID 바꾸기). 첫 연결 명령을 Rust로 옮기면 지운다
│   ├── bus/          버스 패키지: Zenoh 키, 정의 파일에서 만든 타입, 로봇과 말할 때의 절차. 응용이 쓴다 (0046)
│   ├── sim/          시뮬레이션 서버 (MuJoCo). 컨트롤러가 서보 버스 자리에 TCP로 붙는다 (0033). 응용이 쓰는 시뮬레이션 입구 (0046)
│   ├── camera/       영상 메시지 형식, PC 쪽 수신. 의존성이 가벼워 파이에서도 쓴다. PC에서 영상을 나눠 주는 카메라 모듈 (0046)
│   └── camera-calibration/  카메라 캘리브레이션 모듈: 렌즈 값, 손-눈, 보드 찾기 (0023, 0046)
├── pi/
│   ├── controller/   컨트롤러 파이 설정: 처음 설정 스크립트, systemd 유닛, 부팅 인자 (0026)
│   └── camera/       카메라 파이 프로그램. 별도 uv 프로젝트, camera 패키지를 경로로 가져다 쓴다
├── params/           설계 값 (TOML)
├── data/             실측 값, 로봇 설정·캘리브레이션, 구매 데이터 (TOML), 부딪힘 검사의 형상 (collision/, 설계가 만든다, 0041), 펜던트 화면의 3D 모양 파일 (model/, 설계가 만든다, 0048의 5), 시험 순서 (scripts/, 0034)
├── docs/             (docs-local/은 git 제외)
├── tools/            레포 도구 (시험 기록 올리고 받기, 파이 배포). tools/nas/는 NAS에 두는 스크립트, tools/local/은 PC마다 받는 실행 파일과 로그인 설정 (git 제외)
├── tests/            패키지 경계와 레포 도구 검사
├── typings/          타입 정보가 없는 라이브러리의 형식 정보
└── build/, target/   생성물 (git 제외)
```

- 폴더는 첫 코드를 넣을 때 만든다. 지금 있는 것은 servo, controller, bench 크레이트, design, servo, sim, camera 패키지와 pi/controller, pi/camera, params, data, docs, tools, tests, typings다.
- 이름: Python 패키지의 import 이름은 `horibot_<폴더>`(`-`는 `_`로), Rust 크레이트 이름은 `horibot-<폴더>`다.
- 의존 방향:
  - design, servo, bus는 다른 horibot 패키지를 불러오지 않는다. camera는 bus만 불러온다: 카메라 파이의 미리보기 메시지는 crates/api에서 뽑은 bus의 타입이다 (2026-12-02, [0048](0048-pendant-screen.md)의 5).
  - sim은 camera만 불러온다 (흉내 낸 카메라 영상을 같은 형식으로 보낸다). design은 불러오지 않고 생성된 MJCF와 서보 사양(`params/servos.toml`)만 읽는다.
  - camera-calibration은 bus와 camera만 불러온다. 팔 자세와 영상은 로봇 모듈과 카메라 모듈에서 버스로 받는다.
  - 응용 레포의 실행 코드는 bus만 불러오고 모듈과는 Zenoh로 말한다. 설계 코드(물건과 지그, 자세 검토, 출력 판)는 design의 허용 목록만 부른다 ([0040](0040-github-organization.md)의 응용 레포가 받아 쓰는 것). 그래서 허용 목록 모듈(`parts/shapes`, `printcheck`, `slicing`, `guide`, 팔 모델 입구)은 로봇 부품 코드와 섞지 않고, 이름과 함수를 바꿀 때는 응용 레포도 같이 본다. 그 검사는 응용 레포의 구조 검사가 한다 ([0046](0046-software-foundation.md)의 4).
  - 서보에 직접 닿는 코드(시리얼 포트, 서보 SDK, servo 패키지)는 `crates/servo`와 Python 기준 구현(`packages/servo`)에만 있다. 모듈과 응용은 컨트롤러를 거친다.
  - 파이에서도 도는 servo, camera와 응용이 따로 설치해 쓸 bus, camera-calibration은 무거운 라이브러리를 불러오지 않는다.
  - 따로 설치되는 것(servo, camera, bus, camera-calibration)은 불러오는 것을 모두 자기 pyproject에 적는다. 한 환경에 다 깔린 PC에서는 빠진 의존성이 드러나지 않기 때문이다.
  - Rust: servo, api, kinematics는 다른 horibot 크레이트를 부르지 않는다. collision은 kinematics만, client는 api만 부른다. controller는 servo, api, kinematics, collision을 부른다 (시험에서는 client도 부른다: 서비스의 통합 시험이 로봇 모듈과 같은 클라이언트로 붙는다). robot-module은 api, client, kinematics, collision만 부르고 controller는 부르지 않는다: 컨트롤러 안쪽에 닿지 않고 같은 기구학과 부딪힘 검사를 쓴다 ([0046](0046-software-foundation.md)). 시험에서는 controller와 servo도 부른다: 버스 통합 시험이 컨트롤러 서비스를 시뮬레이션 서보로 프로세스 안에 띄운다 ([0050](0050-application-path.md)). collision-reference는 kinematics만 부르고, robot-module의 시험과 예제만 부른다. bench는 servo와 controller의 실시간 함수(rt)를 부른다 (실행 명령과 같은 코드로 잰다, [0026](0026-pi-runtime-deploy-records.md)). 시리얼 크레이트는 servo만 쓴다.
  - 펜던트 화면 ([0048](0048-pendant-screen.md)의 9): contract는 아무것도 부르지 않는다. panels는 react와 contract만, scene은 react, three, R3F, contract만 부른다. 연결, 상태 저장(zustand), drei는 app만 쓰고, 꾸러미는 app을 부르지 않는다.
- 경계는 문서에만 두지 않고 코드 검사로 막는다.
  - Python: `tests/test_structure.py`가 커밋 전 검사에서 위 규칙을 모두 본다. 규칙의 원본은 그 파일이고, 아직 없는 패키지(camera-calibration)와 크레이트(kinematics, collision, robot-module)의 규칙도 미리 들어 있다. 규칙이 없는 새 패키지는 테스트를 통과하지 못한다. 서보에 직접 닿는 import는 ruff(banned-api)가 편집기에서도 바로 표시한다.
  - Rust: 크레이트는 Cargo.toml에 적은 크레이트만 부를 수 있고, 크레이트 안의 경계(움직이는 명령은 joints만, [0024](0024-servo-bus.md))는 모듈 공개 범위로 컴파일러가 막는다. 크레이트 사이 방향과 시리얼 크레이트 자리는 같은 테스트가 `cargo metadata`로 본다.
  - 펜던트 화면: 같은 테스트가 꾸러미마다 `package.json`의 의존성을 허용 목록과 견주고, ESLint가 소스의 import가 제 `package.json`에 적힌 것만 쓰는지와 조각이 연결, 기억, `<Canvas>`를 쓰지 않는지 본다.
- 경로 계획(IK, 궤적)은 컨트롤러 안에 Rust로 둔다 ([0033](0033-planning-and-simulation.md)). 기구학과 부딪힘 검사는 로봇 모듈을 만들 때 크레이트(kinematics, collision)로 떼어 같이 쓴다 ([0046](0046-software-foundation.md)의 10).
- 응용과 응용에 딸린 값(블록·박스 규격, 자리)과 출력물은 응용 레포에 둔다 ([0040](0040-github-organization.md)). 젠가 설계 코드만 팔 모델 입구가 생길 때까지 이 레포의 design에 임시로 둔다 ([0046](0046-software-foundation.md)의 6). 무거운 의존성(AI 모델 등)은 응용 레포에만 들어온다.
- 파이 카메라 프로그램의 Python 버전과 pyrealsense2 설치 방법은 hori3에 26.04를 깔 때 실제로 시험해 정한다 (보는 순서는 [0026](0026-pi-runtime-deploy-records.md)의 1). 그 밖의 후보는 conda-forge의 librealsense와 서드파티 휠(dreamscale-pyrealsense2)이다. camera 패키지는 그 Python 버전에서도 돌아야 한다.
- 테스트 폴더 위치와 실행 방법은 기반 결정 7번에서 정한다.

## 근거

- 패키지 경계로 의존 방향이 강제돼서, 파이에 올라가는 것은 설계·시뮬레이션 패키지 없이 만들어진다.
- 서보에 직접 명령하는 코드가 servo에만 있으면 안전 검사를 거치지 않는 길이 생기지 않는다 ([0009](0009-control-architecture.md)). 응용이 쓰는 모듈과 버스 패키지를 servo와 따로 두는 것도 그래서다.
- 서보 버스를 컨트롤러와 다른 크레이트로 두면, 서보 버스만 가짜 서보로 시험하고 hori3의 부하 시험 프로그램도 같은 코드를 쓴다 ([0026](0026-pi-runtime-deploy-records.md)).
- 파이 카메라 프로그램을 별도 프로젝트로 두면 ARM, Python 3.11, 특수한 pyrealsense2가 PC 쪽 버전 선택을 묶지 않는다. 두 쪽이 많이 다르면 별도 프로젝트로 두라는 게 uv 문서의 권고이기도 하다.
- 메시지 형식은 한 곳에서 정한다. 영상은 보내는 쪽과 받는 쪽이 camera 패키지를 같이 쓴다. 컨트롤러 API와 버스 메시지는 `crates/api`의 Rust 타입이 원본이고, 정의 파일(`schema/`)에서 Python과 TypeScript 타입을 만든다 ([0044](0044-controller-structure.md)의 2).
- 값 파일(params/, data/)을 패키지 밖에 두면 코드를 고치지 않고 값을 바꿀 수 있고, 여러 패키지와 컨트롤러가 같은 파일을 읽는다.
- 이름과 자리는 코드가 거의 없을 때 바꾸는 비용이 가장 작다.

## 영향

- pyproject 파일은 루트, 패키지마다 하나, 카메라 파이 프로그램에 하나다.
- .gitignore에 `build/`를 더한다. Rust 워크스페이스를 만들 때 `target/`을 더한다.
- 컨트롤러는 PC에서 파이용으로 교차 컴파일해 올린다 ([0026](0026-pi-runtime-deploy-records.md)).
