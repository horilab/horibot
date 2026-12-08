# 소프트웨어

결정 기록: 값의 형식과 생성 흐름 [0006](decisions/0006-data-and-pipeline.md), 레포 구조 [0007](decisions/0007-repo-structure.md), 개발 환경과 패키지 [0008](decisions/0008-environment-and-packages.md), 제어 구조 [0009](decisions/0009-control-architecture.md), 시험 기록과 데이터 넘기기 [0022](decisions/0022-records-and-sync.md), 로봇 컨트롤러와 응용의 경계 [0023](decisions/0023-robot-controller.md), 서보 버스 [0024](decisions/0024-servo-bus.md), 컨트롤러 자리와 하드웨어 연결 [0025](decisions/0025-controller-on-pi.md), 파이의 실행 환경·배포·기록 [0026](decisions/0026-pi-runtime-deploy-records.md), 실행 루프 [0032](decisions/0032-run-loop.md), 경로 계획과 시뮬레이션 [0033](decisions/0033-planning-and-simulation.md), 영점 명령과 시험 순서 실행 [0034](decisions/0034-first-power-tools.md), 컨트롤러 구조의 빈 곳 [0044](decisions/0044-controller-structure.md), horibot과 응용 레포의 소프트웨어 바탕 [0046](decisions/0046-software-foundation.md).

## 하나의 치수 값에서 모든 결과물을

```
치수 값 (링크 길이, 서보 종류, 베어링, 손목 구조 …)
   │  build123d 코드
   ├─▶ 부품 STL/3MF → 출력 → 실물 조립
   ├─▶ 조립 화면 (최종 모습 확인, 관절 움직여 보기)
   ├─▶ URDF / MuJoCo MJCF → 시뮬레이션
   ├─▶ 부품표 (베어링, 볼트, 너트 종류와 개수)
   └─▶ 관절별 토크·오차 계산
```

- 값 파일은 TOML이고 네 종류(설계 값, 실측 값, 로봇 설정·캘리브레이션, 구매 데이터)로 나눈다. 파일의 단위는 mm와 도이고 키 이름에 단위를 붙인다. 코드 안에서는 SI(m, rad)다.
- 지금 있는 값 파일은 `params/arm.toml`(팔의 치수, 관절 범위, 관절마다 서보), `params/servos.toml`(서보 명목 사양), `data/measured.toml`(실측 값)이다. `horibot_design.values`가 읽어서 검사하고 로봇 기술(SI)로 바꾼다. 모르는 키가 있으면(단위를 빠뜨린 키 이름 등) 읽을 때 실패한다. 구매 데이터는 `data/purchases.toml`이고, `uv run python -m horibot_design.bom`이 [bom.md](bom.md)를 만든다. 로봇 설정은 `data/robot.toml`이고 컨트롤러만 읽는다 ([0024](decisions/0024-servo-bus.md)). 놓는 자리와 도구가 바뀔 때 바뀌는 값은 설치 설정(`data/installation.toml`이 처음 값)이다 ([0047](decisions/0047-controller-service.md)의 7). 설계와 맞는지는 `tests/test_robot_settings.py`가 본다.
- 설계 값은 명목값이고 잰 값으로 덮어쓰지 않는다. 출력할 때마다 같은 차이는 부품 형상으로 보정하고, 로봇마다 다른 차이(영점 등)는 로봇 설정에 두고 실물을 움직일 때만 적용하고, 처짐·백래시 같은 움직임 차이는 시뮬레이션 파라미터로 맞춘다. 표는 [0006](decisions/0006-data-and-pipeline.md)에 있다.
- 무게는 출력 전에는 출력 설정(벽 두께, 채움 비율)으로 근사하고, 출력한 뒤에는 저울로 잰 값을 쓴다. 부피에 필라멘트 밀도를 그냥 곱하면 속이 꽉 찬 것으로 계산돼 실제보다 무겁게 나온다. 서보와 베어링 무게를 더해 URDF와 MJCF의 inertial에 넣는다.
- 축은 정확히 직교하거나 평행하게 만든다. 그래서 모델을 만드는 과정의 오차(CAD에서 URDF를 뽑을 때 생기는 오차)는 없어진다. 하지만 출력과 조립 오차는 남으므로 캘리브레이션은 여전히 필요하다. 마스터링 핀으로 영점을 물리적으로 정해서 캘리브레이션할 변수를 줄인다.
- URDF와 MJCF는 같은 로봇 기술에서 따로 작성하고, 둘과 설계 값에서 직접 계산한 FK를 서로 대조하는 테스트를 둔다.
- 부품표: 설계에 필요한 수량은 치수 값에서 자동으로 뽑는다. 주문 상태, 가격, 예산처럼 코드로 알 수 없는 것은 data/의 구매 데이터로 관리하고, 사람이 보는 docs/bom.md는 스크립트가 만든다 ([0002](decisions/0002-docs-system.md)).
- 생성물은 build/에 만들고 git에 넣지 않는다. docs/bom.md만 예외다.

## 레포 구조

맨 위는 언어 도구별로 나눈다: Rust 크레이트는 `crates/`, Python 패키지는 `packages/`, 펜던트 화면은 `pendant/`, 파이에 올리는 것은 `pi/`다. 응용은 응용 레포에 있다 ([0040](decisions/0040-github-organization.md)). 폴더 구조, 지금 있는 폴더, 이름, 의존 방향은 [0007](decisions/0007-repo-structure.md)에 있다. 의존 방향은 문서에만 두지 않고 테스트(`tests/test_structure.py`)와 ruff로 막는다.

## 설계 도구

- **build123d**: Python 코드 CAD다. FreeCAD와 같은 OpenCascade 커널이라 원하는 모서리만 골라 필렛할 수 있고, STEP/STL/3MF로 내보낼 수 있고, 조인트로 조립할 수 있다.
- **OCP CAD Viewer**: VS Code 확장이다. 코드를 실행하면 VS Code 안에 3D로 보여 준다.
- **bd_warehouse**: 나사, 너트, 베어링 같은 표준 부품 라이브러리다. 너트 홈을 내는 구멍도 있다 ([0003](decisions/0003-fastening-nut-traps.md)).

## 시뮬레이션 (MuJoCo)

- 지금 MJCF는 새 관절의 골격에 막대 모양을 두고, 링크마다 팔 검토 모델의 무게를 단 모델이다. 평행 그리퍼는 피니언 관절 하나로만 있다 (`horibot_design.mjcf`, [0033](decisions/0033-planning-and-simulation.md)). 아래의 충돌 형상과 보이는 메시는 아직 없다.
- MJCF를 같은 치수 값에서 MuJoCo의 MjSpec으로 만든다. 그리퍼는 따로 만들어 플랜지 사이트에 붙인다.
- 충돌 형상은 치수 값에서 만든 기본 도형(상자, 원기둥, 캡슐)이고, 튀어나온 볼트 머리까지 부품을 다 감싸는 크기로 만든다. CAD 부품이 그 안에 들어가는지 테스트로 확인한다. 보이는 모양만 CAD 메시를 쓴다.
- 출력하기 전에 시뮬레이션에서 움직여 보고 작업 범위, IK, 특이점, 충돌을 확인한다. 이전 프로젝트의 손목 문제 같은 걸 만들기 전에 잡으려는 것이다.
- 박스 쌓기도 MuJoCo에서 먼저 돌려 본다. 쌓는 순서와 패턴, 쌓은 박스가 무너지지 않는지를 실물 전에 확인한다.
- 백래시와 처짐은 MuJoCo에 기본으로 나오지 않는다. 실물에서 잰 값(서보 강성, 백래시, 처짐)으로 시뮬레이션 파라미터를 맞춘다.

## 제어 구조

```
[응용 모듈: 게임, 인식, 정책 …]                    PC, 응용 레포
     │  Zenoh (PC 안)
[로봇 모듈 (Rust)]  명령 임대, 장면(바깥 물체)과 물체 검사      PC, horibot
     │  이동 명령 ↓  ↑ 상태, 이벤트 (컨트롤러 API, WSS)
[컨트롤러 (Rust)]                                          컨트롤러 파이
 ├─ API 서버, 조종권, 펜던트 화면
 ├─ 경로 계획: IK, 블렌드, 시간 매기기, 조그
 │     │  관절 궤적, 정지, 토크 켜기·끄기 ↓  ↑ 관절 위치, 부하, 온도, 전압, 오류
 └─ 실행 루프 + 안전 검사
       └─ 서보 버스 자리 ─┬─ 실물: Feetech 버스 → 서보
                          └─ 시뮬레이션: MuJoCo 시뮬레이션 서버 (PC, TCP)
```

- 응용은 로봇 모듈을 거쳐 이동 명령을 보내고, 컨트롤러가 IK와 블렌드로 관절 궤적을 만들어 실행 루프가 일정한 주기로 실행한다. 응용은 상대가 시뮬레이션인지 실물인지 모른다. 경계, API, 조종권, 펜던트는 [0023](decisions/0023-robot-controller.md), 실행 루프와 안전은 [0009](decisions/0009-control-architecture.md), 로봇 모듈, 버스, 응용 레포와의 경계는 [0046](decisions/0046-software-foundation.md)에 있다.
- 컨트롤러가 늘 도는 서비스가 될 때의 속 층(손님 → 조종권 → 동작 층 → 실행 루프)은 [0023](decisions/0023-robot-controller.md)의 9에, 그 빈 곳(켜고 끄는 흐름, 메시지 정의, 설정의 자리, 로봇 모델, 카메라, 기록)은 [0044](decisions/0044-controller-structure.md)에 있다. 새 기능은 이 층 어디에 들어가는지와 나중에 누가 같이 쓰는지부터 정한다.
- 관절은 이름으로 부르고, 단위는 rad와 s다. 서보 값과 rad 사이 변환은 관절 층에서만 한다 (실물과 시뮬레이션이 같이 쓴다).
- 컨트롤러는 Rust로 짜고(`crates/controller`, 서보 버스는 `crates/servo`) 로봇 옆 컨트롤러 파이에서 돈다. 개발과 시뮬레이션은 PC에서 같은 프로그램으로 한다 ([0025](decisions/0025-controller-on-pi.md)). 로봇 설정과 부딪힘 검사의 형상은 data/에서만 읽는다.
- 안전 검사(시작 절차, 한계, 통신 오류, 서보 보호, 막힘과 부하, 온도, 정지)는 실행 루프에 있다 ([0032](decisions/0032-run-loop.md)). 자기 충돌과 안전 평면은 실행 전에 궤적을 통째로 검사한다 (`crates/controller/src/collision.rs`, [0041](decisions/0041-collision-checking.md)). 형상은 설계가 만든 `data/collision/`이고, 지금은 실행 명령(`run`)이 움직이기 전에 순서의 이동을 모두 거른다. 실물을 처음 움직이기 전에 통과할 시험은 [0009](decisions/0009-control-architecture.md)에 있다.
- 서보 버스는 메모리 표, 서보마다 확인하는 동기 읽기, EEPROM 쓰기 절차를 둔다. 실물이 없는 PC에서는 가짜 서보 버스로 시험한다 ([0024](decisions/0024-servo-bus.md)). 공식 SDK 위에 Python으로 먼저 짠 것(`horibot_servo.feetech`)은 기준 구현이다.
- 프로그램은 기본으로 시뮬레이션만 움직이고, 실물은 명시적으로 켰을 때만 움직인다.

### 산업용 컨트롤러와 견주기

이 레포에서 "경로 계획"은 두 뜻으로 쓰인다. 하나는 컨트롤러 안의 IK, 이동 명령, 시간 매기기다 ([0033](decisions/0033-planning-and-simulation.md)). 다른 하나는 바깥 물체를 피해 가는 길 찾기로, 응용이 길 후보를 내고 로봇 모듈의 장면이 물체와 견준다 ([0023](decisions/0023-robot-controller.md#1-경계), [0046](decisions/0046-software-foundation.md)). 아래 표는 앞의 것을 궤적 생성, 뒤의 것을 경로 계획이라 부른다. 산업용 쪽 사실과 출처는 [controller-research.md](controller-research.md#1-산업용-컨트롤러)에 있다.

| 항목 | 산업용 (UR, ABB, FANUC, KUKA) | 호리봇 | 같은가, 다른 까닭 |
|---|---|---|---|
| 응용과 컨트롤러 | 응용은 이동 명령을 보내고, IK, 블렌드, 한계, 안전은 컨트롤러가 한다 | 같게 나눈다. 응용은 PC, 컨트롤러는 로봇 옆 파이에서 돈다 | 같다 ([0023](decisions/0023-robot-controller.md)) |
| 경로 계획 | 사람이 점을 찍거나 PC가 한다. UR도 제어 상자와 따로인 계산 모듈(AI Accelerator)이 계획한 관절 궤적을 로봇에 넘긴다 | 응용이 길 후보를 내고, PC의 로봇 모듈이 장면의 바깥 물체와 견준다. 컨트롤러는 피해 가지 않는다 | 같다. 셀의 물체를 보는 층을 응용마다 짜지 않게 horibot이 낸다 ([0023](decisions/0023-robot-controller.md#1-경계), [0046](decisions/0046-software-foundation.md)) |
| 궤적 생성 | 컨트롤러가 IK, 이동 명령(관절, 직선, 원호), 블렌드, 시간 매기기를 한다 | 컨트롤러(Rust)가 한다. 관절 이동, 직선 이동, 조그, 경유 자세 묶음 안의 블렌드는 있고, 이어지는 명령 사이의 블렌드는 프로그램 재생과 같이 만든다 | 같다 ([0033](decisions/0033-planning-and-simulation.md)). 블렌드는 산업용처럼 일정한 속도까지는 노리지 않는다 ([0023](decisions/0023-robot-controller.md#하드웨어가-정하는-한계)) |
| 움직이기 전 부딪힘 검사 | PC의 시뮬레이션(ABB RobotStudio 등)에서 미리 본다 | 컨트롤러가 궤적 전체를 자기 충돌(베이스와 파이 포함)과 안전 평면(책상, 벽)으로 검사해, 닿으면 시작하지 않는다. 바깥 물체는 로봇 모듈이 같은 검사 코드로 먼저 본다 | 다르다. 부딪힌 뒤 알아채는 것이 어림이고 펜던트로 PC 없이 움직여서, 닿기 전에 모든 명령이 지나는 컨트롤러에서 거른다 ([0009](decisions/0009-control-architecture.md#근거)) |
| 움직이는 중 감시 | 인증된 안전 장치(UR은 기능마다 PLd, 범주 3)가 도구와 팔 일부를 공, 캡슐 같은 단순한 모양으로 평면과 구역에 견준다. UR은 한계 앞에서 미리 느려진다 | 컨트롤러 소프트웨어가 한다. 궤적은 시작 전에 검사했고, 실행 중에는 한계와 서보 상태를 본다. 조그는 가까워지면 느려지다 그 앞에서 멈춘다. 형상은 팔과 베이스 부품 전체의 볼록 조각이다 | 다르다. 안전 인증 수준의 장치가 없다 ([0023](decisions/0023-robot-controller.md#하드웨어가-정하는-한계)). 손목 틈이 2 ~ 9 mm라 단순한 모양으로는 헛경보가 난다 ([0041](decisions/0041-collision-checking.md)) |
| 부딪힌 뒤 멈추기 | 관절 토크가 예상과 다르면 알아채고 멈춘다. ABB는 뒤로 물러나 누르는 힘을 푼다 | 서보가 읽는 부하로 큰 충돌만 잡는다 | 다르다. 서보가 정하는 한계다 ([0023](decisions/0023-robot-controller.md#하드웨어가-정하는-한계)) |
| 정지 | 관절 브레이크가 팔을 잡으므로 전원을 끊어 멈추기(Cat 0, 1)도 쓴다 | 감속해 토크를 켠 채 버틴다 (Cat 2). 최종 수단인 서보 전원 차단에서는 팔이 떨어진다. 끌 때는 쉬는 자세에 얹는다 | 다르다. 서보에 브레이크가 없다 ([0023](decisions/0023-robot-controller.md#7-브레이크가-없는-팔의-정지), [0037](decisions/0037-rest-pose.md)) |
| 조종권과 펜던트 | 한 번에 한 쪽만 조종한다. 수동 모드는 3단 인에이블 스위치를 누르는 동안만 움직인다 | 조종권은 같다. 펜던트(폰과 PC 화면, 게임패드)에는 실제 비상정지 버튼과 인에이블 스위치가 없어서, 누르는 동안만 움직이고 명령이 끊기면 멈춘다 | 조종권은 같고 펜던트는 다르다 ([0023](decisions/0023-robot-controller.md#3-조종권과-모드)) |
| 시뮬레이터 | 같은 컨트롤러 프로그램을 하나 더 띄우고, 응용은 같은 인터페이스로 붙는다 (URSim) | 같은 컨트롤러가 서보 버스 자리에 시뮬레이션을 붙여 돈다 | 같다 ([0033](decisions/0033-planning-and-simulation.md)) |
| PC가 궤적을 흘려보내기 | 된다 (UR 외부 제어, ABB EGM, KUKA RSI, FANUC Stream Motion). 센서가 고리 안에 있을 때만 쓰라고 한다 | 흐름 목표로 둔다 (응용의 3층 정책). 조그와 같은 길로 한계, 부딪힘 지킴이, 수명을 지나고, 로봇 모듈이 목표마다 바깥 물체와 견준다 | 같은 방침이다 ([0023](decisions/0023-robot-controller.md#2-api), [0046](decisions/0046-software-foundation.md)) |

힘 제어와 안전 인증 수준의 정지는 하지 않고, 손으로 끌어 가르치기는 어렵다. 서보가 정하는 한계다 ([0023](decisions/0023-robot-controller.md#하드웨어가-정하는-한계)).

## 하드웨어 연결

```
[PC (Windows)]  개발, 시뮬레이션, 영상 처리, 응용
 └─ 유선 랜 ─┬─ [컨트롤러 파이, 로봇 옆] ── USB ── [Waveshare 버스 서보 어댑터] ── 서보 7개
             └─ [카메라 파이, 로봇 옆] ── USB 2 ── [D405]
```

- 컨트롤러는 컨트롤러 파이에서 돈다. 그래서 PC가 꺼져 있어도 폰·게임패드로 로봇을 쓸 수 있고, PC 부하가 실행 루프에 닿지 않는다 ([0025](decisions/0025-controller-on-pi.md)). 파이는 로봇을 쓸 때만 켜고, 안 쓸 때는 멀티탭까지 끈다 ([0026](decisions/0026-pi-runtime-deploy-records.md)). 서보와 카메라는 USB 컨트롤러를 나누려고 다른 파이에 꽂는다. 파이는 라즈베리파이 4B다.
- 개발할 때는 어댑터를 PC에 꽂고(5 m USB 2) 같은 컨트롤러를 PC에서 돌려도 된다. 맨 서보 확인이 그렇다.
- 카메라 파이는 D405 영상을 압축 없이 PC로 보내는 일만 하고([0039](decisions/0039-camera-stream.md)), 켜지면 자동으로 실행된다. PC에서는 카메라 모듈이 한 번 받아 최근 2초를 들고, 받는 쪽이 버스(Zenoh)로 장을 묻는다 ([0053](decisions/0053-camera-module.md)). 손-눈과 렌즈 값은 카메라 캘리브레이션 모듈이 카메라마다 값 묶음으로 갖고 버스로 내며, 찍은 때의 카메라 자리는 받는 쪽이 로봇 상태의 링크 자세와 그 묶음으로 셈한다 ([0054](decisions/0054-camera-calibration-in-operation.md)). D405는 얇은 선이라 USB 2로 잡힌다 ([0031](decisions/0031-wiring.md#d405-선)).
- 펜던트: 안드로이드 폰과 PC 브라우저가 컨트롤러의 웹 화면에 들어간다 (집 랜에서는 바로, 밖에서는 NAS의 로그인 출입구를 거쳐). 주된 조작 기기이고, 게임패드는 컨트롤러 파이에 꽂는 보조다 ([0023](decisions/0023-robot-controller.md), [0048](decisions/0048-pendant-screen.md)).
- 경로 계획(IK, 궤적, 조그)은 처음부터 컨트롤러 안에 있다 ([0033](decisions/0033-planning-and-simulation.md)).

## 시험 기록과 데이터

[0022](decisions/0022-records-and-sync.md)에서 정했다.

- 실물 실행의 기록은 그것만 보고 실물이 없는 다른 PC에서 분석할 수 있게 남긴다. 분석은 레포 안 스크립트로 한다.
- 데이터는 종류마다 표준 경로에 둔다. git에서 뺀 데이터 폴더는 rclone으로 집 NAS에 레포와 같은 경로로 비춘다. 명령 한 번으로 올리고 받는다.
- 올리고 받는 명령은 `tools/sync.py`다 (명령은 [CLAUDE.md](../CLAUDE.md#자주-쓰는-명령), PC 준비는 [setup.md](setup.md#7-시험-기록-올리고-받기)). 동기화 목록은 그 파일의 `SYNC_DIRS`다: 실물 실행 기록 `records/`와 폰 영상 `videos/` ([0024](decisions/0024-servo-bus.md)). 표준 경로를 더할 때는 목록과 `.gitignore`에 같이 넣는다. 첫 기록은 서보 첫 연결 명령이 `records/servo/`에 남긴다 ([servo-setup.md](servo-setup.md)).

## 개발 환경

- Windows 네이티브에서 한다 (WSL 아님). 서보 어댑터가 COM 포트로 바로 잡히고, OCP CAD Viewer와 MuJoCo 뷰어가 GPU로 바로 그린다. 리눅스가 꼭 필요한 일은 라즈베리파이가 맡는다. 파이에서 도는 컨트롤러도 Windows에서 짜고 파이용으로 빌드하며, 리눅스에서만 도는 부분은 컨트롤러 파이(hori1)에 올려 돌려 본다 ([0008](decisions/0008-environment-and-packages.md)).
- Python은 3.12로 고정하고 uv로 관리한다. 패키지 버전은 uv.lock으로 고정하고, 올릴 때는 따로 검토한다.
- Windows의 기본 인코딩이 cp949라서 파일은 항상 UTF-8로 읽고 쓰고, `PYTHONUTF8=1`을 켠다.
- conda로만 설치되는 라이브러리는 쓰지 않는다.
- 컨트롤러는 Rust로 짠다 ([0025](decisions/0025-controller-on-pi.md)). PC마다 Windows용 Rust를 두고([setup.md](setup.md#8-rust)), 파이용 실행 파일은 PC에서 교차 컴파일한다 ([0026](decisions/0026-pi-runtime-deploy-records.md)).
- 작업하는 PC는 모두 Windows이고 NVIDIA GPU가 있다 ([hardware.md](hardware.md#가진-것)). GPU는 기본 전제다. 도구와 방법을 고를 때 GPU로 할 수 있는 방법을 먼저 따진다.
  - 주로 쓸 곳: 영상 처리(물체 인식, 파지 검출, 포인트 클라우드), 많은 후보를 한꺼번에 돌리는 시뮬레이션.
  - CAD 커널(OpenCascade)과 서보 통신은 CPU 일이고, 라즈베리파이에는 CUDA가 없다.
  - Windows에서 CUDA를 지원하는지 확인한다 (PyTorch는 지원한다). 꼭 필요한 GPU 도구가 리눅스 전용이면, 그 부분만 WSL2로 돌리는 방법과 같이 따져서 정한다.
  - MuJoCo Warp(GPU용 MuJoCo)는 지금은 쓰지 않는다. Windows와 RTX 3060에서 돌지만, 세계 수만 개를 한꺼번에 돌릴 때만 CPU보다 빠르고(약 25배) 세계 하나는 훨씬 느리다 (2026-11-07 측정). 강화학습처럼 대량 병렬 시뮬레이션이 필요해지면 먼저 본다. float32로 계산하므로 써도 탐색용으로만 쓰고, 무언가를 정하는 근거는 CPU MuJoCo(float64)로 확인한다.
- 맥은 지원 대상에 넣지 않는다. 경로를 `pathlib`으로 다뤄 OS에 묶이지 않게만 하고, 맥에서 시험하지는 않는다.

## 패키지

| 역할 | 패키지 |
|---|---|
| 코드 CAD, 뷰어, 표준 부품 | build123d, ocp_vscode (VS Code 확장과 major.minor를 맞춘다), bd_warehouse |
| 값 파일 | tomllib (읽기), tomlkit (쓰기), pydantic (검사) |
| 시뮬레이션, MJCF | mujoco |
| URDF | xml.etree (작성), yourdfpy (테스트에서 읽기) |
| IK | 컨트롤러는 직접 짠 닫힌 해 (Rust, [0033](decisions/0033-planning-and-simulation.md)). 설계 검토와 그 대조 시험은 EAIK (해석적, 가능한 해를 전부 준다) |
| 궤적 (컨트롤러) | rsruckig (순수 Rust). 직선 이동의 시간 매기기는 직접 짠다 (0033) |
| 서보 | 컨트롤러는 Rust로 직접 짠 서보 버스(`crates/servo`, [0024](decisions/0024-servo-bus.md)), 시리얼은 serialport. Feetech ftservo-python-sdk는 Python 기준 구현에만 |
| 영상 전송 (카메라 파이 → PC) | pyzmq |
| 모듈 사이 통신 (PC 안) | Zenoh ([0046](decisions/0046-software-foundation.md)의 7) |
| 카메라 (파이) | pyrealsense2 (PyPI 공식 휠, uv의 Python 3.12, [0026](decisions/0026-pi-runtime-deploy-records.md)) |

- 버전과 고른 이유는 [0008](decisions/0008-environment-and-packages.md)에 있다.
- EAIK 1.2.2는 Windows에서 동작을 확인했다 (2026-11-07, Python 3.12, 예제 6축 모델): 축 배치만 넣으면 구조를 알아서 판별했다 (구형 손목 예제, UR5e 치수의 UR형). 목표 50개를 모두 풀고, 목표마다 가능한 해를 전부(2~8개) 줬다. 한 번에 약 10 µs.
- React(R3F) 화면은 펜던트 화면으로, 컨트롤러가 HTTPS로 준다 ([0048](decisions/0048-pendant-screen.md)). 관절 조그, 실물 상태를 3D로 보는 디지털 트윈, 카메라 화면 같은 것이다. 3D의 모양 파일(glTF)은 설계 코드가 링크마다 내고 링크 자리는 컨트롤러가 주어서, 치수 값 하나에서 나온 결과물을 그대로 쓴다. 응용 화면(젠가의 트윈과 조작)은 응용 레포에 따로 있고 같은 프론트 스택을 쓴다. 화면 코드를 나눠 쓸지는 젠가 화면을 만들 때 정하고, 펜던트는 3D 조각과 보여 주기 조각을 떼어 낼 수 있게 짠다 ([0046](decisions/0046-software-foundation.md)).

## 구현할 때 알아 둘 것

2026-11 조사 기준이다.

- build123d: STEP으로 내보낼 때 한글 라벨이 깨지는 열린 이슈가 있다. 부품 이름은 영어로 쓴다.
- build123d의 3MF 내보내기는 여러 물체와 이름, 색을 담지만 면별 색은 안 된다.
- bd_warehouse 0.4는 build123d 0.12 이상 0.14 미만을 요구한다. build123d를 올릴 때 같이 확인한다.
- OCP CAD Viewer: VS Code의 Python Environments 확장 때문에 뷰어가 멈추면, VS Code 설정에 `"python-envs.terminal.autoActivationType": "shellStartup"`을 넣는다.
- MuJoCo 메시는 바이너리 STL이나 OBJ로 넣는다. STL은 면 20만 개 이하다. 관성은 계산한 값을 명시적으로 넣는다.
- MuJoCo가 MJCF를 XML로 쓸 때 숫자를 유효숫자 6자리로 줄인다 (0.0123456789 → 0.0123457, 2026-11-07 확인). 위치 1 µm, 각도 1 µrad 안쪽이라 쓰는 데는 문제없지만, 다시 읽은 모델과 비교할 때는 그만큼 허용 오차를 둔다.
- MJCF, URDF, FK가 서로 어긋나는 흔한 원인: mm와 m 혼동, MJCF 각도의 기본 단위가 도(°)인 것, URDF rpy와 MJCF 오일러 순서(`eulerseq="XYZ"`)의 대응, 쿼터니언 순서(MuJoCo는 w가 앞, SciPy는 뒤), 합쳐진 고정 링크(테스트에서 URDF를 MuJoCo로 읽을 때는 `fusestatic`을 끈다), 메시를 출력 방향으로 내보내는 실수, 서보 영점과 방향.
- pyzmq PUB/SUB: 멀티파트 메시지에는 CONFLATE(최신 메시지만 남기기)가 안 된다. 받는 쪽 큐(RCVHWM)를 작게 잡아 지연이 쌓이지 않게 한다.
- D405 장의 시각(`get_timestamp()`)은 전역 시각(`RS2_OPTION_GLOBAL_TIME_ENABLED`, 기본으로 켜져 있다)이라 파이 시계(ms)로 온다. 읽기를 시작한 때라서, 노출 가운데는 메타데이터 `frame_timestamp − sensor_timestamp`(µs)를 빼서 얻는다. 파이와 PC의 시계 차이는 받는 프로그램이 왕복으로 잰다 ([0039](decisions/0039-camera-stream.md)).
- Windows의 Python 3.12에서는 `time.time()`과 `time.monotonic()`이 15.6 ms 단위다 (2026-11-22, `time.get_clock_info`로 확인). 시각을 잴 때는 `time.perf_counter()`를 쓴다.

## 참고

- build123d: https://github.com/gumyr/build123d (문서 https://build123d.readthedocs.io)
- bd_warehouse: https://github.com/gumyr/bd_warehouse
- OCP CAD Viewer: https://github.com/bernhard-42/vscode-ocp-cad-viewer
- MuJoCo: https://github.com/google-deepmind/mujoco (문서 https://mujoco.readthedocs.io)
