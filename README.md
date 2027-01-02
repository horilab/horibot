<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/logo-dark.png">
  <img src="docs/logo.png" alt="horibot 로고: 홈 자세의 호리봇" width="128">
</picture>

# horibot

3D 프린터로 출력한 부품과 Feetech 서보로 만드는 6축 로봇팔 호리봇(horibot). GitHub 조직 horilab의 로봇 레포다 ([0040](docs/decisions/0040-github-organization.md)). 응용은 따로 된 레포에 있고(첫 응용은 [jenga](https://github.com/horilab/jenga)), horibot과 응용의 구조와 경계는 [0046](docs/decisions/0046-software-foundation.md)이다.

지금 단계와 다음 할 일은 [진행 상황](docs/status.md)에 있다.

## 문서

| 문서 | 내용 |
|---|---|
| [status.md](docs/status.md) | 지금 단계, 다음 할 일, 남은 질문 |
| [calibration.md](docs/calibration.md) | 지금 쓰는 캘리브레이션 값, 정확도, 관절마다의 상태, 다시 해야 할 때 |
| [calibration-guide.md](docs/calibration-guide.md) | 캘리브레이션 모듈을 만들 때 참고할 차례, 기준, 함정 |
| [bom.md](docs/bom.md) | 부품표: 지금 살 것, 단계에 맞춰 살 것, 주문한 것 |
| [direction.md](docs/direction.md) | horilab 전체의 장기 방향: 목표, 차례, 고르는 기준. 모든 레포가 함께 본다 |
| [goals.md](docs/goals.md) | 무엇을 만드나, 목표 기준, 대표 작업, 작업 공간 |
| [background.md](docs/background.md) | 이전 프로젝트에서 배운 것 |
| [references.md](docs/references.md) | 기준 모델 UR3e, 다른 로봇팔에서 가져올 점과 피할 것 |
| [hardware.md](docs/hardware.md) | 가진 부품과 장비, 서보 사양, 서보 어댑터, D405, 서보 설정 주의, 전원, 안전, 구매처 |
| [design.md](docs/design.md) | 기구 설계 원칙과 구조, D405 케이블, 체결, 그리퍼 교체 구조 |
| [manufacturing.md](docs/manufacturing.md) | 출력 제약, 재료, 색, 공차 |
| [servo-setup.md](docs/servo-setup.md) | 서보 준비: 첫 연결(찾기, 덤프, 통신 시간, ID 바꾸기)과 값 적용의 순서와 명령 |
| [software.md](docs/software.md) | 치수 값에서 결과물까지의 흐름, 레포 구조, 도구, 시뮬레이션, 제어 구조와 산업용 컨트롤러와 견주기, 하드웨어 연결, 개발 환경, 패키지 |
| [architecture.toml](docs/architecture.toml) | 전체 지도에서 이 레포의 몫: 무엇이 어느 기기에서 돌고 무엇과 이어지나. 지도는 [site](https://github.com/horilab/site)가 그려 집 안에서 낸다 |
| [controller-research.md](docs/controller-research.md) | 로봇 컨트롤러 리서치: 산업용 컨트롤러, 데스크톱 팔, 전송 방식, 시뮬레이션 연결과 계획 라이브러리 |
| [pendant-research.md](docs/pendant-research.md) | 펜던트 화면 리서치: 폰 브라우저의 터치·화면 켜 두기·떨림, 집 랜 막기, 모양 파일 줄이기, HTTPS 크레이트, 카메라 JPEG, 출입구 후보, 프런트 도구의 판 |
| [conventions.md](docs/conventions.md) | 문서·코드·테스트·git 규칙 |
| [setup.md](docs/setup.md) | 새 PC 준비 |
| [decisions/](docs/decisions/) | 결정 기록 |

## 라이선스

[MIT](LICENSE)
