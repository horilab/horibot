# 0056. NAS의 둘째 사본: USB 외장하드와 Hyper Backup

- 상태: 채택 (외장하드는 아직 사지 않았다. 2027년에 두 제품 가운데 하나를 산다)
- 날짜: 2026-12-27

## 배경

- NAS(Synology DS220+)는 디스크 하나로 돈다. 둘째 사본은 "잃으면 아까운 데이터가 쌓이면" 두기로 미뤄 두었다 (2026-12-01, [0026](0026-pi-runtime-deploy-records.md)의 6, [0046](0046-software-foundation.md)의 14).
- 그때가 됐다 (2026-12-27).
  - 다시 만들 수 없는 실물 기록이 NAS에 355 GB 쌓였다. 가장 큰 카메라 기록 324 GB는 대부분 NAS에만 있다 (PC에 남은 카메라 기록은 54 GiB다).
  - 프로젝트 밖의 자료(사진 약 42 GB)도 이 NAS에 쌓이기 시작했다. 사진 폴더에는 스냅샷도 없다.
  - 학습 파이프라인의 Postgres와 MLflow가 NAS에서 도는데 ([jenga 0008](https://github.com/horilab/jenga/blob/main/docs/decisions/0008-learning-pipeline.md)), 백업이 없다.
- NAS가 며칠 서도 실물 판은 돈다 (판이 도는 길에 NAS가 없다, 0046의 1). 판 사이에 다시 가르치는 일(할 일 표, MLflow에 올리기, 모델 받기)은 선다.

### 2026-12-27에 NAS에서 읽은 것

관리자 계정으로 읽기 명령만 돌렸다. 설정은 바꾸지 않았다.

| 무엇 | 값 |
|---|---|
| DSM | 7.2.2-72806 |
| 볼륨 | Btrfs 1.8 TiB 가운데 618 GiB(663 GB)를 썼고 1.2 TiB가 남았다 |
| 디스크 묶음 | SHR, 디스크 보호 없음 (`shr_without_disk_protect`). 디스크 1개, 칸 하나는 비었다 |
| 디스크 | Seagate BarraCuda ST2000DM008 (2 TB, 7200 rpm). 켜진 시간 30,893시간(약 3.5년). SMART 통과, 재할당·대기·수정 불가 섹터와 CRC 오류는 모두 0 |
| 스냅샷 | 공유 폴더 `horilab`만 날마다 04:00에 찍는다 (2026-12-02부터 26개). 다른 공유 폴더에는 없다. 스냅샷은 같은 디스크에 있다 |
| 예약 작업 | 셋뿐이다: DSM 자동 업데이트, 보안 점검, `horilab` 스냅샷. 백업 작업은 없다 |
| Hyper Backup | 깔려 있지 않다 |
| 알림 | 메일과 휴대폰 알림이 모두 꺼져 있다. 디스크가 경고를 내도 알 길이 없다 |
| USB | 꽂힌 장치가 없다 |

| 공유 폴더 | 크기 | 든 것 |
|---|---|---|
| `horilab` | 332 GiB | 기록, 영상, 젠가의 데이터셋과 판 폴더 ([0022](0022-records-and-sync.md)) |
| `video` | 201 GiB | 내용을 보지 않았다 |
| `homes` | 39 GiB | 사진(한 계정의 Photos 폴더)이 거의 전부다. 관리자 홈의 스크립트와 설정([hardware.md](../hardware.md#가진-것)의 NAS)도 여기 있다 |
| `backup` | 14 GiB | 내용을 보지 않았다 |
| `docker` | 1.1 GiB | 학습 파이프라인의 Compose 폴더 (MLflow 파일 904 MiB) |
| `docker-registry`, `docker-minio`, `photo` | 2.4 GiB, 0.1 GiB, 0 | 앞의 둘은 이 프로젝트가 쓰지 않는 옛 컨테이너의 폴더다. `photo`는 비어 있다 |

`horilab` 안 (rclone으로 셌다):

| 폴더 | 크기 | |
|---|---|---|
| `horibot/records/camera` | 323.8 GB (419,051 파일) | 줄인 폴더 29개가 8.8 GB, 줄이지 않은 폴더 57개가 315.0 GB다 (2026-12-04 밤 ~ 12-12). 날짜별로는 12-05 95.2, 12-06 34.4, 12-07 59.5, 12-08 47.5, 12-09 63.5, 12-10 5.1, 12-12 9.3 GB |
| `horibot/records/r1` | 28.8 GB | 젠가의 첫 닿는 판들 (2026-12-06 ~ 12-12) |
| `horibot/records`의 나머지와 `horibot/videos` | 2.3 GB | 실행 기록, 서비스 기록, 서보, 폰 영상 |
| `jenga/datasets`, `jenga/experiments`, `jenga/records` | 0.33, 0.02, 0.09 GB | 정답과 데이터셋 판, 갈래 실험 결과, 영상 |

- Postgres 데이터는 166 MiB다 (도커 볼륨. DB는 `horilab` 44 MB, `mlflow` 23 MB, 시험용 10 MB).
- 개발 PC(하드디스크 하나)에만 있고 NAS에 없던 실물 기록이 27 GiB였다. 젠가 실물 판 폴더 22개(2026-12-12 ~ 12-27, 10.6 GiB)와 horibot 기록 16.7 GiB(12-11 밤의 카메라 기록 9.95 GiB, 12-08 셀 카메라 영상의 장 4.87 GiB 등)다. 그날 NAS에 올렸다. 판이 끝난 뒤 올리는 것이 손으로 돌리는 명령이라 보름 치가 PC에만 있었다.

## 검토한 대안

| 대안 | 막는 것 | 못 막는 것 | 값 (2026-12-27) |
|---|---|---|---|
| USB 외장하드에 Hyper Backup (지난 판이 남는 백업) | 디스크 고장, 잘못 지우거나 덮어쓴 것(지난 판에서 꺼낸다), 깨진 파일 시스템. NAS 본체가 망가져도 디스크를 떼어 PC에서 읽는다 | 늘 꽂아 두므로 집 전체의 사고(불, 도난, 벼락)와 꽂힌 디스크까지 지우는 사고에는 NAS와 같이 당한다 | 고를 두 제품은 2TB 157,500원과 175,000원 (2026-12-28, 아래 "견준 제품") |
| 빈 칸에 디스크를 더해 거울로 묶기 (SHR, RAID 1) | 디스크 하나의 고장. NAS가 멈추지 않고 돈다 | 잘못 지운 것, 깨진 파일 시스템, 본체와 전원 사고. 거울은 지운 것도 두 디스크에서 같이 지운다 | 2TB 약 33만 원, 4TB 약 34만 원 |
| 빈 칸의 디스크를 따로 된 볼륨으로 두고 Hyper Backup | 디스크 고장, 잘못 지운 것 | 본체와 전원 사고 (원본과 같은 상자에 있다) | 위와 같다 |
| 지금대로 (스냅샷만) | `horilab`에서 잘못 지운 것 (30일) | 디스크 고장: 스냅샷이 같은 디스크에 있다 | 0 |

## 결정

1. 둘째 사본은 USB 외장하드를 NAS에 꽂아 Hyper Backup으로 둔다 (사용자, 2026-12-27).
2. 외장하드는 2TB로 하고 2027년에 산다. 제품은 WD Elements Portable 2TB와 도시바 Canvio Basics 2TB 가운데 하나이고, 사용자가 상품 페이지를 더 살펴본 뒤 고른다 (사용자, 2026-12-28).
   - 이 NAS에서 된다는 근거는 WD가 더 많고, 값은 도시바가 17,500원 싸다. 두 제품 모두 2TB를 DS220+에서 시험했거나 썼다는 기록은 찾지 못했다. 견준 것과 살 때 볼 것은 아래 "견준 제품"에 있다.
   - 받으면 아래 "외장하드가 오면 할 일"대로 한다.
3. NAS의 빈 칸에 디스크를 더하는 것은 지금 하지 않는다. 지금 디스크가 경고를 내거나 망가져 바꿀 때 다시 묻는다 (0046의 14).
4. 백업에서 카메라 기록을 빼지 않는다. 범위는 아래 표다.
5. Postgres는 도는 DB의 파일이 아니라 덤프 파일로 백업한다. 날마다 `pg_dump`로 `horilab`과 `mlflow` DB를 날짜가 든 이름의 파일로 떨구고, 떨군 파일이 백업에 들어가게 한다.
6. 외장하드와 상관없이 돈이 들지 않는 일은 먼저 한다: DSM 알림 켜기, Postgres 덤프, 스냅샷 넓히기, 판이 끝나면 PC의 기록 올리기. 할 일과 차례는 [status.md](../status.md)의 "Claude: 소프트웨어" 1의 2에 있다.

### 견준 제품

시놀로지는 NAS 모델마다 시험한 장치의 목록(호환 목록)을 낸다. DS220+의 USB 저장 장치 목록은 22줄(외장 디스크 17, 플래시 드라이브 4, RDX 1)이고, 호환되지 않는다고 적힌 장치는 없다 (2026-12-28에 다시 읽었다).

- 목록에 없다는 것은 시놀로지가 시험하지 않았다는 뜻이고, 안 된다는 뜻이 아니다. 시놀로지는 그런 장치를 알아보지 못하거나 가끔 놓칠 수 있고 문제가 생겨도 기술 지원이 제한된다며, 늘 목록의 장치를 고르라고 안내한다.
- 목록에 있어도 보장하는 것은 저장한 데이터가 온전하다는 것뿐이다. 펌웨어나 하드웨어가 바뀌면 달라질 수 있고, 디스크 잠재우기와 전송 속도는 보장하지 않는다. USB 허브를 거친 연결은 지원하지 않는다.
- 제조사가 적은 지원 운영 체제에 리눅스가 없는 것은 고르는 기준이 아니다. DSM은 리눅스 기반이지만, 목록에 있는 Seagate One Touch 5TB의 제조사 페이지에도 Windows, macOS, Chrome OS만 있다. DSM이 읽는 파일 시스템이면 된다 (아래 "그때 정할 것").

고를 두 제품 (값은 2026-12-28에 본 다나와. 둘 다 2.5인치, USB 전원, USB 3.x 5 Gbps):

| | WD Elements Portable 2TB | 도시바 Canvio Basics 2TB |
|---|---|---|
| 다나와의 이름과 값 | [WD NEW Elements Portable Gen2](https://prod.danawa.com/info/?pcode=2115186), 175,000원 (무료배송) | [CANVIO BASICS 5](https://prod.danawa.com/info/?pcode=20274074), 157,500원 (무료배송, 도시바 인증판매원도 같은 값) |
| DS220+ 호환 목록 | 같은 시리즈의 4TB(WDBU6Y0040BBK-WESN)가 있다. 2TB는 없다 | 도시바 제품이 없다 |
| 모든 NAS를 합친 호환 목록 | 같은 시리즈의 1TB, 3TB, 4TB가 된다고 적혀 있다. 이 가운데 3TB 두 모델은 어떤 NAS에서는 안 된다고도 적혀 있다 (어느 NAS인지는 보지 않았다) | 같은 시리즈의 옛 2TB(HDTB320AK3CA)가 된다고 적혀 있다. 안 된다고 적힌 도시바 제품은 없다 |
| 시놀로지에 쓴 사람의 글 | DS220+를 WD Elements에 Hyper Backup으로 백업해 끝났다는 글이 하나 있다. 용량은 글에 없다 | 찾지 못했다 |
| 보증 | 2년 | 다나와에는 3년, 제조사의 유럽 페이지에는 2년 |
| 모델 번호 | 다나와에 없다. WD 한국 페이지에는 4TB와 5TB만 있고 2TB는 없다 | HDTB520AK3AA (판매 상품의 이름에 있다) |

살 때 볼 것:

- 값: 그날의 값으로 다시 견준다. 사서 안 되는데 반품도 못 해 WD를 새로 사는 가장 나쁜 경우로 치면, 도시바가 이 NAS에서 안 될 확률이 (두 값의 차이) ÷ (WD의 값)보다 클 때 WD가 낫다. 지금 값이면 17,500 ÷ 175,000 = 10 %다. 안 될 확률은 5 %쯤으로 어림한다: DS220+ 목록의 외장 디스크 17개가 모두 된다고 적혀 있어 1 ÷ (17 + 2)로 셈했다. 그래서 지금 값이면 도시바가 조금 낫고, 차이가 1만 원쯤 아래로 줄면 WD가 낫다. 5 %는 재지 않은 어림이라, 더 확실한 쪽을 원하면 WD다.
- 두 제품 모두 새 제품인지, 국내에서 받는 보증이 몇 년인지, 뜯은 뒤에도 반품이 되는지 본다. 된다는 근거가 적은 도시바는 반품되는 곳에서 사는 것이 더 중요하다. 받으면 바로 꽂아 NAS가 알아보는지와 어댑터 없이 도는지부터 본다.
- WD는 휴대용(Portable, 2.5인치)인지도 본다. WD Elements에는 3.5인치도 있다.
- 2TB로 모자라지 않은지 본다. NAS에 쓴 것은 2026-12-27에 663 GB였다. 사진과 영상을 NAS에 자동으로 올리기 시작하면 더 빨리 찬다.

접은 것 (값은 다나와):

| 제품 | 값 | 접은 까닭 |
|---|---|---|
| Seagate One Touch HDD 5TB 블랙 (STKZ5000400) | [284,050원](https://prod.danawa.com/info/?pcode=14974649) | DS220+ 목록에 있지만 너무 비싸다 (사용자, 2026-12-27) |
| WD Elements Portable 4TB | [265,000원](https://prod.danawa.com/info/?pcode=5117111) | 2TB보다 9만 원 비싸다. 국내 판의 모델 번호(WDBHJS0040BBK-JESN)도 목록의 것과 다르다 |
| Seagate One Touch HDD 2TB | [179,550원](https://prod.danawa.com/info/?pcode=14974760) | 둘보다 비싸고, 목록에는 One Touch가 5TB만 있다 |
| ADATA HV620S 2TB | [165,640원](https://prod.danawa.com/info/?pcode=5948935) (2026-11-11의 값) | 도시바보다 비싸고, 목록에는 옛 HV620 3TB만 있다 |
| 목록에 있는 2TB: ADATA HD710 Pro, ADATA HC660, Sony HD-E2 | HD710 Pro는 해외 구매 280,100원, HC660은 오픈마켓에서 배송비를 넣어 약 206,000 ~ 211,000원 | 비싸다. HC660은 판매 글을 열지 못해 모델 번호를 확인하지 못했고, Sony의 국내 값은 보지 않았다 |
| 엠지텍 STELL Z5 2TB (3.5인치, 외부 전원) | [109,900원](https://prod.danawa.com/info/?pcode=13560443) | 가장 싸지만, 안에 든 디스크가 새것인지 확인하지 못했다 |
| 도시바 Canvio Basics 1TB | [129,600원](https://prod.danawa.com/info/?pcode=20274065) | NAS에 이미 663 GB가 있어 곧 찬다 |

### 백업에 넣을 것

| 무엇 | NAS의 자리 | 다시 만들 수 있나 | 백업 |
|---|---|---|---|
| 실물 기록과 영상 | `horilab/horibot` | 없다. 실물 판을 다시 해야 한다 | 넣는다 |
| 젠가 실물 판 폴더 | `horilab/jenga/records` | 없다 | 넣는다 |
| 정답과 데이터셋 | `horilab/jenga/datasets` | 사람이 고친 정답은 없다. 나머지는 재료에서 다시 그린다 | 넣는다 |
| 갈래 실험 결과 | `horilab/jenga/experiments` | 다시 돌리면 된다 (시간이 든다) | 넣는다 |
| MLflow의 모델과 그림 | `docker/horilab-pipeline/mlartifacts` | 다시 가르치면 된다 (그래픽카드 시간이 든다) | 넣는다 |
| Postgres | 도커 볼륨 | 판 목록은 파일에서 다시 만든다. MLflow의 실행 기록(값, 지표, 어느 모델이 어느 데이터에서 나왔는지)과 파이프라인의 할 일 표는 Postgres에만 있다 | 덤프 파일을 넣는다 |
| Compose 파일과 설정 | `docker/horilab-pipeline` | Compose 파일은 레포에 있다 | 넣는다 |
| 사진 | `homes`의 Photos 폴더, `photo` | 없다 | 넣는다 |
| 관리자 홈의 스크립트와 설정 | `homes` | [setup.md](../setup.md)의 절차로 다시 만든다 | `homes`에 같이 들어간다 |
| `video`, `backup` | | 내용을 보지 않았다 | 사용자가 정한다 |

### 외장하드가 오면 할 일

이 차례는 해 보지 않았다. 6의 메뉴 이름은 시놀로지 지식 센터의 안내(한국어 판, 맨 아래)에서 옮겼다. DSM 화면과 다르면 화면을 따른다.

1. 상자의 모델 번호가 부품표의 것인지 본다. 부품표 데이터에 받은 날을 넣고 [hardware.md](../hardware.md#가진-것)의 가진 것에 넣는다.
2. NAS의 USB 단자에 허브 없이 바로 꽂는다. DSM의 외부 장치에 디스크가 보이는지, 어댑터 없이 도는지 본다. 디스크에 암호로 잠그는 기능이 있어도 쓰지 않는다 (잠근 디스크를 NAS가 여는 길을 확인하지 못했다. 백업을 잠그는 것은 Hyper Backup의 설정으로 한다).
3. 아래 "그때 정할 것"을 사용자와 정한다.
4. Postgres 덤프 예약과 DSM 알림이 아직 안 돼 있으면 먼저 한다 (결정 6).
5. 패키지 센터에서 Hyper Backup을 깐다.
6. Hyper Backup을 열어 백업 작업을 만든다.
   - 왼쪽 위의 +에서 "폴더 및 패키지"를 고른다 ("전체 시스템" 백업은 USB를 대상으로 받지 않는다고 한다. 검색 요약으로만 봤다).
   - 백업 대상: "로컬 공유 폴더 또는 USB".
   - 백업 버전 유형: "다중 버전". 지난 판이 남는 것은 이쪽이고, `.hbk` 파일로 저장한다. "단일 버전"은 파일을 원래 꼴과 폴더 그대로 두지만 가장 새 판만 남기고 앞의 것을 덮어쓴다.
   - "백업 작업 생성"을 고르고 외장하드를 고른다.
   - 원본 폴더: 위 표의 폴더. 이어서 백업할 응용 프로그램을 고른다 (Synology Photos 같은 패키지가 나오면 넣는다).
   - 설정: "작업 알림 활성화", "백업 일정 활성화"(날마다. `horilab` 스냅샷(04:00)과 Postgres 덤프가 끝난 뒤), "무결성 검사 활성화"를 켠다. "클라이언트 측 암호화 활성화"와 "백업 데이터 압축"은 "그때 정할 것"대로 한다.
   - "백업 버전 회전 활성화"를 켜고 "Smart Recycle"과 "최대 보존 버전 수"를 정한다. Smart Recycle은 지난 24시간은 시간마다, 한 달까지는 날마다, 그보다 오래된 것은 주마다 한 판씩 남긴다.
   - "적용"을 누르고, 바로 백업할지 물으면 "예"를 누른다.
7. 첫 백업이 끝나면 되살려 본다. 첫 백업은 663 GB 안팎이라 오래 걸린다 (재지 않았다. DS220+에서 USB 외장하드로 3.43 TB에 52시간 32분, 1.6 TB에 72시간 넘게 걸렸다는 사용자 글이 하나씩 있다. 뒤의 글은 검색 요약으로만 봤다. 그 빠르기면 10 ~ 30시간이다). 끝날 때까지 디스크를 빼지 않는다.
   - 백업 탐색기로 파일 셋(카메라 장, 판 폴더, 사진)을 꺼내 원본과 해시를 견준다.
   - Postgres 덤프를 시험 DB에 되살려 표마다 줄 수를 원본과 견준다.
   - 외장하드를 떼어 PC에 꽂고 Hyper Backup Explorer로 읽히는지 본다. NAS 본체가 망가졌을 때 쓸 길이다.
8. 실패를 알게 한다: 외장하드를 뺀 채 한 번 돌려, 실패 알림이 DSM 알림으로 오는지 본다.
9. 이 기록의 상태, 0026의 6, hardware.md, status.md, 구조 지도([architecture-map.html](../architecture-map.html))를 한 것에 맞게 고친다.

그때 정할 것:

- 외장하드의 파일 시스템: DSM은 외장 디스크의 ext4, ext3, FAT32, NTFS, Btrfs, exFAT, HFS+를 받고, DSM에서 포맷할 수 있는 것은 ext4, FAT32, exFAT다 (시놀로지 규격 페이지의 DSM 7.4 판). ext4로 포맷하면 윈도 PC가 바로 읽지 못한다 (포럼의 사용자도 Hyper Backup에 쓰던 디스크가 윈도 노트북에서 보이지 않았다). 7의 셋째 확인(PC에서 읽기)이 되는 포맷으로 고른다. 도시바는 NTFS로 포맷돼 오고, WD는 Windows 10 이상에서 바로 쓰고 다른 운영 체제에서는 다시 포맷하라고만 적혀 있다 (제조사 페이지). NTFS와 exFAT에서는 이름의 대소문자만 다른 파일을 단일 버전 백업이 건너뛰지만, 여기서 쓰는 다중 버전은 그 파일도 백업한다 (시놀로지 안내).
- 백업을 암호로 잠글지 ("클라이언트 측 암호화 활성화"): 잠그면 디스크를 잃어버려도 남이 못 읽지만, 패스워드를 잃으면 백업 전체를 못 쓴다 (시놀로지 안내에도 그렇게 적혀 있다).
- 백업 데이터를 압축할지: 대상의 자리를 아끼지만 백업이 더 오래 걸린다고 적혀 있다.
- 남길 판 수 ("최대 보존 버전 수").
- `video`와 `backup` 공유 폴더를 넣을지.
- 늘 꽂아 둘지: 권하는 것은 늘 꽂아 두고 날마다 도는 것이다. 사람이 꽂아야 도는 백업은 끊긴다.

## 근거

- 거울은 백업이 아니다. 지운 것, 덮어쓴 것, 깨진 파일 시스템을 두 디스크에 똑같이 적는다. 다시 만들 수 없는 자료에는 지난 판이 남고 원본과 떨어진 사본이 먼저다.
- 빈 칸의 디스크를 백업용 볼륨으로 쓰면 막는 범위는 USB보다 좁고(본체와 전원 사고에 같이 당한다) 값도 더 든다 (2TB 약 33만 원. 고를 두 USB 제품은 157,500원과 175,000원).
- 제품을 DS220+ 호환 목록에 있는 것으로만 고르지 않는다. 목록에 있고 국내에서 살 수 있는 것으로 찾은 제품은 모두 20만 원이 넘는다. 고를 두 제품은 같은 시리즈가 시놀로지의 호환 목록에 된다고 적혀 있다. 안 되더라도 원본은 NAS에 있어, 잃는 것은 디스크 값이다.
- 용량은 2TB면 된다: NAS에 쓴 것이 663 GB라 지난 판까지 들어간다. NAS의 디스크와 같은 크기다.
- 카메라 기록은 가장 크지만(324 GB) 다시 만들 수 없는 실물 판의 장이고, 외장하드에 다 들어가므로 뺄 까닭이 없다.
- 도는 DB의 파일을 그대로 복사한 것은 되살아난다고 믿을 수 없어서 덤프를 뜬다. "DB는 파일에서 다시 만든다"(0046의 1)는 판 목록에만 맞는다.
- 디스크는 3.5년을 켜져 있었고, 경고가 나도 알릴 곳이 없다. 알림은 돈이 들지 않고 사본보다 먼저 듣는다.

## 영향

- 부품표에 "여유가 생기면" 갈래를 더했다 (`data/purchases.toml`의 `when = "later"`). 사기 전에는 예산 합에 넣지 않는다: [0004](0004-purchasing.md)의 예산은 팔의 추가 부품 예산이고, 이 디스크를 거기에 넣을지는 정하지 않았다.
- 고친 문서: 0026의 6, 0046의 요약·1·13·14, [0022](0022-records-and-sync.md)의 영향, hardware.md의 NAS, status.md.
- 이 결정이 막지 못하는 것: 집 전체의 사고와, 꽂힌 디스크까지 지우는 사고. 집 밖 사본은 정하지 않았다 (값을 조사하지 않았다).
- 다시 볼 때: 디스크가 경고를 내거나 망가질 때(결정 3. 지금 디스크는 데스크톱용이고 SMR로 알려져 있어, 그때 더할 디스크는 NAS용으로 고른다), NAS에 쓴 양이 외장하드 크기에 가까워질 때(남길 판 수나 외장하드 크기).
- 카메라 기록 줄이기([0022](0022-records-and-sync.md))는 2026-12-04 뒤로 돌리지 않았다. `tools/storage.py thin`은 horibot 실행 기록의 버티기 단계로 남길 장을 고르므로, 젠가 판의 카메라 기록에는 그대로 쓰지 못한다. 젠가용 남길 규칙은 jenga에서 정한다 ([jenga status](https://github.com/horilab/jenga/blob/main/docs/status.md)).

## 출처와 원문 확인 여부

**원문을 열어 확인한 것** (2026-12-27, 28)
- [시놀로지 호환 목록의 DS220+, USB 저장 장치](https://www.synology.com/en-global/compatibility?search_by=products&model=DS220%2B&category=usb_3_0_storage_devices): 22줄이다. Seagate One Touch STKZ5000400(5TB, 2.5인치 외장)과 Western Digital Elements WDBU6Y0040BBK-WESN(4TB, 2.5인치 외장) 줄이 있고, 둘 다 덧붙인 말이 없다. 목록 위의 설명("견준 제품"에 옮긴 것). 호환되지 않는 장치의 목록은 비어 있다.
- 시놀로지의 모든 NAS를 합친 USB 저장 장치 목록: [된다고 적힌 것](https://www.synology.com/api/compatibility/findHclList?lang=en-global&tab=category&model=&category=usb_3_0_storage_devices&expansion_unit=&recommend=t) 118줄, [안 된다고 적힌 것](https://www.synology.com/api/compatibility/findHclList?lang=en-global&tab=category&model=&category=usb_3_0_storage_devices&expansion_unit=&recommend=f) 66줄. 한 제품이 양쪽에 다 있기도 하다: NAS 모델에 따라 다르다.
- [시놀로지 DS220+ 하드웨어 설치 설명서](https://global.download.synology.com/download/Document/Hardware/HIG/DiskStation/20-year/DS220+/krn/Syno_HIG_DS220_Plus_krn.pdf) (한국어 판): USB 3.0 단자는 앞과 뒤에 하나씩 둘이다.
- [시놀로지 지식 센터의 글 "목록에 없는 장치를 써도 되는가"](https://www.synology.com/knowledgebase/DSM/tutorial/Compatibility_Peripherals/Can_I_use_devices_that_are_not_on_the_Products_Compatibility_List) (2026-07-14에 고친 글): 목록에 없는 장치에서 생길 수 있는 문제와, 늘 목록의 장치를 고르라는 안내.
- [시놀로지 지식 센터의 글 "Hyper Backup으로 로컬 공유 폴더나 USB에 백업하기"](https://kb.synology.com/ko-kr/DSM/tutorial/How_to_back_up_your_data_to_local_shared_folders_or_USB_with_Hyper_Backup) (한국어 판, 2026-12-23에 고친 글. 영어에서 기계로 옮긴 글이라고 적혀 있다): 백업 작업을 만드는 차례와 메뉴 이름, 다중 버전과 단일 버전의 차이, 설정, 회전.
- [WD 한국의 Elements Portable 페이지](https://www.westerndigital.com/ko-kr/products/portable-drives/wd-elements-portable-usb-3-0-hdd?sku=WDBHJS0040BBK-JESN): 모델 번호는 4TB WDBHJS0040BBK-JESN과 5TB WDBHJS0050BBK-JESN뿐이고, 2TB와 WDBU6Y로 시작하는 번호는 없다. 들어 있는 것은 디스크, USB A 케이블, 설명서다. 호환성은 Windows 10 이상이고, 다른 운영 체제에서는 다시 포맷하라고 적혀 있다. 보증 2년.
- 다나와의 WD NEW Elements Portable Gen2 [2TB](https://prod.danawa.com/info/?pcode=2115186)(값을 고친 날 2026-12-21, 보증 2년. 2017년 4월부터 보증 기간이 바뀌어 살 때 확인하라고 적혀 있다)와 [4TB](https://prod.danawa.com/info/?pcode=5117111): 모델 번호가 없다.
- [다나와의 도시바 CANVIO BASICS 5 2TB](https://prod.danawa.com/info/?pcode=20274074): 2.5인치, USB 전원, 보증 3년. 157,500원은 쿠팡과 도시바 인증판매원의 값이고, 모델 번호 HDTB520AK3AA는 다른 판매 상품(179,000원)의 이름에 있다.
- [도시바 유럽의 Canvio Basics 페이지](https://www.toshiba-storage.com/products/canvio-basics/): USB 전원(최대 900 mA), USB 3.2 Gen 1, NTFS, 보증 2년. 이 페이지의 2TB는 유럽 판(HDTB520EK3AA)이다.
- [씨게이트 한국의 One Touch 페이지](https://www.seagate.com/kr/ko/products/external-hard-drives/one-touch-external-drives/?sku=STKZ5000400): 5TB 블랙의 모델 번호 STKZ5000400, 시스템 요구 사항(Windows, macOS, Chrome OS). [씨게이트의 리눅스 안내](https://www.seagate.com/kr/ko/support/kb/seagate-products-linux-and-unix-support/)에는 리눅스에 대한 기술 지원을 하지 않는다고 적혀 있다.
- 접은 제품의 다나와 페이지("견준 제품"의 링크)와 다나와 검색: ADATA HD710 Pro 2TB는 값 견주기가 없고 해외 구매 280,100원(쿠팡)이 나온다. ADATA HC660 2TB는 오픈마켓 상품만 나오고 이름에 모델 번호가 없다.
- [시놀로지 DSM 규격의 Hyper Backup 페이지](https://www.synology.com/ko-kr/dsm/7.2/software_spec/hyper_backup): 백업 대상에 "외부 장치"가 있다. 대상에는 빈 자리가 8 GB 넘게 있어야 한다. 백업 파일(`.hbk`)은 Hyper Backup, Hyper Backup Explorer, Hyper Backup Vault로만 읽는다. Hyper Backup Explorer는 PC 프로그램이고(Windows, macOS, Ubuntu 18.04 ~ 24.04 LTS) 지난 판을 골라 꺼낸다.
- [시놀로지 DSM 규격의 외부 장치 페이지](https://www.synology.com/en-global/dsm/7.4/software_spec/external_devices_printing) (DSM 7.4 판. NAS는 7.2.2인데 7.2 판 페이지에서는 이 표가 열리지 않았다): 외장 디스크에서 받는 파일 시스템과 DSM에서 포맷할 수 있는 파일 시스템.
- [시놀로지 포럼의 글](https://www.synoforum.com/threads/determine-size-of-wd-elements-backed-up-with-hyper-backup-under-dsm-7-on-windows-10.10842/) (2023-04-06): DS218+, DS220+, DS1520+를 WD Elements에 Hyper Backup으로 백업하는 사용자. 기록에는 백업이 끝났다고 나왔고, 디스크가 차 간다는 경고를 받았으며, 그 디스크가 윈도 노트북에서는 보이지 않았다. 디스크의 용량과 종류(휴대용인지)는 글에 없다.
- [시놀로지 커뮤니티의 글](https://community.synology.com/enu/forum/1/post/147109) (2021-09): DS220+에 Seagate 5TB 외장하드를 꽂아 Hyper Backup으로 3.43 TB를 백업하는 데 52시간 32분(18 MB/s)이 걸렸고, 파일 몇 개를 되살려 봤다는 사용자.

**검색 요약으로만 본 것** (원문을 열어 보지 않았다)
- "전체 시스템" 백업의 대상은 다른 시놀로지 NAS나 C2뿐이다.
- DSM에서 exFAT를 쓰려면 exFAT Access 패키지를 깐다.
- ST2000DM008은 기록 방식이 SMR이다.
- DS220+에서 1.6 TB를 USB 외장하드에 Hyper Backup으로 백업하는 데 72시간이 넘게 걸렸다는 사용자 글 (같은 양을 그대로 복사하면 9시간쯤이었다고 한다).

**다른 조사에서 온 값** (이 기록을 쓰며 다시 확인하지 않았다)
- NAS의 빈 칸에 넣을 디스크 2TB 약 33만 원, 4TB 약 34만 원.
