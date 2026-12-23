//! 로봇 컨트롤러 (docs/decisions/0023-robot-controller.md, 0024-servo-bus.md).
//!
//! 로봇 설정 확인, 포트 목록, 값 적용(0024 만드는 순서 2~3), 맨 서보 확인(만드는 순서 5), 영점 재기와 시험
//! 순서 실행(0034)이 있다. 레포 루트에서 돌린다:
//!
//!     cargo run -p horibot-controller -- settings
//!     cargo run -p horibot-controller -- apply --port COM5            (바꿀 칸만 보여 준다)
//!     cargo run -p horibot-controller -- apply --port COM5 --yes      (쓴다)
//!     cargo run -p horibot-controller -- check --port COM5 --id 20    (할 일을 보여 주고 상태를 읽는다)
//!     cargo run -p horibot-controller -- check --port COM5 --id 20 --yes
//!     cargo run -p horibot-controller -- check-state --port COM5 --id 20
//!     cargo run -p horibot-controller -- zero --port COM5 --joint j2 [--yes]
//!     cargo run -p horibot-controller -- run --script <파일> --port COM5 [--yes]
//!     cargo run -p horibot-controller -- run --script <파일> --sim 127.0.0.1:5600 --yes
//!     horibot-controller selfcheck                                    (컨트롤러 파이: 판과 실행 환경)
//!     cargo run -p horibot-controller -- serve --sim 127.0.0.1:5600    (컨트롤러 서비스, 0047)
//!
//! 컨트롤러 파이(리눅스)에서 실물 서보로 `run`을 돌리면 실행 루프 스레드를 코어 3에 묶고 SCHED_FIFO 80으로
//! 돌리며 메모리를 잠근다. 기록은 다른 코어의 낮은 우선순위 스레드가 쓴다 (0026의 2, 5).

use std::collections::BTreeSet;
use std::fs;
use std::io::{self, BufRead, IsTerminal, Write};
use std::net::{SocketAddr, TcpListener};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::sync::{Arc, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use chrono::Local;
use horibot_controller::bus_timing;
use horibot_controller::check::{
    self, BENCH_RANGE, Check, Console, SPARE_IDS, STEPS, Terminal, WallClock,
};
use horibot_controller::collision::{self, Fingers, Model};
use horibot_controller::correction;
use horibot_controller::gamepad::{Buzz, Gamepad, PadShared, PadState, Press};
use horibot_controller::installation::{self, Installation};
use horibot_controller::jog::JogKit;
use horibot_controller::joints::{BENCH_CAPS, Caps, Joints, Servo, Snapshot};
use horibot_controller::poses;
use horibot_controller::prepare::{self, Change};
use horibot_controller::record::{self, Log};
use horibot_controller::recorder;
use horibot_controller::rt;
use horibot_controller::runloop::{Mode, RunLoop};
use horibot_controller::runner::{Runner, Script, Status, Step};
use horibot_controller::server;
use horibot_controller::service::{
    CameraPowerOff, Config, Pace, PowerOff, RecordsSetup, Service, UpkeepSetup,
};
use horibot_controller::settings::{Direction, GRIPPER_NAME, JOINT_NAMES, Joint, Settings};
use horibot_controller::system::{self, CameraPi, Environment, LoopStats, LoopThread};
use horibot_controller::tls;
use horibot_controller::trial::{self, Trials};
use horibot_controller::upkeep::{self, Probes};
use horibot_controller::zero;
use horibot_servo::feetech::registers::{self as reg, BAUD_RATES, Register};
use horibot_servo::feetech::{Bus, Error, SerialLink, ServoBus};
use horibot_servo::sim::{SimBus, SimServo};
use serde_json::{Value, json};

const USAGE: &str = "\
쓰는 법: horibot-controller <명령> [옵션]

명령:
  settings            로봇 설정과 설치 설정을 읽어 검사하고 보여 준다
  model               로봇 모델 파일(JSON)을 쓴다: 기구학, 도구 끝점, 관절 한계, 이름 붙은 자세, 부딪힘 검사의
                      기준. PC의 로봇 모듈(길 찾기)과 카메라 캘리브레이션 모듈이 읽는다 (0046). --out이 없으면
                      화면에 낸다. 서보에 닿지 않는다
  ports               이 컴퓨터의 시리얼 포트를 보여 준다
  apply               값 적용: 서보의 EEPROM을 로봇 설정과 견주어 다른 칸을 보여 주고,
                      --yes가 있으면 쓴다. 토크가 꺼져 있어야 하고, 서보는 움직이지 않는다
  check               맨 서보 확인: 로봇에 달지 않은 서보 하나의 동작을 단계마다 본다.
                      --yes가 없으면 할 일을 보여 주고 서보 상태를 한 번 읽는다 (움직이지 않는다).
                      --yes가 있으면 서보가 움직인다. --only로 단계를 고르면 그 단계만 한다
  check-state         맨 서보의 상태만 읽는다 (끊김 확인). 서보는 움직이지 않는다.
                      --situation이 없으면 상황을 묻는다
  zero                영점 재기: 관절 하나(--joint)의 영점 핀 자리를 읽어 위치 오프셋을 굽는다.
                      --yes가 없으면 지금 상태와 할 일만 보여 준다. --yes가 있으면 방향을 재고(로봇
                      설정에 방향이 없으면) 핀 자리를 읽어 굽는다. 토크가 꺼져 있어야 하고 움직이지 않는다.
                      그리퍼(--joint gripper)는 손가락끼리 맞닿은 자리를 읽고, 방향은 --direction으로 준다
  run                시험 순서(--script)를 실행 루프로 돌린다. --yes가 없으면 순서를 검사해 보여 주고
                      서보 상태만 읽는다. --yes가 있으면 서보가 움직인다. 움직이기 전에 지금 팔 자세에서
                      순서의 모든 움직이기를 부딪힘 검사로 거르고(로봇 설정 옆의 collision/), 막히면 시작하지
                      않는다. 리눅스에서 실물 서보로 돌리면 실행 루프를 실시간으로 돌린다 (코어 3, SCHED_FIFO 80).
                      리눅스에서 --yes로 돌리면 게임패드가 있어야 한다. 버튼은 둘이다: A는 다음(A를 눌러야 토크를
                      켜고 시작하고, 멈춤에서 넘어간다), B는 멈춤(언제든 그 자리에 서서 끝낸다). 키보드 Enter는
                      멈춤에서 다음, 움직이거나 버티는 동안은 서기다 (리눅스가 아니면 Enter만 쓴다). 기록 폴더의
                      남은 공간이 5 GB 아래면 시작하지 않는다
  timing              서보 통신 시간 재기: 로봇 설정의 서보(그리퍼 포함)를 다 이은 채 짧은 읽기, 상태 읽기,
                      동기 읽기, 한 박자(동기 쓰기 + 동기 읽기)를 실행 루프처럼 10 ms마다 잰다.
                      --yes가 없으면 서보의 토크와 응답 지연만 읽어 보인다. 토크가 꺼져 있어야 하고
                      서보는 움직이지 않는다 (토크 한도에 읽은 값을 다시 쓰고, 응답 지연이 0이 아니면
                      잠근 채 0으로 바꿔 한 번 더 잰다). 리눅스에서는 실행 루프처럼 실시간으로 잰다
  selfcheck           판(커밋), 로봇 설정, 설치 설정, 실행 환경(부팅 인자, 클럭 정책, 시각, 실시간 설정), 서보
                      어댑터 경로를 보여 준다. 로봇 설정이나 설치 설정을 읽지 못하면 실패한다. 서보에 닿지 않는다
  serve               컨트롤러 서비스: 늘 돌며 API 서버(웹소켓, --listen)로 손님을 받고, 컨트롤러 파이에서는
                      게임패드도 읽는다 (0047). 꺼짐(토크 꺼짐)에서 시작해 서보를 읽기만 하고, 일어나기·쉬러
                      가기·끄기와 이동은 손님(명령 줄 도구 horibot-remote, 게임패드)이 시킨다. 토크가 켜진 팔을
                      만나면 이어받아 버틴다. --port(서보)나 --sim(시뮬레이션, 쉬는 자세에서 시작한다)에 붙는다.
                      둘 다 없으면 /dev/serial/by-id/의 서보 어댑터 하나에 붙는다. 끄기를 마치면 끝난다
                      (--power-off면 남은 기록을 올리고 \"꺼도 된다\"를 알린 뒤 컴퓨터를 끈다). 리눅스에서 Ctrl+C나
                      SIGTERM을 받으면 움직임을 감속해 세우고 토크를 켠 채 끝낸다 (다시 띄우면 이어받는다).
                      기록 폴더 이름은 시계가 맞은 뒤에 짓는다 (90초까지 기다리고, 못 맞으면 이름에 unsynced를
                      단다. 그동안에도 API와 제어는 돈다). 남은 공간이 5 GB 아래면 기록을 열지 않는다 (제어는 돈다).
                      컨트롤러 파이에서는 systemd 유닛 horilab-controller로 늘 돈다

  컨트롤러 파이에서 서비스가 돌고 있으면 서보 포트를 쓰는 명령(apply, check, check-state, zero, run, timing,
  손으로 띄운 serve)은 돌지 않는다: 팔이 꺼짐일 때 PC에서 uv run tools/deploy.py stop <파이>로 멈춘 뒤 한다

옵션:
  --settings <파일>   로봇 설정 파일. 기본 data/robot.toml (레포 루트에서 돌릴 때)
  --installation <파일>  설치 설정 파일 (도구 끝점, 사람이 서는 쪽, 안전 평면, 로봇 이름). 기본은 컨트롤러 파이의
                      /var/lib/horilab/settings/installation.toml, 없으면 로봇 설정 옆의 installation.toml
  --calibration <파일>  보정 결과 파일 (관절 각 보정과 축 기울기, 0049의 5). 기본은 컨트롤러 파이의
                      /var/lib/horilab/settings/calibration.toml, 없으면 로봇 설정 옆의 calibration.toml. none이면
                      보정 없이 (서보 각이 관절 각이다). 무게 모형은 로봇 설정 옆의 masses.json이다
  --port <포트>       서보 어댑터 포트 (예: COM5, /dev/ttyACM0)
  --joint <이름>      이 관절만 (여러 번 줄 수 있다, 그리퍼는 gripper). 기본은 로봇 설정의 모든 관절
  --id <ID>           맨 서보의 ID (check, check-state)
  --yes               보여 준 대로 서보에 쓰거나 움직인다
  --only <단계,단계>  맨 서보 확인에서 이 단계만 한다 (예: state,overload_hold,voltage)
  --situation <1~4>   끊김 확인의 상황 (check-state): 1 프로그램을 끈 뒤, 2 USB를 뺐다 꽂은 뒤,
                      3 + 플러그를 뺀 채, 4 + 플러그를 다시 꽂은 뒤
  --records <폴더>    기록 폴더. 기본 records (그 아래 servo/, run/에 쓴다)
  --direction <1|-1>  영점을 잴 때 방향을 재지 않고 이 값을 쓴다 (zero)
  --script <파일>     시험 순서 (run). 쓰는 법은 crates/controller/src/runner.rs
  --out <파일>        쓸 파일 (model)
  --sim <주소>        서보 대신 시뮬레이션 서버에 붙는다 (run, serve, 예: 127.0.0.1:5600)
  --no-realtime       리눅스에서도 실행 루프를 보통 스레드로 돌린다 (run, timing, serve. 실시간 설정이 안 걸릴
                      때만)
  --listen <주소>     API 서버의 주소 (serve, 기본 127.0.0.1:5700. 집 랜의 다른 컴퓨터가 붙으려면 0.0.0.0:5700.
                      컨트롤러 파이의 유닛은 [::]:5700: 리눅스에서는 IPv6와 IPv4를 같이 듣는다)
  --auto              자동 모드로 시작한다 (serve --sim에서만: 사람이 없는 판)
  --pace <real|fast>  실행 루프의 박자 (serve --sim --auto에서만 fast: 팔이 일하는 동안 벽시계를 기다리지 않는다.
                      시험과 리허설용. 기본 real)
  --pendant <폴더>    펜던트 화면 파일을 이 폴더에서 낸다 (serve. 기본은 실행 파일 옆의 pendant/가 있으면 그것.
                      PC에서는 pendant/app/dist: `corepack pnpm build`로 만든다, 0048의 9)
  --https <주소>      API와 펜던트 화면을 이 주소에서 HTTPS로도 낸다 (serve, --tls와 같이. 컨트롤러 파이의 유닛은
                      [::]:443). 인증서를 읽지 못하거나 주소를 열지 못하면 HTTPS 없이 뜨고 살필 것에 올린다 (0048의 7)
  --tls <파일>        HTTPS의 열쇠와 인증서 사슬을 묶은 PEM 파일 (예: /var/lib/horilab/tls/home.pem. 컨트롤러 파이는
                      켤 때 NAS에서 받아 온다)
  --power-off         끄기를 마치면 남은 기록을 올리고(2분까지) \"꺼도 된다\"를 이벤트와 게임패드 떨림으로 알린 뒤
                      이 컴퓨터를 끈다 (serve, 실물에서만. 컨트롤러 파이의 유닛이 준다. sudo 규칙은 처음 설정)
  --camera-off <사용자@호스트>
                      끄기에서 남은 기록을 올린 뒤 이 카메라 파이에 SSH로 붙어(명령 없이: 카메라 파이의 강제 명령이
                      끈다) 끄고, 꺼지는 것을 1분까지 지켜본다 (serve --power-off. 예: horilab-poweroff@hori2.local).
                      여러 번 주면 같이 끈다. \"꺼도 된다\"에 파이마다 봤는지를 싣는다. --camera-off-key,
                      --camera-off-known-hosts가 같이 있어야 한다
  --camera-off-key <파일>
                      카메라 파이를 끄기만 할 수 있는 SSH 열쇠 (예: /var/lib/horilab/keys/camera-pi-poweroff)
  --camera-off-known-hosts <파일>
                      카메라 파이의 호스트 키 (예: /var/lib/horilab/keys/known_hosts). 다른 키면 붙지 않는다
  --poses <파일>      응용 자세 파일 (serve, 0050의 6). 없으면 실물은 컨트롤러 파이의
                      /var/lib/horilab/settings/poses.toml(설정 폴더가 있을 때), 시뮬레이션과 설정 폴더가 없는
                      컴퓨터는 파일 없이 메모리에만 둔다 (판마다 빈 채로 시작하고 바뀜은 기록에 남는다)
  --upload-status <파일>
                      업로드 유닛이 성공할 때마다 그 올리기를 시작한 유닉스 시각 [s]을 한 줄로 쓰는 파일 (serve. 예:
                      /var/lib/horilab/upload/last-ok). 상태의 기록 칸에 마지막으로 올린 때와 못 올린 기록을 싣고,
                      올리기가 끊기면 살필 것에 올린다. 없으면 올리기를 보지 않는다
  --no-collision      부딪힘 검사를 끈다 (run. 팔을 다 조립하지 않은 시험대처럼 형상이 실물과 다를 때만.
                      기록에 남는다)
  --hold-max <초>     순서의 버티기를 이 시간까지로 줄인다 (run --sim에서만. 시뮬레이션은 온도를 흉내 내지
                      않아 오래 버텨도 새로 볼 것이 없다. 기록에 남는다)
  --no-gamepad        게임패드 없이 Enter로만 돌린다 (run, 리눅스. 기록에 남는다)
  --trial <값>        이번 실행에만 서보 게인, 서보 안 가속 상한, 실행 루프 값(처짐 보정 이득, 목표 앞당김, 출발
                      밀어 주기)을 바꿔 본다 (run, 여러 번 준다. 예: j2,j3:p_gain=48, acceleration=0,
                      sag_breakaway_deg_s=0. 관절을 적지 않으면 순서의 모든 팔
                      관절). 토크를 켠 뒤 쓰고 순서가 끝나면 되돌린다. 받는 값은 crates/controller/src/trial.rs (0042)
  --count <n>         동작마다 되풀이할 횟수 (timing, 기본 300)
";

/// 서보 응답 하나를 더 기다리는 여유. 서보 준비는 박자가 없어 넉넉히 둔다.
const LATENCY: Duration = Duration::from_millis(20);
/// 실행 루프가 박자마다 응답을 기다리는 여유
const LOOP_LATENCY: Duration = Duration::from_millis(5);
/// 실행 루프의 주기 (100 Hz, 0032의 후보)
const LOOP_PERIOD: Duration = Duration::from_millis(10);

#[derive(Debug, PartialEq)]
enum Command {
    Settings,
    Model,
    Ports,
    Apply,
    Check,
    CheckState,
    Zero,
    Run,
    Timing,
    SelfCheck,
    Serve,
}

#[derive(Debug)]
struct Options {
    command: Command,
    settings: PathBuf,
    /// 설치 설정 파일. 없으면 [`installation::default_path`]
    installation: Option<PathBuf>,
    /// 보정 결과 파일 (`none`이면 보정 없이). 없으면 [`correction::default_path`]
    calibration: Option<PathBuf>,
    port: Option<String>,
    joints: Vec<String>,
    id: Option<u8>,
    yes: bool,
    only: Vec<String>,
    situation: Option<usize>,
    records: PathBuf,
    direction: Option<Direction>,
    script: Option<PathBuf>,
    /// 쓸 파일 (model)
    out: Option<PathBuf>,
    sim: Option<String>,
    no_realtime: bool,
    no_collision: bool,
    hold_max: Option<f64>,
    no_gamepad: bool,
    count: Option<usize>,
    /// --trial로 준 시험 값 (읽기는 순서를 읽은 뒤에 한다: 순서의 관절이 있어야 한다)
    trials: Vec<String>,
    /// API 서버의 주소 (serve)
    listen: Option<SocketAddr>,
    /// 자동 모드로 시작한다 (serve --sim)
    auto: bool,
    /// 실행 루프의 박자 (serve --sim --auto만 빠른 박자)
    pace: Pace,
    /// 펜던트 화면 파일의 폴더 (serve)
    pendant: Option<PathBuf>,
    /// HTTPS의 주소 (serve)
    https: Option<SocketAddr>,
    /// HTTPS의 열쇠와 인증서 사슬 (serve)
    tls: Option<PathBuf>,
    /// 끄기를 마치면 남은 기록을 올리고 컴퓨터를 끈다 (serve, 컨트롤러 파이)
    power_off: bool,
    /// 끄기에서 끌 카메라 파이들 (`사용자@호스트`, serve --power-off)
    camera_off: Vec<String>,
    /// 카메라 파이를 끄기만 할 수 있는 열쇠
    camera_off_key: Option<PathBuf>,
    /// 카메라 파이의 호스트 키
    camera_off_known_hosts: Option<PathBuf>,
    /// 업로드 유닛이 성공할 때마다 쓰는 파일 (serve)
    upload_status: Option<PathBuf>,
    /// 응용 자세 파일 (serve). 없으면 [`Options::poses_path`]
    poses: Option<PathBuf>,
}

impl Options {
    /// 끄기에서 끌 카메라 파이들 (`--camera-off`와 그 열쇠, known_hosts가 다 있을 때. 아니면 비었다).
    fn camera_pis(&self) -> Vec<CameraPi> {
        let (Some(key), Some(known_hosts)) = (&self.camera_off_key, &self.camera_off_known_hosts)
        else {
            return Vec::new();
        };
        self.camera_off
            .iter()
            .map(|target| CameraPi {
                target: target.clone(),
                key: key.clone(),
                known_hosts: known_hosts.clone(),
            })
            .collect()
    }

    /// 읽을 설치 설정 파일: --installation, 없으면 컨트롤러 파이에 깔린 것, 그것도 없으면 로봇 설정 옆의 처음 값.
    fn installation_path(&self) -> PathBuf {
        self.installation
            .clone()
            .unwrap_or_else(|| installation::default_path(&self.settings))
    }

    /// 읽을 보정 결과 파일: --calibration, 없으면 컨트롤러 파이에 깔린 것, 그것도 없으면 로봇 설정 옆의 처음 값.
    fn calibration_path(&self) -> PathBuf {
        self.calibration
            .clone()
            .unwrap_or_else(|| correction::default_path(&self.settings))
    }

    /// 응용 자세 파일 (0050의 6): --poses, 없으면 실물은 컨트롤러 파이의 설정 폴더에 둔다 (폴더가 있을 때).
    /// 시뮬레이션과 설정 폴더가 없는 컴퓨터는 없다 (메모리에만 둔다).
    fn poses_path(&self) -> Option<PathBuf> {
        if let Some(path) = &self.poses {
            return Some(path.clone());
        }
        let pi = Path::new(poses::PI_PATH);
        let folder = pi.parent().is_some_and(Path::is_dir);
        (self.sim.is_none() && folder).then(|| pi.to_path_buf())
    }

    /// 로봇 설정과 설치 설정, 관절 각 보정을 읽어 단다.
    fn installed_settings(&self) -> Result<(Settings, Installation, PathBuf), String> {
        let path = self.installation_path();
        let (settings, installation) =
            Settings::load_calibrated(&self.settings, &path, &self.calibration_path())?;
        Ok((settings, installation, path))
    }
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Options, String> {
    let mut command = None;
    let mut options = Options {
        command: Command::Settings,
        settings: PathBuf::from("data/robot.toml"),
        installation: None,
        calibration: None,
        port: None,
        joints: Vec::new(),
        id: None,
        yes: false,
        only: Vec::new(),
        situation: None,
        records: PathBuf::from("records"),
        direction: None,
        script: None,
        out: None,
        sim: None,
        pace: Pace::Real,
        no_realtime: false,
        no_collision: false,
        hold_max: None,
        no_gamepad: false,
        count: None,
        trials: Vec::new(),
        listen: None,
        auto: false,
        pendant: None,
        https: None,
        tls: None,
        power_off: false,
        camera_off: Vec::new(),
        camera_off_key: None,
        camera_off_known_hosts: None,
        upload_status: None,
        poses: None,
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--settings" => {
                options.settings = PathBuf::from(args.next().ok_or("--settings 뒤에 파일이 없다")?)
            }
            "--installation" => {
                options.installation = Some(PathBuf::from(
                    args.next().ok_or("--installation 뒤에 파일이 없다")?,
                ))
            }
            "--calibration" => {
                options.calibration = Some(PathBuf::from(
                    args.next().ok_or("--calibration 뒤에 파일이 없다")?,
                ))
            }
            "--poses" => {
                options.poses = Some(PathBuf::from(
                    args.next().ok_or("--poses 뒤에 파일이 없다")?,
                ))
            }
            "--port" => options.port = Some(args.next().ok_or("--port 뒤에 포트가 없다")?),
            "--joint" => options
                .joints
                .push(args.next().ok_or("--joint 뒤에 이름이 없다")?),
            "--id" => {
                let text = args.next().ok_or("--id 뒤에 ID가 없다")?;
                options.id = Some(
                    text.parse()
                        .map_err(|_| format!("ID는 0~252의 수다: {text}"))?,
                );
            }
            "--yes" => options.yes = true,
            "--only" => {
                let text = args.next().ok_or("--only 뒤에 단계 이름이 없다")?;
                for name in text.split(',').filter(|name| !name.is_empty()) {
                    if !STEPS.iter().any(|(step, _)| *step == name) {
                        let names: Vec<&str> = STEPS.iter().map(|(step, _)| *step).collect();
                        return Err(format!(
                            "모르는 단계다: {name} (단계: {})",
                            names.join(", ")
                        ));
                    }
                    options.only.push(name.to_owned());
                }
            }
            "--situation" => {
                let text = args.next().ok_or("--situation 뒤에 번호가 없다")?;
                let number = text
                    .parse()
                    .ok()
                    .filter(|n| check::situation_name(*n).is_some());
                options.situation =
                    Some(number.ok_or_else(|| format!("상황은 1~4의 번호다: {text}"))?);
            }
            "--records" => {
                options.records = PathBuf::from(args.next().ok_or("--records 뒤에 폴더가 없다")?)
            }
            "--direction" => {
                let text = args.next().ok_or("--direction 뒤에 1이나 -1이 없다")?;
                options.direction = Some(match text.as_str() {
                    "1" => Direction::Same,
                    "-1" => Direction::Reversed,
                    _ => return Err(format!("방향은 1이나 -1이다: {text}")),
                });
            }
            "--script" => {
                options.script = Some(PathBuf::from(
                    args.next().ok_or("--script 뒤에 파일이 없다")?,
                ))
            }
            "--out" => {
                options.out = Some(PathBuf::from(args.next().ok_or("--out 뒤에 파일이 없다")?))
            }
            "--sim" => options.sim = Some(args.next().ok_or("--sim 뒤에 주소가 없다")?),
            "--pace" => {
                options.pace = match args
                    .next()
                    .ok_or("--pace 뒤에 real이나 fast가 없다")?
                    .as_str()
                {
                    "real" => Pace::Real,
                    "fast" => Pace::Fast,
                    other => return Err(format!("--pace는 real이나 fast다: {other}")),
                }
            }
            "--no-realtime" => options.no_realtime = true,
            "--no-collision" => options.no_collision = true,
            "--no-gamepad" => options.no_gamepad = true,
            "--hold-max" => {
                let text = args.next().ok_or("--hold-max 뒤에 초가 없다")?;
                options.hold_max = Some(
                    text.parse()
                        .ok()
                        .filter(|&s: &f64| s.is_finite() && s > 0.0)
                        .ok_or_else(|| format!("--hold-max는 0보다 큰 초다: {text}"))?,
                );
            }
            "--trial" => options.trials.push(
                args.next()
                    .ok_or("--trial 뒤에 값이 없다 (예: j2:p_gain=48)")?,
            ),
            "--count" => {
                let text = args.next().ok_or("--count 뒤에 횟수가 없다")?;
                options.count = Some(
                    text.parse()
                        .ok()
                        .filter(|&n: &usize| n > 0)
                        .ok_or_else(|| format!("횟수는 1 이상의 수다: {text}"))?,
                );
            }
            "--listen" => {
                let text = args.next().ok_or("--listen 뒤에 주소가 없다")?;
                options.listen = Some(text.parse().map_err(|_| {
                    format!("--listen은 주소:포트다 (예: 0.0.0.0:5700, [::]:5700): {text}")
                })?);
            }
            "--auto" => options.auto = true,
            "--pendant" => {
                options.pendant = Some(PathBuf::from(
                    args.next().ok_or("--pendant 뒤에 폴더가 없다")?,
                ))
            }
            "--https" => {
                let text = args.next().ok_or("--https 뒤에 주소가 없다")?;
                options.https = Some(text.parse().map_err(|_| {
                    format!("--https는 주소:포트다 (예: [::]:443, 127.0.0.1:5743): {text}")
                })?);
            }
            "--tls" => {
                options.tls = Some(PathBuf::from(args.next().ok_or("--tls 뒤에 파일이 없다")?))
            }
            "--power-off" => options.power_off = true,
            "--camera-off" => options.camera_off.push(
                args.next()
                    .ok_or("--camera-off 뒤에 사용자@호스트가 없다")?,
            ),
            "--camera-off-key" => {
                options.camera_off_key = Some(PathBuf::from(
                    args.next().ok_or("--camera-off-key 뒤에 파일이 없다")?,
                ))
            }
            "--camera-off-known-hosts" => {
                options.camera_off_known_hosts = Some(PathBuf::from(
                    args.next()
                        .ok_or("--camera-off-known-hosts 뒤에 파일이 없다")?,
                ))
            }
            "--upload-status" => {
                options.upload_status = Some(PathBuf::from(
                    args.next().ok_or("--upload-status 뒤에 파일이 없다")?,
                ))
            }
            "-h" | "--help" => return Err(String::new()),
            name if command.is_none() && !name.starts_with('-') => {
                command = Some(match name {
                    "settings" => Command::Settings,
                    "model" => Command::Model,
                    "ports" => Command::Ports,
                    "apply" => Command::Apply,
                    "check" => Command::Check,
                    "check-state" => Command::CheckState,
                    "zero" => Command::Zero,
                    "run" => Command::Run,
                    "timing" => Command::Timing,
                    "selfcheck" => Command::SelfCheck,
                    "serve" => Command::Serve,
                    other => return Err(format!("모르는 명령이다: {other}")),
                })
            }
            other => return Err(format!("모르는 옵션이다: {other}")),
        }
    }
    options.command = command.ok_or("명령이 없다")?;
    let needs_port = matches!(
        options.command,
        Command::Apply | Command::Check | Command::CheckState | Command::Zero | Command::Timing
    );
    if needs_port && options.port.is_none() {
        return Err(
            "이 명령에는 --port가 있어야 한다 (포트 목록: horibot-controller ports)".to_owned(),
        );
    }
    let needs_id = matches!(options.command, Command::Check | Command::CheckState);
    if needs_id && options.id.is_none() {
        return Err("이 명령에는 맨 서보의 --id가 있어야 한다 (예비 서보는 20)".to_owned());
    }
    if options.command == Command::Zero && options.joints.len() != 1 {
        return Err("영점은 관절 하나씩 잰다: --joint를 하나 준다".to_owned());
    }
    if options.command == Command::Run {
        if options.script.is_none() {
            return Err("run에는 --script가 있어야 한다".to_owned());
        }
        if options.port.is_some() == options.sim.is_some() {
            return Err("run은 --port(서보)나 --sim(시뮬레이션) 가운데 하나에 붙는다".to_owned());
        }
    }
    if options.command == Command::Serve && options.port.is_some() && options.sim.is_some() {
        return Err(
            "serve는 --port(서보)나 --sim(시뮬레이션) 가운데 하나에 붙는다 (둘 다 없으면 서보 어댑터를 찾는다)"
                .to_owned(),
        );
    }
    if options.power_off && (options.command != Command::Serve || options.sim.is_some()) {
        return Err(
            "--power-off는 실물의 serve에서만 쓴다 (시뮬레이션은 서비스만 끝난다)".to_owned(),
        );
    }
    if options.listen.is_some() && options.command != Command::Serve {
        return Err("--listen은 serve에서만 쓴다".to_owned());
    }
    if options.pendant.is_some() && options.command != Command::Serve {
        return Err("--pendant는 serve에서만 쓴다".to_owned());
    }
    if (options.https.is_some() || options.tls.is_some()) && options.command != Command::Serve {
        return Err("--https와 --tls는 serve에서만 쓴다".to_owned());
    }
    if options.https.is_some() != options.tls.is_some() {
        return Err("--https(주소)와 --tls(인증서)는 같이 준다".to_owned());
    }
    if options.upload_status.is_some() && options.command != Command::Serve {
        return Err("--upload-status는 serve에서만 쓴다".to_owned());
    }
    let camera = [
        !options.camera_off.is_empty(),
        options.camera_off_key.is_some(),
        options.camera_off_known_hosts.is_some(),
    ];
    if camera.contains(&true) {
        if !options.power_off {
            return Err(
                "--camera-off는 serve --power-off와 같이 쓴다 (끄기의 끝에 카메라 파이를 끈다)"
                    .to_owned(),
            );
        }
        if camera.contains(&false) {
            return Err(
                "--camera-off, --camera-off-key, --camera-off-known-hosts는 셋이 같이 있어야 한다"
                    .to_owned(),
            );
        }
    }
    if options.auto && (options.command != Command::Serve || options.sim.is_none()) {
        return Err(
            "--auto는 serve --sim에서만 쓴다 (실물은 수동 모드로 켜고 사람이 바꾼다, 0047의 3)"
                .to_owned(),
        );
    }
    if options.pace == Pace::Fast && !(options.command == Command::Serve && options.auto) {
        return Err(
            "--pace fast는 serve --sim --auto에서만 쓴다 (수동 모드의 허용 신호는 벽시계로 온다)"
                .to_owned(),
        );
    }
    if options.hold_max.is_some() && (options.command != Command::Run || options.sim.is_none()) {
        return Err(
            "--hold-max는 run --sim에서만 쓴다 (실물에서는 순서의 버티기를 그대로 한다)".to_owned(),
        );
    }
    if options.no_gamepad && options.command != Command::Run {
        return Err("--no-gamepad는 run에서만 쓴다".to_owned());
    }
    if !options.trials.is_empty() && options.command != Command::Run {
        return Err("--trial은 run에서만 쓴다".to_owned());
    }
    Ok(options)
}

fn main() -> ExitCode {
    // 죽으면(패닉) 그 자리와 역추적을 표준 오류에 남긴다: 컨트롤러 파이에서는 systemd 기록에 간다 (0026의 3)
    system::install_panic_hook();
    let options = match parse_args(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(error) => {
            if !error.is_empty() {
                eprintln!("{error}\n");
            }
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let result = match options.command {
        Command::Settings => show_settings(&options),
        Command::Model => write_model(&options),
        Command::Ports => show_ports(),
        Command::Apply => apply(&options),
        Command::Check => run_check(&options),
        Command::CheckState => check_state(&options),
        Command::Zero => measure_zero(&options),
        Command::Run => run_script(&options),
        Command::Timing => measure_bus_timing(&options),
        Command::SelfCheck => self_check(&options),
        Command::Serve => serve(&options),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("오류: {error}");
            ExitCode::FAILURE
        }
    }
}

fn show_settings(options: &Options) -> Result<(), String> {
    let settings = Settings::load(&options.settings)?;
    println!("로봇 설정: {}", options.settings.display());
    print!("{}", settings.summary());
    let path = options.installation_path();
    let installation = Installation::load(&path)?;
    println!(
        "\n설치 설정: {} (지문 {})",
        path.display(),
        installation.fingerprint
    );
    print!("{}", installation.summary());
    let calibration = options.calibration_path();
    let (calibrated, _) = Settings::load_calibrated(&options.settings, &path, &calibration)?;
    println!(
        "\n보정 결과: {}\n  {}",
        calibration.display(),
        calibrated.correction.describe()
    );
    Ok(())
}

/// 로봇 모델 파일 (0046의 5): 로봇 설정에 설치 설정과 관절 각 보정을 달아 PC의 모듈이 읽을 값을 쓴다.
fn write_model(options: &Options) -> Result<(), String> {
    let (settings, _) = Settings::load_calibrated(
        &options.settings,
        &options.installation_path(),
        &options.calibration_path(),
    )?;
    let file = collision::robot_file(&settings)?;
    let text = serde_json::to_string_pretty(&file).map_err(|e| e.to_string())?
        + "
";
    match &options.out {
        Some(path) => {
            if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
                std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
            }
            std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))?;
            println!(
                "로봇 모델: {} (기구학 지문 {})",
                path.display(),
                file.kinematics_hash
            );
        }
        None => print!("{text}"),
    }
    Ok(())
}

/// 실행 기록에 남기는 관절 각 보정 (0049의 5): 파일 자리, 지문, 글, 무게 모형의 글. `applied`는 이 순서에 단 것인지다
/// (팔 관절 여섯을 다 쓰는 순서에만 단다). 기록의 서보 값을 같은 변환으로 다시 풀 수 있다.
fn calibration_record(options: &Options, settings: &Settings, applied: bool) -> Value {
    let path = options.calibration_path();
    let masses = correction::masses_path(&options.settings);
    json!({
        "path": path.display().to_string(),
        "fingerprint": settings.correction.fingerprint(),
        "applied": applied && settings.correction.active(),
        "summary": settings.correction.describe(),
        "text": fs::read_to_string(&path).ok(),
        "masses_json": fs::read_to_string(&masses).ok(),
    })
}

fn show_ports() -> Result<(), String> {
    let names = horibot_servo::port_names().map_err(|e| format!("포트를 읽지 못했다: {e}"))?;
    if names.is_empty() {
        println!("시리얼 포트가 없다. 서보 어댑터의 USB를 꽂았는지 본다");
    }
    for name in names {
        println!("{name}");
    }
    for path in system::serial_by_id() {
        println!("{path} (고정 경로: 컨트롤러 파이에서는 이것을 --port로 준다)");
    }
    Ok(())
}

/// 자가 점검: 판, 로봇 설정, 설치 설정, 실행 환경, 실시간 설정, 서보 어댑터 경로 (0026의 2, 4). 배포 명령이 새 판을
/// 켠 뒤 이것으로 판이 도는지 본다. 로봇 설정이나 설치 설정을 읽지 못할 때만 실패한다 (실행 환경은 판이 아니라
/// 파이의 일이다).
fn self_check(options: &Options) -> Result<(), String> {
    println!("{}", system::version());
    let (settings, installation, path) = options.installed_settings()?;
    println!(
        "통과 로봇 설정: {} (관절 {}개{})",
        options.settings.display(),
        settings.joints.len(),
        if settings.gripper.is_some() {
            ", 그리퍼"
        } else {
            ""
        }
    );
    println!(
        "통과 설치 설정: {} (지문 {}, 로봇 이름 {}, 도구 {})",
        path.display(),
        installation.fingerprint,
        installation.robot,
        installation.tool
    );
    let environment = Environment::read();
    for finding in environment.findings() {
        let mark = if finding.ok { "통과" } else { "확인" };
        println!("{mark} {}: {}", finding.name, finding.detail);
    }
    if !cfg!(target_os = "linux") {
        return Ok(());
    }
    if system::service_running() {
        // 시험 스레드를 서비스의 실행 루프와 같은 코어, 같은 우선순위에 걸면 그 박자를 늦춘다
        println!(
            "건너뜀 실시간 설정: 컨트롤러 서비스가 돌고 있다 (걸린 설정은 서비스 기록의 메타데이터 loop에 있다)"
        );
    } else {
        match realtime_trial() {
            Ok(thread) => println!(
                "통과 실시간 설정: 메모리 잠금, {} {}, 코어 {:?}",
                thread.policy, thread.priority, thread.affinity
            ),
            Err(error) => println!("확인 실시간 설정: {error}"),
        }
    }
    let by_id = system::serial_by_id();
    if by_id.is_empty() {
        println!("확인 서보 어댑터: /dev/serial/by-id/에 없다 (USB를 꽂았는지 본다)");
    }
    for path in by_id {
        println!("통과 서보 어댑터: {path}");
    }
    Ok(())
}

/// 서보 통신 시간 재기 ([`bus_timing`], 0024의 만드는 순서 6). --yes가 없으면 서보의 토크와 응답 지연만 읽어
/// 보인다. 리눅스에서는 실행 루프처럼 실시간 스레드(코어 3, SCHED_FIFO 80, 메모리 잠금)에서 잰다.
fn measure_bus_timing(options: &Options) -> Result<(), String> {
    system::refuse_if_service_runs()?;
    let settings = Settings::load(&options.settings)?;
    let servos: Vec<&Joint> = if options.joints.is_empty() {
        let gripper = settings.gripper.as_ref().map(|g| &g.joint);
        settings.joints.iter().chain(gripper).collect()
    } else {
        selected(&settings, &options.joints)?
    };
    let port = options.port.as_deref().unwrap_or_default();
    let baud = BAUD_RATES[0].1;
    let bus = Bus::open(port, baud, LOOP_LATENCY).map_err(|e| e.to_string())?;
    time_servos(options, bus, &servos, record::run_info(port, baud), baud).map(|_| ())
}

/// 열린 버스로 통신 시간을 잰다 ([`measure_bus_timing`]). 잰 기록 폴더를 돌려준다 (--yes가 없으면 없다).
fn time_servos<B: ServoBus + Send + 'static>(
    options: &Options,
    mut bus: B,
    servos: &[&Joint],
    link: Value,
    baud: u32,
) -> Result<Option<PathBuf>, String> {
    let ids: Vec<u8> = servos.iter().map(|joint| joint.id).collect();
    let count = options.count.unwrap_or(bus_timing::DEFAULT_COUNT);
    let period_s = LOOP_PERIOD.as_secs_f64();
    let states = bus_timing::read_servos(&mut bus, &ids)?;
    for (joint, state) in servos.iter().zip(&states) {
        println!(
            "서보 {} ({}): 토크 {}, 응답 지연 7번 = {} ({} µs)",
            state.id,
            joint.name,
            if state.torque_enable == 0 {
                "꺼짐"
            } else {
                "켜짐"
            },
            state.response_delay,
            f64::from(state.response_delay) * bus_timing::RESPONSE_DELAY_STEP_S * 1e6
        );
    }
    let seconds = 2.0 * bus_timing::OPS.len() as f64 * count as f64 * period_s;
    if !options.yes {
        println!(
            "짧은 읽기, 상태 읽기, 동기 읽기, 한 박자(동기 쓰기 + 동기 읽기)를 {} ms마다 {count}번씩 잰다 (길면 {seconds:.0}초). 서보를 움직이지 않는다:",
            period_s * 1000.0
        );
        println!("- 토크가 켜진 서보가 있으면 재지 않는다");
        println!("- 동기 쓰기는 토크 한도에 읽은 값을 그대로 쓴다");
        println!(
            "- 응답 지연(7번)이 0이 아닌 서보가 있으면 잠근 채 0으로 바꿔 한 번 더 잰다 (서보 전원을 껐다 켜면 돌아간다)"
        );
        println!("재려면 --yes를 붙인다");
        return Ok(None);
    }
    if let Some(on) = states.iter().find(|s| s.torque_enable != 0) {
        return Err(format!("서보 {}의 토크가 켜져 있어서 재지 않는다", on.id));
    }
    let off = realtime_off_reason(options);
    let environment = Environment::read();
    if off.is_none() {
        for finding in environment.findings().iter().filter(|f| !f.ok) {
            println!("알림: {}: {}", finding.name, finding.detail);
        }
        rt::lock_memory().map_err(|e| {
            format!(
                "메모리를 잠그지 못했다: {e}. {}. 실시간 없이 재려면 --no-realtime을 붙인다",
                system::LIMITS_HINT
            )
        })?;
    }
    println!(
        "통신 시간을 잰다: 서보 {}개, 동작마다 {count}번 (길면 {seconds:.0}초)",
        ids.len()
    );
    let started = Local::now();
    let realtime = off.is_none();
    let measured = thread::Builder::new()
        .name("timing".to_owned())
        .stack_size(rt::PREFAULT_STACK + 1024 * 1024)
        .spawn(move || {
            let thread = if realtime {
                Some(system::make_loop_thread()?)
            } else {
                None
            };
            let mut clock = bus_timing::RtClock::default();
            let run = bus_timing::measure(&mut bus, &ids, count, period_s, baud, &mut clock)?;
            Ok::<_, String>((thread, run, bus))
        })
        .map_err(|e| format!("재는 스레드를 띄우지 못했다: {e}"))?
        .join()
        .map_err(|_| "재는 스레드가 죽었다".to_owned())?;
    let (thread, run, bus) = measured?;
    let folder = record::new_record_dir(&options.records, "servo", "timing", &started)?;
    let samples = folder.join("samples.csv");
    fs::write(&samples, run.samples_csv())
        .map_err(|e| format!("{}를 쓰지 못했다: {e}", samples.display()))?;
    let stats = record::link_stats_json(bus.stats());
    let mut meta = json!({
        "kind": "servo-timing",
        "started": record::time_text(&started),
        "ended": record::time_text(&Local::now()),
        "run": link,
        "program": system::version(),
        "environment": environment.to_json(),
        "realtime": match off {
            None => "재는 스레드: 코어 3, SCHED_FIFO 80, 메모리 잠금".to_owned(),
            Some(why) => format!("끔: {why}"),
        },
        "loop_thread": thread.as_ref().map_or(Value::Null, LoopThread::to_json),
        "link_stats": stats,
        "garbled": record::garbled_json(bus.garbled()),
    });
    if let (Some(meta), Value::Object(result)) = (meta.as_object_mut(), run.to_json()) {
        meta.extend(result);
    }
    record::write_json(&folder.join("meta.json"), &meta)?;
    print!("{}", run.report());
    println!("기록: {}", folder.display());
    Ok(Some(folder))
}

/// 실행 루프와 같은 실시간 설정을 시험 스레드에 걸어 본다 (메모리 잠금, 코어 3, SCHED_FIFO 80).
fn realtime_trial() -> Result<LoopThread, String> {
    rt::lock_memory()
        .map_err(|e| format!("메모리를 잠그지 못했다: {e}. {}", system::LIMITS_HINT))?;
    thread::Builder::new()
        .name("realtime-trial".to_owned())
        .stack_size(rt::PREFAULT_STACK + 1024 * 1024)
        .spawn(system::make_loop_thread)
        .map_err(|e| format!("시험 스레드를 띄우지 못했다: {e}"))?
        .join()
        .map_err(|_| "시험 스레드가 죽었다".to_owned())?
}

/// 고른 관절. 고르지 않았으면 로봇 설정의 모든 관절.
fn selected<'a>(settings: &'a Settings, names: &[String]) -> Result<Vec<&'a Joint>, String> {
    if names.is_empty() {
        return Ok(settings.joints.iter().collect());
    }
    names
        .iter()
        .map(|name| {
            // 그리퍼 서보도 관절처럼 이름으로 고른다 (영점, 값 적용)
            settings
                .servo(name)
                .ok_or_else(|| format!("로봇 설정에 없는 관절이다: {name}"))
        })
        .collect()
}

fn changes_json(changes: &[Change]) -> Value {
    let changes: serde_json::Map<String, Value> = changes
        .iter()
        .map(|change| {
            (
                change.register.name.to_owned(),
                json!([change.current, change.target]),
            )
        })
        .collect();
    Value::Object(changes)
}

/// 값 적용 (0024): 서보마다 다른 칸을 보여 주고, --yes면 쓴 뒤 다시 읽어 확인한다.
/// 쓰기 전 덤프를 먼저 기록에 남기고 쓴다. 중간에 실패해도 되돌릴 자리가 남는다.
fn apply(options: &Options) -> Result<(), String> {
    system::refuse_if_service_runs()?;
    let settings = Settings::load(&options.settings)?;
    let joints = selected(&settings, &options.joints)?;
    let port = options.port.as_deref().unwrap_or_default();
    let baud = BAUD_RATES[0].1;
    let mut bus = Bus::open(port, baud, LATENCY).map_err(|e| e.to_string())?;

    let mut found = Vec::new();
    for joint in joints {
        let before = prepare::inspect(&mut bus, joint)?;
        let changes = prepare::plan(&joint.eeprom, &before)?;
        if changes.is_empty() {
            println!(
                "{} (ID {}, {}): 로봇 설정과 같다",
                joint.name, joint.id, joint.model
            );
        } else {
            println!(
                "{} (ID {}, {}): 바꿀 칸 {}개",
                joint.name,
                joint.id,
                joint.model,
                changes.len()
            );
            for change in &changes {
                println!("  {}", change.describe());
            }
        }
        found.push((joint, before, changes));
    }
    let total: usize = found.iter().map(|(_, _, changes)| changes.len()).sum();
    if total == 0 {
        println!("쓸 것이 없다");
        return Ok(());
    }
    if !options.yes {
        println!("쓰려면 토크를 끈 채로 --yes를 붙여 다시 돌린다 (서보는 움직이지 않는다)");
        return Ok(());
    }

    let started = Local::now();
    let folder = record::new_record_dir(&options.records, "servo", "apply", &started)?;
    let meta_path = folder.join("meta.json");
    let robot_toml = fs::read_to_string(&options.settings)
        .map_err(|e| format!("{}을 읽지 못했다: {e}", options.settings.display()))?;
    let mut meta = json!({
        "kind": "servo-apply",
        "started": record::time_text(&started),
        "run": record::run_info(port, baud),
        "robot_toml": robot_toml,
        "joints": {},
    });
    for (joint, before, changes) in &found {
        meta["joints"][joint.name] = json!({
            "id": joint.id,
            "model": joint.model,
            "before": record::dump_json(before),
            "changes": changes_json(changes),
        });
    }
    record::write_json(&meta_path, &meta)?;

    let mut result = Ok(());
    for (joint, _, changes) in &found {
        if changes.is_empty() {
            continue;
        }
        match prepare::write(&mut bus, joint, changes) {
            Ok(after) => {
                meta["joints"][joint.name]["after"] = record::dump_json(&after);
                println!(
                    "{}: {}칸을 쓰고 다시 읽어 확인했다",
                    joint.name,
                    changes.len()
                );
            }
            Err(error) => {
                meta["joints"][joint.name]["error"] = json!(error);
                result = Err(error);
                break;
            }
        }
    }
    meta["ended"] = json!(record::time_text(&Local::now()));
    meta["end"] = json!(if result.is_ok() { "normal" } else { "error" });
    record::write_json(&meta_path, &meta)?;
    println!("기록: {}", folder.display());
    result
}

/// 맨 서보 하나를 연다: 응답하는 모델을 읽어 맨 서보로 관절 층을 만든다. 서보가 응답하지 않으면 없다.
/// 시리얼 어댑터에 물린 서보의 관절 층.
type SerialJoints = Joints<Bus<SerialLink>>;

fn open_bench(options: &Options, id: u8) -> Result<Option<(SerialJoints, u16)>, String> {
    let port = options.port.as_deref().unwrap_or_default();
    let mut bus = Bus::open(port, BAUD_RATES[0].1, LATENCY).map_err(|e| e.to_string())?;
    let model = match bus.ping(id) {
        Ok(model) => model,
        Err(Error::NoReply { .. }) => return Ok(None),
        Err(error) => return Err(error.to_string()),
    };
    let servo = Servo::bench(id, model, BENCH_RANGE.0, BENCH_RANGE.1);
    Ok(Some((Joints::open(bus, vec![servo], BENCH_CAPS)?, model)))
}

/// 맨 서보가 응답하지 않을 때 볼 것. 같은 서보를 Python 첫 연결 명령이 찾으면 선과 전원은 맞다.
fn no_reply(id: u8) -> String {
    format!(
        "서보 {id}가 응답하지 않는다. + 플러그를 꽂았는지, 서보 선과 USB, 포트 이름(ports)을 본다. 다 맞으면 \
         `uv run python -m horibot_servo scan`으로 같은 서보가 찾아지는지 본다 (찾아지면 선과 전원은 맞고 \
         컨트롤러 쪽 문제다)"
    )
}

fn servo_json(id: u8, model: u16) -> Value {
    json!({ "id": id, "model": model, "model_name": prepare::model_name(model) })
}

/// 맨 서보 확인 ([`check`]). --yes가 없으면 할 일을 보여 주고 서보 상태를 한 번 읽는다 (움직이지 않는다).
fn run_check(options: &Options) -> Result<(), String> {
    system::refuse_if_service_runs()?;
    let id = options.id.ok_or("--id가 없다")?;
    if !SPARE_IDS.contains(&id) {
        return Err(format!(
            "맨 서보 확인은 예비 서보 ID({}~{})로만 한다. 관절에 단 서보를 크게 돌리지 않으려는 것이다",
            SPARE_IDS.start(),
            SPARE_IDS.end()
        ));
    }
    println!(
        "맨 서보 확인: 서보 {id} 하나만 어댑터에 꽂아 책상에 두고, 혼에는 아무것도 달지 않는다."
    );
    for (index, (name, text)) in STEPS.iter().enumerate() {
        let chosen = options.only.is_empty() || options.only.iter().any(|only| only == name);
        let mark = if chosen {
            ""
        } else {
            " (이번에는 하지 않는다)"
        };
        println!("  {}. {text}{mark}", index + 1);
    }
    println!(
        "토크 한도 {} (0.1 %), 속도 {}, 가속 {} (100 step/s²)로 움직인다. 서보 설정은 잠근 채 잠깐 바꾸고 \
         단계마다 되돌린다. 중간에 끊으면 서보 전원을 껐다 켠다 (잠근 채 바꾼 값이 사라진다).",
        BENCH_CAPS.torque_limit, BENCH_CAPS.speed, BENCH_CAPS.acceleration
    );
    if !options.yes {
        // 움직이기 전에 서보를 한 번 읽어 본다. 컨트롤러가 이 서보와 처음 말하는 자리다
        let (mut joints, model) = open_bench(options, id)?.ok_or_else(|| no_reply(id))?;
        let state = joints.snapshot(id)?;
        println!(
            "서보 {id} ({})가 응답한다: {}",
            prepare::model_name(model),
            check::describe(&state)
        );
        println!("--yes를 붙이면 서보가 움직인다. 준비되면 --yes를 붙여 다시 돌린다");
        return Ok(());
    }
    let (joints, model) = open_bench(options, id)?.ok_or_else(|| no_reply(id))?;
    let port = options.port.as_deref().unwrap_or_default();
    let started = Local::now();
    let folder = record::new_record_dir(&options.records, "servo", "check", &started)?;
    let meta_path = folder.join("meta.json");
    let mut meta = json!({
        "kind": "servo-check",
        "started": record::time_text(&started),
        "run": record::run_info(port, BAUD_RATES[0].1),
        "servo": servo_json(id, model),
        "caps": {
            "torque_limit": BENCH_CAPS.torque_limit,
            "speed": BENCH_CAPS.speed,
            "acceleration": BENCH_CAPS.acceleration,
        },
        "range": [BENCH_RANGE.0, BENCH_RANGE.1],
        "only": options.only,
        "results": {},
    });
    record::write_json(&meta_path, &meta)?;
    let log = Log::create(&folder, &Snapshot::columns())?;
    let mut run = Check::new(joints, id, Terminal::default(), WallClock::default(), log);
    run.only = options.only.clone();
    let result = run.run(&mut |results| {
        meta["results"] = Value::Object(results.clone());
        let _ = record::write_json(&meta_path, &meta);
    });
    meta["results"] = Value::Object(run.results.clone());
    meta["ended"] = json!(record::time_text(&Local::now()));
    meta["end"] = json!(if result.is_ok() { "normal" } else { "stopped" });
    record::write_json(&meta_path, &meta)?;
    println!("기록: {}", folder.display());
    result
}

/// 맨 서보의 상태만 읽는다 (끊김 확인). 상황은 --situation으로 받거나 묻고, 앞선 맨 서보 확인과 견준다.
fn check_state(options: &Options) -> Result<(), String> {
    system::refuse_if_service_runs()?;
    let id = options.id.ok_or("--id가 없다")?;
    let mut console = Terminal::default();
    let situation = match options.situation {
        Some(number) => check::situation_name(number),
        None => check::ask_situation(&mut console),
    };
    let port = options.port.as_deref().unwrap_or_default();
    let started = Local::now();
    let mut meta = json!({
        "kind": "servo-check-state",
        "started": record::time_text(&started),
        "run": record::run_info(port, BAUD_RATES[0].1),
        "situation": situation,
    });
    match open_bench(options, id)? {
        Some((mut joints, model)) => {
            if situation == Some("power_out") {
                println!("+ 플러그를 뺐는데 서보가 응답한다: USB 전기로 서보가 살아 있다");
            }
            let previous = last_check_results(&options.records, id);
            let report =
                check::state_report(&mut joints, id, &mut console, previous.as_ref(), situation)?;
            meta["servo"] = servo_json(id, model);
            meta["responds"] = json!(true);
            meta["report"] = report;
        }
        None => {
            println!("서보 {id}가 응답하지 않는다");
            if situation == Some("power_out") {
                println!("+ 플러그를 뺐으니 맞다: USB 전기만으로는 서보가 살아 있지 않다");
            }
            meta["servo"] = json!({ "id": id });
            meta["responds"] = json!(false);
        }
    }
    let folder = record::new_record_dir(&options.records, "servo", "check-state", &started)?;
    record::write_json(&folder.join("meta.json"), &meta)?;
    println!("기록: {}", folder.display());
    Ok(())
}

/// 이 서보의 가장 최근 맨 서보 확인 기록에서, 잠금 단계까지 마친 것의 결과를 찾는다.
fn last_check_results(records: &Path, id: u8) -> Option<Value> {
    let mut folders: Vec<PathBuf> = fs::read_dir(records.join("servo"))
        .ok()?
        .filter_map(|entry| entry.ok().map(|entry| entry.path()))
        .collect();
    folders.sort(); // 폴더 이름이 시각으로 시작한다
    folders.iter().rev().find_map(|folder| {
        let text = fs::read_to_string(folder.join("meta.json")).ok()?;
        let meta: Value = serde_json::from_str(&text).ok()?;
        let same = meta["kind"] == "servo-check" && meta["servo"]["id"] == id;
        let results = &meta["results"];
        (same && results["lock"].get("p_before").is_some()).then(|| results.clone())
    })
}

/// 영점 재기 ([`zero`], 0024의 영점, 0034). --yes가 없으면 지금 상태와 할 일만 보여 준다.
fn measure_zero(options: &Options) -> Result<(), String> {
    system::refuse_if_service_runs()?;
    let settings = Settings::load(&options.settings)?;
    let joint = selected(&settings, &options.joints)?[0];
    let port = options.port.as_deref().unwrap_or_default();
    let baud = BAUD_RATES[0].1;
    let mut bus = Bus::open(port, baud, LATENCY).map_err(|e| e.to_string())?;
    let before = prepare::inspect(&mut bus, joint)?;
    let (torque_off, offset_now) = zero::state_in(&before)?;
    let reading = zero::read_position(&mut bus, joint.id, zero::READS)?;
    let known = options
        .direction
        .or(joint.calibration.map(|calibration| calibration.direction));
    println!(
        "{} (ID {}, {}): 지금 서보 값 {reading}, 위치 오프셋 {offset_now}, 토크 {}",
        joint.name,
        joint.id,
        joint.model,
        if torque_off { "꺼짐" } else { "켜짐" }
    );
    // 그리퍼는 핀 대신 손가락끼리 맞닿은 자리(열림 폭 0)가 영점이다 (0030)
    let gripper = joint.name == GRIPPER_NAME;
    if gripper {
        println!("그리퍼의 영점은 손가락끼리 맞닿은 자리다 (열림 폭 0).");
    } else {
        println!(
            "영점 핀 자리의 관절 각은 {:.1}°다 (설계 값). 핀 구멍의 틈은 + 쪽(관절 각이 느는 쪽)으로 붙인다.",
            joint.pin.to_degrees()
        );
    }
    match known {
        Some(direction) => println!("방향 {:+} (재지 않는다)", direction.number()),
        // 그리퍼는 서보 기어가 뻑뻑해 손으로 벌리기 어렵다. 서보로 조금 돌려 본 사진으로 정한다
        None if gripper => {
            return Err(
                "그리퍼는 방향을 --direction으로 준다 (벌리는 쪽으로 서보 값이 늘면 1)".to_owned(),
            );
        }
        None => println!("방향은 핀을 꽂기 전에 관절을 + 쪽으로 돌려 잰다"),
    }
    if !torque_off {
        return Err(
            "토크가 켜져 있다. 팔을 받친 뒤 서보 전원을 껐다 켜면 토크가 꺼진다 (영점은 토크를 끈 채 잰다)"
                .to_owned(),
        );
    }
    if !options.yes {
        println!("--yes를 붙이면 순서대로 안내하고 위치 오프셋을 굽는다 (서보는 움직이지 않는다)");
        return Ok(());
    }
    if !std::io::stdin().is_terminal() {
        return Err(
            "영점은 사람이 핀을 꽂으며 Enter를 누르는 일이라 터미널 창에서 돌린다".to_owned(),
        );
    }

    let mut console = Terminal::default();
    let direction = match known {
        Some(direction) => direction,
        None => {
            console.ask("영점 핀을 빼고, 관절을 손으로 돌릴 수 있게 되면 Enter: ");
            let start = zero::read_position(&mut bus, joint.id, zero::READS)?;
            console.ask("관절을 + 쪽(관절 각이 느는 쪽)으로 20°쯤 돌린 채 Enter: ");
            let end = zero::read_position(&mut bus, joint.id, zero::READS)?;
            let direction = zero::direction_from(start, end)?;
            println!("서보 값 {start} → {end}: 방향 {:+}", direction.number());
            direction
        }
    };
    console.ask(if gripper {
        "손가락끼리 맞닿게 닫힌 채 Enter: "
    } else {
        "영점 핀을 꽂고, 핀 구멍의 틈을 + 쪽으로 밀어 붙인 채 Enter: "
    });
    let reading = zero::read_position(&mut bus, joint.id, zero::READS)?;
    let plan = zero::plan(
        joint,
        settings.boundary_clearance,
        direction,
        reading,
        offset_now,
    )?;
    println!(
        "핀 자리 {reading} (오프셋 {offset_now}): 오프셋 {}을 구우면 {}로 읽힌다",
        plan.offset_new, plan.target
    );

    let started = Local::now();
    let folder = record::new_record_dir(&options.records, "servo", "zero", &started)?;
    let meta_path = folder.join("meta.json");
    let mut meta = json!({
        "kind": "servo-zero",
        "started": record::time_text(&started),
        "run": record::run_info(port, baud),
        "joint": {
            "name": joint.name,
            "id": joint.id,
            "model": joint.model,
            "pin_deg": joint.pin.to_degrees(),
        },
        "direction": direction.number(),
        "direction_measured": known.is_none(),
        "plan": {
            "reading": plan.reading,
            "offset_now": plan.offset_now,
            "encoder": plan.encoder,
            "target": plan.target,
            "offset_new": plan.offset_new,
        },
        "before": record::dump_json(&before),
    });
    record::write_json(&meta_path, &meta)?;
    let burned = zero::burn_offset(&mut bus, joint, plan.offset_new).and_then(|after| {
        meta["after"] = record::dump_json(&after);
        bus.pause(Duration::from_millis(20));
        let zero_raw = zero::read_position(&mut bus, joint.id, zero::READS)?;
        meta["zero_raw"] = json!(zero_raw);
        zero::check_zero(&plan, zero_raw).map(|()| zero_raw)
    });
    meta["ended"] = json!(record::time_text(&Local::now()));
    match &burned {
        Ok(zero_raw) => {
            let lines = zero::settings_lines(*zero_raw, direction, plan.offset_new);
            meta["settings_lines"] = json!(lines);
            meta["end"] = json!("normal");
            let section = if gripper {
                "[gripper]".to_owned()
            } else {
                format!("[joints.{}]", joint.name)
            };
            println!(
                "로봇 설정(data/robot.toml)의 {section}에 적는다:\n{lines}그다음 apply로 각도 한계를 굽는다 (영점에서 계산한다)"
            );
        }
        Err(error) => {
            meta["error"] = json!(error);
            meta["end"] = json!("error");
        }
    }
    record::write_json(&meta_path, &meta)?;
    println!("기록: {}", folder.display());
    burned.map(|_| ())
}

/// 시험 순서를 실행 루프로 돌린다 ([`horibot_controller::runner`], 0034).
fn run_script(options: &Options) -> Result<(), String> {
    if options.sim.is_none() {
        system::refuse_if_service_runs()?;
    }
    // 남은 공간이 모자라면 기록을 열지 않으므로 재기 판을 시작하지 않는다 (0026의 5): 서보에 붙기 전에 본다
    if let Some(why) = upkeep::space_problem((Probes::host().free_space)(&options.records)) {
        return Err(format!("{why}. 순서를 시작하지 않는다"));
    }
    let (settings, installation, installation_path) = options.installed_settings()?;
    println!(
        "설치 설정: {} (지문 {}, 도구 {})",
        installation_path.display(),
        installation.fingerprint,
        installation.tool
    );
    let installation_record = json!({
        "path": installation_path.display().to_string(),
        "fingerprint": installation.fingerprint,
        "text": installation.text,
    });
    let path = options.script.as_ref().ok_or("--script가 없다")?;
    let text =
        fs::read_to_string(path).map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
    let mut script = Script::parse(&text, &settings)?;
    let mut trials = Trials::parse(&options.trials, &script.joints, &settings)?;
    // 관절마다 이동 한계의 시험 값 (이동 확인 판, 0032): 이번 실행의 로봇 설정에 넣고 순서와 시험 값을 그 설정으로
    // 다시 읽는다 (순서는 그 한계로 계획하고, 서보 값의 가속 상한도 새 한계로 본다)
    let settings = if trials.changes_motion() {
        let changed = trials.settings(&settings)?;
        script = Script::parse(&text, &changed)?;
        trials = Trials::parse(&options.trials, &script.joints, &changed)?;
        changed
    } else {
        settings
    };
    // 시뮬레이션 서보에 맞춘다: 출발 밀어 주기와 목표 앞당김을 끈다 (Settings::simulated). 서보와 실행 루프를 이
    // 설정으로 만든다. 시험 값(--trial의 lead_s, sag_breakaway_deg_s)으로 주면 그 값을 쓴다
    let settings = if options.sim.is_some() {
        let (simulated, notes) = settings.simulated();
        for note in notes {
            println!("{note}");
        }
        simulated
    } else {
        settings
    };
    if let Some(max) = options.hold_max {
        let shortened = script.cap_holds(max);
        println!("버티기 {shortened}개를 {max} s까지로 줄였다 (--hold-max, 시뮬레이션)");
    }
    print!("{}", script.describe());
    if !trials.is_empty() {
        println!("{}", trials.describe());
    }
    let mut joints: Vec<&Joint> = script
        .joints
        .iter()
        .map(|name| {
            settings
                .joint(name)
                .ok_or_else(|| format!("로봇 설정에 없는 관절이다: {name}"))
        })
        .collect::<Result<_, _>>()?;
    // 그리퍼 단계가 있으면 그리퍼 서보도 켠다 (순서를 읽을 때 그리퍼와 영점이 있는지 봤다)
    if script.uses_gripper()
        && let Some(gripper) = &settings.gripper
    {
        joints.push(&gripper.joint);
    }
    let servos: Vec<Servo> = joints
        .iter()
        .map(|joint| Servo::from_joint(joint))
        .collect::<Result<_, _>>()?;
    let caps = Caps::for_loop(&settings.run_loop);
    let robot_toml = fs::read_to_string(&options.settings)
        .map_err(|e| format!("{}을 읽지 못했다: {e}", options.settings.display()))?;
    // 부딪힘 검사의 형상은 서보에 붙기 전에 읽는다 (없거나 틀리면 붙지 않고 멈춘다)
    let model = if options.no_collision {
        None
    } else {
        Some(collision::load(
            &collision_dir(options),
            &settings,
            Fingers::Swept,
        )?)
    };
    if let Some(address) = &options.sim {
        let sim: Vec<SimServo> = joints
            .iter()
            .map(|joint| SimServo {
                id: joint.id,
                joint: joint.name.to_owned(),
                model: joint.model_number,
                // 영점이 없는 관절은 위 Servo::from_joint에서 이미 걸렀다
                direction: joint.calibration.map_or(1, |c| c.direction.number()),
                position_offset: joint.calibration.map_or(0, |c| c.position_offset),
                p_gain: joint.p_gain(),
            })
            .collect();
        // 시뮬레이션은 순서의 시작 자세에서 시작한다 (없으면 범위 가운데). 서버는 서보를 흉내 내므로, 팔 관절 여섯을
        // 다 쓰는 순서는 관절 각 보정을 뺀 서보 각으로 준다
        let mut start: Vec<(String, f64)> = Vec::new();
        if let Some(pose) = &script.start {
            let mut angles = pose.angles.clone();
            if let Ok(q) = <[f64; 6]>::try_from(angles.as_slice()) {
                angles = settings.servo_angles(&q)?.to_vec();
            }
            start = script
                .joints
                .iter()
                .zip(angles)
                .map(|(name, angle)| ((*name).to_owned(), angle))
                .collect();
        }
        let mut bus =
            SimBus::connect_at(address, LOOP_PERIOD, &sim, &start).map_err(|e| e.to_string())?;
        let collision = check_script(&settings, &script, model.as_ref(), &mut bus, true)?;
        let source = Source {
            settings: &settings,
            script_text: &text,
            robot_toml: &robot_toml,
            installation: installation_record,
            collision,
            hold_max_s: options.hold_max,
            trials: &trials,
        };
        let link = json!({ "sim": address });
        // 시뮬레이션은 메모리 표(EEPROM)를 흉내 내지 않아서, 토크를 켤 때 값 적용의 목표와 견주지 않는다
        let servos = servos
            .into_iter()
            .map(|mut servo| {
                servo.eeprom.clear();
                servo
            })
            .collect();
        return start_script(
            options,
            &source,
            script,
            Joints::open(bus, servos, caps)?,
            link,
            model,
        );
    }
    let port = options.port.as_deref().unwrap_or_default();
    let mut bus = Bus::open(port, BAUD_RATES[0].1, LOOP_LATENCY).map_err(|e| e.to_string())?;
    let collision = check_script(&settings, &script, model.as_ref(), &mut bus, false)?;
    let source = Source {
        settings: &settings,
        script_text: &text,
        robot_toml: &robot_toml,
        installation: installation_record,
        collision,
        hold_max_s: None,
        trials: &trials,
    };
    let link = record::run_info(port, BAUD_RATES[0].1);
    start_script(
        options,
        &source,
        script,
        Joints::open(bus, servos, caps)?,
        link,
        model,
    )
}

/// 펜던트 화면 파일의 폴더 (0048의 9): `--pendant`로 준 것, 없으면 실행 파일 옆의 `pendant/`(판 폴더에 같이
/// 올린다). 둘 다 없으면 화면 없이 API만 연다.
fn pendant_dir(options: &Options) -> Result<Option<PathBuf>, String> {
    if let Some(dir) = &options.pendant {
        if !dir.join("index.html").is_file() {
            return Err(format!(
                "펜던트 화면 파일이 없다: {}/index.html (pendant에서 corepack pnpm build)",
                dir.display()
            ));
        }
        return Ok(Some(dir.clone()));
    }
    let beside = std::env::current_exe()
        .ok()
        .and_then(|exe| exe.parent().map(|dir| dir.join("pendant")));
    Ok(beside.filter(|dir| dir.join("index.html").is_file()))
}

/// HTTPS (0048의 7): `--https`의 주소를 묶는다. 인증서(`--tls`)는 API 스레드가 읽고 바뀌면 다시 읽는다. 주소를 열지
/// 못하면 까닭을 알리고 HTTPS 없이 뜬다 (살필 것에 오른다): 팔과 집 랜의 API는 인증서에 기대지 않는다.
fn https_setup(options: &Options) -> tls::Setup {
    let (Some(path), Some(address)) = (&options.tls, options.https) else {
        return tls::Setup::Off;
    };
    match TcpListener::bind(address) {
        Ok(listener) => {
            println!("HTTPS: {address} (인증서 {})", path.display());
            tls::Setup::Serving {
                listener,
                path: path.clone(),
            }
        }
        Err(error) => {
            let why = format!("HTTPS 주소 {address}을 열지 못했다: {error}");
            println!("알림: {why}");
            tls::Setup::Failed(why)
        }
    }
}

/// 부딪힘 검사의 형상 폴더: 로봇 설정 옆의 `collision/`.
fn collision_dir(options: &Options) -> PathBuf {
    options
        .settings
        .parent()
        .map_or_else(|| PathBuf::from("collision"), |p| p.join("collision"))
}

/// 시뮬레이션 서보: 팔 여섯과 그리퍼를 로봇 설정의 방향과 위치 오프셋으로 단다 (영점이 없는 관절은 범위 가운데가
/// 서보 값 2048이다, 0033).
fn sim_servos(settings: &Settings) -> Result<Vec<SimServo>, String> {
    let mut joints = Vec::new();
    for name in JOINT_NAMES {
        joints.push(
            settings
                .joint(name)
                .ok_or_else(|| format!("로봇 설정에 {name}이 없다"))?,
        );
    }
    if let Some(gripper) = &settings.gripper {
        joints.push(&gripper.joint);
    }
    Ok(joints
        .into_iter()
        .map(|joint| SimServo {
            id: joint.id,
            joint: joint.name.to_owned(),
            model: joint.model_number,
            direction: joint.calibration.map_or(1, |c| c.direction.number()),
            position_offset: joint.calibration.map_or(0, |c| c.position_offset),
            p_gain: joint.p_gain(),
        })
        .collect())
}

/// 컨트롤러 서비스 (0047): 서보 버스(실물이나 시뮬레이션)에 붙어 서비스를 띄우고 끝나기를 기다린다.
fn serve(options: &Options) -> Result<(), String> {
    let (mut settings, installation, installation_path) = options.installed_settings()?;
    println!(
        "설치 설정: {} (지문 {}, 로봇 {}, 도구 {})",
        installation_path.display(),
        installation.fingerprint,
        installation.robot,
        installation.tool
    );
    let dir = collision_dir(options);
    let model = collision::load(&dir, &settings, Fingers::Swept)?;
    let collision_hash = collision::fingerprint(&dir)?;
    let listen = options
        .listen
        .unwrap_or_else(|| SocketAddr::from(([127, 0, 0, 1], server::DEFAULT_PORT)));
    let listener =
        TcpListener::bind(listen).map_err(|e| format!("API 주소 {listen}을 열지 못했다: {e}"))?;
    let pendant = pendant_dir(options)?;
    match &pendant {
        Some(dir) => println!("펜던트 화면: {} (http://{listen}/)", dir.display()),
        None => println!("펜던트 화면 파일이 없어 API만 연다 (--pendant)"),
    }
    let https = https_setup(options);
    let poses = options.poses_path();
    match &poses {
        Some(path) => println!("응용 자세: {}", path.display()),
        None => println!("응용 자세: 파일 없이 메모리에만 둔다 (--poses로 파일을 준다)"),
    }
    let off = realtime_off_reason(options);
    let environment = Environment::read();
    if off.is_none() {
        for finding in environment.findings().iter().filter(|f| !f.ok) {
            println!("알림: {}: {}", finding.name, finding.detail);
        }
    }
    // 서비스의 기록 (0047의 6): 서비스가 뜰 때마다 records/controller/ 아래 폴더 하나
    let robot_toml = fs::read_to_string(&options.settings)
        .map_err(|e| format!("{}을 읽지 못했다: {e}", options.settings.display()))?;
    let calibration_toml = fs::read_to_string(options.calibration_path()).unwrap_or_default();
    let calibration_hash = settings.correction.fingerprint().to_owned();
    let records = |link: String| RecordsSetup {
        root: options.records.clone(),
        robot_toml: robot_toml.clone(),
        installation_path: installation_path.clone(),
        calibration_toml: calibration_toml.clone(),
        calibration_hash: calibration_hash.clone(),
        link,
        environment: options
            .sim
            .is_none()
            .then(|| environment.to_json().to_string()),
    };
    // 리눅스: SIGTERM(systemd)과 Ctrl+C면 실행 루프가 팔을 세우고 끝낸다. 다른 OS에서는 바로 끝난다
    let _ = rt::catch_stop_signals();
    let gamepad = cfg!(target_os = "linux");
    match &options.sim {
        Some(address) => {
            // 시뮬레이션 서보에 맞춘다: 출발 밀어 주기와 목표 앞당김을 끈다 (실행 명령과 같다, Settings::simulated)
            let (simulated, notes) = settings.simulated();
            settings = simulated;
            for note in notes {
                println!("{note}");
            }
            let servos = sim_servos(&settings)?;
            let rest = settings
                .pose("rest")
                .ok_or("로봇 설정에 쉬는 자세(rest)가 없다")?;
            // 서버는 서보를 흉내 내므로 관절 각 보정을 뺀 서보 각으로 시작한다
            let rest = settings.servo_angles(rest)?;
            let start: Vec<(String, f64)> = JOINT_NAMES
                .iter()
                .zip(rest)
                .map(|(name, angle)| ((*name).to_owned(), angle))
                .collect();
            let bus = SimBus::connect_at(address, LOOP_PERIOD, &servos, &start)
                .map_err(|e| e.to_string())?;
            println!("시뮬레이션 {address}에 붙었다 (쉬는 자세에서 시작한다)");
            run_service(Config {
                bus,
                settings,
                installation,
                model,
                collision_hash,
                sim: true,
                auto: options.auto,
                realtime: off.is_none(),
                pace: options.pace,
                gamepad,
                listener,
                period: LOOP_PERIOD,
                liveness: server::LIVENESS,
                records: Some(records(format!("시뮬레이션 {address}"))),
                power_off: None,
                upkeep: UpkeepSetup::host(options.upload_status.clone(), None),
                pendant,
                https,
                poses,
            })
        }
        None => {
            // 유닛이 띄운 서비스가 아니면, 서비스가 포트를 쥐고 있을 때 돌지 않는다 (0047의 8)
            system::refuse_if_service_runs()?;
            // 어댑터는 기록 폴더를 열기 전에 찾고 연다: 못 찾으면 빈 기록을 남기지 않고 끝난다
            let port = match &options.port {
                Some(port) => port.clone(),
                None => system::pick_adapter(&system::serial_by_id())?,
            };
            let bus = Bus::open(&port, BAUD_RATES[0].1, LOOP_LATENCY).map_err(|e| e.to_string())?;
            println!("서보 어댑터: {port}");
            // 부팅 인자가 빠졌으면 살필 것에 올린다 (0048의 6, selfcheck와 같은 검사). 리눅스가 아니면 보지 않는다
            let boot = environment
                .cores_finding()
                .filter(|finding| !finding.ok)
                .map(|finding| finding.detail);
            let cameras: Vec<(String, CameraPowerOff)> = options
                .camera_pis()
                .into_iter()
                .map(|camera| {
                    let host = camera.host().to_owned();
                    let power_off: CameraPowerOff =
                        Box::new(move |limit| system::power_off_camera(&camera, limit));
                    (host, power_off)
                })
                .collect();
            run_service(Config {
                bus,
                settings,
                installation,
                model,
                collision_hash,
                sim: false,
                auto: false,
                realtime: off.is_none(),
                pace: Pace::Real,
                gamepad,
                listener,
                period: LOOP_PERIOD,
                liveness: server::LIVENESS,
                records: Some(records(format!("{port} ({} bps)", BAUD_RATES[0].1))),
                power_off: options.power_off.then(|| PowerOff {
                    upload: Box::new(system::upload_records),
                    cameras,
                }),
                upkeep: UpkeepSetup::host(options.upload_status.clone(), boot),
                pendant,
                https,
                poses,
            })
        }
    }
}

fn run_service<B: ServoBus + Send + 'static>(config: Config<B>) -> Result<(), String> {
    let sim = config.sim;
    if let Some(setup) = &config.records {
        println!(
            "기록: {} 아래 (폴더는 시계가 맞은 뒤 연다)",
            setup.root.join(recorder::KIND).display()
        );
    }
    let service = Service::start(config)?;
    match service.loop_thread() {
        Some(t) => println!(
            "실행 루프: {} {}, 코어 {:?}, 메모리 잠금",
            t.policy, t.priority, t.affinity
        ),
        None => println!("실행 루프: 보통 스레드"),
    }
    println!(
        "API: {} (명령 줄 도구: cargo run -p horibot-client -- --url {} state)",
        service.url(),
        server::reach_url(service.address())
    );
    let ended = service.wait()?;
    let lost = if ended.lost_reports > 0 {
        format!(", 넣지 못한 보고 {}", ended.lost_reports)
    } else {
        String::new()
    };
    let stats = ended.stats;
    println!(
        "서비스를 끝냈다: 박자 {}, 깨어나는 지연 최악 {} µs (1 ms를 넘은 박자 {}), 한 박자 일 최악 {} µs{lost}",
        stats.ticks, stats.wake_max_us, stats.wake_over, stats.tick_max_us
    );
    if let Some(records) = &ended.records {
        let dropped = if records.dropped > 0 {
            format!(", 버린 기록 {}", records.dropped)
        } else {
            String::new()
        };
        match &records.folder {
            Some(folder) => println!(
                "기록: {} (파일 {}개{dropped})",
                folder.display(),
                records.files
            ),
            None => println!("기록: 열지 않았다{dropped}"),
        }
        if let Some(error) = &records.error {
            println!("알림: 기록을 끝까지 쓰지 못했다: {error}");
        }
    }
    if ended.power_off {
        // "꺼도 된다"를 알렸다: 컴퓨터를 끈다 (systemd가 서비스들을 멈추고 끈다)
        println!("끄기를 마쳤다: 파이를 끈다. 서보 전원의 + 플러그를 빼고 멀티탭을 끈다");
        return system::power_off().map_err(|e| format!("파이를 끄지 못했다: {e}"));
    }
    if ended.shutdown {
        if sim {
            println!("끄기를 마쳤다 (시뮬레이션은 서비스만 끝난다)");
        } else {
            println!(
                "끄기를 마쳤다 (--power-off가 없어 컴퓨터는 켜 둔다): 서보 전원의 + 플러그를 빼고 멀티탭을 끈다"
            );
        }
    } else if ended.torque_on {
        println!(
            "토크는 켠 채 버틴다: 다시 띄우면 이어받는다 (사람이 확인한 뒤 움직인다). 끝내려면 팔을 받친 뒤 + 플러그를 뺀다"
        );
    }
    Ok(())
}

/// 움직이기 전의 부딪힘 검사 (0041): 지금 팔 자세를 읽어 순서의 모든 움직이기를 거른다. 막히면 오류라 서보에
/// 손대지 않고 끝난다. 기록에 남길 결과를 낸다.
fn check_script<B: ServoBus>(
    settings: &Settings,
    script: &Script,
    model: Option<&Model>,
    bus: &mut B,
    sim: bool,
) -> Result<Value, String> {
    let Some(model) = model else {
        println!("부딪힘 검사: 끔 (--no-collision)");
        return Ok(json!({ "checked": false, "why": "--no-collision" }));
    };
    let start = arm_angles(bus, settings, script, sim)?;
    let summary = script.check_collisions(model, &start)?;
    println!("{summary}");
    Ok(json!({
        "checked": true,
        "margin_mm": model.margin(),
        "start_deg": start.map(f64::to_degrees),
        "summary": summary,
    }))
}

/// 지금 팔의 관절 각 [rad] (J1 ~ J6): 서보에서 읽어 영점으로 각을 낸다. 시뮬레이션은 순서에 없는 관절을 범위
/// 가운데로 본다 (시뮬레이션 서버가 그 자리에 거의 잠가 둔다, 0033). 영점이 없거나 읽지 못하는 관절이 있으면 팔
/// 자세를 몰라 검사할 수 없으므로 오류다.
fn arm_angles<B: ServoBus>(
    bus: &mut B,
    settings: &Settings,
    script: &Script,
    sim: bool,
) -> Result<[f64; 6], String> {
    let unknown = "부딪힘 검사에 팔 자세가 있어야 해서 움직이지 않는다 (팔을 다 조립하지 않은 시험이면 --no-collision)";
    let mut q = [0.0; 6];
    for (k, name) in JOINT_NAMES.iter().enumerate() {
        let joint = settings
            .joint(name)
            .ok_or_else(|| format!("로봇 설정에 {name}이 없다. {unknown}"))?;
        if sim && !script.joints.contains(name) {
            q[k] = (joint.lower + joint.upper) / 2.0;
            continue;
        }
        let calibration = joint
            .calibration
            .ok_or_else(|| format!("{name}의 영점을 재지 않았다. {unknown}"))?;
        let raw = horibot_controller::joints::read_again(bus, joint.id, &[reg::PRESENT_POSITION])
            .map_err(|e| format!("{name}의 위치를 읽지 못했다: {e}. {unknown}"))?
            .get(reg::PRESENT_POSITION)
            .ok_or_else(|| format!("{name}의 위치가 답에 없다. {unknown}"))?;
        q[k] = calibration.angle_at(f64::from(raw));
    }
    // 실제 관절 각 (관절 각 보정, 0049의 5): 순서가 팔 관절 여섯을 다 쓸 때만 실행 루프도 보정을 단다
    if script.joints.len() == 6 {
        q = settings.correction.actual(&settings.design(), &q, None);
    }
    Ok(q)
}

/// 시험 순서를 돌릴 때 기록에 함께 남길 것.
struct Source<'a> {
    settings: &'a Settings,
    script_text: &'a str,
    robot_toml: &'a str,
    /// 설치 설정의 자리, 지문, 글 (0047의 7)
    installation: Value,
    /// 움직이기 전의 부딪힘 검사 결과
    collision: Value,
    /// 줄인 버티기의 상한 [s] (--hold-max, 시뮬레이션에서만)
    hold_max_s: Option<f64>,
    /// 이번 실행에만 바꿀 값 (--trial)
    trials: &'a Trials,
}

/// --yes가 없으면 서보 상태와 게임패드만 보이고, 있으면 실행 루프를 세워 순서를 돌린다. `model`은 부딪힘 검사의
/// 형상이다 (조그 단계의 부딪힘 지킴이가 쓴다).
fn start_script<B: ServoBus + Send + 'static>(
    options: &Options,
    source: &Source,
    script: Script,
    mut joints: Joints<B>,
    link: Value,
    model: Option<Model>,
) -> Result<(), String> {
    // 게임패드는 리눅스(컨트롤러 파이)에서만 읽는다. 거기서는 --no-gamepad가 아니면 꼭 있어야 한다: 팔 옆에 선
    // 사람이 쥐는 리모컨이라, 없는 줄 모르고 시작하면 세울 손이 없다 (0034)
    let wants_pad = !options.no_gamepad && cfg!(target_os = "linux");
    if !options.yes {
        for id in joints.ids() {
            let state = joints.snapshot(id)?;
            println!("서보 {id}: {}", check::describe(&state));
        }
        for servo in &source.trials.servos {
            let registers: Vec<Register> = servo.values.iter().map(|(r, _)| *r).collect();
            let now = joints.read(servo.id, &registers)?;
            let parts: Vec<String> = now
                .iter()
                .zip(&servo.values)
                .map(|((register, old), (_, new))| format!("{} {old} → {new}", register.name))
                .collect();
            println!("시험 값 {}: {}", servo.joint, parts.join(", "));
        }
        if wants_pad {
            match Gamepad::find() {
                Ok(pad) => println!("게임패드: {}", pad_label(&pad)),
                Err(error) => println!("게임패드: {error}"),
            }
        }
        println!(
            "--yes를 붙이면 토크를 켜고 순서대로 움직인다. 움직이거나 버티는 동안 Enter(게임패드는 B)를 누르면 \
             감속해 선다"
        );
        return Ok(());
    }
    let pad = if wants_pad {
        let found = Gamepad::find()
            .map_err(|e| format!("{e}. 게임패드 없이 Enter로만 돌리려면 --no-gamepad"))?;
        Some(found)
    } else {
        None
    };
    let pauses = script
        .steps
        .iter()
        .any(|step| matches!(step, Step::Pause(_)));
    if pauses && pad.is_none() && !io::stdin().is_terminal() {
        return Err("멈춤 단계가 있는 순서는 Enter를 눌러야 해서 터미널 창에서 돌린다".to_owned());
    }
    // 조그 단계는 게임패드와 부딪힘 검사가 있어야 한다 (0043): 시작하기 전에 거른다
    if script.steps.contains(&Step::Jog) {
        if pad.is_none() {
            return Err(
                "조그 단계가 있는 순서는 게임패드가 있어야 한다 (컨트롤러 파이에서 --no-gamepad 없이)"
                    .to_owned(),
            );
        }
        if model.is_none() {
            return Err(
                "조그 단계가 있는 순서는 부딪힘 검사를 끄지 않는다 (--no-collision)".to_owned(),
            );
        }
    }
    drive_script(options, source, script, joints, link, pad, model)
}

/// 게임패드 이름과 경로, 떨림이 있는지.
fn pad_label(pad: &Gamepad) -> String {
    let rumble = if pad.rumbles() {
        "떨림 있음"
    } else {
        "떨림 없음: 차례는 PC의 삑 소리로 안다"
    };
    format!("{} ({}, {rumble})", pad.name(), pad.path().display())
}

/// 시작할 때 누르는 법을 알린다.
fn print_legend(pad: Option<&Gamepad>) {
    match pad {
        Some(pad) => {
            println!("게임패드: {}", pad_label(pad));
            println!(
                "  A = 다음: \">> A를 누를 차례\"가 뜨면(짧게 두 번 떨린다) 할 일을 하고 누른다"
            );
            println!(
                "  B = 멈춤: 위험하면 언제든 누른다. 감속해 그 자리에 서고 순서를 끝낸다. 게임패드가 끊겨도 선다"
            );
            println!(
                "  다른 버튼은 쓰지 않는다. 순서가 끝나면(마쳤거나 섰으면) 길게 떨린다: 그때 화면을 본다. \
                 키보드 Enter도 전처럼 된다"
            );
        }
        None => println!(
            "Enter: \">> Enter를 누를 차례\"가 뜨면 할 일을 하고 누른다. 움직이거나 버티는 동안에는 지켜보다 \
             위험할 때만 누른다 (감속해 그 자리에 선다)"
        ),
    }
}

/// 기록(meta.json)에 남길 게임패드.
fn pad_record(pad: Option<&Gamepad>, options: &Options) -> Value {
    match pad {
        Some(pad) => json!({
            "name": pad.name(),
            "path": pad.path().display().to_string(),
            "rumble": pad.rumbles(),
        }),
        None if options.no_gamepad => json!("끔: --no-gamepad"),
        None => json!("끔: 리눅스가 아니다"),
    }
}

/// 상태 줄의 칸 수: 창 폭(보통 120칸)보다 좁게 둔다. 줄이 창 폭을 넘으면 다음 줄로 넘어가 같은 줄을 고쳐 쓰지
/// 못하고 쌓여서, 멈춤의 안내가 위로 밀려 Enter를 누를 차례인지 알 수 없었다 (2026-11-27).
const STATUS_COLUMNS: usize = 100;

/// 터미널에서 차지하는 칸 수: 한글 같은 넓은 글자는 두 칸이다.
fn columns_of(c: char) -> usize {
    match u32::from(c) {
        0x1100..=0x115F
        | 0x2E80..=0xA4CF
        | 0xAC00..=0xD7A3
        | 0xF900..=0xFAFF
        | 0xFE30..=0xFE4F
        | 0xFF00..=0xFF60
        | 0xFFE0..=0xFFE6 => 2,
        _ => 1,
    }
}

/// 한 줄을 `columns` 칸 안으로 자르고 남는 칸은 빈칸으로 채운다 (고쳐 쓸 때 앞 줄의 글자를 지운다).
fn fit_line(text: &str, columns: usize) -> String {
    let mut out = String::new();
    let mut used = 0;
    for c in text.chars() {
        let width = columns_of(c);
        if used + width > columns {
            break;
        }
        out.push(c);
        used += width;
    }
    out.extend(std::iter::repeat_n(' ', columns - used));
    out
}

/// 실행 명령의 터미널: 맨 아래 한 줄은 고쳐 쓰는 상태 줄이고, 알림은 그 위에 쌓인다. 상태 줄 앞머리는 사람이
/// 할 일이다: 멈춤에서는 누를 차례(Enter, 게임패드는 A), 움직이거나 버티는 동안은 지켜보다 위험할 때만 누른다
/// (Enter, 게임패드는 B. 그 자리에 선다).
struct RunConsole {
    /// 지금 쓴 상태 줄의 칸 수 (없으면 0)
    status_width: usize,
    /// 멈춤에서 누름을 기다린다
    waiting: bool,
    /// 게임패드로 다룬다 (다음은 A, 멈춤은 B)
    pad: bool,
}

impl RunConsole {
    /// 상태 줄을 지운다 (알림을 그 자리에 쓴다).
    fn end_status(&mut self) {
        if self.status_width > 0 {
            print!("\r{}\r", " ".repeat(self.status_width));
            let _ = io::stdout().flush();
            self.status_width = 0;
        }
    }

    fn say(&mut self, text: &str) {
        self.end_status();
        println!("{text}");
    }

    /// 멈춤: 빈 줄 뒤에 눈에 띄게 쓰고 삑 소리를 낸다 (팔을 보고 있어도 알게).
    fn wait(&mut self, prompt: &str) {
        self.end_status();
        self.waiting = true;
        let key = if self.pad { "A" } else { "Enter" };
        println!("\n>> {key}를 누를 차례: {prompt}\x07");
    }

    /// 멈춤에서 누름을 받아 다음으로 간다.
    fn resumed(&mut self) {
        self.end_status();
        self.waiting = false;
        if self.pad {
            println!("   A를 받았다. 이제 지켜본다 (위험할 때만 B를 누르면 그 자리에 선다)");
        } else {
            println!(
                "   Enter를 받았다. 이제 지켜본다 (위험할 때만 Enter를 누르면 그 자리에 선다)"
            );
        }
    }

    fn status(&mut self, text: &str) {
        let todo = match (self.waiting, self.pad) {
            (true, true) => ">> A 누를 차례",
            (true, false) => ">> Enter 누를 차례",
            (false, true) => "지켜보기 (위험할 때만 B)",
            (false, false) => "지켜보기 (위험할 때만 Enter)",
        };
        print!(
            "\r{}",
            fit_line(&format!("{todo} | {text}"), STATUS_COLUMNS)
        );
        let _ = io::stdout().flush();
        self.status_width = STATUS_COLUMNS;
    }
}

/// 기록(samples.csv)의 한 줄: 실행 루프 상태와 서보마다 값 ([`record::SERVO_FIELDS`]).
fn run_row<B: ServoBus>(run: &RunLoop<B>) -> Vec<i32> {
    let mut row = vec![record::mode_code(run.mode())];
    for ((_, state), target) in run.states().iter().zip(run.intended()) {
        row.extend(record::servo_values(state, target));
    }
    row
}

/// 상태 줄의 값: 관절 각 [°], 그리퍼 열림 폭, 가장 큰 부하와 그 관절, 가장 높은 온도 (실행 루프가 판단에 쓰는 값.
/// 기록에는 읽은 값 그대로 남는다). 창 폭에 들게 짧게 쓴다 (예: `j1~j6 -55 52 154 325 0 0 | 그리퍼 30mm | 부하 j3
/// 11% | 25°C`).
fn run_status<B: ServoBus>(run: &RunLoop<B>, settings: &Settings, names: &[&str]) -> String {
    let mut joints: Vec<&str> = Vec::new();
    let mut angles = Vec::new();
    let mut gripper = None;
    let mut heaviest: Option<(&str, f64)> = None;
    let mut hottest: Option<i32> = None;
    for ((id, state), name) in run.states().iter().zip(names) {
        let temperature = run
            .temperatures()
            .iter()
            .find(|(known, _)| known == id)
            .map_or(state.temperature, |&(_, temperature)| temperature);
        hottest = Some(hottest.map_or(temperature, |most| most.max(temperature)));
        let load = (f64::from(state.load) / 10.0).abs();
        if heaviest.is_none_or(|(_, most)| load > most) {
            heaviest = Some((name, load));
        }
        if *name == GRIPPER_NAME {
            gripper = run.gripper().map(|(width, _)| width);
            continue;
        }
        let angle = settings
            .joint(name)
            .and_then(|joint| joint.calibration)
            .map_or(f64::NAN, |c| {
                c.angle_at(f64::from(state.position)).to_degrees()
            });
        joints.push(name);
        angles.push(format!("{angle:.0}"));
    }
    let label = match (joints.first(), joints.last()) {
        (Some(first), Some(last)) if first != last => format!("{first}~{last}"),
        (Some(only), _) => (*only).to_owned(),
        _ => String::new(),
    };
    let mut parts = vec![format!("{label} {}", angles.join(" "))];
    if let Some(width) = gripper {
        parts.push(format!("그리퍼 {width:.0}mm"));
    }
    if let Some((name, load)) = heaviest {
        parts.push(format!("부하 {name} {load:.0}%"));
    }
    if let Some(temperature) = hottest {
        parts.push(format!("{temperature}°C"));
    }
    parts.join(" | ")
}

/// 실행 루프 스레드에서 기록 스레드로 넘기는 것. 실행 루프는 파일에 쓰지 않는다 (0026의 5).
enum Record {
    Sample {
        t: f64,
        step: String,
        values: Vec<i32>,
    },
    Event {
        t: f64,
        step: String,
        text: String,
    },
}

/// 실행 루프 스레드에서 터미널(이 프로그램의 첫 스레드)로 넘기는 줄.
enum Line {
    Say(String),
    /// 멈춤의 안내: 사람이 누를 차례 (Enter, 게임패드는 A)
    Wait(String),
    /// 멈춤에서 누름을 받아 다음으로 간다
    Resumed,
    Status(String),
    /// 게임패드를 떨게 한다 (조그의 손으로 알기, 0043)
    Buzz(Buzz),
}

/// 게임패드가 낸 서기 요청 ([`LoopConsole`]의 `stop`): 없다, B를 눌렀다, 게임패드가 끊겼다.
const STOP_NONE: u8 = 0;
const STOP_BUTTON: u8 = 1;
const STOP_GONE: u8 = 2;

/// 기록 줄의 크기: 박자마다 하나라 10초 몫이다. 차면 실행 루프는 기다리지 않고 버리고 센다 (0026의 5)
const RECORD_QUEUE: usize = 1000;
/// 터미널 줄의 크기. 차면 버린다 (끝난 까닭은 기록과 마지막 줄에 남는다)
const LINE_QUEUE: usize = 200;
/// 기록 스레드가 디스크에 확정하는 간격 (0026의 7)
const RECORD_SYNC: Duration = Duration::from_secs(1);
/// 이만큼 넘게 밀리면 밀린 박자를 따라잡으려 서두르지 않고 지금부터 다시 센다 [ns]
const CATCH_UP_LIMIT_NS: u64 = 200_000_000;

/// 실행 루프가 순서의 사람 쪽 일을 넘기는 곳: 말은 터미널 줄로 보내고(기다리지 않는다), 누름은 표준 입력과
/// 게임패드를 읽는 스레드가 세운 표시로 본다. Enter는 멈춤에서 다음, 움직이거나 버티는 동안은 서기다. 게임패드의
/// A는 멈춤에서만 다음이고 (다른 때 누른 A는 버린다), B는 언제든 서기다.
struct LoopConsole {
    lines: SyncSender<Line>,
    /// 키보드 Enter
    enter: Arc<AtomicBool>,
    /// 게임패드 A
    next: Arc<AtomicBool>,
    /// 게임패드가 낸 서기 요청 ([`STOP_NONE`], [`STOP_BUTTON`], [`STOP_GONE`])
    stop: Arc<AtomicU8>,
    /// 게임패드가 끊긴 까닭 (게임패드 스레드가 끊길 때 한 번 쓴다)
    gone: Arc<OnceLock<String>>,
    /// 멈춤에서 누름을 기다린다
    waiting: bool,
    /// 게임패드 입력의 지금 상태 (게임패드가 있을 때. 조그 단계가 읽는다)
    pad: Option<Arc<PadShared>>,
}

impl Console for LoopConsole {
    fn say(&mut self, text: &str) {
        let _ = self.lines.try_send(Line::Say(text.to_owned()));
    }

    /// 실행 루프는 묻지 않는다 (순서는 누름만 받는다).
    fn ask(&mut self, _question: &str) -> String {
        String::new()
    }

    fn begin_wait(&mut self, prompt: &str) {
        // 앞서 누른 것을 버린다
        self.enter.store(false, Ordering::Relaxed);
        self.next.store(false, Ordering::Relaxed);
        self.waiting = true;
        let _ = self.lines.try_send(Line::Wait(prompt.to_owned()));
    }

    fn enter_pressed(&mut self) -> bool {
        let enter = self.enter.swap(false, Ordering::Relaxed);
        // 게임패드의 A는 멈춤에서만 센다: 움직이는 동안 누른 A로 서지 않는다
        let next = self.next.swap(false, Ordering::Relaxed) && self.waiting;
        let pressed = enter || next;
        if pressed && std::mem::take(&mut self.waiting) {
            let _ = self.lines.try_send(Line::Resumed);
        }
        pressed
    }

    fn status(&mut self, text: &str) {
        let _ = self.lines.try_send(Line::Status(text.to_owned()));
    }

    fn stop_requested(&mut self) -> Option<String> {
        match self.stop.load(Ordering::Acquire) {
            STOP_NONE => None,
            STOP_BUTTON => Some("사람이 멈췄다 (게임패드 B)".to_owned()),
            _ => Some(format!(
                "{}. 그 자리에 섰다",
                self.gone.get().map_or("게임패드가 끊겼다", String::as_str)
            )),
        }
    }

    fn pad(&mut self) -> Option<PadState> {
        self.pad.as_ref().map(|pad| pad.state())
    }

    /// 떨림은 터미널 스레드가 게임패드에 튼다 (떨림 효과는 그쪽이 쥐고 있다). 줄이 차면 버린다.
    fn buzz(&mut self, buzz: Buzz) {
        let _ = self.lines.try_send(Line::Buzz(buzz));
    }

    /// 터미널 스레드가 게임패드를 다시 열면 [`STOP_GONE`]을 [`STOP_NONE`]으로 돌린다.
    fn pad_lost(&mut self) -> bool {
        self.stop.load(Ordering::Acquire) == STOP_GONE
    }
}

/// 게임패드 읽기 스레드를 띄운다: A는 `next`를 세우고, B는 `stop`에 [`STOP_BUTTON`]을 둔다. 끊기면 `gone`에 까닭을
/// 남기고 `stop`에 [`STOP_GONE`]을 둔다 (B로 세운 것은 덮지 않는다).
fn spawn_pad_reader(
    pad: &mut Gamepad,
    shared: &Arc<PadShared>,
    next: &Arc<AtomicBool>,
    stop: &Arc<AtomicU8>,
    gone: &Arc<OnceLock<String>>,
) -> Result<(), String> {
    let (pad_next, pad_stop) = (Arc::clone(next), Arc::clone(stop));
    let (gone_stop, gone_why) = (Arc::clone(stop), Arc::clone(gone));
    pad.spawn(
        Arc::clone(shared),
        move |press| match press {
            Press::Next => pad_next.store(true, Ordering::Relaxed),
            Press::Stop => pad_stop.store(STOP_BUTTON, Ordering::Release),
        },
        move |why| {
            let _ = gone_why.set(why);
            let _ = gone_stop.compare_exchange(
                STOP_NONE,
                STOP_GONE,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
        },
    )
}

/// 게임패드가 끊긴 뒤 다시 열기 시작하기까지 [s]: 실행 루프가 끊긴 것을 본 뒤에 다시 붙인다 (박자 10 ms)
const PAD_RETRY_AFTER: Duration = Duration::from_millis(500);
/// 다시 열어 보는 간격
const PAD_RETRY_EVERY: Duration = Duration::from_millis(500);
/// 터미널 스레드가 줄을 기다리다 게임패드를 보러 깨는 간격
const PAD_POLL: Duration = Duration::from_millis(200);

/// 끊긴 게임패드를 다시 찾는다 (2026-11-29 조그 중에 동글이 혼자 끊겼다가 1초 안에 같은 게임패드로 다시 잡혔다).
/// 찾으면 읽기 스레드를 다시 띄우고 `stop`을 [`STOP_NONE`]으로 돌린다: 조그 단계는 A를 누르면 이어 간다 (0043).
struct PadReconnect {
    lost_at: Option<Instant>,
    tried_at: Option<Instant>,
}

impl PadReconnect {
    fn new() -> Self {
        Self {
            lost_at: None,
            tried_at: None,
        }
    }

    /// 끊겼으면 때가 됐을 때 다시 연다. 열었으면 새 게임패드를 낸다 (떨림 효과도 새로 올렸다).
    fn poll(
        &mut self,
        shared: &Arc<PadShared>,
        next: &Arc<AtomicBool>,
        stop: &Arc<AtomicU8>,
        gone: &Arc<OnceLock<String>>,
    ) -> Option<Gamepad> {
        if stop.load(Ordering::Acquire) != STOP_GONE {
            self.lost_at = None;
            return None;
        }
        let lost_at = *self.lost_at.get_or_insert_with(Instant::now);
        let due = self
            .tried_at
            .is_none_or(|tried| tried.elapsed() >= PAD_RETRY_EVERY);
        if lost_at.elapsed() < PAD_RETRY_AFTER || !due {
            return None;
        }
        self.tried_at = Some(Instant::now());
        let mut found = Gamepad::find().ok()?;
        spawn_pad_reader(&mut found, shared, next, stop, gone).ok()?;
        let _ = stop.compare_exchange(STOP_GONE, STOP_NONE, Ordering::AcqRel, Ordering::Acquire);
        self.lost_at = None;
        Some(found)
    }
}

/// 표준 입력의 줄마다 Enter 표시를 세운다. 입력이 닫히면 끝난다 (Enter로 보지 않는다).
fn watch_enter(enter: Arc<AtomicBool>) {
    let _ = thread::Builder::new()
        .name("stdin".to_owned())
        .spawn(move || {
            system::make_background_thread();
            for line in io::stdin().lock().lines() {
                if line.is_err() {
                    break;
                }
                enter.store(true, Ordering::Relaxed);
            }
        });
}

/// 실행 루프 스레드에 넘기는 것.
struct LoopJob {
    /// 시험 순서 (궤적의 계산 스레드는 이 스레드에서 띄웠다)
    runner: Runner,
    /// 로봇 설정 (처짐 보정 이득은 시험 값을 넣었다)
    settings: Settings,
    /// 토크를 켠 뒤 쓰고 끝나면 되돌릴 서보 값 (--trial)
    trials: Trials,
    /// 실행 루프를 실시간 스레드로 돌린다 (코어 3, SCHED_FIFO 80)
    realtime: bool,
}

/// 실행 루프 스레드가 준비를 마치고(토크를 켜고 시험 값을 쓴 뒤) 넘기는 것.
struct Ready {
    thread: Option<LoopThread>,
    /// 서보마다 게인과 가속 상한 (시험 값을 쓰기 전)
    servo_values: Value,
    /// 쓴 시험 값 (쓰기 전 값과 같이)
    written: Value,
    /// 기록의 시각 0(`t_s` = 0)인 때의 세계 시각 [유닉스 s]: 카메라 사진(파이 시계의 유닉스 시각)과 기록을 맞춘다
    t0_unix_s: f64,
}

/// 실행 루프 스레드가 끝낸 모양.
struct LoopEnd {
    status: Status,
    released: bool,
    mode: String,
    stats: LoopStats,
    /// 시험 값을 되돌린 결과 (쓴 것이 없으면 없다)
    restored: Option<Result<(), String>>,
    /// 서보마다 통신 성적과 최근의 깨진 응답 ([`ServoLink`])
    link: ServoLink,
}

/// 실행 루프 스레드가 준비하지 못하고 끝낸 까닭과 그때까지의 서보 통신.
struct LoopFailed {
    error: String,
    link: Option<ServoLink>,
}

/// 서보 버스의 통신 기록: 서보마다 성적과 최근의 깨진 응답(받은 바이트). 실행 기록의 meta.json에 남긴다
/// (`link_stats`, `garbled`). 시작 점검은 한 번 깨진 응답을 다시 읽고 넘어가서, 판이 서지 않아도 여기에 남는다.
struct ServoLink {
    stats: Value,
    garbled: Value,
    /// 실패한 서보만 한 줄로 (없으면 없다)
    failures: Option<String>,
}

impl ServoLink {
    fn of<B: ServoBus>(bus: &B) -> Self {
        Self {
            stats: record::link_stats_json(bus.stats()),
            garbled: record::garbled_json(bus.garbled()),
            failures: record::link_failures_text(bus.stats()),
        }
    }

    fn write_to(&self, meta: &mut Value) {
        meta["link_stats"] = self.stats.clone();
        meta["garbled"] = self.garbled.clone();
    }
}

fn micros_i32(us: u64) -> i32 {
    i32::try_from(us).unwrap_or(i32::MAX)
}

fn push_event(records: &SyncSender<Record>, dropped: &AtomicU64, t: f64, step: &str, text: String) {
    let event = Record::Event {
        t,
        step: step.to_owned(),
        text,
    };
    if records.try_send(event).is_err() {
        dropped.fetch_add(1, Ordering::Relaxed);
    }
}

/// 실행 루프를 실시간으로 돌리지 않는 까닭. 리눅스에서 실물 서보에 붙으면 실시간으로 돈다 (없다).
fn realtime_off_reason(options: &Options) -> Option<&'static str> {
    if options.no_realtime {
        Some("--no-realtime")
    } else if !cfg!(target_os = "linux") {
        Some("리눅스가 아니다")
    } else if options.sim.is_some() {
        Some("시뮬레이션에 붙었다")
    } else {
        None
    }
}

/// 시험 순서를 돌린다. 이 스레드는 터미널을 맡고, 실행 루프와 기록 쓰기는 따로 스레드를 둔다 (0026의 2, 5):
/// 실행 루프 스레드는 실시간 설정을 건 뒤에 토크를 켠다 (못 걸면 서보에 손대지 않고 끝낸다). 게임패드가 있으면
/// 사람이 A를 누른 뒤에 토크를 켠다.
fn drive_script<B: ServoBus + Send + 'static>(
    options: &Options,
    source: &Source,
    script: Script,
    joints: Joints<B>,
    link: Value,
    mut pad: Option<Gamepad>,
    model: Option<Model>,
) -> Result<(), String> {
    // 기록 칸과 상태 줄의 서보 이름 (관절 층의 순서: 관절 번호 순, 그리퍼는 마지막)
    let mut names = script.joints.clone();
    if script.uses_gripper() {
        names.push(GRIPPER_NAME);
    }
    let off = realtime_off_reason(options);
    let environment = Environment::read();
    let started = Local::now();
    let folder = record::new_record_dir(&options.records, "run", "run", &started)?;
    let meta_path = folder.join("meta.json");
    let mut meta = json!({
        "kind": "run",
        "started": record::time_text(&started),
        "link": link,
        "script_name": script.name,
        "script": source.script_text,
        "robot_toml": source.robot_toml,
        "installation": source.installation,
        "calibration": calibration_record(options, source.settings, script.joints.len() == 6),
        "collision": source.collision,
        "hold_max_s": source.hold_max_s,
        "gamepad": pad_record(pad.as_ref(), options),
        "period_s": LOOP_PERIOD.as_secs_f64(),
        "joints": names,
        "program": system::version(),
        "environment": environment.to_json(),
        "realtime": match off {
            None => "실행 루프: 코어 3, SCHED_FIFO 80, 메모리 잠금".to_owned(),
            Some(why) => format!("끔: {why}"),
        },
        "trial": if source.trials.is_empty() {
            Value::Null
        } else {
            json!({ "asked": source.trials.to_json() })
        },
    });
    record::write_json(&meta_path, &meta)?;
    if off.is_none() {
        for finding in environment.findings().iter().filter(|f| !f.ok) {
            println!("알림: {}: {}", finding.name, finding.detail);
        }
        // 다른 스레드를 띄우기 전에 잠가서 모든 스레드의 스택이 잠긴다
        if let Err(e) = rt::lock_memory() {
            let error = format!(
                "메모리를 잠그지 못했다: {e}. {}. 실시간 없이 돌리려면 --no-realtime을 붙인다",
                system::LIMITS_HINT
            );
            return finish_failed(&meta_path, &mut meta, error);
        }
    }
    // 사람이 누르는 것: 표준 입력(Enter)과 게임패드(A, B). 게임패드가 있으면 A를 눌러야 토크를 켜고 시작한다:
    // 명령을 친 뒤 게임패드를 들고 팔 옆에 가서 시작하고, 게임패드가 살아 있는지도 여기서 본다
    let enter = Arc::new(AtomicBool::new(false));
    let next = Arc::new(AtomicBool::new(false));
    let stop = Arc::new(AtomicU8::new(STOP_NONE));
    let gone: Arc<OnceLock<String>> = Arc::new(OnceLock::new());
    // 게임패드의 모든 입력의 지금 상태 (조그 단계가 박자마다 읽는다)
    let pad_state = Arc::new(PadShared::new());
    print_legend(pad.as_ref());
    watch_enter(Arc::clone(&enter));
    if let Some(pad) = &mut pad {
        println!(
            "\n>> A를 누를 차례: 게임패드를 들고 팔 옆에 섰으면 A를 누른다. 토크를 켜고 순서를 시작한다 \
             (B는 시작하지 않고 끝낸다)\x07"
        );
        pad.buzz(Buzz::Ready);
        match pad.wait_press() {
            Ok(Press::Next) => println!("   A를 받았다. 시작한다"),
            Ok(Press::Stop) => {
                let why = "시작하지 않았다 (게임패드 B)".to_owned();
                meta["end"] = json!("cancelled");
                meta["result"] = json!(why);
                meta["ended"] = json!(record::time_text(&Local::now()));
                record::write_json(&meta_path, &meta)?;
                return Err(why);
            }
            Err(error) => return finish_failed(&meta_path, &mut meta, error),
        }
        if let Err(error) = spawn_pad_reader(pad, &pad_state, &next, &stop, &gone) {
            return finish_failed(&meta_path, &mut meta, error);
        }
    }
    let mut columns = vec![
        "mode".to_owned(),
        "wake_us".to_owned(),
        "tick_us".to_owned(),
    ];
    for name in &names {
        for field in record::SERVO_FIELDS {
            columns.push(format!("{name}_{field}"));
        }
    }
    let column_refs: Vec<&str> = columns.iter().map(String::as_str).collect();
    let log = Log::create_batched(&folder, &column_refs)?;
    let (record_tx, record_rx) = mpsc::sync_channel::<Record>(RECORD_QUEUE);
    let writer = thread::Builder::new()
        .name("records".to_owned())
        .spawn(move || write_records(record_rx, log))
        .map_err(|e| format!("기록 스레드를 띄우지 못했다: {e}"))?;

    let (ready_tx, ready_rx) = mpsc::channel();
    let (line_tx, line_rx) = mpsc::sync_channel::<Line>(LINE_QUEUE);
    let dropped = Arc::new(AtomicU64::new(0));
    // 궤적의 계산 스레드와 조그의 부딪힘 지킴이는 여기서 띄운다: 실행 루프 스레드에서 띄우면 그 실시간 설정(코어
    // 3, SCHED_FIFO)을 물려받는다
    let home_speed = script.speed;
    let mut runner = match Runner::with_planner_thread(
        script,
        &source.settings.run_loop,
        LOOP_PERIOD.as_secs_f64(),
    ) {
        Ok(runner) => runner,
        Err(error) => {
            drop(record_tx);
            let _ = writer.join();
            return finish_failed(&meta_path, &mut meta, error);
        }
    };
    if runner.has_jog()
        && let Some(model) = model
    {
        match JogKit::from_settings(source.settings, model, home_speed) {
            Ok(kit) => runner.set_jog(kit),
            Err(error) => {
                drop(record_tx);
                let _ = writer.join();
                return finish_failed(&meta_path, &mut meta, error);
            }
        }
    }
    // 식히기 단계는 팔이 쉬는 자세에 앉아 있으면 토크를 끄고 식힌다 (끄면 켜 둔 채보다 빨리 식는다, 0032의 온도)
    if let Some(rest) = source.settings.pose("rest") {
        runner.set_rest(*rest, source.settings.seat_within());
    }
    let mut settings = source.settings.clone();
    if let Some(gain) = source.trials.sag_gain {
        settings.run_loop.sag_gain = gain;
    }
    let job = LoopJob {
        runner,
        settings,
        trials: source.trials.clone(),
        realtime: off.is_none(),
    };
    // 시작을 기다리는 동안 누른 Enter와 A는 버린다
    enter.store(false, Ordering::Relaxed);
    next.store(false, Ordering::Relaxed);
    let console = LoopConsole {
        lines: line_tx,
        enter: Arc::clone(&enter),
        next: Arc::clone(&next),
        stop: Arc::clone(&stop),
        gone: Arc::clone(&gone),
        waiting: false,
        pad: pad.is_some().then(|| Arc::clone(&pad_state)),
    };
    let loop_dropped = Arc::clone(&dropped);
    let runner = thread::Builder::new()
        .name("runloop".to_owned())
        .stack_size(rt::PREFAULT_STACK + 1024 * 1024)
        .spawn(move || drive_loop(job, joints, &ready_tx, &record_tx, console, &loop_dropped))
        .map_err(|e| format!("실행 루프 스레드를 띄우지 못했다: {e}"))?;
    let ready = match ready_rx.recv() {
        Ok(Ok(ready)) => ready,
        Ok(Err(failed)) => {
            let _ = runner.join();
            let _ = writer.join();
            if let Some(link) = &failed.link {
                link.write_to(&mut meta);
            }
            return finish_failed(&meta_path, &mut meta, failed.error);
        }
        Err(_) => {
            let error = match runner.join() {
                Ok(Err(error)) => error,
                _ => "실행 루프 스레드가 준비 전에 멈췄다".to_owned(),
            };
            let _ = writer.join();
            return finish_failed(&meta_path, &mut meta, error);
        }
    };
    let loop_thread = ready.thread;
    meta["loop_thread"] = loop_thread
        .as_ref()
        .map_or(Value::Null, LoopThread::to_json);
    meta["servo_values"] = ready.servo_values;
    // samples.csv와 events.csv의 t_s = 0인 때의 세계 시각 [유닉스 s]. 사진을 단계 시각으로 고를 때 쓴다 (0049)
    meta["t0_unix_s"] = json!(ready.t0_unix_s);
    if !source.trials.is_empty() {
        meta["trial"]["written"] = ready.written;
    }
    record::write_json(&meta_path, &meta)?;
    match (&loop_thread, off) {
        (Some(t), _) => println!(
            "실행 루프: {} {}, 코어 {:?}, 메모리 잠금",
            t.policy, t.priority, t.affinity
        ),
        (None, Some(why)) => println!("실행 루프: 보통 스레드 ({why})"),
        (None, None) => {}
    }

    let mut console = RunConsole {
        status_width: 0,
        waiting: false,
        pad: pad.is_some(),
    };
    // 실행 루프가 끝나 줄을 닫을 때까지 받는다. 그 사이 게임패드가 끊기면 다시 붙여 본다
    let mut reconnect = PadReconnect::new();
    loop {
        let line = match line_rx.recv_timeout(PAD_POLL) {
            Ok(line) => Some(line),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        };
        match line {
            Some(Line::Say(text)) => console.say(&text),
            Some(Line::Wait(text)) => {
                console.wait(&text);
                if let Some(pad) = &mut pad {
                    pad.buzz(Buzz::Turn);
                }
            }
            Some(Line::Resumed) => console.resumed(),
            Some(Line::Status(text)) => console.status(&text),
            Some(Line::Buzz(buzz)) => {
                if let Some(pad) = &mut pad {
                    pad.buzz(buzz);
                }
            }
            None => {}
        }
        if pad.is_some()
            && let Some(found) = reconnect.poll(&pad_state, &next, &stop, &gone)
        {
            pad = Some(found);
        }
    }
    console.end_status();
    if let Some(pad) = &mut pad {
        pad.buzz(Buzz::End);
    }
    let end = runner
        .join()
        .map_err(|_| "실행 루프 스레드가 죽었다".to_owned())??;
    let written = writer
        .join()
        .map_err(|_| "기록 스레드가 죽었다".to_owned())?;
    let dropped = dropped.load(Ordering::Relaxed);

    meta["end"] = json!(match &end.status {
        Status::Stopped(_) => "stopped",
        _ => "done",
    });
    meta["result"] = json!(match &end.status {
        Status::Stopped(reason) => reason.clone(),
        _ => "순서를 마쳤다".to_owned(),
    });
    meta["released"] = json!(end.released);
    meta["mode_at_end"] = json!(end.mode);
    meta["loop"] = end.stats.to_json();
    meta["dropped_records"] = json!(dropped);
    end.link.write_to(&mut meta);
    if let Err(error) = &written {
        meta["records_error"] = json!(error);
    }
    if let Some(restored) = &end.restored {
        meta["trial"]["restored"] = match restored {
            Ok(()) => json!(true),
            Err(error) => json!(error),
        };
    }
    meta["ended"] = json!(record::time_text(&Local::now()));
    record::write_json(&meta_path, &meta)?;
    let stats = end.stats;
    println!(
        "실행 루프: {}박자, 깨어나는 지연 최악 {} µs (1 ms를 넘은 박자 {}), 한 박자 일 최악 {} µs, 버린 기록 {dropped}",
        stats.ticks, stats.wake_max_us, stats.wake_over, stats.tick_max_us
    );
    if let Err(error) = written {
        println!("알림: 기록을 끝까지 쓰지 못했다: {error}");
    }
    if let Some(failures) = &end.link.failures {
        println!(
            "서보 통신 실패 (다시 해서 넘어간 것 포함, 받은 바이트는 meta.json의 garbled): {failures}"
        );
    }
    match &end.restored {
        Some(Ok(())) => println!("시험 값을 처음 값으로 되돌렸다"),
        Some(Err(error)) => println!("알림: {error}"),
        None => {}
    }
    if !end.released {
        println!(
            "서보는 마지막 자리에서 버틴다 (토크 켜짐). 끝내려면 팔을 받친 뒤 + 플러그를 뺀다 (0016)"
        );
    }
    println!("기록: {}", folder.display());
    match end.status {
        Status::Stopped(reason) => Err(reason),
        _ => Ok(()),
    }
}

/// 실행 루프를 세우지 못하고 끝낸다: 까닭을 기록에 남긴다.
fn finish_failed(meta_path: &Path, meta: &mut Value, error: String) -> Result<(), String> {
    meta["end"] = json!("error");
    meta["result"] = json!(error);
    meta["ended"] = json!(record::time_text(&Local::now()));
    record::write_json(meta_path, meta)?;
    Err(error)
}

/// 기록 스레드: 실행 루프가 넘긴 줄을 파일에 쓰고 1초쯤마다 디스크에 확정한다. 실행 루프가 끝나 줄이 닫히면
/// 남은 것을 쓰고 돌아온다. 쓰지 못하면 멈추고, 실행 루프는 그 뒤의 기록을 버린 것으로 센다 (제어는 그대로 돈다).
fn write_records(rx: Receiver<Record>, mut log: Log) -> Result<(), String> {
    system::make_background_thread();
    let mut synced = Instant::now();
    loop {
        match rx.recv_timeout(Duration::from_millis(200)) {
            Ok(Record::Sample { t, step, values }) => log.sample(t, &step, &values)?,
            Ok(Record::Event { t, step, text }) => log.event(t, &step, &text)?,
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return log.sync(),
        }
        if synced.elapsed() >= RECORD_SYNC {
            log.sync()?;
            synced = Instant::now();
        }
    }
}

/// 실행 루프 스레드: 실시간 설정을 걸고, 토크를 켜고(실행 루프 시작), 시험 값을 쓰고, 준비됐다고 알린 뒤 박자마다
/// 실행 루프와 시험 순서를 돌린다. 박자는 정한 시각까지 자는 방식이라 늦게 깬 만큼이 다음 박자로 쌓이지 않는다.
/// 순서가 끝나면(마쳤거나, 섰거나, 고장) 시험 값을 되돌린다.
fn drive_loop<B: ServoBus>(
    job: LoopJob,
    joints: Joints<B>,
    ready: &Sender<Result<Ready, LoopFailed>>,
    records: &SyncSender<Record>,
    mut console: LoopConsole,
    dropped: &AtomicU64,
) -> Result<LoopEnd, String> {
    let fail = |error: String, link: Option<ServoLink>| {
        let _ = ready.send(Err(LoopFailed {
            error: error.clone(),
            link,
        }));
        error
    };
    let thread = if job.realtime {
        match system::make_loop_thread() {
            Ok(thread) => Some(thread),
            Err(error) => return Err(fail(error, Some(ServoLink::of(joints.bus())))),
        }
    } else {
        None
    };
    let mut runner = job.runner;
    let gripper = job
        .settings
        .gripper
        .as_ref()
        .filter(|_| runner.script().uses_gripper());
    // 세우지 못하면 몇 서보는 켜진 채다: 버티던 팔이 떨어지지 않게 끄지 않는다
    let mut run = match RunLoop::try_start(joints, job.settings.run_loop, gripper) {
        Ok(run) => run,
        Err((joints, error)) => return Err(fail(error, Some(ServoLink::of(joints.bus())))),
    };
    // 시작 점검에서 다시 읽고 넘어간 통신 실패는 알리고 기록에 남긴다 (서보와 받은 바이트는 meta.json)
    if let Some(failures) = ServoLink::of(run.joints().bus()).failures {
        let text = format!("시작 점검에서 서보 통신이 실패해 다시 했다: {failures}");
        console.say(&format!("알림: {text}"));
        push_event(records, dropped, 0.0, "start", text);
    }
    // 그리퍼를 쓰지 않고 끝에 토크를 끄는 순서는 그리퍼에도 끄라고 보낸다: 앞 판을 세우면 그리퍼가 켜진 채 남아
    // 닫은 손가락을 밀었다 (2026-12-02). 실행 루프에는 넣지 않는다 (그리퍼의 보호, 온도, 답이 순서를 막지 않게)
    if gripper.is_none()
        && runner.script().releases()
        && let Some(installed) = &job.settings.gripper
    {
        run.release_also(installed.joint.id);
    }
    // 관절 각 보정 (0049의 5): 팔 관절 여섯을 다 쓰는 순서에만 단다. 몇 관절만 쓰는 순서(시험대)는 서보 각 그대로다
    if job.settings.correction.active()
        && run.targets().len() == 6
        && let Err(error) =
            run.set_correction(job.settings.correction.clone(), job.settings.design())
    {
        return Err(fail(error, Some(ServoLink::of(run.joints().bus()))));
    }
    // 서보 값을 바꿔 보는 순서에서는 실행 루프가 게인을 바꾸지 않는다: 시험 값을 쓰기 전 값과 되돌릴 값이 섞인다
    if (runner.script().tries_values() || !job.trials.is_empty())
        && let Err(error) = run.set_balance(false)
    {
        return Err(fail(error, Some(ServoLink::of(run.joints().bus()))));
    }
    // 직교 조그는 실행 루프가 도구 끝점을 단 기구학으로 박자마다 관절 속도를 낸다 (0043). 조그는 여섯 관절을 다 켠다
    if runner.has_jog()
        && let Err(error) = run.set_kinematics(job.settings.kinematics.clone())
    {
        return Err(fail(error, Some(ServoLink::of(run.joints().bus()))));
    }
    let mut names = runner.script().joints.clone();
    if gripper.is_some() {
        names.push(GRIPPER_NAME);
    }
    // 시험 값은 토크를 켜고 지금 자리를 붙잡은 뒤에 쓴다: 켤 때 서보의 EEPROM 값을 로봇 설정과 견준다
    let servos: Vec<(&str, u8)> = names
        .iter()
        .copied()
        .zip(run.states().iter().map(|(id, _)| *id))
        .collect();
    let servo_values = trial::servo_values(&mut run, &servos);
    let applied = match job.trials.apply(&mut run) {
        Ok(applied) => applied,
        Err(error) => return Err(fail(error, Some(ServoLink::of(run.joints().bus())))),
    };
    job.trials.set_loop(&mut run);
    if !applied.is_empty() || job.trials.changes_the_loop() {
        let text = format!("{}를 썼다", job.trials.describe());
        console.say(&text);
        push_event(records, dropped, 0.0, "start", text);
    }
    // 기록의 시각은 여기서부터 잰다. 세계 시각은 단조 시계 바로 뒤에 읽는다 (사이는 1 µs 안)
    let start = rt::now_ns();
    let t0_unix_s = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(f64::NAN, |since| since.as_secs_f64());
    let _ = ready.send(Ok(Ready {
        thread,
        servo_values,
        written: applied.to_json(),
        t0_unix_s,
    }));

    let period_ns = u64::try_from(LOOP_PERIOD.as_nanos()).unwrap_or(u64::MAX);
    let period_us = period_ns / 1_000;
    let mut stats = LoopStats::default();
    let mut seen = BTreeSet::new();
    let mut next = start;
    let mut last = start;
    let mut tick = |run: &mut RunLoop<B>, label: &str, stats: &mut LoopStats| -> f64 {
        next += period_ns;
        if rt::now_ns() > next + CATCH_UP_LIMIT_NS {
            next = rt::now_ns(); // 많이 밀렸으면 따라잡으려 서두르지 않는다
        }
        rt::sleep_until_ns(next);
        let woke = rt::now_ns();
        let dt = ((woke - last) as f64 / 1e9).max(1e-4);
        last = woke;
        run.tick(dt);
        let wake_us = woke.saturating_sub(next) / 1_000;
        let tick_us = rt::now_ns().saturating_sub(woke) / 1_000;
        stats.add(wake_us, tick_us, period_us);
        let mut values = run_row(run);
        values.splice(1..1, [micros_i32(wake_us), micros_i32(tick_us)]);
        let t = (woke - start) as f64 / 1e9;
        let sample = Record::Sample {
            t,
            step: label.to_owned(),
            values,
        };
        if records.try_send(sample).is_err() {
            dropped.fetch_add(1, Ordering::Relaxed);
        }
        t
    };
    let mut last_t;
    let status = loop {
        let label = runner.label();
        let now = tick(&mut run, &label, &mut stats);
        last_t = now;
        let status = runner.tick(&mut run, &mut console, now);
        for event in runner.take_events().into_iter().chain(run.take_notes()) {
            push_event(records, dropped, now, &label, event);
        }
        for warning in run.warnings() {
            if seen.insert(warning.clone()) {
                console.say(&format!("알림: {warning}"));
                push_event(records, dropped, now, &label, warning);
            }
        }
        if stats.ticks.is_multiple_of(50) {
            console.status(&run_status(&run, &job.settings, &names));
        }
        if status != Status::Running {
            break status;
        }
    };
    // 멈췄으면 감속이 끝나 붙잡을 때까지 박자를 더 돌린다 (그 전에 끝내면 마지막 목표에서 갑자기 선다). 토크를 끄고
    // 식히던 팔은 앉은 채 꺼진 대로 둔다
    if matches!(status, Status::Stopped(_)) {
        for _ in 0..1000 {
            if matches!(run.mode(), Mode::Holding | Mode::Fault(_) | Mode::Cooling) {
                break;
            }
            last_t = tick(&mut run, "settle", &mut stats);
        }
    }
    // 시험 값을 되돌린다: 다음 실행이 물려받지 않고, 버틸 때 흔들려 세웠으면 처음 값으로 돌아간다. 순서의 trial
    // 단계에서 쓴 것(그 앞의 값으로)을 먼저, 실행 명령의 --trial을 뒤에 되돌린다
    let from_script = runner.restore_trials(&mut run);
    let from_command = (!applied.is_empty()).then(|| applied.restore(&mut run));
    let restored = match (from_script, from_command) {
        (None, None) => None,
        (first, second) => {
            let failed: Vec<String> = [first, second]
                .into_iter()
                .flatten()
                .filter_map(Result::err)
                .collect();
            Some(if failed.is_empty() {
                Ok(())
            } else {
                Err(failed.join("\n"))
            })
        }
    };
    if let Some(result) = &restored {
        let text = match result {
            Ok(()) => "시험 값을 처음 값으로 되돌렸다".to_owned(),
            Err(error) => error.clone(),
        };
        push_event(records, dropped, last_t, "end", text);
    }
    Ok(LoopEnd {
        status,
        released: runner.released() || *run.mode() == Mode::Cooling,
        mode: format!("{:?}", run.mode()),
        stats,
        restored,
        link: ServoLink::of(run.joints().bus()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(text: &str) -> impl Iterator<Item = String> {
        text.split_whitespace()
            .map(str::to_owned)
            .collect::<Vec<_>>()
            .into_iter()
    }

    #[test]
    fn the_status_line_fits_the_window_counting_hangul_as_two_columns() {
        // 한글 2칸 + 2칸 + 빈칸 1칸 + ab 2칸 = 7칸, 남는 3칸은 빈칸으로 채운다
        assert_eq!(fit_line("가나 ab", 10), "가나 ab   ");
        // 다음 한글은 두 칸이라 9칸 안에 들지 않는다
        assert_eq!(fit_line("가나다라마바사", 9), "가나다라 ");
        let line = fit_line(
            ">> Enter 누를 차례 | j1~j6 -55 52 154 325 0 0 | 그리퍼 30mm | 부하 j3 11% | 25°C",
            STATUS_COLUMNS,
        );
        assert_eq!(line.chars().map(columns_of).sum::<usize>(), STATUS_COLUMNS);
        assert!(line.contains("25°C"), "{line}");
    }

    #[test]
    fn settings_command_reads_the_file_option() {
        let options = parse_args(args("settings")).unwrap();
        assert_eq!(options.command, Command::Settings);
        assert_eq!(options.settings, PathBuf::from("data/robot.toml"));
        let options = parse_args(args("--settings other.toml settings")).unwrap();
        assert_eq!(options.settings, PathBuf::from("other.toml"));
        // 설치 설정: 주지 않으면 컨트롤러 파이의 것, 없으면 로봇 설정 옆의 처음 값 (이 PC에는 파이의 것이 없다)
        assert_eq!(
            parse_args(args("settings")).unwrap().installation_path(),
            PathBuf::from("data/installation.toml")
        );
        assert_eq!(
            parse_args(args("settings --settings /x/robot.toml"))
                .unwrap()
                .installation_path(),
            PathBuf::from("/x/installation.toml")
        );
        let options = parse_args(args("settings --installation here.toml")).unwrap();
        assert_eq!(options.installation_path(), PathBuf::from("here.toml"));
        assert!(parse_args(args("settings --installation")).is_err());
    }

    #[test]
    fn apply_reads_port_joints_and_yes() {
        let options = parse_args(args("apply --port COM5")).unwrap();
        assert_eq!(options.command, Command::Apply);
        assert_eq!(options.port.as_deref(), Some("COM5"));
        assert!(options.joints.is_empty() && !options.yes);
        let options = parse_args(args(
            "apply --port COM5 --joint j3 --joint j2 --yes --records r",
        ))
        .unwrap();
        assert_eq!(options.joints, ["j3", "j2"]);
        assert!(options.yes);
        assert_eq!(options.records, PathBuf::from("r"));
    }

    #[test]
    fn bad_arguments_are_refused() {
        assert!(parse_args(args("")).is_err());
        assert!(parse_args(args("move")).is_err());
        assert!(parse_args(args("settings settings")).is_err());
        assert!(parse_args(args("settings --settings")).is_err());
        assert!(parse_args(args("apply")).is_err()); // --port가 없다
        assert!(parse_args(args("settings --what")).is_err());
        assert_eq!(parse_args(args("--help")).unwrap_err(), "");
    }

    #[test]
    fn check_needs_port_and_id() {
        let options = parse_args(args("check --port COM5 --id 20")).unwrap();
        assert_eq!(options.command, Command::Check);
        assert_eq!(options.id, Some(20));
        assert!(!options.yes);
        let options = parse_args(args("check-state --port COM5 --id 20")).unwrap();
        assert_eq!(options.command, Command::CheckState);
        assert_eq!(options.situation, None);
        let options = parse_args(args("check-state --port COM5 --id 20 --situation 3")).unwrap();
        assert_eq!(options.situation, Some(3));
        assert!(parse_args(args("check-state --port COM5 --id 20 --situation 5")).is_err());
        assert!(parse_args(args("check --port COM5")).is_err());
        assert!(parse_args(args("check --id 20")).is_err());
        assert!(parse_args(args("check --port COM5 --id 300")).is_err());
    }

    #[test]
    fn zero_and_run_take_their_options() {
        let options = parse_args(args("zero --port COM5 --joint j2 --direction -1")).unwrap();
        assert_eq!(options.command, Command::Zero);
        assert_eq!(options.direction, Some(Direction::Reversed));
        assert!(parse_args(args("zero --port COM5")).is_err()); // 관절이 없다
        assert!(parse_args(args("zero --port COM5 --joint j2 --joint j3")).is_err());
        assert!(parse_args(args("zero --port COM5 --joint j2 --direction 2")).is_err());
        let options = parse_args(args("run --script a.toml --sim 127.0.0.1:5600 --yes")).unwrap();
        assert_eq!(options.command, Command::Run);
        assert_eq!(options.script, Some(PathBuf::from("a.toml")));
        assert_eq!(options.sim.as_deref(), Some("127.0.0.1:5600"));
        assert!(parse_args(args("run --script a.toml")).is_err()); // 붙을 곳이 없다
        assert!(parse_args(args("run --script a.toml --port COM5 --sim x:1")).is_err());
        assert!(parse_args(args("run --port COM5")).is_err()); // 순서가 없다
        let options = parse_args(args("run --script a.toml --sim x:1 --hold-max 5")).unwrap();
        assert_eq!(options.hold_max, Some(5.0));
        // 버티기를 줄이는 것은 시뮬레이션에서만이다
        assert!(parse_args(args("run --script a.toml --port COM5 --hold-max 5")).is_err());
        assert!(parse_args(args("run --script a.toml --sim x:1 --hold-max 0")).is_err());
        let options = parse_args(args("run --script a.toml --port COM5 --no-gamepad")).unwrap();
        assert!(options.no_gamepad);
        assert!(
            !parse_args(args("run --script a.toml --port COM5"))
                .unwrap()
                .no_gamepad
        );
        assert!(parse_args(args("timing --port COM5 --no-gamepad")).is_err());
    }

    #[test]
    fn the_pi_unit_serves_without_a_port_and_powers_off() {
        // 컨트롤러 파이의 유닛이 주는 인자 (pi/controller/horilab-controller.service)
        let options = parse_args(args(
            "serve --listen [::]:5700 --records /var/lib/horilab/records --power-off",
        ))
        .unwrap();
        assert_eq!(options.command, Command::Serve);
        assert!(options.port.is_none() && options.sim.is_none() && options.power_off);
        assert!(!parse_args(args("serve --sim x:1")).unwrap().power_off);
        assert!(parse_args(args("serve --port COM5 --sim x:1")).is_err());
        // 컴퓨터를 끄는 것은 실물의 서비스만이다
        assert!(parse_args(args("serve --sim x:1 --power-off")).is_err());
        assert!(parse_args(args("run --script a.toml --port COM5 --power-off")).is_err());
    }

    #[test]
    fn the_pi_unit_can_power_off_the_camera_pis_and_watch_uploads() {
        let options = parse_args(args(
            "serve --listen [::]:5700 --records /var/lib/horilab/records --power-off \
             --camera-off horilab-poweroff@hori2.local --camera-off horilab-poweroff@hori3.local \
             --camera-off-key /var/lib/horilab/keys/camera-pi-poweroff \
             --camera-off-known-hosts /var/lib/horilab/keys/known_hosts \
             --upload-status /var/lib/horilab/upload/last-ok",
        ))
        .unwrap();
        let cameras = options.camera_pis();
        let targets: Vec<&str> = cameras.iter().map(|c| c.target.as_str()).collect();
        assert_eq!(
            targets,
            [
                "horilab-poweroff@hori2.local",
                "horilab-poweroff@hori3.local"
            ]
        );
        assert_eq!(cameras[1].host(), "hori3.local");
        assert_eq!(
            cameras[0].known_hosts,
            PathBuf::from("/var/lib/horilab/keys/known_hosts")
        );
        assert_eq!(
            options.upload_status,
            Some(PathBuf::from("/var/lib/horilab/upload/last-ok"))
        );
        // 카메라 파이는 끄기의 끝에만 끄고, 열쇠와 호스트 키가 같이 있어야 한다
        let without_power_off =
            "serve --camera-off a@b --camera-off-key k --camera-off-known-hosts h";
        assert!(parse_args(args(without_power_off)).is_err());
        assert!(
            parse_args(args(
                "serve --power-off --camera-off a@b --camera-off-key k"
            ))
            .is_err()
        );
        assert!(
            parse_args(args("serve --power-off"))
                .unwrap()
                .camera_pis()
                .is_empty()
        );
        // 올리기를 보는 것은 서비스다 (PC 시뮬레이션은 주지 않는다)
        assert!(parse_args(args("serve --sim x:1 --upload-status f")).is_ok());
        assert!(parse_args(args("run --script a.toml --port COM5 --upload-status f")).is_err());
    }

    /// 실행 루프 쪽 콘솔과 누름 표시들.
    fn loop_console() -> (LoopConsole, Receiver<Line>) {
        let (lines, received) = mpsc::sync_channel(LINE_QUEUE);
        let console = LoopConsole {
            lines,
            enter: Arc::new(AtomicBool::new(false)),
            next: Arc::new(AtomicBool::new(false)),
            stop: Arc::new(AtomicU8::new(STOP_NONE)),
            gone: Arc::new(OnceLock::new()),
            waiting: false,
            pad: None,
        };
        (console, received)
    }

    /// 게임패드의 A는 멈춤에서만 다음이다: 움직이는 동안 누른 A는 버려서 서지 않는다. 키보드 Enter는 전처럼
    /// 멈춤에서 다음, 움직이는 동안은 서기다. 멈춤에서 넘어가면 터미널에 알린다.
    #[test]
    fn a_counts_only_at_a_pause_and_enter_still_stops_a_move() {
        let (mut console, lines) = loop_console();
        // 움직이는 중(기다리지 않는다): A는 버리고, Enter는 센다(실행 루프는 서기로 본다)
        console.next.store(true, Ordering::Relaxed);
        assert!(!console.enter_pressed());
        assert!(
            !console.next.load(Ordering::Relaxed),
            "버린 A는 남지 않는다"
        );
        console.enter.store(true, Ordering::Relaxed);
        assert!(console.enter_pressed());
        // 멈춤: 앞서 누른 것을 버리고 A를 기다린다
        console.next.store(true, Ordering::Relaxed);
        console.begin_wait("[2-pause] 선을 봤으면");
        assert!(!console.enter_pressed());
        console.next.store(true, Ordering::Relaxed);
        assert!(console.enter_pressed());
        assert!(!console.waiting);
        let received: Vec<Line> = lines.try_iter().collect();
        assert!(
            matches!(&received[..], [Line::Wait(prompt), Line::Resumed] if prompt == "[2-pause] 선을 봤으면")
        );
    }

    #[test]
    fn b_and_a_lost_gamepad_ask_the_loop_to_stop() {
        let (mut console, _lines) = loop_console();
        assert_eq!(console.stop_requested(), None);
        console.stop.store(STOP_BUTTON, Ordering::Relaxed);
        assert_eq!(
            console.stop_requested().as_deref(),
            Some("사람이 멈췄다 (게임패드 B)")
        );
        console
            .gone
            .set("게임패드가 끊겼다 (꺼졌거나 잠들었거나 동글이 빠졌다)".to_owned())
            .unwrap();
        console.stop.store(STOP_GONE, Ordering::Relaxed);
        assert_eq!(
            console.stop_requested().as_deref(),
            Some("게임패드가 끊겼다 (꺼졌거나 잠들었거나 동글이 빠졌다). 그 자리에 섰다")
        );
    }

    #[test]
    fn check_takes_step_names() {
        let options =
            parse_args(args("check --port COM5 --id 20 --only state,voltage --yes")).unwrap();
        assert_eq!(options.only, ["state", "voltage"]);
        let error = parse_args(args("check --port COM5 --id 20 --only volt")).unwrap_err();
        assert!(error.contains("모르는 단계"), "{error}");
    }

    #[test]
    fn check_runs_only_on_spare_ids() {
        let options = parse_args(args("check --port COM99 --id 3 --yes")).unwrap();
        assert!(run_check(&options).unwrap_err().contains("예비 서보"));
    }

    #[test]
    fn last_check_results_finds_the_newest_check_of_that_servo() {
        let root = std::env::temp_dir().join(format!("horibot-lock-test-{}", std::process::id()));
        let servo = root.join("servo");
        for (name, id, p) in [
            ("2026-11-12_100000_check-a", 20, Some(32)),
            ("2026-11-12_110000_check-a", 20, Some(30)),
            ("2026-11-12_113000_check-a", 20, None), // 잠금 단계 전에 끊겼다
            ("2026-11-12_120000_check-a", 21, Some(28)),
        ] {
            fs::create_dir_all(servo.join(name)).unwrap();
            let lock = p.map_or(json!({}), |p| json!({ "p_before": p, "p_trial": p + 8 }));
            let meta = json!({
                "kind": "servo-check",
                "servo": { "id": id },
                "results": { "lock": lock },
            });
            record::write_json(&servo.join(name).join("meta.json"), &meta).unwrap();
        }
        let results = last_check_results(&root, 20).unwrap();
        assert_eq!(results["lock"]["p_before"], 30);
        assert!(last_check_results(&root, 5).is_none());
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn joints_can_be_selected() {
        let settings = Settings::load(&PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../data/robot.toml"
        )))
        .unwrap();
        assert_eq!(
            selected(&settings, &[]).unwrap().len(),
            settings.joints.len()
        );
        assert_eq!(
            selected(&settings, &["j3".to_owned()]).unwrap()[0].name,
            "j3"
        );
        assert!(selected(&settings, &["j7".to_owned()]).is_err());
    }

    #[test]
    fn timing_takes_its_options() {
        let options = parse_args(args("timing --port COM5 --count 50 --no-realtime")).unwrap();
        assert_eq!(options.command, Command::Timing);
        assert_eq!(options.count, Some(50));
        assert!(options.no_realtime && !options.yes);
        assert!(parse_args(args("timing")).is_err(), "포트가 있어야 한다");
        assert!(parse_args(args("timing --port COM5 --count 0")).is_err());
    }

    /// 통신 시간 명령을 가짜 서보로 끝까지 돌린다: 재고, Python 기록과 같은 꼴로 남기고, 서보는 그대로다.
    #[test]
    fn timing_measures_fake_servos_and_records_like_the_python_command() {
        use horibot_servo::feetech::fake::{FakeServo, open_fake_bus};

        let settings = Settings::load(&PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../data/robot.toml"
        )))
        .unwrap();
        let servos = selected(&settings, &["j1".to_owned(), "j5".to_owned()]).unwrap();
        let fakes = servos
            .iter()
            .map(|joint| FakeServo::with(joint.id, joint.model_number, 2048));
        let root = std::env::temp_dir().join(format!("horibot-timing-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let text = format!(
            "timing --port fake --count 3 --yes --no-realtime --records {}",
            root.display()
        );
        let options = parse_args(args(&text)).unwrap();
        let folder = time_servos(
            &options,
            open_fake_bus(fakes),
            &servos,
            json!({}),
            1_000_000,
        )
        .unwrap()
        .expect("기록 폴더");
        let meta: Value =
            serde_json::from_str(&fs::read_to_string(folder.join("meta.json")).unwrap()).unwrap();
        assert_eq!(meta["kind"], "servo-timing");
        assert_eq!(meta["ids"], json!([1, 5]));
        assert_eq!(meta["summaries"].as_array().unwrap().len(), 4);
        assert_eq!(meta["tick_write"], "torque_limit");
        assert!(meta["realtime"].as_str().unwrap().starts_with("끔"));
        let samples = fs::read_to_string(folder.join("samples.csv")).unwrap();
        assert_eq!(samples.lines().count(), 1 + 4 * 3);
        assert!(folder.starts_with(root.join("servo")));
        fs::remove_dir_all(&root).unwrap();
    }
}
