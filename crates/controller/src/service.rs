//! 컨트롤러 서비스 (docs/decisions/0047-controller-service.md의 1, 2, 8): 동작 층을 실행 루프 스레드에서 박자마다
//! 돌리고, API 서버와 게임패드를 따로 된 스레드에 두어 길이를 정한 줄로 잇는다. `horibot-controller serve`가 띄우고,
//! 통합 시험은 같은 것을 같은 프로세스에 띄운다.
//!
//! - 실행 루프 스레드 (실물·리눅스: 코어 3, SCHED_FIFO 80): 박자마다 API의 명령을 꺼내 동작 층에 주고, 게임패드
//!   상태를 읽어 한 박자 돌리고, 답·이벤트·떨림을 넣는다. 상태는 가장 빠른 손님의 주기로 넣는다. 기다리는 일이
//!   없다: 줄에는 넣고 꺼내기만 하고, 차면 버리고 센다 (0047의 1).
//! - API 스레드: [`server::run`].
//! - 게임패드 스레드 (리눅스): 게임패드를 찾고, 끊기면 다시 찾고, 떨림을 튼다. 입력은 읽기 스레드가 고치는 공유
//!   상태를 실행 루프가 박자마다 읽는다 (0023의 8).
//! - 기록 스레드 ([`crate::recorder`], 0047의 6): 실행 루프는 박자마다 관절 값(꺼짐이면 1초마다)과 끝난 구간을,
//!   API 스레드는 오간 메시지를 넣기만 한다. 서비스가 뜰 때마다 기록 폴더 하나이고, 폴더는 시계가 맞은 뒤에 연다.
//! - 살림 스레드 ([`crate::upkeep`], 0048의 6, 8): 남은 공간, 시계, 못 올린 기록을 1분마다 다시 잰다. API 스레드가
//!   상태에 기록 칸과 살필 것을 싣는다.
//! - 끝: 실행 루프가 끝나면 끝내는 스레드가 API 서버, 게임패드, 기록을 차례로 닫는다. 끄기를 마치면(쉬러 가서
//!   토크를 껐다) 끝나고, 컨트롤러 파이([`PowerOff`])에서는 그 사이에 기록을 먼저 닫아 남은 기록을 올리고, 카메라
//!   파이를 끈 뒤 "꺼도 된다"를 이벤트와 게임패드 떨림으로 알리고 끝난다: 부르는 쪽이 파이를 끈다 (0047의 2,
//!   0026의 7). 멈춤 신호(리눅스의 SIGTERM과 Ctrl+C)나 [`Service::stop`]이면 하던 움직임을 감속해 세우고 토크를 켠
//!   채 끝난다: 다시 뜬 서비스가 이어받는다.
//! - systemd (컨트롤러 파이의 유닛, 0047의 8): 떴다, 지금 흐름(상태 글), 끝내는 중을 알리고, 실행 루프의 박자가
//!   나아갈 때만 살아 있다는 신호를 보낸다. 실행 루프는 박자 수와 흐름을 원자 값에 쓰기만 하고, 알리는 일은 따로
//!   된 스레드가 한다. 유닛 밖에서는 알리지 않는다.

use std::collections::BTreeMap;
use std::net::{SocketAddr, TcpListener};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use horibot_api::{
    Backend, CameraOff, CameraOffResult, Event, Geometry, JogSpeeds, JogSteps, Limits, Phase,
    Pose as ApiPose, Safety, SafetyPlane as ApiPlane, SpeedLevel, StepLevel,
};

use horibot_servo::feetech::ServoBus;

use crate::arm::{Activity, Arm, Parts};
use crate::collision::{self, Model};
use crate::gamepad::{Buzz, Gamepad, PadShared, PadState};
use crate::installation::Installation;
use crate::jog::{self, JogKit};
use crate::motion::{Context, Worker};
use crate::plan::{MotionLimits, Planner};
use crate::poses;
use crate::record;
use crate::recorder::{self, Ending, Entry, Records, RecordsEnd, Segment, Tick};
use crate::rt;
use crate::server::{self, Inbound, Info, LoopSide, Report, Sample};
use crate::settings::{GRIPPER_NAME, JOINT_NAMES, Settings};
use crate::system::{self, LoopStats, LoopThread};
use crate::tls;
use crate::upkeep::{self, Probes, Upkeep};

/// 조그의 홈 버튼이 홈 자세로 가는 빠르기 (실행 루프의 한계에 곱한다. 일어나기, 쉬러 가기와 같다)
const HOME_SPEED: f64 = 0.5;
/// 이만큼 넘게 밀리면 밀린 박자를 따라잡으려 서두르지 않고 지금부터 다시 센다 [ns] (실행 명령과 같다)
const CATCH_UP_LIMIT_NS: u64 = 200_000_000;
/// 멈출 때 감속이 끝나기를 기다리는 박자의 상한 (10 ms 박자로 5초)
const EXIT_TICKS: u64 = 500;
/// 게임패드를 다시 찾는 간격 (2026-11-29 동글이 혼자 끊겼다가 1초 안에 다시 잡혔다)
const PAD_RETRY: Duration = Duration::from_millis(500);
/// 게임패드 스레드가 떨림 줄을 들여다보는 간격
const PAD_POLL: Duration = Duration::from_millis(20);
/// 떨림 줄. 차면 버린다
const BUZZES: usize = 16;
/// 끄기를 마친 뒤 남은 기록을 올리는 시간의 상한 (0047의 2). 컨트롤러 유닛의 멈추는 시간 상한(TimeoutStopSec)은
/// 이보다 길다
pub const UPLOAD_LIMIT: Duration = Duration::from_secs(120);
/// 남은 기록을 올린 뒤 카메라 파이가 꺼지기를 기다리는 시간의 상한 (0026의 7). 올리기가 오래 걸렸으면
/// [`STOP_LIMIT`] 안에 들게 줄인다
pub const CAMERA_OFF_LIMIT: Duration = Duration::from_secs(60);
/// 실행 루프가 끝나 systemd에 끝내는 중이라 알린 뒤 "꺼도 된다"까지의 상한: 컨트롤러 유닛의 멈추는 시간
/// 상한(TimeoutStopSec 180초)을 넘기면 systemd가 서비스를 죽이고 다시 띄워 파이가 꺼지지 않는다. 연결을 닫고
/// 파이를 끄라고 하는 몫(몇 초)을 남긴다
pub const STOP_LIMIT: Duration = Duration::from_secs(170);
/// systemd에 알릴 것이 바뀌었는지 들여다보는 간격
const NOTIFY_POLL: Duration = Duration::from_millis(200);

/// 실행 루프의 박자. 실물은 늘 [`Pace::Real`]이다.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Pace {
    /// 박자마다 벽시계로 한 주기를 채운다
    #[default]
    Real,
    /// 팔이 일하는 동안(움직임, 그리퍼, 조그, 일어나기, 쉬러 가기)은 벽시계를 기다리지 않는다. 시뮬레이션 서버는 동기
    /// 읽기마다 한 주기만 가므로(0033) 시뮬레이션 시각은 그대로 가고 기다림만 빠진다. 동작 층의 시각은 박자 수 ×
    /// 주기다. 한가하면 지금처럼 한 주기를 잔다: 손님(시험 스크립트, 로봇 모듈)은 벽시계로 산다. 사람 없는
    /// 시뮬레이션(`serve --sim --auto`)에서만 받는다: 수동 모드의 허용 신호는 벽시계로 와서, 빠른 박자에서는 끊긴
    /// 것으로 보인다
    Fast,
}

/// 서비스를 띄울 때 넘기는 것.
pub struct Config<B> {
    /// 서보 버스 (실물이나 시뮬레이션)
    pub bus: B,
    /// 설치 설정을 단 로봇 설정. J1 ~ J6, 그리퍼, 자세 rest, rest_above, home이 있어야 한다
    pub settings: Settings,
    pub installation: Installation,
    /// 부딪힘 검사의 형상
    pub model: Model,
    /// 형상 자료의 지문 ([`crate::collision::fingerprint`])
    pub collision_hash: String,
    /// 서보 자리에 시뮬레이션이 붙었다
    pub sim: bool,
    /// 자동 모드로 시작한다 (시뮬레이션의 사람 없는 판)
    pub auto: bool,
    /// 실행 루프를 실시간 스레드로 돌린다 (리눅스, 실물)
    pub realtime: bool,
    /// 실행 루프의 박자 ([`Pace`]: 빠른 박자는 사람 없는 시뮬레이션에서만)
    pub pace: Pace,
    /// 게임패드를 찾는다 (리눅스)
    pub gamepad: bool,
    /// API 서버의 소켓 (부르는 쪽이 묶는다: 시험은 포트 0)
    pub listener: TcpListener,
    /// 실행 루프의 박자
    pub period: Duration,
    /// 연결이 끊긴 것으로 보는 시간 ([`server::LIVENESS`], 시험에서 줄인다)
    pub liveness: Duration,
    /// 기록을 남긴다 (0047의 6). 없으면 남기지 않는다 (API 서버만 보는 시험)
    pub records: Option<RecordsSetup>,
    /// 끄기를 마친 뒤 남은 기록을 올리고 "꺼도 된다"를 알린다 (컨트롤러 파이, `serve --power-off`). 없으면 끄기를
    /// 마치고 바로 끝난다 (시뮬레이션)
    pub power_off: Option<PowerOff>,
    /// 상태의 기록 칸과 살필 것 (0048의 6, 8)
    pub upkeep: UpkeepSetup,
    /// 펜던트 화면 파일의 폴더 (0048의 9). 없으면 API만 연다
    pub pendant: Option<PathBuf>,
    /// API와 화면을 HTTPS로도 낸다 (0048의 7, `serve --tls`). 열지 못했으면 살필 것에 올린다
    pub https: tls::Setup,
    /// 응용 자세 파일 (0050의 6, `serve --poses`). 없으면 파일 없이 메모리에만 둔다
    pub poses: Option<PathBuf>,
}

/// 카메라 파이 하나를 끄고 꺼지기를 지켜본다 (상한을 받는다): 결과와 사람이 읽는 글
/// ([`system::power_off_camera`]).
pub type CameraPowerOff = Box<dyn FnOnce(Duration) -> (CameraOff, String) + Send>;

/// 끄기를 마친 뒤 컨트롤러 파이가 할 일 (0047의 2, 0026의 7): 기록을 닫은 뒤 남은 기록을 올리고 카메라 파이를 끈다.
/// 그 뒤 "꺼도 된다"를 알리고 서비스가 끝나면 부르는 쪽이 컴퓨터를 끈다 ([`Ended::power_off`]).
pub struct PowerOff {
    /// 남은 기록을 올린다 (상한을 받는다): 다 올렸으면 Ok
    pub upload: Box<dyn FnOnce(Duration) -> Result<(), String> + Send>,
    /// 끌 카메라 파이: (이름, 끄기). 같이 끄고 다 기다린다. 비었으면 끄지 않는다 (`serve --camera-off`가 없다)
    pub cameras: Vec<(String, CameraPowerOff)>,
}

/// 기록 칸과 살필 것에 넘기는 것 (0048의 6, 8, [`crate::upkeep`]).
pub struct UpkeepSetup {
    /// 업로드 유닛이 성공할 때마다 그 올리기를 시작한 유닉스 시각 [s]을 쓰는 파일 (`serve --upload-status`). 없으면
    /// 올리기를 보지 않는다 (PC 시뮬레이션)
    pub upload_status: Option<PathBuf>,
    /// 부팅 설정에 빠진 것 (실물 리눅스에서 본 코어 3 떼어 두기의 까닭). 있으면 살필 것에 올린다
    pub boot: Option<String>,
    /// 시계와 남은 공간을 잰다
    pub probes: Probes,
    /// 기록 폴더 이름을 짓기 전에 시계가 맞기를 기다리는 상한 ([`recorder::CLOCK_WAIT`], 시험에서 줄인다)
    pub clock_wait: Duration,
    /// 남은 공간, 시계, 못 올린 기록을 다시 재는 간격 ([`upkeep::SCAN_EVERY`], 시험에서 줄인다)
    pub scan_every: Duration,
}

impl UpkeepSetup {
    /// 이 컴퓨터를 재고 정한 간격을 쓴다.
    pub fn host(upload_status: Option<PathBuf>, boot: Option<String>) -> Self {
        Self {
            upload_status,
            boot,
            probes: Probes::host(),
            clock_wait: recorder::CLOCK_WAIT,
            scan_every: upkeep::SCAN_EVERY,
        }
    }
}

/// 서비스의 기록에 넘기는 것.
pub struct RecordsSetup {
    /// 기록 폴더의 뿌리 (레포의 `records/`, 컨트롤러 파이는 `/var/lib/horilab/records`)
    pub root: PathBuf,
    /// 로봇 설정의 글 그대로
    pub robot_toml: String,
    /// 읽은 설치 설정 파일
    pub installation_path: PathBuf,
    /// 보정 결과 파일의 글과 관절 각 보정의 지문 (0049의 5, 보정이 없으면 빈 글)
    pub calibration_toml: String,
    pub calibration_hash: String,
    /// 서보 버스: 시뮬레이션 서버 주소나 실물 포트
    pub link: String,
    /// 실행 환경의 자가 점검 (JSON 글, 실물에서)
    pub environment: Option<String>,
}

/// 서비스가 끝난 모양.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ended {
    /// 끄기를 마쳤다 (쉬러 가서 토크를 껐다): 부르는 쪽이 파이를 끈다
    pub shutdown: bool,
    /// 실행 루프의 박자 시간
    pub stats: LoopStats,
    /// 넣지 못한 보고 수 (API 스레드가 밀렸다)
    pub lost_reports: u64,
    /// 끝날 때 토크가 켜져 있었다 (다시 뜬 서비스가 이어받는다)
    pub torque_on: bool,
    /// 남긴 기록
    pub records: Option<RecordsEnd>,
    /// "꺼도 된다"를 알렸다 ([`PowerOff`]): 부르는 쪽이 컴퓨터를 끈다
    pub power_off: bool,
}

/// 띄운 서비스.
pub struct Service {
    address: SocketAddr,
    quit: Arc<AtomicBool>,
    thread: Option<LoopThread>,
    /// 끝내는 스레드: 실행 루프가 끝나기를 기다렸다가 서비스를 닫고 끝난 모양을 낸다 ([`Finish`])
    finish: Option<JoinHandle<Result<Ended, String>>>,
}

impl Service {
    /// 스레드를 띄운다: 계획·지킴이 스레드, 실행 루프(동작 층을 만들고 서보를 연다), API 서버, 게임패드. 동작 층을
    /// 만들지 못하면(설정, 서보 버스) 오류다.
    pub fn start<B: ServoBus + Send + 'static>(config: Config<B>) -> Result<Self, String> {
        let Config {
            bus,
            settings,
            installation,
            model,
            collision_hash,
            sim,
            auto,
            realtime,
            pace,
            gamepad,
            listener,
            period,
            liveness,
            records: records_setup,
            power_off,
            upkeep: upkeep_setup,
            pendant,
            https,
            poses,
        } = config;
        if pace == Pace::Fast && !(sim && auto) {
            return Err(
                "빠른 박자는 사람 없는 시뮬레이션(serve --sim --auto)에서만 쓴다: 수동 모드의 허용 신호는 \
                 벽시계로 온다"
                    .to_owned(),
            );
        }
        let address = listener
            .local_addr()
            .map_err(|e| format!("API 서버의 주소를 읽지 못했다: {e}"))?;
        let period_s = period.as_secs_f64();
        let started = Instant::now();
        if realtime {
            // 다른 스레드를 띄우기 전에 잠가서 모든 스레드의 스택이 잠긴다
            rt::lock_memory().map_err(|e| {
                format!(
                    "메모리를 잠그지 못했다: {e}. {}. 실시간 없이 돌리려면 --no-realtime을 붙인다",
                    system::LIMITS_HINT
                )
            })?;
        }
        let info = Info {
            robot: installation.robot.clone(),
            tool: installation.tool.clone(),
            controller: system::version(),
            backend: if sim { Backend::Sim } else { Backend::Real },
            kinematics: settings.kinematics.clone(),
            kinematics_hash: settings.kinematics.fingerprint(),
            collision_hash,
            installation_hash: installation.fingerprint.clone(),
            calibration_hash: settings.correction.fingerprint().to_owned(),
            base: ApiPose {
                xyz_mm: installation.base_xyz_mm,
                quat_xyzw: installation.base_quat_xyzw,
            },
            poses: settings.poses.keys().cloned().collect(),
            robot_model: robot_model(&settings)?,
            limits: limits(&settings),
            geometry: geometry(&settings),
            cameras: installation.cameras.clone(),
            period: period_s,
            liveness,
        };
        let UpkeepSetup {
            upload_status,
            boot,
            probes,
            clock_wait,
            scan_every,
        } = upkeep_setup;
        let upkeep = Arc::new(Upkeep::new(
            records_setup.as_ref().map(|setup| setup.root.clone()),
            upload_status,
            boot,
            probes.clone(),
        ));
        // 인증서를 읽으면 API 스레드가 알린다
        if let tls::Setup::Failed(why) = &https {
            upkeep.https(tls::Standing::Failed(why.clone()));
        }
        // 응용 자세: 저장 스레드도 실행 루프 스레드 밖에서 띄운다 (실시간 설정을 물려받지 않게)
        let poses = poses::open(poses.as_deref(), Some(&upkeep))?;
        // 기록: 폴더는 기록 스레드가 시계를 기다린 뒤 연다 (0026의 5). 그동안에도 API와 제어는 돈다. 남은 공간이
        // 모자라 열지 못해도 서비스는 띄운다 (제어는 그대로 돈다)
        let (records, recorder) = match &records_setup {
            Some(setup) => {
                let metadata = vec![
                    (
                        "service".to_owned(),
                        service_metadata(setup, &info, address, auto),
                    ),
                    (
                        "settings".to_owned(),
                        settings_metadata(setup, &installation, &info),
                    ),
                ];
                let (records, recorder) = recorder::prepare(recorder::Setup {
                    root: setup.root.clone(),
                    started,
                    names: record_names(&settings),
                    metadata,
                    clock_wait,
                    retry_every: scan_every,
                    probes,
                    upkeep: Arc::clone(&upkeep),
                });
                (Some(records), Some(recorder))
            }
            None => (None, None),
        };
        // 계획, 길 검사, 조그의 지킴이와 궤적 계산은 여기서 띄운다: 실행 루프 스레드에서 띄우면 그 실시간 설정(코어
        // 3, SCHED_FIFO)을 물려받는다
        let context = Context::from_settings(&settings, Some(model.clone()), period_s)?;
        let worker = Worker::spawn(context)?;
        let mut kit = JogKit::from_settings(&settings, model, HOME_SPEED)?;
        kit.home = jog_home(kit.home, &installation);
        let planner = Planner::spawn(MotionLimits::from_settings(&settings.run_loop, 6), period_s)?;
        let parts = Parts {
            settings,
            installation,
            worker,
            jog: Some((kit, planner)),
            auto,
            sim,
            poses: poses.poses,
        };
        let poses_saver = poses.saver;
        let quit = Arc::new(AtomicBool::new(false));
        let pad = gamepad.then(PadLink::new);
        let reader = pad.as_ref().map(PadLink::reader);
        // 끝내는 스레드가 "꺼도 된다"를 떨림으로 알린다
        let pad_buzz = pad.as_ref().map(PadLink::reader);
        let (loop_side, api_side) = server::link();
        // 끝내는 스레드가 실행 루프가 끝난 뒤 "꺼도 된다"를 넣는 보고 줄 (이것까지 버려야 API 서버가 끝난다)
        let end_reports = loop_side.reports.clone();
        let shared = Arc::clone(&loop_side.shared);
        let pulse = Arc::new(Pulse::new());
        let (ready_tx, ready_rx) = mpsc::channel();
        let loop_quit = Arc::clone(&quit);
        let loop_records = records.clone();
        let loop_pulse = Arc::clone(&pulse);
        let runloop = thread::Builder::new()
            .name("runloop".to_owned())
            .stack_size(rt::PREFAULT_STACK + 1024 * 1024)
            .spawn(move || {
                let job = LoopJob {
                    parts,
                    side: loop_side,
                    pad: reader,
                    records: loop_records,
                    pulse: loop_pulse,
                    period,
                    realtime,
                    pace,
                };
                run_loop(bus, job, &loop_quit, &ready_tx)
            })
            .map_err(|e| format!("실행 루프 스레드를 띄우지 못했다: {e}"))?;
        let thread_info = match ready_rx.recv() {
            Ok(Ok(thread_info)) => thread_info,
            Ok(Err(error)) => {
                let _ = runloop.join();
                return Err(error);
            }
            Err(_) => {
                return Err(match runloop.join() {
                    Ok(Err(error)) => error,
                    _ => "실행 루프 스레드가 준비 전에 멈췄다".to_owned(),
                });
            }
        };
        let records_stop = Arc::new(AtomicBool::new(false));
        let recorder = match recorder {
            Some(recorder) => {
                let mut values = BTreeMap::new();
                values.insert("thread".to_owned(), loop_thread_text(thread_info.as_ref()));
                match recorder.spawn(vec![("loop".to_owned(), values)], Arc::clone(&records_stop)) {
                    Ok(handle) => Some(handle),
                    Err(error) => {
                        quit.store(true, Ordering::Relaxed);
                        let _ = runloop.join();
                        return Err(error);
                    }
                }
            }
            None => None,
        };
        let api_quit = Arc::clone(&quit);
        let api_upkeep = Arc::clone(&upkeep);
        let api = thread::Builder::new()
            .name("api".to_owned())
            .spawn(move || {
                // API 서버가 멈추면(오류나 패닉도) 서비스도 끝낸다: 손님이 붙을 길도, 끊김을 알릴 길도 없다
                let _quit = QuitOnDrop(api_quit);
                system::avoid_loop_cpu();
                server::run(
                    listener,
                    info,
                    api_side,
                    records,
                    Some(api_upkeep),
                    pendant,
                    https,
                )
            });
        let api = match api {
            Ok(api) => api,
            Err(error) => {
                quit.store(true, Ordering::Relaxed);
                let _ = runloop.join();
                records_stop.store(true, Ordering::Relaxed);
                if let Some(recorder) = recorder {
                    let _ = recorder.join();
                }
                return Err(format!("API 스레드를 띄우지 못했다: {error}"));
            }
        };
        let pad = match pad {
            Some(pad) => match pad.spawn(Arc::clone(&quit)) {
                Ok(thread) => Some(thread),
                Err(error) => {
                    server::log(&error);
                    None
                }
            },
            None => None,
        };
        // systemd에 알리는 스레드 (유닛 안에서만). 못 띄우면 알리기만 빠진다: 살아 있다는 신호가 없으면 systemd가
        // 다시 띄우니 알린다
        let notifier = if system::notifying() {
            let pulse = Arc::clone(&pulse);
            let watchdog = system::watchdog_every();
            thread::Builder::new()
                .name("systemd-notify".to_owned())
                .spawn(move || notify_systemd(&pulse, watchdog))
                .map_err(|e| server::log(&format!("systemd에 알리는 스레드를 띄우지 못했다: {e}")))
                .ok()
        } else {
            None
        };
        // 살림 스레드: 못 띄우면 기록 칸과 살필 것이 처음 모양에 머문다 (제어는 그대로 돈다)
        let upkeep_stop = Arc::new(AtomicBool::new(false));
        let upkeep_thread = upkeep
            .spawn(scan_every, Arc::clone(&upkeep_stop))
            .map_err(|error| server::log(&error))
            .ok();
        let finish = Finish {
            runloop,
            api,
            pad,
            recorder,
            records_stop,
            reports: end_reports,
            shared,
            pad_buzz,
            quit: Arc::clone(&quit),
            pulse,
            notifier,
            power_off,
            upkeep,
            upkeep_stop,
            upkeep_thread,
            poses_saver,
        };
        let finish = thread::Builder::new()
            .name("service-end".to_owned())
            .spawn(move || finish.run())
            .map_err(|e| {
                // 끝내는 스레드 없이는 닫을 길이 없다: 실행 루프와 API 서버를 세운다
                quit.store(true, Ordering::Relaxed);
                format!("끝내는 스레드를 띄우지 못했다: {e}")
            })?;
        // systemd: 떴다 (Type=notify의 유닛은 이것을 받아야 시작을 마친다)
        system::notify("READY=1");
        Ok(Self {
            address,
            quit,
            thread: thread_info,
            finish: Some(finish),
        })
    }

    /// API 서버의 주소.
    pub fn address(&self) -> SocketAddr {
        self.address
    }

    /// API 웹소켓의 주소.
    pub fn url(&self) -> String {
        server::url(self.address)
    }

    /// 실행 루프 스레드에 걸린 실시간 설정 (보통 스레드면 없다).
    pub fn loop_thread(&self) -> Option<&LoopThread> {
        self.thread.as_ref()
    }

    /// 서비스를 멈춘다: 하던 움직임을 감속해 세우고 토크를 켠 채 끝낸다 (멈춤 신호와 같다).
    pub fn stop(&self) {
        self.quit.store(true, Ordering::Relaxed);
    }

    /// 서비스가 끝나기를 기다린다 (끄기를 마쳤거나, 멈춤 신호, [`Service::stop`]).
    pub fn wait(mut self) -> Result<Ended, String> {
        self.join()
    }

    fn join(&mut self) -> Result<Ended, String> {
        match self.finish.take() {
            Some(finish) => finish
                .join()
                .unwrap_or_else(|_| Err("끝내는 스레드가 죽었다".to_owned())),
            None => Err("이미 끝났다".to_owned()),
        }
    }
}

impl Drop for Service {
    /// 기다리지 않고 버리면(시험이 실패했을 때 등) 멈추고 스레드가 끝나기를 기다린다.
    fn drop(&mut self) {
        if self.finish.is_some() {
            self.stop();
            let _ = self.join();
        }
    }
}

/// 끝내는 스레드가 쥐는 것: 다른 스레드들과 그 사이의 줄 (0047의 2).
struct Finish {
    runloop: JoinHandle<Result<Ended, String>>,
    api: JoinHandle<Result<(), String>>,
    pad: Option<JoinHandle<()>>,
    recorder: Option<JoinHandle<RecordsEnd>>,
    /// 기록 스레드를 세운다
    records_stop: Arc<AtomicBool>,
    /// "꺼도 된다"를 넣을 보고 줄. 이것을 버려야 API 서버가 남은 것을 보내고 연결을 닫는다
    reports: SyncSender<Report>,
    shared: Arc<server::Shared>,
    pad_buzz: Option<PadReader>,
    quit: Arc<AtomicBool>,
    pulse: Arc<Pulse>,
    notifier: Option<JoinHandle<()>>,
    power_off: Option<PowerOff>,
    /// 기록 칸과 살필 것 ("꺼도 된다"에 못 올린 기록 수를 싣는다)
    upkeep: Arc<Upkeep>,
    /// 살림 스레드를 세운다
    upkeep_stop: Arc<AtomicBool>,
    upkeep_thread: Option<JoinHandle<()>>,
    /// 응용 자세의 저장 스레드: 실행 루프가 끝나면(동작 층이 없어지면) 남은 것을 쓰고 끝난다
    poses_saver: Option<JoinHandle<()>>,
}

impl Finish {
    /// 실행 루프가 끝나기를 기다렸다가 서비스를 닫는다. 끄기를 마쳤고 [`PowerOff`]가 있으면 기록을 먼저 닫아 남은
    /// 기록을 올리고 카메라 파이를 끈 뒤 "꺼도 된다"를 알리고 닫는다.
    fn run(self) -> Result<Ended, String> {
        system::avoid_loop_cpu();
        let Finish {
            runloop,
            api,
            pad,
            mut recorder,
            records_stop,
            reports,
            shared,
            pad_buzz,
            quit,
            pulse,
            notifier,
            power_off,
            upkeep,
            upkeep_stop,
            upkeep_thread,
            poses_saver,
        } = self;
        let ended = runloop
            .join()
            .unwrap_or_else(|_| Err("실행 루프 스레드가 죽었다".to_owned()));
        // 바뀐 응용 자세를 다 쓴 뒤에 끈다
        if let Some(saver) = poses_saver
            && saver.join().is_err()
        {
            server::log("응용 자세 저장 스레드가 죽었다");
        }
        // 실행 루프가 섰다: systemd에 끝내는 중이라고 알린다. 끝내는 동안(기록 올리기, 카메라 파이 끄기)은 박자 없이
        // 살아 있다는 신호를 보낸다. 이때부터 유닛의 멈추는 시간 상한이 흐른다 ([`STOP_LIMIT`])
        let stopping = Instant::now();
        pulse.ending.store(true, Ordering::Relaxed);
        system::notify("STOPPING=1");
        let mut records = None;
        let mut powering_off = false;
        if let (Ok(done), Some(plan)) = (&ended, power_off)
            && done.shutdown
        {
            // 끄기 (0047의 2): 기록을 닫아야 올린다. API 서버와 게임패드는 "꺼도 된다"를 알릴 때까지 둔다
            records = close_records(&records_stop, recorder.take());
            system::notify("STATUS=shutting_down: 끄는 중 (남은 기록을 올린다)");
            let uploaded = match (plan.upload)(UPLOAD_LIMIT) {
                Ok(()) => true,
                Err(why) => {
                    server::log(&format!(
                        "남은 기록을 다 올리지 못했다 (다음에 켤 때 올린다): {why}"
                    ));
                    false
                }
            };
            // 카메라 파이를 같이 끈다 (0026의 7): 올리기가 오래 걸렸으면 유닛의 상한 안에 들게 줄인다
            let cameras = power_off_cameras(
                plan.cameras,
                CAMERA_OFF_LIMIT.min(STOP_LIMIT.saturating_sub(stopping.elapsed())),
            );
            let unsent = upkeep.unsent_after_upload(uploaded);
            let detail = power_off_detail(uploaded, &cameras);
            server::log(&detail);
            let report = Report {
                t_ms: shared.clock_ms.load(Ordering::Relaxed),
                replies: Vec::new(),
                events: vec![Event::PowerOff {
                    uploaded,
                    unsent,
                    cameras,
                    detail,
                }],
                notes: Vec::new(),
            };
            if reports.try_send(report).is_err() {
                server::log("\"꺼도 된다\"를 API 서버에 넘기지 못했다");
            }
            if let Some(pad) = &pad_buzz {
                pad.buzz(Buzz::PowerOff);
            }
            powering_off = true;
        }
        // 넣을 것을 다 넣었다: API 서버는 남은 것을 보내고 연결을 닫은 뒤 끝난다. 게임패드 스레드는 남은 떨림을
        // 다 튼 뒤 끝난다
        drop(reports);
        quit.store(true, Ordering::Relaxed);
        let api = api.join().map_err(|_| "API 스레드가 죽었다".to_owned());
        if let Some(pad) = pad {
            let _ = pad.join();
        }
        // 넣는 쪽이 다 끝났다: 기록은 남은 것을 쓰고 닫는다
        if records.is_none() {
            records = close_records(&records_stop, recorder.take());
        }
        upkeep_stop.store(true, Ordering::Relaxed);
        if let Some(thread) = upkeep_thread {
            let _ = thread.join();
        }
        pulse.done.store(true, Ordering::Relaxed);
        if let Some(notifier) = notifier {
            let _ = notifier.join();
        }
        let mut ended = ended?;
        ended.records = records;
        ended.power_off = powering_off;
        match api {
            Ok(Err(error)) | Err(error) => Err(error),
            Ok(Ok(())) => Ok(ended),
        }
    }
}

/// 기록 스레드를 세우고 남은 것을 쓰고 닫기를 기다린다.
fn close_records(
    stop: &AtomicBool,
    recorder: Option<JoinHandle<RecordsEnd>>,
) -> Option<RecordsEnd> {
    stop.store(true, Ordering::Relaxed);
    recorder.map(|recorder| {
        recorder.join().unwrap_or_else(|_| RecordsEnd {
            folder: None,
            files: 0,
            dropped: 0,
            error: Some("기록 스레드가 죽었다".to_owned()),
        })
    })
}

/// 카메라 파이를 같이 끄고 다 기다린다 (각자 상한 안): 파이마다 결과. 사람이 읽는 글은 서비스의 로그에 남긴다.
fn power_off_cameras(
    cameras: Vec<(String, CameraPowerOff)>,
    limit: Duration,
) -> Vec<CameraOffResult> {
    if cameras.is_empty() {
        return Vec::new();
    }
    system::notify("STATUS=shutting_down: 끄는 중 (카메라 파이를 끈다)");
    let running: Vec<(String, JoinHandle<(CameraOff, String)>)> = cameras
        .into_iter()
        .map(|(host, power_off)| (host, thread::spawn(move || power_off(limit))))
        .collect();
    running
        .into_iter()
        .map(|(host, thread)| {
            let (result, detail) = thread.join().unwrap_or_else(|_| {
                (
                    CameraOff::NotSeen,
                    format!("카메라 파이({host})를 끄던 스레드가 죽었다"),
                )
            });
            server::log(&detail);
            CameraOffResult { host, result }
        })
        .collect()
}

/// "꺼도 된다"의 글 (이벤트, 서비스의 로그): 남은 기록을 다 올렸는지와 카메라 파이를 끈 결과 (끄지 않으면 없다).
fn power_off_detail(uploaded: bool, cameras: &[CameraOffResult]) -> String {
    let mut notes = Vec::new();
    if !uploaded {
        notes.push("남은 기록은 다음에 켤 때 올린다".to_owned());
    }
    for camera in cameras {
        match camera.result {
            CameraOff::Seen => {}
            CameraOff::NotSeen => notes.push(format!("{}이 꺼지는 것은 보지 못했다", camera.host)),
            CameraOff::Unreachable => notes.push(format!("{}에는 닿지 않았다", camera.host)),
        }
    }
    let what = if !cameras.is_empty() && cameras.iter().all(|c| c.result == CameraOff::Seen) {
        "카메라 파이를 껐고 컨트롤러 파이를 끈다"
    } else {
        "파이를 끈다"
    };
    let notes = if notes.is_empty() {
        String::new()
    } else {
        format!(" ({})", notes.join(", "))
    };
    format!("꺼도 된다: {what}{notes}. 서보 전원의 + 플러그를 빼고 멀티탭을 끈다")
}

/// 실행 루프가 박자마다 쓰고 systemd에 알리는 스레드가 읽는 것 (0047의 8). 실행 루프는 원자 값에 쓰기만 한다.
struct Pulse {
    /// 실행 루프가 돈 박자 수
    beats: AtomicU64,
    /// 켜고 끄는 흐름과 안전 상태 ([`status_code`], 아직 박자가 없으면 [`UNKNOWN`])
    status: AtomicU8,
    /// 실행 루프가 끝나 서비스를 닫는 중이다
    ending: AtomicBool,
    /// 알리는 스레드를 세운다
    done: AtomicBool,
}

/// 아직 박자가 돌지 않았다
const UNKNOWN: u8 = u8::MAX;

impl Pulse {
    fn new() -> Self {
        Self {
            beats: AtomicU64::new(0),
            status: AtomicU8::new(UNKNOWN),
            ending: AtomicBool::new(false),
            done: AtomicBool::new(false),
        }
    }

    /// 실행 루프가 박자마다 부른다.
    fn beat(&self, ticks: u64, phase: Phase, safety: Safety) {
        self.beats.store(ticks, Ordering::Relaxed);
        self.status
            .store(status_code(phase, safety), Ordering::Relaxed);
    }
}

/// systemd 상태 글의 흐름: API의 이름(배포 명령이 읽는다)과 사람이 읽는 이름
const PHASES: [(Phase, &str, &str); 5] = [
    (Phase::Off, "off", "꺼짐"),
    (Phase::Waking, "waking", "일어나는 중"),
    (Phase::Ready, "ready", "준비"),
    (Phase::Resting, "resting", "쉬러 가는 중"),
    (Phase::ShuttingDown, "shutting_down", "끄는 중"),
];
/// systemd 상태 글의 안전 상태
const SAFETIES: [(Safety, &str); 3] = [
    (Safety::Normal, "정상"),
    (Safety::Stopped, "보호 정지"),
    (Safety::Fault, "고장"),
];

fn status_code(phase: Phase, safety: Safety) -> u8 {
    let p = PHASES
        .iter()
        .position(|(known, ..)| *known == phase)
        .unwrap_or(0);
    let s = SAFETIES
        .iter()
        .position(|(known, _)| *known == safety)
        .unwrap_or(0);
    u8::try_from(p * SAFETIES.len() + s).unwrap_or(UNKNOWN)
}

/// systemd의 상태 글 (`systemctl status`의 Status, 0047의 8): `<흐름의 API 이름>: <흐름>, <안전 상태>`. 배포 명령은
/// 앞의 이름이 `off`일 때만 판을 바꾸고 서비스를 멈춘다 (`tools/deploy.py`).
fn status_text(code: u8) -> String {
    let code = usize::from(code);
    let (_, key, phase) = PHASES[(code / SAFETIES.len()).min(PHASES.len() - 1)];
    let (_, safety) = SAFETIES[code % SAFETIES.len()];
    format!("{key}: {phase}, {safety}")
}

/// systemd에 알리는 스레드 (0047의 8): 흐름이나 안전 상태가 바뀌면 상태 글을 보내고, 살아 있다는 신호는 실행
/// 루프의 박자가 지난번 뒤로 나아갔을 때만 보낸다 (끝내는 중이면 박자 없이). 실행 루프가 먹통이면 신호가 끊겨
/// systemd가 서비스를 다시 띄운다.
fn notify_systemd(pulse: &Pulse, watchdog: Option<Duration>) {
    system::avoid_loop_cpu();
    let mut told: Option<u8> = None;
    let mut last_beats = pulse.beats.load(Ordering::Relaxed);
    let mut next_ping = Instant::now();
    while !pulse.done.load(Ordering::Relaxed) {
        let ending = pulse.ending.load(Ordering::Relaxed);
        let status = pulse.status.load(Ordering::Relaxed);
        if !ending && status != UNKNOWN && told != Some(status) {
            told = Some(status);
            system::notify(&format!("STATUS={}", status_text(status)));
        }
        if let Some(every) = watchdog
            && Instant::now() >= next_ping
        {
            next_ping = Instant::now() + every;
            let beats = pulse.beats.load(Ordering::Relaxed);
            if beats != last_beats || ending {
                last_beats = beats;
                system::notify("WATCHDOG=1");
            }
        }
        thread::sleep(NOTIFY_POLL);
    }
}

/// 버려질 때(돌아오거나 패닉으로 풀릴 때) 서비스를 끝내라고 표시한다.
struct QuitOnDrop(Arc<AtomicBool>);

impl Drop for QuitOnDrop {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// 로봇 모델 받기의 답 (0050의 1): `model` 명령이 쓰는 로봇 모델 파일과 같은 값. 부딪힘 검사의 기준이 없는 로봇
/// 설정(시험대)이면 빈 값이다.
fn robot_model(settings: &Settings) -> Result<serde_json::Map<String, serde_json::Value>, String> {
    if settings.collision.is_none() {
        return Ok(serde_json::Map::new());
    }
    match serde_json::to_value(collision::robot_file(settings)?) {
        Ok(serde_json::Value::Object(model)) => Ok(model),
        Ok(_) => Err("로봇 모델이 JSON 객체가 아니다".to_owned()),
        Err(e) => Err(format!("로봇 모델을 JSON으로 쓰지 못했다: {e}")),
    }
}

/// 인사에 싣는 한계와 단의 값 (0048의 8): 로봇 설정의 온도·전압 기준, 조그 단의 값, 그리퍼 폭.
pub fn limits(settings: &Settings) -> Limits {
    // 설정은 [m, rad]로 들고 있다: 화면에는 mm와 °로 (읽은 값으로 되돌리며 생긴 끝자리는 깎는다)
    let mm = |v: f64| (v * 1e6).round() / 1e3;
    let deg = |v: f64| (v.to_degrees() * 1e3).round() / 1e3;
    let speed = |[linear, rotation, joint]: [f64; 3]| SpeedLevel {
        linear_mm_s: mm(linear),
        rotation_deg_s: deg(rotation),
        joint_deg_s: deg(joint),
    };
    let step = |[linear, rotation, joint]: [f64; 3]| StepLevel {
        linear_mm: mm(linear),
        rotation_deg: deg(rotation),
        joint_deg: deg(joint),
    };
    let [slow, normal, fast] = settings.jog.speeds;
    let [small, medium, large] = settings.jog.steps;
    let run = &settings.run_loop;
    Limits {
        temp_warn_c: run.temperature_warn,
        temp_rest_c: run.temperature_rest,
        voltage_warn_v: run.voltage_warn,
        jog_speeds: JogSpeeds {
            slow: speed(slow),
            normal: speed(normal),
            fast: speed(fast),
        },
        jog_steps: JogSteps {
            small: step(small),
            medium: step(medium),
            large: step(large),
        },
        gripper_max_width_mm: settings.gripper.as_ref().map(|gripper| gripper.max_width),
    }
}

/// 인사에 싣는 3D의 생김새 (0048의 5): 기구학의 관절 축, 사람이 서는 쪽에서 낸 직교 조그의 베이스 기준 쪽,
/// 부딪힘 검사가 지키는 안전 평면 (부딪힘 검사가 없으면 지키는 평면도 없다).
pub fn geometry(settings: &Settings) -> Geometry {
    let planes = settings
        .collision
        .as_ref()
        .map_or_else(Vec::new, |collision| {
            collision
                .planes
                .iter()
                .map(|plane| ApiPlane {
                    name: plane.name.clone(),
                    normal: plane.normal,
                    offset_mm: plane.offset_mm,
                })
                .collect()
        });
    Geometry {
        joint_axes: settings.kinematics.axes(),
        jog_base_axes: server::axes_of(jog::base_axes(settings.jog.facing)),
        planes,
    }
}

/// 서비스에서 게임패드 홈 버튼(LT를 쥔 채 홈)이 가는 자세: 설치 설정에 준비 자세가 있으면 홈 자세 대신 준비 자세
/// (0047의 7, 0050의 10). 준비 자세를 둔 날은 홈 둘레에 물체가 있는 날이라, 습관대로 누른 홈 버튼이 물체를 치지
/// 않게 한다. 순서 실행(`run`)의 조그는 로봇 설정의 홈 자세 그대로다.
fn jog_home(robot_home: [f64; 6], installation: &Installation) -> [f64; 6] {
    installation.ready.unwrap_or(robot_home)
}

/// 기록의 서보 이름: 팔은 j1 ~ j6, 그리퍼는 gripper (실행 명령의 기록 칸과 같다).
fn record_names(settings: &Settings) -> Vec<(u8, String)> {
    let mut names: Vec<(u8, String)> = JOINT_NAMES
        .iter()
        .filter_map(|name| {
            settings
                .joint(name)
                .map(|joint| (joint.id, (*name).to_owned()))
        })
        .collect();
    if let Some(gripper) = &settings.gripper {
        names.push((gripper.joint.id, GRIPPER_NAME.to_owned()));
    }
    names
}

fn values(pairs: Vec<(&str, String)>) -> BTreeMap<String, String> {
    pairs
        .into_iter()
        .map(|(key, value)| (key.to_owned(), value))
        .collect()
}

/// 기록의 메타데이터 `service`: 어디서 어떤 코드로 무엇에 붙어 돌렸나 (기록만 보고 다른 PC에서 분석한다, 0022).
/// 뜬 때(`started`)와 그때 시계가 맞았는지(`clock`)는 기록 스레드가 폴더를 지을 때 더한다.
fn service_metadata(
    setup: &RecordsSetup,
    info: &Info,
    address: SocketAddr,
    auto: bool,
) -> BTreeMap<String, String> {
    let mut found = values(vec![
        ("program", info.controller.clone()),
        ("host", record::hostname()),
        (
            "system",
            format!("{}-{}", std::env::consts::OS, std::env::consts::ARCH),
        ),
        (
            "backend",
            match info.backend {
                Backend::Sim => "sim",
                Backend::Real => "real",
            }
            .to_owned(),
        ),
        ("link", setup.link.clone()),
        ("api", server::url(address)),
        ("period_s", info.period.to_string()),
        ("auto", auto.to_string()),
    ]);
    if let Some(environment) = &setup.environment {
        found.insert("environment".to_owned(), environment.clone());
    }
    found
}

/// 기록의 메타데이터 `settings`: 로봇 설정과 설치 설정의 글, 지문 (0047의 6).
fn settings_metadata(
    setup: &RecordsSetup,
    installation: &Installation,
    info: &Info,
) -> BTreeMap<String, String> {
    values(vec![
        ("robot_toml", setup.robot_toml.clone()),
        ("installation_toml", installation.text.clone()),
        (
            "installation_path",
            setup.installation_path.display().to_string(),
        ),
        ("installation_hash", installation.fingerprint.clone()),
        ("calibration_toml", setup.calibration_toml.clone()),
        ("calibration_hash", setup.calibration_hash.clone()),
        ("kinematics_hash", info.kinematics_hash.clone()),
        ("collision_hash", info.collision_hash.clone()),
        ("robot", installation.robot.clone()),
        ("tool", installation.tool.clone()),
    ])
}

/// 실행 루프 스레드의 실시간 설정 (기록의 메타데이터 `loop`).
fn loop_thread_text(thread: Option<&LoopThread>) -> String {
    match thread {
        Some(t) => format!(
            "{} {}, 코어 {:?}, 메모리 잠금",
            t.policy, t.priority, t.affinity
        ),
        None => "보통 스레드".to_owned(),
    }
}

/// 실행 루프 스레드에 넘기는 것.
struct LoopJob {
    parts: Parts,
    side: LoopSide,
    pad: Option<PadReader>,
    records: Option<Records>,
    /// 박자 수와 흐름 (systemd에 알리는 스레드가 읽는다)
    pulse: Arc<Pulse>,
    period: Duration,
    /// 실행 루프를 실시간 스레드로 돌린다
    realtime: bool,
    pace: Pace,
}

/// 실행 루프 스레드: 실시간 설정을 걸고, 동작 층을 만들고(서보를 연다), 준비됐다고 알린 뒤 박자를 돌린다.
fn run_loop<B: ServoBus>(
    bus: B,
    job: LoopJob,
    quit: &AtomicBool,
    ready: &mpsc::Sender<Result<Option<LoopThread>, String>>,
) -> Result<Ended, String> {
    let fail = |error: String| {
        let _ = ready.send(Err(error.clone()));
        Err(error)
    };
    let LoopJob {
        parts,
        side,
        pad,
        records,
        pulse,
        period,
        realtime,
        pace,
    } = job;
    let thread = if realtime {
        match system::make_loop_thread() {
            Ok(thread) => Some(thread),
            Err(error) => return fail(error),
        }
    } else {
        None
    };
    let arm = match Arm::new(bus, parts, 0.0) {
        Ok(arm) => arm,
        Err(error) => return fail(error),
    };
    let _ = ready.send(Ok(thread));
    Ok(drive(
        arm,
        &side,
        pad.as_ref(),
        records.as_ref(),
        &pulse,
        quit,
        period,
        pace,
    ))
}

/// 지금 유닉스 시각 [ns].
fn unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX))
}

/// 같은 구간인가: 이동과 그리퍼 명령은 명령이 같아야 한다.
fn same_segment(a: &Activity, b: &Activity) -> bool {
    match (a, b) {
        (Activity::Move { cmd: x, .. }, Activity::Move { cmd: y, .. })
        | (Activity::Grip { cmd: x, .. }, Activity::Grip { cmd: y, .. }) => x == y,
        (Activity::Jog, Activity::Jog)
        | (Activity::Wake, Activity::Wake)
        | (Activity::Rest, Activity::Rest)
        | (Activity::Idle, Activity::Idle) => true,
        _ => false,
    }
}

/// 구간이 끝난 모양: 끝난 박자의 이벤트로 본다 (명령의 끝 이벤트, 일어나 준비가 됨, 쉬러 가서 꺼짐).
fn ending_of(activity: &Activity, events: &[Event]) -> Ending {
    match activity {
        Activity::Move { cmd: Some(cmd), .. } | Activity::Grip { cmd: Some(cmd), .. } => events
            .iter()
            .find_map(|event| match event {
                Event::Done { command, .. } | Event::GripperDone { command, .. }
                    if command == cmd =>
                {
                    Some(Ending::Done)
                }
                Event::Failed { command, .. } if command == cmd => Some(Ending::Failed),
                Event::Cancelled { command } if command == cmd => Some(Ending::Cancelled),
                _ => None,
            })
            .unwrap_or(Ending::Stopped),
        Activity::Wake => {
            let ready = events.iter().any(|event| {
                matches!(
                    event,
                    Event::PhaseChanged {
                        phase: Phase::Ready,
                        detail: None
                    }
                )
            });
            if ready { Ending::Done } else { Ending::Stopped }
        }
        Activity::Rest => {
            let off = events.iter().any(|event| {
                matches!(
                    event,
                    Event::PhaseChanged {
                        phase: Phase::Off,
                        ..
                    }
                )
            });
            if off { Ending::Done } else { Ending::Stopped }
        }
        Activity::Jog => Ending::Done,
        _ => Ending::Stopped,
    }
}

/// 실행 루프가 기록에 넣는 것: 박자마다 관절 값(꺼짐이면 [`recorder::OFF_EVERY`]마다)과 끝난 구간.
struct LoopRecord<'a> {
    records: &'a Records,
    /// 지난 기록 뒤의 박자 시간
    interval: LoopStats,
    /// 꺼짐에서 다음에 남길 때 [s]
    next_off: f64,
    /// 열린 구간과 그 시작 [s]
    segment: Option<(Activity, f64)>,
}

impl LoopRecord<'_> {
    fn tick<B: ServoBus>(&mut self, arm: &Arm<B>, now: f64, log_ns: u64, events: &[Event]) {
        let reading = arm.reading();
        if reading.mode.is_some() || now >= self.next_off {
            self.records.put(Entry::Tick(Tick {
                t: now,
                log_ns,
                stats: self.interval,
                reading,
            }));
            self.interval = LoopStats::default();
            self.next_off = now + recorder::OFF_EVERY;
        }
        let activity = arm.activity();
        if let Some((open, start)) = self.segment
            && !same_segment(&open, &activity)
        {
            self.records.put(Entry::Segment(Segment {
                activity: open,
                start,
                end: now,
                log_ns,
                ending: ending_of(&open, events),
            }));
            self.segment = None;
        }
        if self.segment.is_none() && activity != Activity::Idle {
            self.segment = Some((activity, now));
        }
    }

    /// 서비스가 끝난다: 열린 구간을 닫는다.
    fn finish(&mut self, now: f64, log_ns: u64) {
        if let Some((open, start)) = self.segment.take() {
            self.records.put(Entry::Segment(Segment {
                activity: open,
                start,
                end: now,
                log_ns,
                ending: Ending::Stopped,
            }));
        }
    }
}

/// 박자를 돌린다. 박자는 정한 시각까지 자는 방식이라 늦게 깬 만큼이 다음 박자로 쌓이지 않는다 (실행 명령과 같다).
/// 빠른 박자([`Pace::Fast`])는 팔이 일하는 동안 자지 않고, 동작 층의 시각을 박자 수 × 주기로 준다.
#[allow(clippy::too_many_arguments)]
fn drive<B: ServoBus>(
    mut arm: Arm<B>,
    side: &LoopSide,
    pad: Option<&PadReader>,
    records: Option<&Records>,
    pulse: &Pulse,
    quit: &AtomicBool,
    period: Duration,
    pace: Pace,
) -> Ended {
    let period_ns = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX);
    let period_s = period.as_secs_f64();
    let start = rt::now_ns();
    let mut next = start;
    let mut last = start;
    let mut ticks = 0u64;
    let mut stats = LoopStats::default();
    let mut stopping_since: Option<u64> = None;
    let mut record = records.map(|records| LoopRecord {
        records,
        interval: LoopStats::default(),
        next_off: 0.0,
        segment: None,
    });
    loop {
        if pace == Pace::Fast && arm.activity() != Activity::Idle {
            // 일하는 동안은 자지 않는다. 한가해지면 지금부터 한 주기를 잔다 (앞서간 만큼 자지 않게)
            next = rt::now_ns();
        } else {
            next += period_ns;
            if rt::now_ns() > next + CATCH_UP_LIMIT_NS {
                next = rt::now_ns(); // 많이 밀렸으면 따라잡으려 서두르지 않는다
            }
            rt::sleep_until_ns(next);
        }
        let woke = rt::now_ns();
        let (now, dt) = match pace {
            Pace::Real => (
                (woke - start) as f64 / 1e9,
                ((woke - last) as f64 / 1e9).max(1e-4),
            ),
            // 시뮬레이션은 박자마다 한 주기를 간다: 동작 층의 시각도 그렇게 간다
            Pace::Fast => ((ticks + 1) as f64 * period_s, period_s),
        };
        last = woke;
        // 까닭의 때는 메시지와 같은 시계다 (시뮬레이션은 지난 박자의 시뮬레이션 시각)
        let clock_ns = arm
            .sim_time()
            .map_or_else(unix_ns, |s| (s * 1e9).round() as u64);
        arm.set_clock_ms(clock_ns / 1_000_000);
        while let Ok(message) = side.inbound.try_recv() {
            match message {
                Inbound::Command(request) => arm.command(*request),
                Inbound::Gone(session) => arm.disconnected(session),
            }
        }
        let state = pad.and_then(PadReader::state);
        arm.tick(now, dt, state.as_ref());
        let wake_us = woke.saturating_sub(next) / 1_000;
        let tick_us = rt::now_ns().saturating_sub(woke) / 1_000;
        stats.add(wake_us, tick_us, period_ns / 1_000);
        let outputs = arm.take_outputs();
        // 메시지의 시각: 실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각 (API의 봉투)
        let log_ns = arm
            .sim_time()
            .map_or_else(unix_ns, |s| (s * 1e9).round() as u64);
        let t_ms = log_ns / 1_000_000;
        side.shared.clock_ms.store(t_ms, Ordering::Relaxed);
        if let Some(record) = record.as_mut() {
            record.interval.add(wake_us, tick_us, period_ns / 1_000);
            record.tick(&arm, now, log_ns, &outputs.events);
        }
        if let Some(pad) = pad {
            for buzz in &outputs.buzzes {
                pad.buzz(*buzz);
            }
        }
        let shutdown = outputs.shutdown;
        if !(outputs.replies.is_empty() && outputs.events.is_empty() && outputs.notes.is_empty()) {
            let report = Report {
                t_ms,
                replies: outputs.replies,
                events: outputs.events,
                notes: outputs.notes,
            };
            if side.reports.try_send(report).is_err() {
                side.shared.lost_reports.fetch_add(1, Ordering::Relaxed);
            }
        }
        let every = u64::from(side.shared.state_every.load(Ordering::Relaxed));
        if every > 0 && ticks.is_multiple_of(every) {
            let _ = side.samples.try_send(Sample {
                t_ms,
                view: arm.view(),
            });
        }
        ticks += 1;
        pulse.beat(ticks, arm.phase(), arm.safety());
        let mut finished = shutdown;
        if !finished && (quit.load(Ordering::Relaxed) || rt::stop_requested()) {
            let since = *stopping_since.get_or_insert_with(|| {
                arm.stop_for_exit();
                ticks
            });
            // 세운 뒤 한 박자는 더 돌려 그 답과 이벤트를 넣는다
            finished = (ticks > since + 1 && arm.still()) || ticks > since + EXIT_TICKS;
        }
        if finished {
            if let Some(record) = record.as_mut() {
                record.finish(now, log_ns);
            }
            return Ended {
                shutdown,
                stats,
                lost_reports: side.shared.lost_reports.load(Ordering::Relaxed),
                torque_on: arm.torque_on(),
                records: None,
                power_off: false,
            };
        }
    }
}

/// 실행 루프가 보는 게임패드: 읽기 스레드가 고치는 상태, 붙었는지, 떨림 줄.
struct PadReader {
    shared: Arc<PadShared>,
    connected: Arc<AtomicBool>,
    buzzes: SyncSender<Buzz>,
}

impl PadReader {
    /// 게임패드의 지금 상태. 붙어 있지 않으면 없다 (동작 층은 데드맨을 뗀 것으로 본다).
    fn state(&self) -> Option<PadState> {
        self.connected
            .load(Ordering::Acquire)
            .then(|| self.shared.state())
    }

    /// 떨림을 넣는다. 차면 버린다 (기다리지 않는다).
    fn buzz(&self, buzz: Buzz) {
        let _ = self.buzzes.try_send(buzz);
    }
}

/// 게임패드 스레드에 넘기는 것.
struct PadLink {
    shared: Arc<PadShared>,
    connected: Arc<AtomicBool>,
    buzz_tx: SyncSender<Buzz>,
    buzz_rx: Receiver<Buzz>,
}

impl PadLink {
    fn new() -> Self {
        let (buzz_tx, buzz_rx) = mpsc::sync_channel(BUZZES);
        Self {
            shared: Arc::new(PadShared::new()),
            connected: Arc::new(AtomicBool::new(false)),
            buzz_tx,
            buzz_rx,
        }
    }

    fn reader(&self) -> PadReader {
        PadReader {
            shared: Arc::clone(&self.shared),
            connected: Arc::clone(&self.connected),
            buzzes: self.buzz_tx.clone(),
        }
    }

    fn spawn(self, quit: Arc<AtomicBool>) -> Result<JoinHandle<()>, String> {
        thread::Builder::new()
            .name("gamepad-watch".to_owned())
            .spawn(move || watch_pad(self, &quit))
            .map_err(|e| format!("게임패드 스레드를 띄우지 못했다: {e}"))
    }
}

/// 게임패드를 찾아 읽기 스레드를 붙이고, 끊기면 다시 찾고, 떨림을 튼다.
fn watch_pad(link: PadLink, quit: &AtomicBool) {
    system::make_background_thread();
    let PadLink {
        shared,
        connected,
        buzz_rx,
        ..
    } = link;
    let gone = Arc::new(AtomicBool::new(false));
    let why: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let mut pad: Option<Gamepad> = None;
    let mut next_try = Instant::now();
    let mut told_missing = false;
    while !quit.load(Ordering::Relaxed) {
        if pad.is_some() && gone.load(Ordering::Acquire) {
            pad = None;
            connected.store(false, Ordering::Release);
            let reason = why.lock().unwrap_or_else(PoisonError::into_inner).take();
            server::log(&reason.unwrap_or_else(|| "게임패드가 끊겼다".to_owned()));
            next_try = Instant::now() + PAD_RETRY;
        }
        if pad.is_none() && Instant::now() >= next_try {
            next_try = Instant::now() + PAD_RETRY;
            match Gamepad::find() {
                Ok(mut found) => {
                    gone.store(false, Ordering::Release);
                    let (flag, reason) = (Arc::clone(&gone), Arc::clone(&why));
                    let spawned = found.spawn(
                        Arc::clone(&shared),
                        |_| {},
                        move |text| {
                            *reason.lock().unwrap_or_else(PoisonError::into_inner) = Some(text);
                            flag.store(true, Ordering::Release);
                        },
                    );
                    match spawned {
                        Ok(()) => {
                            server::log(&format!("게임패드: {}", found.name()));
                            found.buzz(Buzz::Ready);
                            connected.store(true, Ordering::Release);
                            pad = Some(found);
                            told_missing = false;
                        }
                        Err(error) => server::log(&error),
                    }
                }
                Err(error) => {
                    if !told_missing {
                        server::log(&error);
                        told_missing = true;
                    }
                }
            }
        }
        while let Ok(buzz) = buzz_rx.try_recv() {
            if let Some(pad) = pad.as_mut() {
                pad.buzz(buzz);
            }
        }
        thread::sleep(PAD_POLL);
    }
    // 끝내기 바로 전에 넣은 떨림("꺼도 된다")도 튼다. 게임패드를 놓을 때 떨림이 끝나기를 기다린다
    while let Ok(buzz) = buzz_rx.try_recv() {
        if let Some(pad) = pad.as_mut() {
            pad.buzz(buzz);
        }
    }
    connected.store(false, Ordering::Release);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_systemd_status_starts_with_the_api_name_of_the_phase() {
        for (phase, key, _) in PHASES {
            // 배포 명령은 이 이름으로 꺼짐인지 본다: API의 흐름 이름과 같아야 한다
            assert_eq!(
                serde_json::to_value(phase).unwrap(),
                serde_json::Value::from(key)
            );
            for (safety, name) in SAFETIES {
                let text = status_text(status_code(phase, safety));
                assert!(text.starts_with(&format!("{key}: ")), "{text}");
                assert!(text.ends_with(name), "{text}");
            }
        }
        assert_eq!(
            status_text(status_code(Phase::Off, Safety::Normal)),
            "off: 꺼짐, 정상"
        );
    }

    /// 게임패드 홈 버튼은 설치 설정에 준비 자세가 있으면 준비 자세로 간다 (0047의 7, 0050의 10).
    #[test]
    fn the_gamepad_home_button_goes_to_the_ready_pose_when_there_is_one() {
        use crate::installation::TEST_INSTALLATION;
        let home = [0.0, 15.0, 110.0, 145.0, 90.0, 0.0].map(f64::to_radians);
        let plain = Installation::parse(TEST_INSTALLATION).unwrap();
        assert_eq!(jog_home(home, &plain), home);
        let ready = [-35.0, 20.0, 140.0, 329.0, 0.0, 0.0];
        let text = format!("{TEST_INSTALLATION}\n[ready]\npose_deg = {ready:?}\n");
        let with_ready = Installation::parse(&text).unwrap();
        let got = jog_home(home, &with_ready).map(f64::to_degrees);
        for (a, b) in got.iter().zip(ready) {
            assert!((a - b).abs() < 1e-9, "{got:?}");
        }
    }

    #[test]
    fn the_power_off_notice_says_whether_the_records_went_up() {
        assert!(power_off_detail(true, &[]).starts_with("꺼도 된다: 파이를 끈다."));
        assert!(power_off_detail(false, &[]).contains("다음에 켤 때 올린다"));
    }

    fn off(host: &str, result: CameraOff) -> CameraOffResult {
        CameraOffResult {
            host: host.to_owned(),
            result,
        }
    }

    #[test]
    fn the_power_off_notice_says_what_happened_to_each_camera_pi() {
        let both = [
            off("hori2.local", CameraOff::Seen),
            off("hori3.local", CameraOff::Seen),
        ];
        assert_eq!(
            power_off_detail(true, &both),
            "꺼도 된다: 카메라 파이를 껐고 컨트롤러 파이를 끈다. 서보 전원의 + 플러그를 빼고 멀티탭을 끈다"
        );
        assert_eq!(
            power_off_detail(
                false,
                &[
                    off("hori2.local", CameraOff::Seen),
                    off("hori3.local", CameraOff::NotSeen)
                ]
            ),
            "꺼도 된다: 파이를 끈다 (남은 기록은 다음에 켤 때 올린다, hori3.local이 꺼지는 것은 보지 못했다). \
             서보 전원의 + 플러그를 빼고 멀티탭을 끈다"
        );
        assert!(
            power_off_detail(true, &[off("hori2.local", CameraOff::Unreachable)])
                .contains("hori2.local에는 닿지 않았다")
        );
    }

    #[test]
    fn camera_pis_are_powered_off_together_and_all_awaited() {
        let started = Instant::now();
        let slow = |result: CameraOff| -> CameraPowerOff {
            Box::new(move |limit: Duration| {
                assert_eq!(limit, Duration::from_secs(7));
                thread::sleep(Duration::from_millis(300));
                (result, "시험".to_owned())
            })
        };
        let results = power_off_cameras(
            vec![
                ("hori2.local".to_owned(), slow(CameraOff::Seen)),
                ("hori3.local".to_owned(), slow(CameraOff::Unreachable)),
            ],
            Duration::from_secs(7),
        );
        assert_eq!(
            results,
            [
                off("hori2.local", CameraOff::Seen),
                off("hori3.local", CameraOff::Unreachable)
            ]
        );
        // 하나씩 끄면 0.6초다: 같이 끄면 하나의 시간이다
        assert!(
            started.elapsed() < Duration::from_millis(550),
            "{:?}",
            started.elapsed()
        );
        assert!(power_off_cameras(Vec::new(), Duration::from_secs(7)).is_empty());
    }

    /// 카메라 파이를 끄는 몫은 유닛의 멈추는 시간 상한(TimeoutStopSec 180초) 안에 든다: 올리기가 상한까지 걸려도.
    #[test]
    fn uploading_and_the_camera_pi_fit_in_the_stop_limit() {
        let worst = UPLOAD_LIMIT + CAMERA_OFF_LIMIT.min(STOP_LIMIT.saturating_sub(UPLOAD_LIMIT));
        assert!(worst <= STOP_LIMIT);
        assert!(STOP_LIMIT < Duration::from_secs(180));
        assert!(STOP_LIMIT.saturating_sub(UPLOAD_LIMIT) >= Duration::from_secs(30));
    }
}
