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
//! - 끝: 끄기를 마치면(쉬러 가서 토크를 껐다) 끝나고, 부르는 쪽이 파이를 끈다. 멈춤 신호(리눅스의 SIGTERM과
//!   Ctrl+C)나 [`Service::stop`]이면 하던 움직임을 감속해 세우고 토크를 켠 채 끝난다: 다시 뜬 서비스가 이어받는다
//!   (0047의 2).

use std::net::{SocketAddr, TcpListener};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use horibot_api::Backend;
use horibot_servo::feetech::ServoBus;

use crate::arm::{Arm, Parts};
use crate::collision::Model;
use crate::gamepad::{Buzz, Gamepad, PadShared, PadState};
use crate::installation::Installation;
use crate::jog::JogKit;
use crate::motion::{Context, Worker};
use crate::plan::{MotionLimits, Planner};
use crate::rt;
use crate::server::{self, Inbound, Info, LoopSide, Report, Sample};
use crate::settings::Settings;
use crate::system::{self, LoopThread};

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
    /// 게임패드를 찾는다 (리눅스)
    pub gamepad: bool,
    /// API 서버의 소켓 (부르는 쪽이 묶는다: 시험은 포트 0)
    pub listener: TcpListener,
    /// 실행 루프의 박자
    pub period: Duration,
    /// 연결이 끊긴 것으로 보는 시간 ([`server::LIVENESS`], 시험에서 줄인다)
    pub liveness: Duration,
}

/// 서비스가 끝난 모양.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ended {
    /// 끄기를 마쳤다 (쉬러 가서 토크를 껐다): 부르는 쪽이 파이를 끈다
    pub shutdown: bool,
    /// 돈 박자 수
    pub ticks: u64,
    /// 넣지 못한 보고 수 (API 스레드가 밀렸다)
    pub lost_reports: u64,
    /// 끝날 때 토크가 켜져 있었다 (다시 뜬 서비스가 이어받는다)
    pub torque_on: bool,
}

/// 띄운 서비스.
pub struct Service {
    address: SocketAddr,
    quit: Arc<AtomicBool>,
    runloop: Option<JoinHandle<Result<Ended, String>>>,
    api: Option<JoinHandle<Result<(), String>>>,
    pad: Option<JoinHandle<()>>,
    thread: Option<LoopThread>,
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
            gamepad,
            listener,
            period,
            liveness,
        } = config;
        let address = listener
            .local_addr()
            .map_err(|e| format!("API 서버의 주소를 읽지 못했다: {e}"))?;
        let period_s = period.as_secs_f64();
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
            poses: settings.poses.keys().cloned().collect(),
            period: period_s,
            liveness,
        };
        // 계획, 길 검사, 조그의 지킴이와 궤적 계산은 여기서 띄운다: 실행 루프 스레드에서 띄우면 그 실시간 설정(코어
        // 3, SCHED_FIFO)을 물려받는다
        let context = Context::from_settings(&settings, Some(model.clone()), period_s)?;
        let worker = Worker::spawn(context)?;
        let kit = JogKit::from_settings(&settings, model, HOME_SPEED)?;
        let planner = Planner::spawn(MotionLimits::from_settings(&settings.run_loop, 6), period_s)?;
        let parts = Parts {
            settings,
            installation,
            worker,
            jog: Some((kit, planner)),
            auto,
            sim,
        };
        let quit = Arc::new(AtomicBool::new(false));
        let pad = gamepad.then(PadLink::new);
        let reader = pad.as_ref().map(PadLink::reader);
        let (loop_side, api_side) = server::link();
        let (ready_tx, ready_rx) = mpsc::channel();
        let loop_quit = Arc::clone(&quit);
        let runloop = thread::Builder::new()
            .name("runloop".to_owned())
            .stack_size(rt::PREFAULT_STACK + 1024 * 1024)
            .spawn(move || {
                run_loop(
                    bus, parts, &loop_side, reader, &loop_quit, period, realtime, &ready_tx,
                )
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
        let api_quit = Arc::clone(&quit);
        let api = thread::Builder::new()
            .name("api".to_owned())
            .spawn(move || {
                // API 서버가 멈추면(오류나 패닉도) 서비스도 끝낸다: 손님이 붙을 길도, 끊김을 알릴 길도 없다
                let _quit = QuitOnDrop(api_quit);
                system::avoid_loop_cpu();
                server::run(listener, info, api_side)
            });
        let api = match api {
            Ok(api) => api,
            Err(error) => {
                quit.store(true, Ordering::Relaxed);
                let _ = runloop.join();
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
        Ok(Self {
            address,
            quit,
            runloop: Some(runloop),
            api: Some(api),
            pad,
            thread: thread_info,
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
        let ended = match self.runloop.take() {
            Some(runloop) => runloop
                .join()
                .unwrap_or_else(|_| Err("실행 루프 스레드가 죽었다".to_owned())),
            None => Err("이미 끝났다".to_owned()),
        };
        // 실행 루프가 끝나면 API 서버는 남은 것을 보내고 스스로 끝난다. 게임패드 스레드는 여기서 세운다
        self.quit.store(true, Ordering::Relaxed);
        let api = self
            .api
            .take()
            .map(|api| api.join().map_err(|_| "API 스레드가 죽었다".to_owned()));
        if let Some(pad) = self.pad.take() {
            let _ = pad.join();
        }
        let ended = ended?;
        match api {
            Some(Ok(Err(error)) | Err(error)) => Err(error),
            _ => Ok(ended),
        }
    }
}

impl Drop for Service {
    /// 기다리지 않고 버리면(시험이 실패했을 때 등) 멈추고 스레드가 끝나기를 기다린다.
    fn drop(&mut self) {
        if self.runloop.is_some() {
            self.stop();
            let _ = self.join();
        }
    }
}

/// 버려질 때(돌아오거나 패닉으로 풀릴 때) 서비스를 끝내라고 표시한다.
struct QuitOnDrop(Arc<AtomicBool>);

impl Drop for QuitOnDrop {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// 실행 루프 스레드: 실시간 설정을 걸고, 동작 층을 만들고(서보를 연다), 준비됐다고 알린 뒤 박자를 돌린다.
#[allow(clippy::too_many_arguments)]
fn run_loop<B: ServoBus>(
    bus: B,
    parts: Parts,
    side: &LoopSide,
    pad: Option<PadReader>,
    quit: &AtomicBool,
    period: Duration,
    realtime: bool,
    ready: &mpsc::Sender<Result<Option<LoopThread>, String>>,
) -> Result<Ended, String> {
    let fail = |error: String| {
        let _ = ready.send(Err(error.clone()));
        Err(error)
    };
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
    Ok(drive(arm, side, pad.as_ref(), quit, period))
}

/// 지금 유닉스 시각 [ms].
fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

/// 박자를 돌린다. 박자는 정한 시각까지 자는 방식이라 늦게 깬 만큼이 다음 박자로 쌓이지 않는다 (실행 명령과 같다).
fn drive<B: ServoBus>(
    mut arm: Arm<B>,
    side: &LoopSide,
    pad: Option<&PadReader>,
    quit: &AtomicBool,
    period: Duration,
) -> Ended {
    let period_ns = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX);
    let start = rt::now_ns();
    let mut next = start;
    let mut last = start;
    let mut ticks = 0u64;
    let mut stopping_since: Option<u64> = None;
    loop {
        next += period_ns;
        if rt::now_ns() > next + CATCH_UP_LIMIT_NS {
            next = rt::now_ns(); // 많이 밀렸으면 따라잡으려 서두르지 않는다
        }
        rt::sleep_until_ns(next);
        let woke = rt::now_ns();
        let dt = ((woke - last) as f64 / 1e9).max(1e-4);
        last = woke;
        let now = (woke - start) as f64 / 1e9;
        while let Ok(message) = side.inbound.try_recv() {
            match message {
                Inbound::Command(request) => arm.command(request),
                Inbound::Gone(session) => arm.disconnected(session),
            }
        }
        let state = pad.and_then(PadReader::state);
        arm.tick(now, dt, state.as_ref());
        let outputs = arm.take_outputs();
        // 메시지의 시각: 실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각 (API의 봉투)
        let t_ms = arm
            .sim_time()
            .map_or_else(unix_ms, |s| (s * 1e3).round() as u64);
        side.shared.clock_ms.store(t_ms, Ordering::Relaxed);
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
        let ended = |shutdown: bool, torque_on: bool| Ended {
            shutdown,
            ticks,
            lost_reports: side.shared.lost_reports.load(Ordering::Relaxed),
            torque_on,
        };
        if shutdown {
            return ended(true, arm.torque_on());
        }
        if quit.load(Ordering::Relaxed) || rt::stop_requested() {
            let since = *stopping_since.get_or_insert_with(|| {
                arm.stop_for_exit();
                ticks
            });
            // 세운 뒤 한 박자는 더 돌려 그 답과 이벤트를 넣는다
            if (ticks > since + 1 && arm.still()) || ticks > since + EXIT_TICKS {
                return ended(false, arm.torque_on());
            }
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
    connected.store(false, Ordering::Release);
}
