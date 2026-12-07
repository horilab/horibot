//! API 서버 (docs/decisions/0047-controller-service.md의 1, 3, 4, 0023의 4): 손님(명령 줄 도구, 펜던트 화면, 로봇
//! 모듈, 시험)이 웹소켓으로 붙는다. 주소는 `ws://<컴퓨터>:5700/api`다 ([`DEFAULT_PORT`], [`PATH`]). 인증서가 있으면
//! 같은 것을 HTTPS로도 낸다 (`wss://<집 안 이름>/api`, [`crate::tls`], 0048의 7).
//!
//! - 같은 포트의 나머지 길에서는 펜던트 화면 파일을 낸다 (0048의 8, [`pendant_files`]): 미리 눌러 둔 gzip 파일을
//!   받는 쪽에 맞춰 내고, 이름에 해시가 든 파일은 오래 기억하게, 나머지(`index.html`, 모양 목록)는 기억하지 않게 낸다.
//! - 출처 검사 (0048의 7, [`origin_allowed`]): 브라우저가 연 웹소켓은 이 서버가 낸 화면에서 연 것만 받는다. 출처가
//!   없는 손님(명령 줄 도구, 로봇 모듈)은 브라우저가 아니라 그대로 받는다.
//!
//! - tokio 실행기 하나가 API 스레드에서 돈다. 실행 루프와는 길이를 정한 줄로만 주고받는다 ([`link`]): 실행 루프는
//!   넣고 꺼내기만 하고, 이쪽은 줄을 잠들어 기다리지 않고 [`POLL`]마다 들여다본다 (실행 루프가 깨우는 데 들지
//!   않게, 0047의 1).
//! - 연결마다 세션이다. 첫 메시지는 인사다: 판이 맞지 않거나 컨트롤러 안의 손님(게임패드, 순서 파일)이면 까닭을
//!   답하고 끊는다. 인증이 들어갈 자리는 [`admit`]이다 (0023의 4: 지금은 집 랜이라 그냥 통과시킨다).
//! - 인사, 받을 상태, 핑은 여기서 받고, 다른 명령은 손님을 붙여 동작 층에 넘긴다. 조종권과 모드는 동작 층이
//!   지킨다. 핑은 실행 루프를 거치지 않고 바로 답한다 (화면이 왕복 시간과 컨트롤러 시계를 어림한다, 0048의 8).
//! - 상태는 손님마다 고른 주기로 보낸다. 끝점·링크 자리와 JSON은 상태 한 번에 한 번만 만들어 같이 쓰고, 느린
//!   연결에는 가장 새것만 간다. 답과 이벤트는 버리지 않는다: 연결의 보낼 줄([`OUTBOX`])이 넘치면 그 연결을 끊고,
//!   실행 루프가 보고를 넣지 못했으면(이 스레드가 밀렸다) 모든 연결을 끊는다.
//! - [`LIVENESS`] 동안 아무것도 오지 않으면 끊긴 것으로 본다 (핑은 그 1/5마다 보내고, 손님의 답도 센다):
//!   와이파이가 1 ~ 2초 끊겨서는 보호 정지가 나지 않고, 죽은 손님은 몇 초 안에 안다 (TCP만으로는 몇 시간 걸릴 수
//!   있다).
//! - 끊긴 연결은 동작 층에 알린다: 조종하던 연결이면 서고 줄을 버리고, 움직이던 중이면 보호 정지다 (0047의 3).
//! - 실행 루프가 끝나면(끄기, 멈춤 신호) 남은 답과 이벤트를 보낸 뒤 모든 연결을 닫고 돌아온다.
//! - 기록([`crate::recorder`])에는 받은 글 그대로, 보낸 답, 이벤트(손님이 없어도), 동작 층의 글, 연결이 열리고
//!   인사하고 닫힌 것을 넣는다. 상태와 핑은 넣지 않는다 (관절 값은 실행 루프가 박자마다 넣는다). 사람 쪽 연결은
//!   웹소켓 핑마다(1초) 왕복 시간과 그동안의 허용 신호 수, 가장 긴 간격을 한 줄 넣는다 ([`Probe`], 0048의 8).

use std::collections::HashMap;
use std::net::{IpAddr, SocketAddr};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use std::path::{Path, PathBuf};

use axum::Router;
use axum::body::Bytes;
use axum::extract::connect_info::Connected;
use axum::extract::ws::{CloseFrame, Message, WebSocket, WebSocketUpgrade};
use axum::extract::{ConnectInfo, State as Extract};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::serve::IncomingStream;
use chrono::Local;
use futures_util::stream::SplitSink;
use futures_util::{SinkExt, StreamExt};
use horibot_api::{
    API_VERSION, Answer, Backend, CameraInfo, Client, ClientKind, Enable, Envelope, Event,
    FromController, Geometry, GripperState, Heat, HeatState, HeldGrip, Hello, JogFrame, JogKind,
    JogMode, JogSpeed, JogStatus as ApiJog, Limits, Near as ApiNear, Pose as ApiPose, ReasonKind,
    RecordsStatus, Reply, ReplyCode, State, StepSize, Subscribe, ToController, compatible,
};
use tokio::sync::{mpsc as tmpsc, watch};
use tokio::time::MissedTickBehavior;
use tower_http::services::ServeDir;

use crate::arm::{Request, View, joint_number};
use crate::heat::Level;
use crate::jog::{self, JogStatus};
use crate::kinematics::{Kinematics, Pose, quaternion};
use crate::record;
use crate::recorder::{Entry, Records, SessionChange};
use crate::settings::GRIPPER_IDS;
use crate::tls;
use crate::upkeep::Upkeep;

/// API 서버의 기본 포트 (시뮬레이션 서버 5600 옆)
pub const DEFAULT_PORT: u16 = 5700;
/// 웹소켓의 자리. `/`는 펜던트 화면 파일에 둔다
pub const PATH: &str = "/api";
/// API 스레드가 실행 루프의 줄을 들여다보는 간격
pub const POLL: Duration = Duration::from_millis(2);
/// 연결마다 보낼 답과 이벤트의 줄. 넘치면 그 연결을 끊는다
pub const OUTBOX: usize = 256;
/// 이만큼 아무것도 오지 않으면 끊긴 것으로 본다 (핑의 답도 센다)
pub const LIVENESS: Duration = Duration::from_secs(5);
/// 끊긴 것으로 보는 시간 안에 보내는 핑의 수 (5초에 1초마다)
const PINGS_PER_LIVENESS: u32 = 5;
/// 받는 메시지 하나의 상한 [바이트]
const MAX_MESSAGE: usize = 1 << 20;
/// 명령 줄 (API → 실행 루프). 차면 받지 못했다고 답한다
const INBOUND: usize = 256;
/// 보고 줄 (실행 루프 → API). 10 ms 박자로 40초 몫이다
const REPORTS: usize = 4096;
/// 상태 줄 (실행 루프 → API). 가장 새것만 쓴다
const SAMPLES: usize = 4;
/// 닫는 까닭의 상한 [바이트] (웹소켓의 닫기 틀)
const REASON_BYTES: usize = 123;
/// 실행 루프가 끝난 뒤 연결들이 닫히기를 기다리는 시간
const CLOSE_WAIT: Duration = Duration::from_secs(1);

/// API 스레드 → 실행 루프.
#[derive(Debug)]
pub enum Inbound {
    /// 손님의 명령 (손님을 붙였다). 상자에 둔다: 끊김보다 크게 커지지 않게 (clippy::large_enum_variant)
    Command(Box<Request>),
    /// 인사한 연결이 끊겼다 (연결 번호)
    Gone(u64),
}

/// 실행 루프 → API 스레드: 한 박자에 나온 답, 이벤트, 기록할 글. 버리지 않는다.
#[derive(Debug)]
pub struct Report {
    /// 컨트롤러 시각 [ms] (실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각)
    pub t_ms: u64,
    /// (연결 번호, 명령 번호, 답)
    pub replies: Vec<(u64, u64, Reply)>,
    pub events: Vec<Event>,
    pub notes: Vec<String>,
}

/// 실행 루프 → API 스레드: 상태로 낼 날 값. 가장 새것만 쓴다.
#[derive(Debug)]
pub struct Sample {
    pub t_ms: u64,
    pub view: View,
}

/// 두 쪽이 같이 보는 값.
#[derive(Debug, Default)]
pub struct Shared {
    /// 상태를 몇 박자마다 넣을지 (0이면 넣지 않는다): 가장 빠른 손님의 주기로 API 쪽이 정한다
    pub state_every: AtomicU32,
    /// 실행 루프가 넣지 못한 보고 수 (줄이 찼다)
    pub lost_reports: AtomicU64,
    /// 컨트롤러 시각 [ms]: 실행 루프가 박자마다 쓴다 (API 쪽이 스스로 만드는 답의 시각)
    pub clock_ms: AtomicU64,
}

/// 실행 루프 쪽 끝.
pub struct LoopSide {
    pub inbound: Receiver<Inbound>,
    pub reports: SyncSender<Report>,
    pub samples: SyncSender<Sample>,
    pub shared: Arc<Shared>,
}

/// API 스레드 쪽 끝.
pub struct ApiSide {
    inbound: SyncSender<Inbound>,
    reports: Receiver<Report>,
    samples: Receiver<Sample>,
    shared: Arc<Shared>,
}

/// 실행 루프와 API 스레드를 잇는 줄을 만든다.
pub fn link() -> (LoopSide, ApiSide) {
    let (inbound_tx, inbound_rx) = mpsc::sync_channel(INBOUND);
    let (reports_tx, reports_rx) = mpsc::sync_channel(REPORTS);
    let (samples_tx, samples_rx) = mpsc::sync_channel(SAMPLES);
    let shared = Arc::new(Shared::default());
    (
        LoopSide {
            inbound: inbound_rx,
            reports: reports_tx,
            samples: samples_tx,
            shared: Arc::clone(&shared),
        },
        ApiSide {
            inbound: inbound_tx,
            reports: reports_rx,
            samples: samples_rx,
            shared,
        },
    )
}

/// 인사의 답과 상태에 싣는 로봇 정보.
#[derive(Debug, Clone)]
pub struct Info {
    /// 셀 안에서 이 로봇을 부르는 이름 (설치 설정)
    pub robot: String,
    /// 단 도구의 이름 (설치 설정)
    pub tool: String,
    /// 컨트롤러 프로그램과 커밋
    pub controller: String,
    pub backend: Backend,
    /// 도구 끝점을 단 기구학 (상태의 끝점과 링크 자리)
    pub kinematics: Kinematics,
    pub kinematics_hash: String,
    pub collision_hash: String,
    pub installation_hash: String,
    /// 관절 각 보정의 지문 (보정을 껐으면 `none`)
    pub calibration_hash: String,
    /// 셀 좌표계에서 본 베이스 자세 (설치 설정)
    pub base: ApiPose,
    /// 이름 붙은 자세 (설치 설정에 준비 자세가 있으면 `ready`도)
    pub poses: Vec<String>,
    /// 로봇 모델 파일의 값 (로봇 모델 받기의 답)
    pub robot_model: serde_json::Map<String, serde_json::Value>,
    /// 한계와 단의 값 (로봇 설정): 화면이 색과 조그 단의 값을 그린다
    pub limits: Limits,
    /// 3D에 그릴 생김새: 관절 축, 직교 조그의 베이스 기준 쪽, 안전 평면 (0048의 5)
    pub geometry: Geometry,
    /// 화면이 볼 카메라 (설치 설정, 0048의 5)
    pub cameras: Vec<CameraInfo>,
    /// 실행 루프의 박자 [s] (상태의 가장 빠른 주기)
    pub period: f64,
    /// 끊긴 것으로 보는 시간 ([`LIVENESS`], 시험에서 줄인다)
    pub liveness: Duration,
}

/// 웹소켓의 주소.
pub fn url(address: SocketAddr) -> String {
    format!("ws://{address}{PATH}")
}

/// 다른 컴퓨터가 붙을 웹소켓 주소. 모든 주소로 들으면(0.0.0.0, [::]) 이 컴퓨터가 집 랜에 알리는 이름
/// (`<이름>.local`, 0026의 4)으로 보인다.
pub fn reach_url(address: SocketAddr) -> String {
    if address.ip().is_unspecified() {
        format!("ws://{}.local:{}{PATH}", record::hostname(), address.port())
    } else {
        url(address)
    }
}

/// 인증이 들어갈 자리 (0023의 4). 지금은 집 랜이라 모두 받는다.
fn admit(_hello: &Hello, _peer: SocketAddr) -> Result<(), String> {
    Ok(())
}

/// 연결의 상대 (0048의 7): 주소와, TLS(HTTPS)로 왔는가. 요청마다 붙는다 (평문은 axum이, HTTPS는 [`tls::serve`]가).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    pub address: SocketAddr,
    pub secure: bool,
}

impl Connected<IncomingStream<'_, tokio::net::TcpListener>> for Peer {
    fn connect_info(stream: IncomingStream<'_, tokio::net::TcpListener>) -> Self {
        Self {
            address: *stream.remote_addr(),
            secure: false,
        }
    }
}

/// 주소의 이름과 포트 (`이름`, `이름:포트`, `[IPv6]`, `[IPv6]:포트`). 꼴이 틀리면 없다.
fn host_and_port(authority: &str) -> Option<(&str, Option<u16>)> {
    if let Some(rest) = authority.strip_prefix('[') {
        let (host, after) = rest.split_once(']')?;
        let port = match after {
            "" => None,
            port => Some(port.strip_prefix(':')?.parse().ok()?),
        };
        return Some((host, port));
    }
    match authority.rsplit_once(':') {
        Some((host, port)) => Some((host, Some(port.parse().ok()?))),
        None => Some((authority, None)),
    }
}

/// 브라우저가 연 웹소켓을 받는가 (0048의 7). 출처(Origin)가 없으면 브라우저가 아니라 받는다. 있으면 이 서버가 낸
/// 화면이어야 한다: 출처의 스킴·이름·포트가 이 요청의 것(TLS로 왔는가, Host)과 같고, 그 이름은 남이 DNS로 이
/// 컴퓨터를 가리키게 만들 수 없는 것이어야 한다. TLS로 온 요청은 브라우저가 인증서로 이름을 확인했으니 된다 (집 안
/// 이름). 평문은 이 컴퓨터의 `<local_name>.local`, IP 주소, localhost(개발할 때)만 받는다: 밖의 페이지가 자기 이름을
/// 이 컴퓨터의 주소로 바꿔(DNS 재바인딩) 같은 출처인 척하는 길을 막는다. "null"은 받지 않는다. 받지 않으면 까닭.
pub fn origin_allowed(
    origin: Option<&str>,
    host: Option<&str>,
    secure: bool,
    local_name: &str,
) -> Result<(), String> {
    let Some(origin) = origin else {
        return Ok(());
    };
    let origin = origin.trim().to_ascii_lowercase();
    if origin == "null" {
        return Err("출처가 null이다".to_owned());
    }
    let bad = || format!("출처의 꼴이 틀렸다: {origin}");
    let (scheme, authority) = origin.split_once("://").ok_or_else(bad)?;
    let (want, default_port) = if secure { ("https", 443) } else { ("http", 80) };
    if scheme != want {
        return Err(format!("출처의 스킴이 연결({want})과 다르다: {origin}"));
    }
    let (name, port) = host_and_port(authority).ok_or_else(bad)?;
    let host = host.map(str::to_ascii_lowercase).unwrap_or_default();
    let same = host_and_port(&host).is_some_and(|(host_name, host_port)| {
        host_name == name && host_port.unwrap_or(default_port) == port.unwrap_or(default_port)
    });
    if !same {
        return Err(format!("출처가 이 서버의 주소({host})가 아니다: {origin}"));
    }
    let fixed = name == "localhost"
        || name.parse::<IpAddr>().is_ok()
        || name.strip_suffix(".local") == Some(&local_name.to_ascii_lowercase());
    if secure || fixed {
        Ok(())
    } else {
        Err(format!(
            "평문 연결은 이 컴퓨터의 이름({local_name}.local)이나 주소로 연 화면만 받는다: {origin}"
        ))
    }
}

/// 손님 종류를 사람이 읽는 말로.
pub fn kind_name(kind: ClientKind) -> &'static str {
    match kind {
        ClientKind::Pendant => "펜던트",
        ClientKind::Gamepad => "게임패드",
        ClientKind::RobotModule => "로봇 모듈",
        ClientKind::Script => "순서 파일",
        ClientKind::Tool => "명령 줄 도구",
        ClientKind::Test => "시험",
    }
}

/// 서비스의 글 한 줄 (때와 같이 표준 출력에. 파이에서는 systemd 기록에 남는다).
pub fn log(text: &str) {
    println!("{} {text}", Local::now().format("%H:%M:%S%.3f"));
}

/// 오래 기억해도 되는 화면 파일인가: 이름에 내용의 해시가 든 파일(`assets/`, `model/`)이다. 모양 목록
/// (`model/manifest.json`)은 이름이 그대로라 기억하지 않는다.
fn long_lived(path: &str) -> bool {
    (path.starts_with("/assets/") || path.starts_with("/model/"))
        && !path.ends_with("/manifest.json")
}

/// 화면 파일의 기억 머리글 (0048의 8): 새 판을 올리면 `index.html`을 다시 받아 새 해시의 파일로 간다.
async fn cache_headers(request: axum::extract::Request, next: Next) -> Response {
    let lasting = long_lived(request.uri().path());
    let mut response = next.run(request).await;
    if response.status().is_success() || response.status() == StatusCode::NOT_MODIFIED {
        let value = if lasting {
            "public, max-age=31536000, immutable"
        } else {
            "no-cache"
        };
        response
            .headers_mut()
            .insert(header::CACHE_CONTROL, HeaderValue::from_static(value));
    }
    response
}

/// 펜던트 화면 파일 (0048의 8, 9): 폴더의 파일을 내고, 받는 쪽이 gzip을 받으면 옆의 `.gz`를 낸다.
pub fn pendant_files(dir: &Path) -> ServeDir {
    ServeDir::new(dir).precompressed_gzip()
}

/// 블로킹 소켓을 실행기의 소켓으로 넘긴다.
fn to_tokio(listener: std::net::TcpListener) -> Result<tokio::net::TcpListener, String> {
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("API 서버의 소켓을 설정하지 못했다: {e}"))?;
    tokio::net::TcpListener::from_std(listener)
        .map_err(|e| format!("API 서버의 소켓을 넘기지 못했다: {e}"))
}

/// API 서버를 이 스레드에서 돌린다. 실행 루프가 끝나 보고 줄이 닫히면 남은 것을 보내고 모든 연결을 닫은 뒤
/// 돌아온다. `records`가 있으면 오간 메시지를 기록에 넣는다. `upkeep`이 있으면 상태에 그 기록 칸과 살필 것을
/// 싣는다 (0048의 6, 8). `pendant`가 있으면 나머지 길에서 그 폴더의 펜던트 화면 파일을 낸다. `https`가 열 것이면
/// 같은 길을 HTTPS로도 낸다 (0048의 7).
pub fn run(
    listener: std::net::TcpListener,
    info: Info,
    side: ApiSide,
    records: Option<Records>,
    upkeep: Option<Arc<Upkeep>>,
    pendant: Option<PathBuf>,
    https: tls::Setup,
) -> Result<(), String> {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| format!("API 서버의 실행기를 만들지 못했다: {e}"))?;
    runtime.block_on(async move {
        let listener = to_tokio(listener)?;
        let secure = match https {
            tls::Setup::Serving { listener, path } => Some((to_tokio(listener)?, path)),
            tls::Setup::Off | tls::Setup::Failed(_) => None,
        };
        let ApiSide {
            inbound,
            reports,
            samples,
            shared,
        } = side;
        let (states, _) = watch::channel(None);
        let hub = Arc::new(Hub {
            info,
            inbound,
            shared,
            sessions: Mutex::new(Sessions::default()),
            states,
            records,
            upkeep: upkeep.clone(),
            local_name: record::hostname(),
        });
        let mut app = Router::new().route(PATH, get(upgrade));
        if let Some(dir) = &pendant {
            app = app
                .fallback_service(pendant_files(dir))
                .layer(middleware::from_fn(cache_headers));
        }
        let app = app.with_state(Arc::clone(&hub));
        // 실행 루프가 끝나 연결을 다 닫으면 선다 (보내는 쪽이 사라져도 선 것으로 본다)
        let (done_tx, done_rx) = watch::channel(false);
        tokio::spawn(bridge(Arc::clone(&hub), reports, samples, done_tx));
        let mut plain_done = done_rx.clone();
        let plain = axum::serve(
            listener,
            app.clone().into_make_service_with_connect_info::<Peer>(),
        )
        .with_graceful_shutdown(async move {
            let _ = plain_done.wait_for(|done| *done).await;
        })
        .into_future();
        let result = match secure {
            Some((listener, path)) => {
                let (current_tx, current) = watch::channel(None);
                let report = move |standing| {
                    if let Some(upkeep) = &upkeep {
                        upkeep.https(standing);
                    }
                };
                let watcher =
                    tls::watch_file(path, tls::RELOAD_EVERY, current_tx, report, done_rx.clone());
                // 지켜보기를 먼저 돌려, 뜰 때 이미 있는 인증서를 첫 연결 전에 읽는다
                let secure = tls::serve(listener, current, app, done_rx);
                tokio::join!(biased; watcher, plain, secure).1
            }
            None => plain.await,
        };
        result.map_err(|e| format!("API 서버가 멈췄다: {e}"))
    })
}

/// 세션의 닫기 요청.
#[derive(Debug, Clone, PartialEq)]
enum Closing {
    /// 바로 닫는다 (넘침, 잃은 보고, 끊긴 쪽)
    Now(u16, String),
    /// 보낼 줄에 남은 것을 보낸 뒤 닫는다 (서비스를 끝낼 때)
    AfterQueue(u16, String),
}

/// 연결에 보낼 것.
#[derive(Debug)]
enum Out {
    Reply {
        t_ms: u64,
        id: u64,
        reply: Reply,
    },
    Event {
        t_ms: u64,
        event: Event,
    },
    /// 앞의 것을 보낸 뒤 닫는다 (인사를 받지 않을 때)
    Close(u16, String),
}

/// 만든 상태: 본문 JSON은 모든 연결이 같이 쓴다 (봉투의 차례 번호만 연결마다 다르다).
#[derive(Debug)]
struct StateFrame {
    t_ms: u64,
    body: String,
}

struct Session {
    /// 인사한 손님 (인사 전에는 없다)
    client: Option<Client>,
    /// 보낼 줄. 서비스를 끝낼 때 버린다
    outbox: Option<tmpsc::Sender<Out>>,
    /// 받을 상태의 주기 [Hz] (f64 비트, 0이면 받지 않는다)
    rate: Arc<AtomicU64>,
    closing: watch::Sender<Option<Closing>>,
    /// 왕복 시간과 허용 신호 간격 (`/api/latency`)
    probe: Arc<Mutex<Probe>>,
}

/// 연결 하나의 왕복 시간과 허용 신호 (0048의 8의 `/api/latency`): 핑을 보낼 때마다(1초) 지난 창을 한 줄로 남기고
/// 비운다. 끊김 기준(0.2초)과 밖의 규칙을 이 기록으로 나중에 정한다.
#[derive(Debug, Default)]
struct Probe {
    /// 마지막으로 보낸 핑의 번호와 때
    ping: Option<(u64, Instant)>,
    /// 그 핑의 왕복 시간 (답이 왔으면)
    rtt: Option<Duration>,
    /// 이 창 동안 받은 허용 신호(누름) 수
    enables: u32,
    /// 이 창 동안 허용 신호 사이의 가장 긴 간격 (누름 뒤의 뗌까지)
    enable_gap: Option<Duration>,
    /// 마지막으로 받은 누름 (뗌을 받으면 지운다: 뗀 뒤의 조용함은 간격이 아니다)
    last_enable: Option<Instant>,
}

/// 창 하나의 줄.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Window {
    rtt: Option<Duration>,
    enables: u32,
    enable_gap: Option<Duration>,
}

impl Probe {
    /// 허용 신호 하나를 받았다.
    fn enable(&mut self, held: bool, now: Instant) {
        if let Some(last) = self.last_enable {
            let gap = now.saturating_duration_since(last);
            self.enable_gap = Some(self.enable_gap.map_or(gap, |known| known.max(gap)));
        }
        self.last_enable = held.then_some(now);
        if held {
            self.enables += 1;
        }
    }

    /// 핑의 답(퐁)이 왔다: 보낸 핑의 번호와 같으면 왕복 시간이다 (늦게 온 지난 답은 버린다).
    fn pong(&mut self, payload: &[u8], now: Instant) {
        if let Some((number, sent)) = self.ping
            && payload == number.to_be_bytes()
        {
            self.rtt = Some(now.saturating_duration_since(sent));
        }
    }

    /// 핑을 보낸다: 지난 창이 있으면 그 줄을 내고 비운다.
    fn turn(&mut self, number: u64, now: Instant) -> Option<Window> {
        let window = self.ping.map(|_| Window {
            rtt: self.rtt,
            enables: self.enables,
            enable_gap: self.enable_gap,
        });
        self.ping = Some((number, now));
        self.rtt = None;
        self.enables = 0;
        self.enable_gap = None;
        window
    }
}

fn lock_probe(probe: &Mutex<Probe>) -> MutexGuard<'_, Probe> {
    probe.lock().unwrap_or_else(PoisonError::into_inner)
}

#[derive(Default)]
struct Sessions {
    next: u64,
    open: HashMap<u64, Session>,
    /// 서비스를 끝내는 중이다: 새 연결을 받지 않고, 끊겨도 동작 층에 알리지 않는다
    closing: bool,
}

struct Hub {
    info: Info,
    inbound: SyncSender<Inbound>,
    shared: Arc<Shared>,
    sessions: Mutex<Sessions>,
    states: watch::Sender<Option<Arc<StateFrame>>>,
    records: Option<Records>,
    /// 상태의 기록 칸과 살필 것
    upkeep: Option<Arc<Upkeep>>,
    /// 이 컴퓨터가 집 랜에 알리는 이름 (`<이름>.local`의 앞, 출처 검사)
    local_name: String,
}

fn reply(code: ReplyCode, detail: impl Into<String>) -> Reply {
    Reply {
        code,
        detail: Some(detail.into()),
        result: None,
    }
}

/// 닫는 까닭을 웹소켓의 상한 안으로 자른다 (글자 가운데서 자르지 않는다).
fn short(reason: &str) -> String {
    if reason.len() <= REASON_BYTES {
        return reason.to_owned();
    }
    let mut end = REASON_BYTES;
    while !reason.is_char_boundary(end) {
        end -= 1;
    }
    reason[..end].to_owned()
}

impl Hub {
    fn lock(&self) -> MutexGuard<'_, Sessions> {
        self.sessions.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn clock(&self) -> u64 {
        self.shared.clock_ms.load(Ordering::Relaxed)
    }

    /// 기록에 넣는다: `entry`는 컨트롤러 시각 [ns]을 받아 넣을 것을 만든다 (기록이 없으면 만들지 않는다).
    fn record(&self, entry: impl FnOnce(u64) -> Entry) {
        if let Some(records) = &self.records {
            records.put(entry(self.clock().saturating_mul(1_000_000)));
        }
    }

    fn record_session(&self, session: u64, change: SessionChange) {
        self.record(|log_ns| Entry::Session {
            log_ns,
            session,
            change,
        });
    }

    /// 새 연결의 세션. 서비스를 끝내는 중이면 없다.
    fn open(
        &self,
        outbox: tmpsc::Sender<Out>,
        closing: watch::Sender<Option<Closing>>,
        rate: Arc<AtomicU64>,
        probe: Arc<Mutex<Probe>>,
    ) -> Option<u64> {
        let mut sessions = self.lock();
        if sessions.closing {
            return None;
        }
        sessions.next += 1;
        let session = sessions.next;
        sessions.open.insert(
            session,
            Session {
                client: None,
                outbox: Some(outbox),
                rate,
                closing,
                probe,
            },
        );
        Some(session)
    }

    /// 핑 하나의 창을 기록에 남긴다 (사람 쪽 손님만, 0048의 8).
    fn record_latency(&self, session: u64, window: Window) {
        let Some(client) = self
            .lock()
            .open
            .get(&session)
            .and_then(|open| open.client.clone())
        else {
            return;
        };
        if !crate::arm::human_side(client.kind) {
            return;
        }
        let ms = |d: Duration| round(d.as_secs_f64() * 1e3, 1e-3);
        self.record(|log_ns| Entry::Latency {
            log_ns,
            session,
            client,
            rtt_ms: window.rtt.map(ms),
            enables: window.enables,
            enable_gap_ms: window.enable_gap.map(ms),
        });
    }

    fn closing(&self) -> bool {
        self.lock().closing
    }

    fn open_count(&self) -> usize {
        self.lock().open.len()
    }

    /// 연결이 끝났다: 세션을 지우고, 인사한 손님이면 동작 층에 알린다.
    fn forget(&self, session: u64) {
        let (client, closing) = {
            let mut sessions = self.lock();
            let closing = sessions.closing;
            (
                sessions.open.remove(&session).and_then(|gone| gone.client),
                closing,
            )
        };
        self.update_rate();
        if let Some(client) = client {
            log(&format!(
                "연결 {session} 끊김: {} ({})",
                client.name,
                kind_name(client.kind)
            ));
            if !closing {
                self.tell_gone(session);
            }
        }
    }

    /// 동작 층에 끊긴 연결을 알린다. 이 알림은 버리지 않는다: 줄이 차면 들여다보며 다시 넣는다.
    fn tell_gone(&self, session: u64) {
        match self.inbound.try_send(Inbound::Gone(session)) {
            Ok(()) | Err(TrySendError::Disconnected(_)) => {}
            Err(TrySendError::Full(message)) => {
                let inbound = self.inbound.clone();
                tokio::spawn(async move {
                    let mut message = message;
                    loop {
                        tokio::time::sleep(POLL).await;
                        match inbound.try_send(message) {
                            Ok(()) | Err(TrySendError::Disconnected(_)) => return,
                            Err(TrySendError::Full(back)) => message = back,
                        }
                    }
                });
            }
        }
    }

    /// 그 세션에 보낸다. 줄이 넘치면 그 연결을 끊는다 (답과 이벤트는 버리지 않는다).
    fn push(&self, session: u64, out: Out) {
        let sessions = self.lock();
        let Some(open) = sessions.open.get(&session) else {
            return;
        };
        let Some(outbox) = &open.outbox else {
            return;
        };
        if let Err(tmpsc::error::TrySendError::Full(_)) = outbox.try_send(out) {
            open.closing.send_replace(Some(Closing::Now(
                1008,
                short("보낼 줄이 넘쳤다 (받는 쪽이 느리다)"),
            )));
            drop(sessions);
            log(&format!(
                "연결 {session}: 보낼 줄({OUTBOX}개)이 넘쳐 끊었다"
            ));
        }
    }

    fn answer(&self, session: u64, id: Option<u64>, answer: Reply) {
        if let Some(id) = id {
            let t_ms = self.clock();
            self.record(|log_ns| Entry::Replied {
                log_ns,
                session,
                id,
                reply: answer.clone(),
            });
            self.push(
                session,
                Out::Reply {
                    t_ms,
                    id,
                    reply: answer,
                },
            );
        }
    }

    /// 이 세션을 바로 닫는다.
    fn kill(&self, session: u64, code: u16, reason: &str) {
        if let Some(open) = self.lock().open.get(&session) {
            open.closing
                .send_replace(Some(Closing::Now(code, short(reason))));
        }
    }

    /// 앞서 넣은 답을 보낸 뒤 닫는다.
    fn close_after(&self, session: u64, code: u16, reason: &str) {
        let sessions = self.lock();
        if let Some(open) = sessions.open.get(&session)
            && let Some(outbox) = &open.outbox
            && outbox.try_send(Out::Close(code, short(reason))).is_err()
        {
            open.closing
                .send_replace(Some(Closing::Now(code, short(reason))));
        }
    }

    /// 손님이 보낸 글 하나.
    fn receive(&self, session: u64, peer: SocketAddr, text: &str) {
        self.record(|log_ns| Entry::Received {
            log_ns,
            session,
            text: text.to_owned(),
        });
        let envelope: Envelope<ToController> = match serde_json::from_str(text) {
            Ok(envelope) => envelope,
            Err(error) => {
                let id = serde_json::from_str::<serde_json::Value>(text)
                    .ok()
                    .and_then(|value| value.get("id").and_then(serde_json::Value::as_u64));
                match id {
                    Some(id) => self.answer(
                        session,
                        Some(id),
                        reply(
                            ReplyCode::BadValue,
                            format!("메시지를 읽지 못했다: {error}"),
                        ),
                    ),
                    None => {
                        log(&format!(
                            "연결 {session}: 번호 없는 메시지를 읽지 못해 끊었다: {error}"
                        ));
                        self.kill(session, 1007, "메시지를 읽지 못했다");
                    }
                }
                return;
            }
        };
        let id = envelope.id;
        let Some((client, probe)) = self
            .lock()
            .open
            .get(&session)
            .map(|open| (open.client.clone(), Arc::clone(&open.probe)))
        else {
            return;
        };
        if let ToController::Enable(Enable { held }) = &envelope.msg {
            lock_probe(&probe).enable(*held, Instant::now());
        }
        match (client, envelope.msg) {
            (None, ToController::Hello(hello)) => self.hello(session, peer, id, hello),
            (None, _) => self.answer(
                session,
                id,
                reply(ReplyCode::BadState, "먼저 인사한다 (hello)"),
            ),
            (Some(_), ToController::Hello(_)) => {
                self.answer(session, id, reply(ReplyCode::BadState, "이미 인사했다"));
            }
            (Some(_), ToController::Subscribe(Subscribe { state_hz })) => {
                self.subscribe(session, id, state_hz);
            }
            // 실행 루프를 거치지 않고 바로 답한다: 답의 봉투 시각이 컨트롤러 시계다
            (Some(_), ToController::Ping) => self.answer(
                session,
                id,
                Reply {
                    code: ReplyCode::Ok,
                    detail: None,
                    result: None,
                },
            ),
            // 로봇 모델은 서비스가 뜰 때 정해져 바뀌지 않는다: 실행 루프를 거치지 않고 답한다
            (Some(_), ToController::RobotModel) => self.answer(
                session,
                id,
                Reply {
                    code: ReplyCode::Ok,
                    detail: None,
                    result: Some(Box::new(Answer::RobotModel {
                        model: self.info.robot_model.clone(),
                    })),
                },
            ),
            (Some(client), command) => {
                let request = Request {
                    client,
                    id,
                    command,
                };
                match self.inbound.try_send(Inbound::Command(Box::new(request))) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => self.answer(
                        session,
                        id,
                        reply(
                            ReplyCode::Failed,
                            "컨트롤러가 명령을 받지 못했다 (줄이 찼다)",
                        ),
                    ),
                    Err(TrySendError::Disconnected(_)) => self.answer(
                        session,
                        id,
                        reply(ReplyCode::Failed, "컨트롤러가 끝나는 중이다"),
                    ),
                }
            }
        }
    }

    /// 인사: 판, 손님 종류, 인증을 보고 로봇 정보를 답한다. 받지 않으면 까닭을 답하고 닫는다.
    fn hello(&self, session: u64, peer: SocketAddr, id: Option<u64>, hello: Hello) {
        let refusal = if !compatible(&hello.api_version, API_VERSION) {
            Some(format!(
                "API 판이 맞지 않는다: 손님 {}, 컨트롤러 {API_VERSION}",
                hello.api_version
            ))
        } else if matches!(hello.client, ClientKind::Gamepad | ClientKind::Script) {
            Some(format!(
                "{}는 컨트롤러 안의 손님이라 API로 붙지 않는다",
                kind_name(hello.client)
            ))
        } else {
            admit(&hello, peer).err()
        };
        self.record_session(
            session,
            SessionChange::Hello {
                client: hello.client,
                name: hello.name.clone(),
                api_version: hello.api_version.clone(),
                refused: refusal.clone(),
            },
        );
        if let Some(why) = refusal {
            log(&format!(
                "연결 {session} ({peer}, {}): 받지 않았다: {why}",
                hello.name
            ));
            self.answer(session, id, reply(ReplyCode::BadValue, why.clone()));
            self.close_after(session, 1008, &why);
            return;
        }
        let client = Client {
            kind: hello.client,
            name: hello.name,
            session: Some(session),
        };
        log(&format!(
            "연결 {session}: {} ({}, {peer})",
            client.name,
            kind_name(client.kind)
        ));
        if let Some(open) = self.lock().open.get_mut(&session) {
            open.client = Some(client);
        }
        let info = &self.info;
        let welcome = Reply {
            code: ReplyCode::Ok,
            detail: None,
            result: Some(Box::new(Answer::Welcome {
                api_version: API_VERSION.to_owned(),
                session,
                robot: info.robot.clone(),
                tool: info.tool.clone(),
                controller: info.controller.clone(),
                backend: info.backend,
                kinematics_hash: info.kinematics_hash.clone(),
                collision_hash: info.collision_hash.clone(),
                installation_hash: info.installation_hash.clone(),
                calibration_hash: info.calibration_hash.clone(),
                base: info.base.clone(),
                poses: info.poses.clone(),
                limits: Box::new(info.limits.clone()),
                geometry: Box::new(info.geometry.clone()),
                cameras: info.cameras.clone(),
            })),
        };
        self.answer(session, id, welcome);
    }

    /// 받을 상태의 주기를 고른다.
    fn subscribe(&self, session: u64, id: Option<u64>, state_hz: f64) {
        if !(state_hz.is_finite() && state_hz >= 0.0) {
            self.answer(
                session,
                id,
                reply(
                    ReplyCode::BadValue,
                    format!("상태의 주기는 0 이상의 수다 [Hz]: {state_hz}"),
                ),
            );
            return;
        }
        let hz = state_hz.min(1.0 / self.info.period);
        if let Some(open) = self.lock().open.get(&session) {
            open.rate.store(hz.to_bits(), Ordering::Relaxed);
        }
        self.update_rate();
        self.answer(
            session,
            id,
            Reply {
                code: ReplyCode::Ok,
                detail: None,
                result: None,
            },
        );
    }

    /// 실행 루프가 상태를 넣을 간격 [박자]: 가장 빠른 손님의 주기보다 자주 넣는다.
    fn update_rate(&self) {
        let fastest = self
            .lock()
            .open
            .values()
            .map(|open| f64::from_bits(open.rate.load(Ordering::Relaxed)))
            .fold(0.0, f64::max);
        let every = if fastest > 0.0 {
            // 줄이므로 넣는 주기는 고른 주기 이상이다
            let ticks = (1.0 / (self.info.period * fastest)).floor().max(1.0);
            ticks.min(f64::from(u32::MAX)) as u32
        } else {
            0
        };
        self.shared.state_every.store(every, Ordering::Relaxed);
    }

    /// 실행 루프의 보고를 연결들에 나눈다.
    fn route(&self, report: Report) {
        let Report {
            t_ms,
            replies,
            events,
            notes,
        } = report;
        let log_ns = t_ms.saturating_mul(1_000_000);
        for (session, id, answer) in replies {
            if let Some(records) = &self.records {
                records.put(Entry::Replied {
                    log_ns,
                    session,
                    id,
                    reply: answer.clone(),
                });
            }
            self.push(
                session,
                Out::Reply {
                    t_ms,
                    id,
                    reply: answer,
                },
            );
        }
        if !events.is_empty() {
            let listeners: Vec<u64> = self
                .lock()
                .open
                .iter()
                .filter(|(_, open)| open.client.is_some())
                .map(|(session, _)| *session)
                .collect();
            for event in events {
                if let Some(records) = &self.records {
                    records.put(Entry::Event {
                        log_ns,
                        event: event.clone(),
                    });
                }
                for session in &listeners {
                    self.push(
                        *session,
                        Out::Event {
                            t_ms,
                            event: event.clone(),
                        },
                    );
                }
            }
        }
        for note in notes {
            log(&note);
            if let Some(records) = &self.records {
                records.put(Entry::Note { log_ns, text: note });
            }
        }
    }

    /// 새 상태를 만들어 모든 연결이 같이 쓰게 둔다.
    fn publish(&self, sample: Sample) {
        let state = state_of(&sample.view, &self.info, self.upkeep.as_deref());
        match serde_json::to_string(&state) {
            Ok(body) => {
                self.states.send_replace(Some(Arc::new(StateFrame {
                    t_ms: sample.t_ms,
                    body,
                })));
            }
            Err(error) => log(&format!("상태를 JSON으로 쓰지 못했다: {error}")),
        }
    }

    /// 모든 연결을 바로 닫는다.
    fn kill_all(&self, reason: &str) {
        for open in self.lock().open.values() {
            open.closing
                .send_replace(Some(Closing::Now(1011, short(reason))));
        }
    }

    /// 서비스를 끝낸다: 새 연결을 받지 않고, 연결마다 남은 것을 보낸 뒤 닫는다.
    fn shut_down(&self) {
        let mut sessions = self.lock();
        sessions.closing = true;
        for open in sessions.open.values_mut() {
            open.closing
                .send_replace(Some(Closing::AfterQueue(1001, short("서비스를 멈춘다"))));
        }
    }
}

/// 실행 루프의 줄을 [`POLL`]마다 들여다본다. 실행 루프가 끝나 보고 줄이 닫히면 연결들을 닫고 서버를 세운다.
async fn bridge(
    hub: Arc<Hub>,
    reports: Receiver<Report>,
    samples: Receiver<Sample>,
    done: watch::Sender<bool>,
) {
    let mut tick = tokio::time::interval(POLL);
    tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut lost_seen = 0;
    loop {
        tick.tick().await;
        let mut ended = false;
        loop {
            match reports.try_recv() {
                Ok(report) => hub.route(report),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    ended = true;
                    break;
                }
            }
        }
        let lost = hub.shared.lost_reports.load(Ordering::Relaxed);
        if lost > lost_seen {
            lost_seen = lost;
            let text =
                "실행 루프가 답이나 이벤트를 넣지 못했다 (API 스레드가 밀렸다): 모든 연결을 끊는다";
            log(text);
            hub.record(|log_ns| Entry::Note {
                log_ns,
                text: text.to_owned(),
            });
            hub.kill_all("답이나 이벤트를 잃었다");
        }
        let mut latest = None;
        while let Ok(sample) = samples.try_recv() {
            latest = Some(sample);
        }
        if let Some(sample) = latest {
            hub.publish(sample);
        }
        if ended {
            break;
        }
    }
    hub.shut_down();
    let deadline = Instant::now() + CLOSE_WAIT;
    while hub.open_count() > 0 && Instant::now() < deadline {
        tokio::time::sleep(POLL * 5).await;
    }
    done.send_replace(true);
}

async fn upgrade(
    ws: WebSocketUpgrade,
    ConnectInfo(peer): ConnectInfo<Peer>,
    headers: HeaderMap,
    Extract(hub): Extract<Arc<Hub>>,
) -> Response {
    if hub.closing() {
        return (StatusCode::SERVICE_UNAVAILABLE, "서비스를 멈추는 중이다").into_response();
    }
    // [::]로 들으면 IPv4 손님은 ::ffff:a.b.c.d로 온다: 로그와 기록에는 IPv4 꼴로 남긴다
    let address = SocketAddr::new(peer.address.ip().to_canonical(), peer.address.port());
    let text = |name| headers.get(name).and_then(|value| value.to_str().ok());
    if let Err(why) = origin_allowed(
        text(header::ORIGIN),
        text(header::HOST),
        peer.secure,
        &hub.local_name,
    ) {
        log(&format!("{address}의 웹소켓을 받지 않았다: {why}"));
        return (StatusCode::FORBIDDEN, why).into_response();
    }
    let peer = address;
    ws.max_message_size(MAX_MESSAGE)
        .on_upgrade(move |socket| connection(socket, peer, hub))
}

/// 연결 하나: 받는 일은 이 작업이, 보내는 일은 [`write`] 작업이 한다.
async fn connection(socket: WebSocket, peer: SocketAddr, hub: Arc<Hub>) {
    let (sink, mut stream) = socket.split();
    let (outbox, outbox_rx) = tmpsc::channel(OUTBOX);
    let (closing, mut closed) = watch::channel(None);
    let rate = Arc::new(AtomicU64::new(0f64.to_bits()));
    let probe = Arc::new(Mutex::new(Probe::default()));
    let Some(session) = hub.open(
        outbox,
        closing.clone(),
        Arc::clone(&rate),
        Arc::clone(&probe),
    ) else {
        return;
    };
    hub.record_session(session, SessionChange::Opened { peer });
    let pings = Pings {
        every: hub.info.liveness / PINGS_PER_LIVENESS,
        probe: Arc::clone(&probe),
        hub: Arc::clone(&hub),
        session,
    };
    let writer = tokio::spawn(write(
        sink,
        outbox_rx,
        hub.states.subscribe(),
        rate,
        closing.subscribe(),
        hub.info.period,
        pings,
    ));
    let liveness = hub.info.liveness;
    // 손님 쪽에서 끝난 까닭 (컨트롤러가 닫았으면 그 까닭을 쓴다)
    let mut ended = String::new();
    loop {
        let next = tokio::select! {
            next = tokio::time::timeout(liveness, stream.next()) => next,
            changed = closed.changed() => {
                if changed.is_err() || matches!(*closed.borrow_and_update(), Some(Closing::Now(..))) {
                    break;
                }
                continue;
            }
        };
        match next {
            Err(_) => {
                log(&format!(
                    "연결 {session}: {:.1} s 동안 아무것도 오지 않아 끊었다",
                    liveness.as_secs_f64()
                ));
                closing.send_replace(Some(Closing::Now(1001, short("답이 없다"))));
                break;
            }
            Ok(None) => {
                "연결이 끊겼다".clone_into(&mut ended);
                break;
            }
            Ok(Some(Err(error))) => {
                ended = format!("연결 오류: {error}");
                break;
            }
            Ok(Some(Ok(Message::Close(frame)))) => {
                ended = match frame {
                    Some(frame) => format!("손님이 닫았다 ({} {})", frame.code, frame.reason),
                    None => "손님이 닫았다".to_owned(),
                };
                break;
            }
            Ok(Some(Ok(Message::Text(text)))) => hub.receive(session, peer, text.as_str()),
            Ok(Some(Ok(Message::Binary(_)))) => {
                hub.close_after(session, 1003, "글(JSON) 메시지만 받는다");
            }
            Ok(Some(Ok(Message::Pong(payload)))) => {
                lock_probe(&probe).pong(&payload, Instant::now());
            }
            Ok(Some(Ok(Message::Ping(_)))) => {}
        }
    }
    let reason = match &*closed.borrow() {
        Some(Closing::Now(code, why) | Closing::AfterQueue(code, why)) => {
            format!("컨트롤러가 닫았다 ({code} {why})")
        }
        None => ended,
    };
    hub.record_session(session, SessionChange::Closed { reason });
    // 아직 닫기 요청이 없으면 보내는 쪽도 바로 끝낸다
    closing.send_if_modified(|request| {
        if request.is_none() {
            *request = Some(Closing::Now(1000, String::new()));
            true
        } else {
            false
        }
    });
    hub.forget(session);
    let _ = tokio::time::timeout(CLOSE_WAIT, writer).await;
}

type Sink = SplitSink<WebSocket, Message>;

async fn close_with(sink: &mut Sink, code: u16, reason: String) {
    let _ = sink
        .send(Message::Close(Some(CloseFrame {
            code,
            reason: reason.into(),
        })))
        .await;
}

/// 보낼 것 하나를 봉투에 넣어 보낸다. 닫기면 닫고 `false`.
async fn send_out(sink: &mut Sink, out: Out, seq: &mut u64) -> bool {
    let (id, t, msg) = match out {
        Out::Reply { t_ms, id, reply } => (Some(id), t_ms, FromController::Reply(reply)),
        Out::Event { t_ms, event } => (None, t_ms, FromController::Event(event)),
        Out::Close(code, reason) => {
            close_with(sink, code, reason).await;
            return false;
        }
    };
    let Ok(text) = serde_json::to_string(&Envelope {
        id,
        seq: *seq,
        t,
        msg,
    }) else {
        return true;
    };
    *seq += 1;
    sink.send(Message::Text(text.into())).await.is_ok()
}

/// 상태 봉투: 같이 쓰는 본문에 이 연결의 차례 번호를 붙인다.
fn state_text(frame: &StateFrame, seq: u64) -> String {
    format!(
        "{{\"seq\":{seq},\"t\":{},\"type\":\"state\",\"body\":{}}}",
        frame.t_ms, frame.body
    )
}

/// 핑: 간격, 왕복 시간을 재는 곳, 창마다 기록할 곳.
struct Pings {
    every: Duration,
    probe: Arc<Mutex<Probe>>,
    hub: Arc<Hub>,
    session: u64,
}

/// 보내는 작업: 답과 이벤트를 차례대로, 상태는 고른 주기로 가장 새것을, 핑은 `pings.every`마다 보낸다. 핑에는
/// 번호를 실어 답(퐁)으로 왕복 시간을 재고, 보낼 때마다 지난 창을 기록에 남긴다 ([`Probe`]).
async fn write(
    mut sink: Sink,
    mut outbox: tmpsc::Receiver<Out>,
    mut states: watch::Receiver<Option<Arc<StateFrame>>>,
    rate: Arc<AtomicU64>,
    mut closing: watch::Receiver<Option<Closing>>,
    period: f64,
    pings: Pings,
) {
    let mut seq = 0u64;
    let mut ping = tokio::time::interval(pings.every);
    ping.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut ping_number = 0u64;
    let mut last_state: Option<Instant> = None;
    let mut states_open = true;
    let mut closing_open = true;
    loop {
        tokio::select! {
            biased;
            changed = closing.changed(), if closing_open => {
                if changed.is_err() {
                    closing_open = false;
                    continue;
                }
                let request = closing.borrow_and_update().clone();
                match request {
                    Some(Closing::Now(code, reason)) => {
                        close_with(&mut sink, code, reason).await;
                        return;
                    }
                    Some(Closing::AfterQueue(code, reason)) => {
                        while let Ok(out) = outbox.try_recv() {
                            if !send_out(&mut sink, out, &mut seq).await {
                                return;
                            }
                        }
                        close_with(&mut sink, code, reason).await;
                        return;
                    }
                    None => {}
                }
            }
            out = outbox.recv() => match out {
                Some(out) => {
                    if !send_out(&mut sink, out, &mut seq).await {
                        return;
                    }
                }
                None => return,
            },
            changed = states.changed(), if states_open => {
                if changed.is_err() {
                    states_open = false;
                    continue;
                }
                let hz = f64::from_bits(rate.load(Ordering::Relaxed));
                // 실행 루프는 가장 빠른 손님의 주기로 넣는다: 한 박자 일찍 온 것도 받는다
                let due = hz > 0.0
                    && last_state.is_none_or(|t| t.elapsed().as_secs_f64() + period >= 1.0 / hz);
                if !due {
                    continue;
                }
                let frame = states.borrow_and_update().clone();
                if let Some(frame) = frame {
                    let text = state_text(&frame, seq);
                    seq += 1;
                    if sink.send(Message::Text(text.into())).await.is_err() {
                        return;
                    }
                    last_state = Some(Instant::now());
                }
            }
            _ = ping.tick() => {
                ping_number += 1;
                let window = lock_probe(&pings.probe).turn(ping_number, Instant::now());
                if let Some(window) = window {
                    pings.hub.record_latency(pings.session, window);
                }
                let payload = Bytes::copy_from_slice(&ping_number.to_be_bytes());
                if sink.send(Message::Ping(payload)).await.is_err() {
                    return;
                }
            }
        }
    }
}

// ===== 상태 =====

fn round(value: f64, step: f64) -> f64 {
    (value / step).round() * step
}

fn pose_of(pose: &Pose) -> ApiPose {
    ApiPose {
        xyz_mm: pose.position.map(|v| round(v * 1e3, 1e-3)),
        quat_xyzw: quaternion(&pose.rotation).map(|v| round(v, 1e-7)),
    }
}

fn jog_of(status: &JogStatus) -> ApiJog {
    ApiJog {
        kind: match status.kind {
            jog::Kind::Joint => JogKind::Joint,
            jog::Kind::Cartesian => JogKind::Cartesian,
        },
        frame: match status.frame {
            jog::Frame::Base => JogFrame::Base,
            jog::Frame::Tool => JogFrame::Tool,
        },
        mode: match status.mode {
            jog::JogMode::Move => JogMode::Move,
            jog::JogMode::Step => JogMode::Step,
        },
        speed: match status.speed {
            jog::Speed::Slow => JogSpeed::Slow,
            jog::Speed::Normal => JogSpeed::Normal,
            jog::Speed::Fast => JogSpeed::Fast,
        },
        step: match status.step {
            jog::StepSize::Small => StepSize::Small,
            jog::StepSize::Medium => StepSize::Medium,
            jog::StepSize::Large => StepSize::Large,
        },
        input: None,
        note: None,
        near: None,
        tool_axes: None,
    }
}

/// 직교 조그의 쪽(오른쪽, 멀리, 위)을 API로: 단위 벡터라 소수 넷째 자리까지.
pub fn axes_of(axes: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    axes.map(|axis| axis.map(|v| round(v, 1e-4) + 0.0))
}

/// 날 값 → API의 상태: 각은 °, 길이는 mm, 끝점과 링크 자리는 여섯 관절을 다 읽었을 때 정기구학으로 낸다. 기록
/// 칸과 살필 것은 `upkeep`에서 읽는다 (없으면 기록을 남기지 않는 서버다).
fn state_of(view: &View, info: &Info, upkeep: Option<&Upkeep>) -> State {
    let (records, notices) = upkeep.map_or_else(
        || {
            (
                RecordsStatus {
                    recording: false,
                    note: Some("기록을 남기지 않는다".to_owned()),
                    folder: None,
                    free_gb: None,
                    clock_synced: None,
                    upload: None,
                },
                Vec::new(),
            )
        },
        Upkeep::snapshot,
    );
    let degrees = |v: f64| round(v.to_degrees(), 1e-4);
    let q_deg = view.q.map(|v| v.is_finite().then(|| degrees(v)));
    let target_deg = (view.torque_on && view.targets.iter().all(|v| v.is_finite()))
        .then(|| view.targets.map(degrees));
    let percent = |load: i32| f64::from(load) / 10.0;
    // 온도는 판단 값(가운데 값)을 낸다: 읽은 값은 한두 번씩 튄다 (0032의 온도)
    let judged = |id: u8| {
        view.temperatures
            .iter()
            .find(|(known, _)| *known == id)
            .map(|&(_, temperature)| temperature)
    };
    let mut load_percent = [None; 6];
    let mut temp_c = [None; 6];
    let mut voltage_v = [None; 6];
    let mut servo_errors = [None; 6];
    let mut gripper_servo = None;
    for (id, snapshot) in &view.servos {
        match usize::from(*id) {
            k @ 1..=6 => {
                load_percent[k - 1] = Some(percent(snapshot.load));
                temp_c[k - 1] = judged(*id);
                voltage_v[k - 1] = Some(f64::from(snapshot.voltage) / 10.0);
                servo_errors[k - 1] = Some(snapshot.status.0);
            }
            _ if GRIPPER_IDS.contains(id) => gripper_servo = Some((*id, snapshot)),
            _ => {}
        }
    }
    let known = view.q.iter().all(|v| v.is_finite());
    let kinematics = &info.kinematics;
    let tool = known.then(|| kinematics.tool_pose(&view.q));
    State {
        phase: view.phase,
        safety: view.safety,
        motion: view.motion,
        mode: view.mode,
        control: view.control.clone(),
        enable: view.enable.clone(),
        speed_percent: round(view.speed * 100.0, 1e-3),
        running: view.running,
        queued: u32::try_from(view.queued).unwrap_or(u32::MAX),
        q_deg,
        target_deg,
        load_percent,
        temp_c,
        voltage_v,
        servo_errors,
        heat: Heat {
            state: match view.heat {
                Level::Normal => HeatState::Normal,
                Level::Warn => HeatState::Warn,
                Level::Rest => HeatState::Rest,
            },
            hottest: view.hottest.and_then(joint_number),
        },
        tcp: tool.as_ref().map(pose_of),
        links: known.then(|| kinematics.link_frames(&view.q).map(|frame| pose_of(&frame))),
        flange: known.then(|| pose_of(&kinematics.forward(&view.q))),
        gripper: view.gripper.as_ref().map(|gripper| GripperState {
            width_mm: round(gripper.width, 1e-3),
            target_mm: round(gripper.target, 1e-3),
            grip: gripper.grip,
            load_percent: gripper_servo.map(|(_, s)| percent(s.load)),
            temp_c: gripper_servo.and_then(|(id, _)| judged(id)),
            held: gripper.held.as_ref().map(|held| HeldGrip {
                outward: held.outward,
                width_mm: round(held.width_mm, 1e-3),
            }),
        }),
        jog: ApiJog {
            input: view.jog_input,
            // 조그가 섰거나 받지 않은 까닭 (까닭 카드와 같은 글)
            note: view
                .reason
                .as_ref()
                .filter(|reason| matches!(reason.kind, ReasonKind::JogStopped | ReasonKind::Seated))
                .map(|reason| reason.detail.clone()),
            near: view.jog_near.as_ref().map(|near| ApiNear {
                part: near.part.clone(),
                other: near.other.clone(),
                distance_mm: round(f64::from(near.distance), 0.1),
                scale: round(near.scale, 0.01),
                points_mm: near
                    .points
                    .map(|points| points.map(|p| p.map(|v| round(f64::from(v), 0.1) + 0.0))),
            }),
            tool_axes: tool
                .as_ref()
                .map(|pose| axes_of(jog::tool_axes(&pose.rotation))),
            ..jog_of(&view.jog)
        },
        tool: view.tool.clone(),
        reason: view.reason.clone(),
        kinematics_hash: info.kinematics_hash.clone(),
        records,
        notices,
        lock: view.lock.clone(),
        payload: view.payload.clone(),
    }
}

#[cfg(test)]
mod tests {
    use std::net::TcpListener;
    use std::sync::atomic::AtomicBool;
    use std::thread::{self, JoinHandle};

    use horibot_api::{Mode, Motion, Phase, Reason, Safety, SetMode};
    use horibot_client::{Error as ClientError, Robot};
    use horibot_servo::feetech::registers::Fault;
    use tokio_tungstenite::tungstenite::Message as WsMessage;

    use super::*;
    use crate::joints::Snapshot;

    /// 시험에서 끊긴 것으로 보는 시간 (줄여 둔다)
    const QUIET: Duration = Duration::from_millis(400);
    /// 시험에서 하나를 기다리는 상한
    const WAIT: Duration = Duration::from_secs(5);

    type Socket = tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >;

    #[test]
    fn listening_everywhere_is_reached_by_the_announced_name() {
        let named = format!("ws://{}.local:5700/api", record::hostname());
        assert_eq!(reach_url("[::]:5700".parse().unwrap()), named);
        assert_eq!(reach_url("0.0.0.0:5700".parse().unwrap()), named);
        assert_eq!(
            reach_url("127.0.0.1:5700".parse().unwrap()),
            "ws://127.0.0.1:5700/api"
        );
    }

    /// 지금 팔과 같은 꼴의 기구학
    fn kinematics() -> Kinematics {
        let mm = |x: f64, y: f64, z: f64| [x * 1e-3, y * 1e-3, z * 1e-3];
        let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        Kinematics::new(
            [
                mm(0.0, 0.0, 0.0),
                mm(0.0, 0.0, 160.0),
                mm(0.0, 0.0, 220.0),
                mm(0.0, 0.0, 180.0),
                mm(0.0, 63.0, 0.0),
                mm(0.0, 0.0, 63.0),
            ],
            [z, y, y, y, z, y],
            [x, y, z],
            mm(0.0, 50.0, 0.0),
        )
        .unwrap()
    }

    fn info() -> Info {
        let kinematics = kinematics();
        let geometry = Geometry {
            joint_axes: kinematics.axes(),
            // 책상 앞(+x)에 서서 벽 쪽(-x)을 본다 (설치 설정의 처음 값)
            jog_base_axes: axes_of(jog::base_axes(std::f64::consts::PI)),
            planes: vec![horibot_api::SafetyPlane {
                name: "책상".to_owned(),
                normal: [0.0, 0.0, 1.0],
                offset_mm: 0.0,
            }],
        };
        Info {
            robot: "horibot".to_owned(),
            tool: "평행 그리퍼".to_owned(),
            controller: "시험".to_owned(),
            backend: Backend::Sim,
            kinematics_hash: kinematics.fingerprint(),
            kinematics,
            collision_hash: "c0111510".to_owned(),
            installation_hash: "1a2b3c4d".to_owned(),
            calibration_hash: "none".to_owned(),
            base: ApiPose {
                xyz_mm: [100.0, 0.0, 0.0],
                quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            poses: vec!["home".to_owned(), "rest".to_owned()],
            robot_model: serde_json::Map::from_iter([(
                "kinematics_hash".to_owned(),
                serde_json::Value::String("4a1fd094".to_owned()),
            )]),
            limits: crate::service::limits(
                &crate::settings::Settings::parse(&format!(
                    "{}{}",
                    crate::settings::TEST_J3,
                    crate::settings::TEST_GRIPPER
                ))
                .unwrap(),
            ),
            geometry,
            cameras: vec![horibot_api::CameraInfo {
                name: "손목".to_owned(),
                kind: horibot_api::CameraKind::Wrist,
                host: "hori2".to_owned(),
                url: None,
            }],
            period: 0.01,
            liveness: QUIET,
        }
    }

    /// 서버를 스레드에 띄운다: (실행 루프 쪽 끝, 웹소켓 주소, 서버 스레드).
    fn start() -> (LoopSide, String, JoinHandle<Result<(), String>>) {
        start_with(None)
    }

    fn start_with(records: Option<Records>) -> (LoopSide, String, JoinHandle<Result<(), String>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let (loop_side, api_side) = link();
        let server = thread::spawn(move || {
            run(
                listener,
                info(),
                api_side,
                records,
                None,
                None,
                tls::Setup::Off,
            )
        });
        (loop_side, url(address), server)
    }

    /// 화면 파일 하나를 받는다: (상태 줄, 머리글(이름은 소문자), 몸).
    fn fetch(
        address: SocketAddr,
        path: &str,
        gzip: bool,
    ) -> (String, Vec<(String, String)>, Vec<u8>) {
        use std::io::{Read, Write};
        let mut stream = std::net::TcpStream::connect(address).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let accept = if gzip {
            "Accept-Encoding: gzip\r\n"
        } else {
            ""
        };
        write!(
            stream,
            "GET {path} HTTP/1.1\r\nHost: localhost\r\n{accept}Connection: close\r\n\r\n"
        )
        .unwrap();
        let mut raw = Vec::new();
        stream.read_to_end(&mut raw).unwrap();
        let split = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        let head = String::from_utf8_lossy(&raw[..split]).to_string();
        let mut lines = head.lines();
        let status = lines.next().unwrap().to_owned();
        let headers = lines
            .filter_map(|line| line.split_once(':'))
            .map(|(name, value)| (name.trim().to_ascii_lowercase(), value.trim().to_owned()))
            .collect();
        (status, headers, raw[split + 4..].to_vec())
    }

    fn header<'a>(headers: &'a [(String, String)], name: &str) -> Option<&'a str> {
        headers
            .iter()
            .find(|(key, _)| key == name)
            .map(|(_, value)| value.as_str())
    }

    #[test]
    fn hashed_files_live_long_and_the_rest_are_checked_each_time() {
        assert!(long_lived("/assets/index-BIa6rD9l.js"));
        assert!(long_lived("/model/j3-1a2b3c4d.glb"));
        assert!(!long_lived("/model/manifest.json"));
        assert!(!long_lived("/index.html"));
        assert!(!long_lived("/"));
    }

    #[test]
    fn serves_the_pendant_files_beside_the_api() {
        let dir =
            std::env::temp_dir().join(format!("horibot-pendant-files-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("assets")).unwrap();
        let page = "<!doctype html><title>펜던트</title>";
        std::fs::write(dir.join("index.html"), page).unwrap();
        std::fs::write(dir.join("index.html.gz"), b"gzip").unwrap();
        std::fs::write(dir.join("assets/index-abc123.js"), "1").unwrap();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let (loop_side, api_side) = link();
        let files = dir.clone();
        let server = thread::spawn(move || {
            run(
                listener,
                info(),
                api_side,
                None,
                None,
                Some(files),
                tls::Setup::Off,
            )
        });

        let (status, headers, body) = fetch(address, "/", false);
        assert!(status.contains(" 200 "), "{status}");
        assert_eq!(header(&headers, "cache-control"), Some("no-cache"));
        assert!(
            header(&headers, "content-type")
                .unwrap()
                .starts_with("text/html")
        );
        assert_eq!(body, page.as_bytes());
        // 받는 쪽이 gzip을 받으면 미리 눌러 둔 파일을 낸다
        let (_, headers, body) = fetch(address, "/", true);
        assert_eq!(header(&headers, "content-encoding"), Some("gzip"));
        assert_eq!(body, b"gzip");
        let (status, headers, _) = fetch(address, "/assets/index-abc123.js", false);
        assert!(status.contains(" 200 "), "{status}");
        assert_eq!(
            header(&headers, "cache-control"),
            Some("public, max-age=31536000, immutable")
        );
        let (status, headers, _) = fetch(address, "/assets/nothing.js", false);
        assert!(status.contains(" 404 "), "{status}");
        assert_eq!(header(&headers, "cache-control"), None);

        drop(loop_side);
        server.join().unwrap().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn browsers_get_in_only_from_this_servers_own_screen() {
        let check =
            |origin, host, secure| origin_allowed(Some(origin), Some(host), secure, "hori1");
        // TLS: 브라우저가 인증서로 확인한 이름이면 된다 (기본 포트는 적지 않아도 같다)
        for (origin, host) in [
            ("https://hori1.home.example.test", "hori1.home.example.test"),
            (
                "https://hori1.home.example.test:443",
                "hori1.home.example.test",
            ),
            ("https://a.example.test:8443", "a.example.test:8443"),
        ] {
            assert_eq!(check(origin, host, true), Ok(()), "{origin}");
        }
        // 평문: 이 컴퓨터의 .local, IP 주소, localhost (개발할 때의 Vite)
        for (origin, host) in [
            ("http://hori1.local:5700", "hori1.local:5700"),
            ("http://HORI1.local:5700", "hori1.local:5700"),
            ("http://192.0.2.7:5700", "192.0.2.7:5700"),
            ("http://[fe80::1]:5700", "[fe80::1]:5700"),
            ("http://localhost:5173", "localhost:5173"),
        ] {
            assert_eq!(check(origin, host, false), Ok(()), "{origin}");
        }
        // 출처가 없으면 브라우저가 아니다 (명령 줄 도구, 로봇 모듈)
        assert_eq!(origin_allowed(None, None, false, "hori1"), Ok(()));
        for (origin, host, secure, why) in [
            ("null", "hori1.local:5700", false, "null"),
            (
                "https://evil.example",
                "hori1.home.example.test",
                true,
                "주소",
            ),
            (
                "http://hori1.home.example.test",
                "hori1.home.example.test",
                true,
                "스킴",
            ),
            (
                "https://hori1.local:5700",
                "hori1.local:5700",
                false,
                "스킴",
            ),
            ("http://hori1.local:5701", "hori1.local:5700", false, "주소"),
            // DNS 재바인딩: 밖의 이름을 이 컴퓨터의 주소로 바꿔 같은 출처인 척한다
            (
                "http://rebind.example:5700",
                "rebind.example:5700",
                false,
                "평문",
            ),
            ("http://hori2.local:5700", "hori2.local:5700", false, "평문"),
            ("http//hori1.local", "hori1.local", false, "꼴"),
        ] {
            let error = check(origin, host, secure).unwrap_err();
            assert!(error.contains(why), "{origin}: {error}");
        }
        assert!(origin_allowed(Some("https://a.example.test"), None, true, "hori1").is_err());
    }

    /// 시험 인증서(localhost)의 파일과, 그것만 믿는 손님의 TLS 설정.
    fn test_certificate() -> (PathBuf, Arc<rustls::ClientConfig>) {
        let certified = rcgen::generate_simple_self_signed(vec!["localhost".to_owned()]).unwrap();
        let path = std::env::temp_dir().join(format!(
            "horibot-server-tls-{}-{:?}.pem",
            std::process::id(),
            thread::current().id()
        ));
        let pem = format!(
            "{}{}",
            certified.cert.pem(),
            certified.signing_key.serialize_pem()
        );
        std::fs::write(&path, pem).unwrap();
        let mut roots = rustls::RootCertStore::empty();
        roots.add(certified.cert.der().clone()).unwrap();
        let provider = Arc::new(rustls::crypto::aws_lc_rs::default_provider());
        let mut client = rustls::ClientConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .unwrap()
            .with_root_certificates(roots)
            .with_no_client_auth();
        // 브라우저처럼 HTTP/2를 먼저 청한다: 서버는 http/1.1만 둔다
        client.alpn_protocols = vec![b"h2".to_vec(), b"http/1.1".to_vec()];
        (path, Arc::new(client))
    }

    type SecureStream = tokio_rustls::client::TlsStream<tokio::net::TcpStream>;

    /// HTTPS로 붙는다 (이름은 localhost).
    async fn connect_tls(address: SocketAddr, client: &Arc<rustls::ClientConfig>) -> SecureStream {
        let tcp = tokio::net::TcpStream::connect(address).await.unwrap();
        let name = rustls::pki_types::ServerName::try_from("localhost").unwrap();
        tokio_rustls::TlsConnector::from(Arc::clone(client))
            .connect(name, tcp)
            .await
            .unwrap()
    }

    /// 웹소켓을 연다: 출처를 주면 브라우저처럼 붙인다. Host는 `url`의 이름이다.
    async fn open_socket<S>(
        stream: S,
        url: &str,
        origin: Option<&str>,
    ) -> Result<tokio_tungstenite::WebSocketStream<S>, u16>
    where
        S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
    {
        use tokio_tungstenite::tungstenite::client::IntoClientRequest;
        let mut request = url.into_client_request().unwrap();
        if let Some(origin) = origin {
            request
                .headers_mut()
                .insert(header::ORIGIN, origin.parse().unwrap());
        }
        match tokio_tungstenite::client_async(request, stream).await {
            Ok((socket, _)) => Ok(socket),
            Err(tokio_tungstenite::tungstenite::Error::Http(response)) => {
                Err(response.status().as_u16())
            }
            Err(other) => panic!("웹소켓이 열리거나 거절되어야 한다: {other}"),
        }
    }

    #[test]
    fn https_serves_the_screen_and_takes_browsers_from_its_own_pages() {
        let dir =
            std::env::temp_dir().join(format!("horibot-pendant-https-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let page = "<!doctype html><title>펜던트</title>";
        std::fs::write(dir.join("index.html"), page).unwrap();
        let (pem, client) = test_certificate();
        let plain = TcpListener::bind("127.0.0.1:0").unwrap();
        let plain_address = plain.local_addr().unwrap();
        let secure = TcpListener::bind("127.0.0.1:0").unwrap();
        let secure_address = secure.local_addr().unwrap();
        let (side, api_side) = link();
        let files = dir.clone();
        let path = pem.clone();
        let server = thread::spawn(move || {
            run(
                plain,
                info(),
                api_side,
                None,
                None,
                Some(files),
                tls::Setup::Serving {
                    listener: secure,
                    path,
                },
            )
        });
        let stop = Arc::new(AtomicBool::new(false));
        let fake = echo(side, Arc::clone(&stop));
        let port = secure_address.port();
        runtime().block_on(async {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            // 화면 파일
            let mut stream = connect_tls(secure_address, &client).await;
            let (_, connection) = stream.get_ref();
            assert_eq!(connection.alpn_protocol(), Some(&b"http/1.1"[..]));
            stream
                .write_all(
                    format!(
                        "GET / HTTP/1.1\r\nHost: localhost:{port}\r\nConnection: close\r\n\r\n"
                    )
                    .as_bytes(),
                )
                .await
                .unwrap();
            let mut raw = Vec::new();
            let _ = stream.read_to_end(&mut raw).await;
            let text = String::from_utf8_lossy(&raw);
            assert!(text.starts_with("HTTP/1.1 200"), "{text}");
            assert!(text.ends_with(page), "{text}");
            // 자기 화면에서 연 웹소켓은 받고 인사가 오간다
            let secure_url = format!("wss://localhost:{port}{PATH}");
            let stream = connect_tls(secure_address, &client).await;
            let own = format!("https://localhost:{port}");
            let mut socket = open_socket(stream, &secure_url, Some(&own)).await.unwrap();
            socket
                .send(WsMessage::Text(hello_text(API_VERSION).into()))
                .await
                .unwrap();
            let WsMessage::Text(answer) = next_message(&mut socket).await else {
                panic!("글 메시지가 와야 한다");
            };
            assert!(answer.as_str().contains("\"welcome\""), "{answer}");
            // 다른 곳의 페이지가 연 웹소켓은 받지 않는다
            let stream = connect_tls(secure_address, &client).await;
            let refused = open_socket(stream, &secure_url, Some("https://evil.example")).await;
            assert_eq!(refused.err(), Some(403));
            // 평문: 밖의 이름을 이 컴퓨터로 돌린 페이지(DNS 재바인딩)는 받지 않고, 주소로 연 화면과 출처 없는 손님은 받는다
            let plain_port = plain_address.port();
            let tcp = tokio::net::TcpStream::connect(plain_address).await.unwrap();
            let rebind = format!("http://rebind.example:{plain_port}");
            let refused = open_socket(
                tcp,
                &format!("ws://rebind.example:{plain_port}{PATH}"),
                Some(&rebind),
            )
            .await;
            assert_eq!(refused.err(), Some(403));
            let tcp = tokio::net::TcpStream::connect(plain_address).await.unwrap();
            let own = format!("http://127.0.0.1:{plain_port}");
            assert!(
                open_socket(tcp, &url(plain_address), Some(&own))
                    .await
                    .is_ok()
            );
            let tcp = tokio::net::TcpStream::connect(plain_address).await.unwrap();
            assert!(open_socket(tcp, &url(plain_address), None).await.is_ok());
        });
        stop.store(true, Ordering::Relaxed);
        fake.join().unwrap();
        server.join().unwrap().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_file(&pem);
    }

    fn runtime() -> tokio::runtime::Runtime {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap()
    }

    fn ok() -> Reply {
        Reply {
            code: ReplyCode::Ok,
            detail: None,
            result: None,
        }
    }

    /// 가짜 실행 루프: 번호 있는 명령마다 됨으로 답하고, 모드 바꾸기에는 모드 이벤트를 낸다. 받은 것을 모으고,
    /// `stop`이 서면 끝나며 줄을 닫는다 (서비스의 끝).
    fn echo(side: LoopSide, stop: Arc<AtomicBool>) -> JoinHandle<Vec<Inbound>> {
        thread::spawn(move || {
            let mut seen = Vec::new();
            while !stop.load(Ordering::Relaxed) {
                match side.inbound.recv_timeout(Duration::from_millis(5)) {
                    Ok(Inbound::Command(request)) => {
                        let events = match &request.command {
                            ToController::SetMode(SetMode { mode }) => {
                                vec![Event::ModeChanged { mode: *mode }]
                            }
                            _ => Vec::new(),
                        };
                        let replies = match (request.client.session, request.id) {
                            (Some(session), Some(id)) => vec![(session, id, ok())],
                            _ => Vec::new(),
                        };
                        side.reports
                            .send(Report {
                                t_ms: 42,
                                replies,
                                events,
                                notes: Vec::new(),
                            })
                            .unwrap();
                        seen.push(Inbound::Command(request));
                    }
                    Ok(other) => seen.push(other),
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                    Err(mpsc::RecvTimeoutError::Disconnected) => break,
                }
            }
            seen
        })
    }

    /// 핑과 퐁을 건너뛴 다음 메시지.
    async fn next_message<S>(socket: &mut tokio_tungstenite::WebSocketStream<S>) -> WsMessage
    where
        S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
    {
        loop {
            let message = tokio::time::timeout(WAIT, socket.next())
                .await
                .expect("시간 안에 와야 한다")
                .expect("연결이 열려 있어야 한다")
                .expect("읽혀야 한다");
            if !matches!(message, WsMessage::Ping(_) | WsMessage::Pong(_)) {
                return message;
            }
        }
    }

    /// 손으로 보낸 메시지의 답.
    async fn answer_to(socket: &mut Socket, text: &str) -> Reply {
        socket.send(WsMessage::Text(text.into())).await.unwrap();
        let WsMessage::Text(answer) = next_message(socket).await else {
            panic!("글 메시지가 와야 한다");
        };
        let envelope: Envelope<FromController> = serde_json::from_str(answer.as_str()).unwrap();
        assert_eq!(envelope.id, Some(1));
        match envelope.msg {
            FromController::Reply(reply) => reply,
            other => panic!("답이 와야 한다: {other:?}"),
        }
    }

    fn hello_text(version: &str) -> String {
        let body = format!(r#""api_version":"{version}","client":"tool","name":"손""#);
        format!(r#"{{"type":"hello","id":1,"seq":0,"t":0,"body":{{{body}}}}}"#)
    }

    #[test]
    fn hello_answers_the_robot_and_refuses_strangers() {
        let (side, url, server) = start();
        let stop = Arc::new(AtomicBool::new(false));
        let fake = echo(side, Arc::clone(&stop));
        runtime().block_on(async {
            let robot = Robot::connect(&url, ClientKind::Tool, "도구")
                .await
                .unwrap();
            let welcome = robot.welcome();
            assert_eq!(welcome.api_version, API_VERSION);
            assert_eq!(welcome.session, 1);
            assert_eq!(welcome.robot, "horibot");
            assert_eq!(welcome.tool, "평행 그리퍼");
            assert_eq!(welcome.backend, Backend::Sim);
            assert_eq!(welcome.kinematics_hash, kinematics().fingerprint());
            assert_eq!(welcome.collision_hash, "c0111510");
            assert_eq!(welcome.installation_hash, "1a2b3c4d");
            assert_eq!(welcome.calibration_hash, "none");
            assert_eq!(
                welcome.base.as_ref().map(|base| base.xyz_mm),
                Some([100.0, 0.0, 0.0])
            );
            assert_eq!(welcome.poses, ["home", "rest"]);
            // 한계와 단의 값은 로봇 설정의 것 (mm, °)
            let limits = welcome.limits.as_ref().unwrap();
            assert_eq!(limits.temp_warn_c, 50.0);
            assert_eq!(limits.temp_rest_c, 55.0);
            assert_eq!(limits.jog_speeds.normal.linear_mm_s, 30.0);
            assert_eq!(limits.jog_speeds.fast.joint_deg_s, 20.0);
            assert_eq!(limits.jog_steps.small.joint_deg, 0.1);
            assert_eq!(limits.gripper_max_width_mm, Some(60.0));
            // 3D의 생김새: 관절 축은 기구학의 것, 직교 조그의 쪽은 책상 앞에 서서 벽 쪽을 볼 때 오른쪽이 +y, 멀리가
            // -x, 위가 +z다
            let geometry = welcome.geometry.as_ref().unwrap();
            assert_eq!(geometry.joint_axes, kinematics().axes());
            assert_eq!(
                geometry.jog_base_axes,
                [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
            );
            assert_eq!(geometry.planes[0].name, "책상");
            // 화면이 볼 카메라는 설치 설정의 것 (주소는 화면이 제 주소에서 만든다)
            let hosts: Vec<&str> = welcome.cameras.iter().map(|c| c.host.as_str()).collect();
            assert_eq!(hosts, ["hori2"]);
            assert_eq!(welcome.cameras[0].url, None);
            // 핑은 실행 루프를 거치지 않고 바로 답한다
            let (_, pong) = robot.request(ToController::Ping).await.unwrap();
            assert_eq!(pong.code, ReplyCode::Ok);
            // 로봇 모델 받기도 바로 답한다 (0050의 1)
            let model = robot.robot_model().await.unwrap();
            assert_eq!(model["kinematics_hash"], "4a1fd094");
            // 게임패드와 순서 파일은 컨트롤러 안의 손님이다
            match Robot::connect(&url, ClientKind::Gamepad, "패드").await {
                Err(ClientError::Refused { code, detail }) => {
                    assert_eq!(code, ReplyCode::BadValue);
                    assert!(detail.contains("컨트롤러 안의 손님"), "{detail}");
                }
                other => panic!("받지 않아야 한다: {:?}", other.map(|r| r.session())),
            }
            // 판이 맞지 않으면 까닭을 답하고 닫는다 (앞자리가 0인 동안은 뒷자리도 같아야 한다)
            let (mut socket, _) = tokio_tungstenite::connect_async(url.as_str())
                .await
                .unwrap();
            let refused = answer_to(&mut socket, &hello_text("0.1")).await;
            assert_eq!(refused.code, ReplyCode::BadValue);
            assert!(
                refused
                    .detail
                    .as_deref()
                    .unwrap()
                    .contains("판이 맞지 않는다"),
                "{refused:?}"
            );
            match next_message(&mut socket).await {
                WsMessage::Close(Some(frame)) => assert_eq!(u16::from(frame.code), 1008),
                other => panic!("닫혀야 한다: {other:?}"),
            }
            // 인사 전의 명령은 받지 않는다
            let (mut socket, _) = tokio_tungstenite::connect_async(url.as_str())
                .await
                .unwrap();
            let early = answer_to(
                &mut socket,
                r#"{"type":"take_control","id":1,"seq":0,"t":0}"#,
            )
            .await;
            assert_eq!(early.code, ReplyCode::BadState);
            // 읽지 못한 메시지에는 번호가 있으면 답한다
            let bad = answer_to(&mut socket, r#"{"type":"fly","id":1,"seq":1,"t":0}"#).await;
            assert_eq!(bad.code, ReplyCode::BadValue);
        });
        stop.store(true, Ordering::Relaxed);
        let seen = fake.join().unwrap();
        // 인사, 핑, 거절, 인사 전의 명령은 동작 층에 가지 않는다
        assert!(
            !seen.iter().any(|m| matches!(m, Inbound::Command(_))),
            "{seen:?}"
        );
        server.join().unwrap().unwrap();
    }

    /// 사람 쪽 연결은 핑마다 왕복 시간과 그동안 받은 허용 신호 수, 신호 사이의 가장 긴 간격을 기록에 한 줄 남긴다
    /// (0048의 8의 `/api/latency`). 로봇 모듈은 남기지 않는다.
    #[test]
    fn human_connections_leave_their_round_trip_and_enable_gaps() {
        let (records, entries) = Records::channel();
        let (side, url, server) = start_with(Some(records));
        let stop = Arc::new(AtomicBool::new(false));
        let fake = echo(side, Arc::clone(&stop));
        runtime().block_on(async {
            let person = Robot::connect(&url, ClientKind::Pendant, "폰")
                .await
                .unwrap();
            let module = Robot::connect(&url, ClientKind::RobotModule, "응용")
                .await
                .unwrap();
            let held = person.press_enable();
            tokio::time::sleep(QUIET).await;
            held.release();
            tokio::time::sleep(QUIET / 2).await;
            module.close().await;
            person.close().await;
        });
        stop.store(true, Ordering::Relaxed);
        fake.join().unwrap();
        server.join().unwrap().unwrap();
        let lines: Vec<(Client, Option<f64>, u32, Option<f64>)> = entries
            .try_iter()
            .filter_map(|entry| match entry {
                Entry::Latency {
                    client,
                    rtt_ms,
                    enables,
                    enable_gap_ms,
                    ..
                } => Some((client, rtt_ms, enables, enable_gap_ms)),
                _ => None,
            })
            .collect();
        assert!(lines.len() >= 3, "핑(80 ms)마다 한 줄: {lines:?}");
        assert!(
            lines.iter().all(|line| line.0.kind == ClientKind::Pendant),
            "{lines:?}"
        );
        assert!(lines.iter().any(|line| line.1.is_some()), "{lines:?}");
        let enables: u32 = lines.iter().map(|line| line.2).sum();
        assert!(enables >= 4, "50 ms마다 보낸 허용 신호를 센다: {lines:?}");
        let gap = lines.iter().filter_map(|line| line.3).fold(0.0, f64::max);
        assert!(gap >= 30.0, "신호 사이 간격 (50 ms 둘레): {lines:?}");
    }

    /// 핑 창: 번호가 맞는 답만 왕복 시간이고, 뗀 뒤의 조용함은 간격이 아니며, 창을 넘기면 비운다.
    #[test]
    fn a_probe_window_counts_only_what_belongs_to_it() {
        let start = Instant::now();
        let at = |ms: u64| start + Duration::from_millis(ms);
        let mut probe = Probe::default();
        assert_eq!(probe.turn(1, at(0)), None, "첫 핑 앞에는 창이 없다");
        probe.pong(&7u64.to_be_bytes(), at(5));
        probe.pong(&1u64.to_be_bytes(), at(12));
        probe.enable(true, at(100));
        probe.enable(true, at(150));
        probe.enable(true, at(230));
        probe.enable(false, at(240));
        // 뗀 뒤 다시 누르기까지는 간격이 아니다
        probe.enable(true, at(900));
        let window = probe.turn(2, at(1000)).unwrap();
        assert_eq!(window.rtt, Some(Duration::from_millis(12)));
        assert_eq!(window.enables, 4);
        assert_eq!(window.enable_gap, Some(Duration::from_millis(80)));
        // 답이 오지 않은 창
        probe.enable(true, at(1300));
        let quiet = probe.turn(3, at(2000)).unwrap();
        assert_eq!(quiet.rtt, None);
        assert_eq!(quiet.enables, 1);
        assert_eq!(quiet.enable_gap, Some(Duration::from_millis(400)));
    }

    #[test]
    fn commands_carry_their_client_and_events_reach_everyone() {
        let (side, url, server) = start();
        let stop = Arc::new(AtomicBool::new(false));
        let fake = echo(side, Arc::clone(&stop));
        runtime().block_on(async {
            let mut first = Robot::connect(&url, ClientKind::Tool, "하나")
                .await
                .unwrap();
            let mut second = Robot::connect(&url, ClientKind::Pendant, "둘")
                .await
                .unwrap();
            let command = first
                .command(ToController::SetMode(SetMode { mode: Mode::Auto }))
                .await
                .unwrap();
            assert_eq!(command.session, first.session());
            for robot in [&mut first, &mut second] {
                let event = tokio::time::timeout(WAIT, robot.next_event())
                    .await
                    .unwrap()
                    .unwrap();
                assert_eq!(event, Event::ModeChanged { mode: Mode::Auto });
            }
        });
        stop.store(true, Ordering::Relaxed);
        let seen = fake.join().unwrap();
        let request = seen
            .iter()
            .find_map(|message| match message {
                Inbound::Command(request) => Some(request),
                Inbound::Gone(_) => None,
            })
            .expect("명령이 동작 층에 가야 한다");
        assert_eq!(
            request.client,
            Client {
                kind: ClientKind::Tool,
                name: "하나".to_owned(),
                session: Some(1),
            }
        );
        assert_eq!(
            request.command,
            ToController::SetMode(SetMode { mode: Mode::Auto })
        );
        server.join().unwrap().unwrap();
    }

    #[test]
    fn messages_and_connections_go_to_the_record() {
        let (records, entries) = Records::channel();
        let (side, url, server) = start_with(Some(records));
        side.shared.clock_ms.store(7, Ordering::Relaxed);
        let stop = Arc::new(AtomicBool::new(false));
        let fake = echo(side, Arc::clone(&stop));
        runtime().block_on(async {
            let robot = Robot::connect(&url, ClientKind::Tool, "기록되는 손님")
                .await
                .unwrap();
            robot
                .command(ToController::SetMode(SetMode { mode: Mode::Auto }))
                .await
                .unwrap();
            robot.close().await;
        });
        // 닫힌 것까지 들어오기를 기다린다
        let mut found = Vec::new();
        while !found.iter().any(|entry| {
            matches!(
                entry,
                Entry::Session {
                    change: SessionChange::Closed { .. },
                    ..
                }
            )
        }) {
            found.push(entries.recv_timeout(WAIT).expect("기록에 들어와야 한다"));
        }
        stop.store(true, Ordering::Relaxed);
        fake.join().unwrap();
        server.join().unwrap().unwrap();
        // 핑마다 남는 왕복 시간 줄은 때에 따라 끼어든다 (따로 본다)
        found.retain(|entry| !matches!(entry, Entry::Latency { .. }));
        let kinds: Vec<String> = found
            .iter()
            .map(|entry| match entry {
                Entry::Session { change, .. } => match change {
                    SessionChange::Opened { .. } => "열림".to_owned(),
                    SessionChange::Hello { refused, .. } => format!("인사 {refused:?}"),
                    SessionChange::Closed { reason } => format!("닫힘 {reason}"),
                },
                Entry::Received { text, .. } => {
                    let value: serde_json::Value = serde_json::from_str(text).unwrap();
                    format!("받음 {}", value["type"].as_str().unwrap_or("?"))
                }
                Entry::Replied { reply, .. } => format!("답 {:?}", reply.code),
                Entry::Event { event, .. } => format!("이벤트 {event:?}"),
                other => format!("{other:?}"),
            })
            .collect();
        assert_eq!(
            kinds[..7],
            [
                "열림",
                "받음 hello",
                "인사 None",
                "답 Ok",
                "받음 set_mode",
                "답 Ok",
                "이벤트 ModeChanged { mode: Auto }",
            ],
            "{kinds:?}"
        );
        assert!(kinds[7].starts_with("닫힘 손님이 닫았다"), "{kinds:?}");
        // 받은 글과 연결은 컨트롤러 시각, 동작 층의 답과 이벤트는 그 보고의 시각이다
        let times: Vec<u64> = found
            .iter()
            .map(|entry| match entry {
                Entry::Session { log_ns, .. }
                | Entry::Received { log_ns, .. }
                | Entry::Replied { log_ns, .. }
                | Entry::Event { log_ns, .. }
                | Entry::Note { log_ns, .. }
                | Entry::Latency { log_ns, .. } => *log_ns,
                Entry::Tick(tick) => tick.log_ns,
                Entry::Segment(segment) => segment.log_ns,
            })
            .collect();
        assert_eq!(times[..3], [7_000_000; 3]);
        assert_eq!(times[5..7], [42_000_000; 2]);
    }

    #[test]
    fn closed_and_silent_connections_are_told_to_the_loop() {
        let (side, url, server) = start();
        runtime().block_on(async {
            let robot = Robot::connect(&url, ClientKind::Test, "닫는 쪽")
                .await
                .unwrap();
            robot.close().await;
            // 인사한 뒤 아무것도 보내지 않는 손님: 읽지 않으니 핑에도 답하지 않는다
            let (mut socket, _) = tokio_tungstenite::connect_async(url.as_str())
                .await
                .unwrap();
            let welcome = answer_to(&mut socket, &hello_text(API_VERSION)).await;
            assert_eq!(welcome.code, ReplyCode::Ok);
            tokio::time::sleep(QUIET * 3).await;
        });
        let mut gone = Vec::new();
        while gone.len() < 2 {
            match side.inbound.recv_timeout(WAIT) {
                Ok(Inbound::Gone(session)) => gone.push(session),
                Ok(other) => panic!("끊김만 와야 한다: {other:?}"),
                Err(error) => panic!("끊김이 와야 한다 ({gone:?}): {error}"),
            }
        }
        assert_eq!(gone, [1, 2]);
        drop(side);
        server.join().unwrap().unwrap();
    }

    /// 기다리지 않고 끊은 손님(`abort`, 로봇 모듈이 조용한 컨트롤러를 버릴 때)은 명령을 보내지 않고 바로 끊겼다는
    /// 오류를 받고, 컨트롤러는 끊김을 안다.
    #[test]
    fn an_aborted_client_fails_requests_at_once() {
        let (side, url, server) = start();
        runtime().block_on(async {
            let robot = Robot::connect(&url, ClientKind::Test, "끊는 쪽")
                .await
                .unwrap();
            robot.abort();
            let started = Instant::now();
            let error = robot.request(ToController::Ping).await.unwrap_err();
            assert!(matches!(error, horibot_client::Error::Closed(_)), "{error}");
            assert!(started.elapsed() < Duration::from_secs(1));
        });
        match side.inbound.recv_timeout(WAIT) {
            Ok(Inbound::Gone(session)) => assert_eq!(session, 1),
            other => panic!("끊김이 와야 한다: {other:?}"),
        }
        drop(side);
        server.join().unwrap().unwrap();
    }

    fn view() -> View {
        let snapshot = Snapshot {
            torque_enable: 1,
            acceleration: 0,
            goal_position: 2048,
            goal_speed: 0,
            torque_limit: 1000,
            lock: 1,
            position: 2048,
            speed: 0,
            load: -125,
            voltage: 121,
            temperature: 33,
            status: Fault(0),
            moving: false,
            current: 0,
        };
        let q = [0.0, 15.0, 110.0, 145.0, 90.0, 0.0].map(f64::to_radians);
        View {
            phase: Phase::Ready,
            safety: Safety::Normal,
            motion: Motion::Still,
            mode: Mode::Manual,
            control: None,
            speed: 1.0,
            torque_on: true,
            running: None,
            queued: 0,
            q,
            targets: q,
            servos: (1..=6).map(|id| (id, snapshot)).collect(),
            // 판단 온도는 읽은 값(33)과 다를 수 있다: J2가 가장 뜨겁다
            temperatures: (1..=6)
                .map(|id| (id, if id == 2 { 46 } else { 34 }))
                .collect(),
            heat: Level::Warn,
            hottest: Some(2),
            gripper: None,
            jog: JogStatus {
                kind: jog::Kind::Joint,
                frame: jog::Frame::Base,
                mode: jog::JogMode::Move,
                speed: jog::Speed::Slow,
                step: jog::StepSize::Small,
            },
            jog_input: None,
            jog_near: None,
            tool: "평행 그리퍼".to_owned(),
            reason: None,
            enable: None,
            lock: None,
            payload: None,
        }
    }

    /// 읽은 값은 단위를 바꿔 싣고, 읽지 못한 값은 null로, 끝점과 링크는 여섯 관절을 다 읽었을 때만 낸다.
    #[test]
    fn states_carry_readings_and_hide_what_is_unknown() {
        let info = info();
        let state = state_of(&view(), &info, None);
        assert_eq!(state.q_deg[1], Some(15.0));
        assert_eq!(state.target_deg.map(|t| t[3]), Some(145.0));
        assert_eq!(state.load_percent[0], Some(-12.5));
        assert_eq!(state.voltage_v[5], Some(12.1));
        // 온도는 읽은 값(33)이 아니라 판단 값이고, 열 칸에 상태와 가장 뜨거운 관절이 온다
        assert_eq!(state.temp_c[2], Some(34));
        assert_eq!(state.temp_c[1], Some(46));
        assert_eq!(state.heat.state, HeatState::Warn);
        assert_eq!(state.heat.hottest, Some(2));
        assert_eq!(state.servo_errors[4], Some(0));
        let q = view().q;
        let tcp = state.tcp.as_ref().unwrap();
        let expected = info.kinematics.tool_pose(&q);
        for k in 0..3 {
            assert!((tcp.xyz_mm[k] - expected.position[k] * 1e3).abs() < 1e-3);
        }
        assert!(state.links.is_some() && state.flange.is_some());
        assert_eq!(state.tool, "평행 그리퍼");
        assert_eq!(state.kinematics_hash, info.kinematics_hash);

        let mut unknown = view();
        unknown.q[2] = f64::NAN;
        unknown.torque_on = false;
        unknown.servos.clear();
        unknown.temperatures.clear();
        unknown.heat = Level::Normal;
        unknown.hottest = None;
        let reason = Reason {
            kind: ReasonKind::NoServoPower,
            detail: "서보가 답하지 않는다".to_owned(),
            joint: None,
            by: None,
            at_ms: 4,
        };
        unknown.reason = Some(reason.clone());
        let state = state_of(&unknown, &info, None);
        assert_eq!(state.reason, Some(reason));
        assert_eq!(state.jog.note, None, "조그의 까닭이 아니다");
        // 기록을 남기지 않는 서버는 기록 칸에 그 까닭을 싣고 살필 것이 없다
        assert!(!state.records.recording);
        assert!(state.notices.is_empty());
        assert_eq!(state.q_deg[2], None);
        assert_eq!(state.q_deg[1], Some(15.0));
        assert!(state.target_deg.is_none());
        assert!(state.tcp.is_none() && state.links.is_none() && state.flange.is_none());
        assert_eq!(state.temp_c, [None; 6]);
        assert_eq!(state.heat.state, HeatState::Normal);
        assert_eq!(state.heat.hottest, None);
        // 같이 쓰는 본문에 차례 번호를 붙인 봉투는 API의 메시지로 읽힌다
        let frame = StateFrame {
            t_ms: 5,
            body: serde_json::to_string(&state).unwrap(),
        };
        let envelope: Envelope<FromController> =
            serde_json::from_str(&state_text(&frame, 3)).unwrap();
        assert_eq!((envelope.seq, envelope.t, envelope.id), (3, 5, None));
        assert_eq!(envelope.msg, FromController::State(Box::new(state)));
    }

    /// 실행 루프는 가장 빠른 손님의 주기로 상태를 넣고, 손님마다 고른 주기로 받는다.
    #[test]
    fn states_go_out_at_each_clients_rate() {
        let (side, url, server) = start();
        runtime().block_on(async {
            let mut slow = Robot::connect(&url, ClientKind::Test, "느린")
                .await
                .unwrap();
            let mut fast = Robot::connect(&url, ClientKind::Test, "빠른")
                .await
                .unwrap();
            let every = || side.shared.state_every.load(Ordering::Relaxed);
            assert_eq!(every(), 0);
            slow.subscribe(10.0).await.unwrap();
            assert_eq!(every(), 10);
            fast.subscribe(50.0).await.unwrap();
            assert_eq!(every(), 2);
            // 실행 루프처럼 10 ms마다 박자를 세며 1초 동안 넣는다
            let feeder = {
                let (samples, shared) = (side.samples.clone(), Arc::clone(&side.shared));
                thread::spawn(move || {
                    for tick in 0..100u64 {
                        let every = u64::from(shared.state_every.load(Ordering::Relaxed));
                        if every > 0 && tick.is_multiple_of(every) {
                            let _ = samples.try_send(Sample {
                                t_ms: tick * 10,
                                view: view(),
                            });
                        }
                        thread::sleep(Duration::from_millis(10));
                    }
                })
            };
            let count = async |robot: &mut Robot| {
                let mut received = 0;
                while let Ok(Ok(_)) =
                    tokio::time::timeout(Duration::from_millis(300), robot.next_state()).await
                {
                    received += 1;
                }
                received
            };
            let (slow_count, fast_count) = tokio::join!(count(&mut slow), count(&mut fast));
            feeder.join().unwrap();
            assert!((6..=14).contains(&slow_count), "10 Hz: {slow_count}");
            assert!((30..=55).contains(&fast_count), "50 Hz: {fast_count}");
            // 받기를 그만두면 넣는 간격도 바뀐다
            fast.subscribe(0.0).await.unwrap();
            assert_eq!(every(), 10);
            slow.subscribe(0.0).await.unwrap();
            assert_eq!(every(), 0);
            assert!(slow.subscribe(f64::NAN).await.is_err());
        });
        drop(side);
        server.join().unwrap().unwrap();
    }

    /// 실행 루프가 보고를 넣지 못했으면 답이나 이벤트를 잃었으니 모든 연결을 끊는다.
    #[test]
    fn lost_reports_close_every_connection() {
        let (side, url, server) = start();
        runtime().block_on(async {
            let mut robot = Robot::connect(&url, ClientKind::Test, "하나")
                .await
                .unwrap();
            side.shared.lost_reports.fetch_add(1, Ordering::Relaxed);
            match tokio::time::timeout(WAIT, robot.next_event()).await {
                Ok(Err(ClientError::Closed(why))) => assert!(why.contains("잃었다"), "{why}"),
                other => panic!("끊겨야 한다: {other:?}"),
            }
        });
        drop(side);
        server.join().unwrap().unwrap();
    }

    /// 실행 루프가 끝나면 남은 이벤트를 보낸 뒤 닫고, 서버도 끝난다.
    #[test]
    fn the_end_of_the_loop_sends_what_is_left_then_closes() {
        let (side, url, server) = start();
        runtime().block_on(async {
            let mut robot = Robot::connect(&url, ClientKind::Test, "하나")
                .await
                .unwrap();
            side.reports
                .send(Report {
                    t_ms: 9,
                    replies: Vec::new(),
                    events: vec![Event::PhaseChanged {
                        phase: Phase::ShuttingDown,
                        detail: None,
                    }],
                    notes: Vec::new(),
                })
                .unwrap();
            drop(side);
            let event = tokio::time::timeout(WAIT, robot.next_event())
                .await
                .unwrap()
                .unwrap();
            assert_eq!(
                event,
                Event::PhaseChanged {
                    phase: Phase::ShuttingDown,
                    detail: None
                }
            );
            match tokio::time::timeout(WAIT, robot.next_event()).await {
                Ok(Err(ClientError::Closed(why))) => {
                    assert!(why.contains("서비스를 멈춘다"), "{why}");
                }
                other => panic!("닫혀야 한다: {other:?}"),
            }
        });
        server.join().unwrap().unwrap();
    }

    #[test]
    fn close_reasons_fit_the_frame() {
        let long = "가".repeat(100);
        let cut = short(&long);
        assert!(cut.len() <= REASON_BYTES);
        assert!(long.starts_with(&cut));
        assert_eq!(short("짧다"), "짧다");
    }
}
