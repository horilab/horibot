//! 컨트롤러 API의 웹소켓 클라이언트 (docs/decisions/0023-robot-controller.md의 4, 0047-controller-service.md):
//! 로봇 모듈, 명령 줄 도구(`horibot-remote`), 통합 시험이 쓴다. 메시지 타입은 `horibot-api`다.
//!
//! - [`Robot::connect`]: 붙어서 인사하고 로봇 정보([`Welcome`])를 받는다. 판이 맞지 않으면 컨트롤러가 까닭을 답하고
//!   끊는다.
//! - [`Robot::request`]: 명령에 번호를 매겨 보내고 답을 기다린다. 이동과 그리퍼 명령은 줄에 선 뒤 답이 오고, 끝은
//!   이벤트로 온다 ([`Robot::finished`]).
//! - 상태는 [`Robot::subscribe`]로 주기를 고르면 오고, 가장 새것만 둔다 ([`Robot::state`]). 이벤트는 붙은 때부터
//!   차례대로 쌓인다 ([`Robot::next_event`], [`EVENT_BUFFER`]개까지).
//! - 받는 일은 따로 된 작업이 늘 한다: 컨트롤러의 핑에 답하므로, 부르는 쪽이 한동안 아무것도 보내지 않아도 끊기지
//!   않는다. [`Robot`]을 버리면 연결이 끊긴다 (조종하던 손님이면 컨트롤러가 팔을 세운다, 0047의 3).
//! - 허용 버튼 (0048의 2): [`Robot::press_enable`]이 [`ENABLE_PERIOD`]마다 허용 신호를 보내고, 돌려받은 것을 버리면
//!   뗌을 한 번 보낸다. 수동 모드의 펜던트는 허용을 누르는 동안만 움직인다.

use std::collections::HashMap;
use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use futures_util::{SinkExt, StreamExt};
use horibot_api::{
    API_VERSION, Answer, Backend, CameraInfo, ClientKind, CommandRef, Enable, Envelope, Event,
    FromController, Geometry, Hello, Limits, NamedPose, Pose, PoseList, PoseSet, Reply, ReplyCode,
    State, Subscribe, ToController,
};
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::task::JoinHandle;
use tokio_tungstenite::tungstenite::Message as WsMessage;

/// 컨트롤러 API의 기본 주소 (PC에서 띄운 서비스). 컨트롤러 파이는 `ws://hori1.local:5700/api`다 (파이가 집 랜에
/// 이름을 알린다, docs/decisions/0026-pi-runtime-deploy-records.md의 4)
pub const DEFAULT_URL: &str = "ws://127.0.0.1:5700/api";
/// 답을 기다리는 시간: 이동은 계획과 부딪힘 검사를 마친 뒤에 답한다 (파이에서 긴 이동도 1초 안팎, 0041)
pub const REPLY_TIMEOUT: Duration = Duration::from_secs(30);
/// 읽지 않은 이벤트를 쌓아 두는 수. 넘으면 오래된 것부터 버린다
pub const EVENT_BUFFER: usize = 4096;
/// 보낼 명령의 줄
const OUTBOX: usize = 256;
/// 허용 신호를 보내는 간격 (0048의 2: 컨트롤러는 0.2초 안에 오지 않으면 뗀 것으로 본다)
pub const ENABLE_PERIOD: Duration = Duration::from_millis(50);

/// 누르고 있는 허용 버튼 ([`Robot::press_enable`]): 버리면 보내기를 멈추고 뗌을 한 번 보낸다.
pub struct Enabling {
    task: JoinHandle<()>,
    outbox: mpsc::Sender<Outgoing>,
}

impl Enabling {
    /// 뗀다 (버리는 것과 같다).
    pub fn release(self) {}
}

impl Drop for Enabling {
    fn drop(&mut self) {
        self.task.abort();
        let _ = self.outbox.try_send(Outgoing::Message {
            id: None,
            command: Box::new(ToController::Enable(Enable { held: false })),
        });
    }
}

/// 인사의 답: 붙은 로봇의 정보 (`horibot_api::Answer::Welcome`).
#[derive(Debug, Clone, PartialEq)]
pub struct Welcome {
    pub api_version: String,
    /// 이 연결의 번호
    pub session: u64,
    /// 셀 안에서 이 로봇을 부르는 이름
    pub robot: String,
    /// 단 도구의 이름
    pub tool: String,
    /// 컨트롤러 프로그램과 커밋
    pub controller: String,
    pub backend: Backend,
    pub kinematics_hash: String,
    pub collision_hash: String,
    pub installation_hash: String,
    /// 관절 각 보정의 지문 (보정을 껐으면 `none`)
    pub calibration_hash: String,
    /// 셀 좌표계에서 본 베이스 자세 (설치 설정). 인사 전에는 없다
    pub base: Option<Pose>,
    /// 이름 붙은 자세 (설치 설정에 준비 자세가 있으면 `ready`도)
    pub poses: Vec<String>,
    /// 한계와 단의 값 (로봇 설정). 인사 전에는 없다
    pub limits: Option<Limits>,
    /// 3D에 그릴 생김새: 관절 축, 직교 조그의 쪽, 안전 평면. 인사 전에는 없다
    pub geometry: Option<Geometry>,
    /// 화면이 볼 카메라 (설치 설정)
    pub cameras: Vec<CameraInfo>,
}

/// 클라이언트의 오류.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// 붙지 못했다
    Connect(String),
    /// 연결이 끊겼다 (까닭)
    Closed(String),
    /// 답이 [`REPLY_TIMEOUT`] 안에 오지 않았다
    Timeout,
    /// 컨트롤러가 받지 않았다
    Refused { code: ReplyCode, detail: String },
    /// 컨트롤러가 보낸 것이 약속과 다르다
    Protocol(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Connect(why) | Error::Closed(why) | Error::Protocol(why) => write!(f, "{why}"),
            Error::Timeout => write!(f, "답이 오지 않았다 ({} s)", REPLY_TIMEOUT.as_secs()),
            Error::Refused { code, detail } => write!(f, "{} ({})", detail, code_name(*code)),
        }
    }
}

impl std::error::Error for Error {}

/// 답의 갈래를 사람이 읽는 말로.
pub fn code_name(code: ReplyCode) -> &'static str {
    match code {
        ReplyCode::Ok => "됨",
        ReplyCode::NoControl => "조종권 없음",
        ReplyCode::BadState => "지금 상태에서 받지 않음",
        ReplyCode::BadValue => "값이 틀림",
        ReplyCode::Blocked => "갈 수 없음",
        ReplyCode::Locked => "사람 확인 잠금",
        ReplyCode::Failed => "실패",
    }
}

/// 이동이나 그리퍼 명령이 끝난 모양.
#[derive(Debug, Clone, PartialEq)]
pub enum Finished {
    /// 이동을 마쳤다
    Done,
    /// 그리퍼가 섰다
    Gripper { grasped: bool, width_mm: f64 },
    /// 끝내지 못했다 (못 잡음, 정지, 보호 정지, 고장)
    Failed(String),
    /// 시작하지 않고 버렸다
    Cancelled,
}

/// 이 이벤트가 그 명령의 끝이면 끝난 모양.
pub fn end_of(event: &Event, command: CommandRef) -> Option<Finished> {
    match event {
        Event::Done { command: c, .. } if *c == command => Some(Finished::Done),
        Event::GripperDone {
            command: c,
            grasped,
            width_mm,
        } if *c == command => Some(Finished::Gripper {
            grasped: *grasped,
            width_mm: *width_mm,
        }),
        Event::Failed { command: c, detail } if *c == command => {
            Some(Finished::Failed(detail.clone()))
        }
        Event::Cancelled { command: c } if *c == command => Some(Finished::Cancelled),
        _ => None,
    }
}

/// 받은 상태와 그 시각.
#[derive(Debug, Clone, PartialEq)]
pub struct StateAt {
    /// 컨트롤러 시각 [ms] (실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각)
    pub t_ms: u64,
    pub state: State,
}

/// 보낼 것.
enum Outgoing {
    Message {
        id: Option<u64>,
        /// 상자에 둔다: 닫기보다 크게 커지지 않게 (clippy::large_enum_variant)
        command: Box<ToController>,
    },
    Close,
}

type Pending = Arc<Mutex<HashMap<u64, oneshot::Sender<Reply>>>>;

/// 컨트롤러에 붙은 연결 하나.
pub struct Robot {
    welcome: Welcome,
    outbox: mpsc::Sender<Outgoing>,
    pending: Pending,
    next_id: AtomicU64,
    /// [`Robot::abort`]로 끊었다
    aborted: AtomicBool,
    events: broadcast::Receiver<Event>,
    state: watch::Receiver<Option<Arc<StateAt>>>,
    closed: watch::Receiver<Option<String>>,
    reader: JoinHandle<()>,
}

/// 지금 유닉스 시각 [ms] (보내는 메시지의 시각).
pub fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

impl Robot {
    /// 붙어서 인사한다. `kind`는 손님 종류(명령 줄 도구, 펜던트, 로봇 모듈, 시험), `name`은 조종권 주인과 기록에
    /// 보일 이름이다.
    pub async fn connect(url: &str, kind: ClientKind, name: &str) -> Result<Self, Error> {
        let (socket, _) = tokio_tungstenite::connect_async(url)
            .await
            .map_err(|e| Error::Connect(format!("{url}에 붙지 못했다: {e}")))?;
        let (sink, stream) = socket.split();
        let (outbox, outbox_rx) = mpsc::channel(OUTBOX);
        let pending: Pending = Arc::new(Mutex::new(HashMap::new()));
        let (events_tx, events) = broadcast::channel(EVENT_BUFFER);
        let (state_tx, state) = watch::channel(None);
        let (closed_tx, closed) = watch::channel(None);
        tokio::spawn(write(sink, outbox_rx));
        let reader = tokio::spawn(read(
            stream,
            Arc::clone(&pending),
            events_tx,
            state_tx,
            closed_tx,
        ));
        let mut robot = Self {
            welcome: Welcome {
                api_version: String::new(),
                session: 0,
                robot: String::new(),
                tool: String::new(),
                controller: String::new(),
                backend: Backend::Sim,
                kinematics_hash: String::new(),
                collision_hash: String::new(),
                installation_hash: String::new(),
                calibration_hash: String::new(),
                base: None,
                poses: Vec::new(),
                limits: None,
                geometry: None,
                cameras: Vec::new(),
            },
            outbox,
            pending,
            next_id: AtomicU64::new(1),
            aborted: AtomicBool::new(false),
            events,
            state,
            closed,
            reader,
        };
        let hello = ToController::Hello(Hello {
            api_version: API_VERSION.to_owned(),
            client: kind,
            name: name.to_owned(),
        });
        let (_, reply) = robot.request(hello).await?;
        if reply.code != ReplyCode::Ok {
            return Err(refused(reply));
        }
        let Some(Answer::Welcome {
            api_version,
            session,
            robot: robot_name,
            tool,
            controller,
            backend,
            kinematics_hash,
            collision_hash,
            installation_hash,
            calibration_hash,
            base,
            poses,
            limits,
            geometry,
            cameras,
        }) = reply.result.map(|answer| *answer)
        else {
            return Err(Error::Protocol("인사의 답에 로봇 정보가 없다".to_owned()));
        };
        robot.welcome = Welcome {
            api_version,
            session,
            robot: robot_name,
            tool,
            controller,
            backend,
            kinematics_hash,
            collision_hash,
            installation_hash,
            calibration_hash,
            base: Some(base),
            poses,
            limits: Some(*limits),
            geometry: Some(*geometry),
            cameras,
        };
        Ok(robot)
    }

    /// 인사의 답.
    pub fn welcome(&self) -> &Welcome {
        &self.welcome
    }

    /// 이 연결의 번호.
    pub fn session(&self) -> u64 {
        self.welcome.session
    }

    /// 명령에 번호를 매겨 보내고 답을 기다린다: (번호, 답). 받지 않은 답도 그대로 돌려준다.
    pub async fn request(&self, command: ToController) -> Result<(u64, Reply), Error> {
        self.request_noted(command, |_| {}).await
    }

    /// [`Robot::request`]처럼 보내되, 매긴 번호를 보내기 바로 전에 `note`에 알린다: 끝 이벤트를 받을 짝을 답보다
    /// 먼저 넣는다 (움직이지 않는 이동은 끝 이벤트가 답보다 먼저 온다).
    pub async fn request_noted(
        &self,
        command: ToController,
        note: impl FnOnce(u64) + Send,
    ) -> Result<(u64, Reply), Error> {
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        note(id);
        let (tx, rx) = oneshot::channel();
        lock(&self.pending).insert(id, tx);
        // 받는 작업이 이미 끝났으면 기다리지 않는다: 끝난 뒤에 넣은 기다림은 아무도 깨우지 않는다 (받는 작업은 끊긴
        // 까닭을 남긴 뒤 기다림을 비운다)
        if self.is_closed() {
            lock(&self.pending).remove(&id);
            return Err(self.closed_error());
        }
        if self
            .outbox
            .send(Outgoing::Message {
                id: Some(id),
                command: Box::new(command),
            })
            .await
            .is_err()
        {
            lock(&self.pending).remove(&id);
            return Err(self.closed_error());
        }
        match tokio::time::timeout(REPLY_TIMEOUT, rx).await {
            Ok(Ok(reply)) => Ok((id, reply)),
            Ok(Err(_)) => Err(self.closed_error()),
            Err(_) => {
                lock(&self.pending).remove(&id);
                Err(Error::Timeout)
            }
        }
    }

    /// 명령을 보내고 받았는지 본다: 받았으면 그 명령을 가리키는 것(끝 이벤트와 견준다), 아니면 [`Error::Refused`].
    pub async fn command(&self, command: ToController) -> Result<CommandRef, Error> {
        let (id, reply) = self.request(command).await?;
        if reply.code == ReplyCode::Ok {
            Ok(CommandRef {
                session: self.session(),
                id,
            })
        } else {
            Err(refused(reply))
        }
    }

    /// 로봇 모델 받기 (0050의 1): 로봇 모델 파일의 값 (`horibot_collision::RobotFile`로 읽는다).
    pub async fn robot_model(&self) -> Result<serde_json::Map<String, serde_json::Value>, Error> {
        let (_, reply) = self.request(ToController::RobotModel).await?;
        if reply.code != ReplyCode::Ok {
            return Err(refused(reply));
        }
        match reply.result.map(|answer| *answer) {
            Some(Answer::RobotModel { model }) => Ok(model),
            _ => Err(Error::Protocol(
                "로봇 모델 받기의 답에 로봇 모델이 없다".to_owned(),
            )),
        }
    }

    /// 응용 자세 넣기·고치기 (0050의 6): 둔 자세. 관절 각을 주지 않으면 지금 자세다. 조종권이 있어야 한다.
    pub async fn pose_set(&self, name: &str, q_deg: Option<[f64; 6]>) -> Result<NamedPose, Error> {
        let (_, reply) = self
            .request(ToController::PoseSet(PoseSet {
                name: name.to_owned(),
                q_deg,
            }))
            .await?;
        if reply.code != ReplyCode::Ok {
            return Err(refused(reply));
        }
        match reply.result.map(|answer| *answer) {
            Some(Answer::Poses { mut poses }) if poses.len() == 1 => Ok(poses.remove(0)),
            _ => Err(Error::Protocol(
                "응용 자세 넣기의 답에 둔 자세가 없다".to_owned(),
            )),
        }
    }

    /// 자세 목록 (0050의 6): 응용을 주면 그 응용의 자세만, 없으면 공통 자세와 모든 응용 자세 (이름 차례).
    pub async fn poses(&self, app: Option<&str>) -> Result<Vec<NamedPose>, Error> {
        let (_, reply) = self
            .request(ToController::PoseList(PoseList {
                app: app.map(str::to_owned),
            }))
            .await?;
        if reply.code != ReplyCode::Ok {
            return Err(refused(reply));
        }
        match reply.result.map(|answer| *answer) {
            Some(Answer::Poses { poses }) => Ok(poses),
            _ => Err(Error::Protocol("자세 목록의 답에 자세가 없다".to_owned())),
        }
    }

    /// 번호 없이 보낸다: 답이 없다 (조그처럼 흘려보내는 명령). 받지 않으면 거절 이벤트가 온다.
    pub async fn send(&self, command: ToController) -> Result<(), Error> {
        self.outbox
            .send(Outgoing::Message {
                id: None,
                command: Box::new(command),
            })
            .await
            .map_err(|_| self.closed_error())
    }

    /// 허용 버튼을 누른다 (0048의 2): [`ENABLE_PERIOD`]마다 허용 신호를 보낸다. 누르기 시작하면 컨트롤러가 이 손님에게
    /// 조종권을 준다. 돌려받은 것을 버리면 뗀다.
    pub fn press_enable(&self) -> Enabling {
        let outbox = self.outbox.clone();
        let task = tokio::spawn(async move {
            let mut ticker = tokio::time::interval(ENABLE_PERIOD);
            loop {
                ticker.tick().await;
                let held = Outgoing::Message {
                    id: None,
                    command: Box::new(ToController::Enable(Enable { held: true })),
                };
                if outbox.send(held).await.is_err() {
                    return;
                }
            }
        });
        Enabling {
            task,
            outbox: self.outbox.clone(),
        }
    }

    /// 상태를 받을 주기 [Hz]를 고른다 (0이면 받지 않는다).
    pub async fn subscribe(&self, state_hz: f64) -> Result<(), Error> {
        self.command(ToController::Subscribe(Subscribe { state_hz }))
            .await
            .map(|_| ())
    }

    /// 가장 새로 받은 상태. 아직 없으면 없다.
    pub fn state(&self) -> Option<Arc<StateAt>> {
        self.state.borrow().clone()
    }

    /// 상태를 따로 지켜보는 받는 쪽 (이벤트와 같이 기다릴 때).
    pub fn states(&self) -> watch::Receiver<Option<Arc<StateAt>>> {
        self.state.clone()
    }

    /// 지금부터 오는 이벤트를 따로 받는 쪽 ([`Robot::next_event`]와 따로 읽는다).
    pub fn events(&self) -> broadcast::Receiver<Event> {
        self.events.resubscribe()
    }

    /// 지금 것보다 새 상태가 올 때까지 기다린다.
    pub async fn next_state(&mut self) -> Result<Arc<StateAt>, Error> {
        loop {
            if self.state.changed().await.is_err() {
                return Err(self.closed_error());
            }
            if let Some(state) = self.state.borrow_and_update().clone() {
                return Ok(state);
            }
        }
    }

    /// 다음 이벤트 (붙은 때부터 차례대로). 쌓아 둔 수를 넘어 버린 것은 건너뛴다.
    pub async fn next_event(&mut self) -> Result<Event, Error> {
        loop {
            match self.events.recv().await {
                Ok(event) => return Ok(event),
                Err(broadcast::error::RecvError::Lagged(_)) => {}
                Err(broadcast::error::RecvError::Closed) => return Err(self.closed_error()),
            }
        }
    }

    /// 그 명령이 끝날 때까지 이벤트를 읽는다 (그 사이의 다른 이벤트는 버린다).
    pub async fn finished(&mut self, command: CommandRef) -> Result<Finished, Error> {
        loop {
            let event = self.next_event().await?;
            if let Some(finished) = end_of(&event, command) {
                return Ok(finished);
            }
        }
    }

    /// 연결이 끊겼으면 그 까닭.
    pub fn closed(&self) -> Option<String> {
        self.closed.borrow().clone()
    }

    /// 받는 작업이 끝났다 (끊겼거나 [`Robot::abort`]로 멈췄다).
    fn is_closed(&self) -> bool {
        self.aborted.load(Ordering::Acquire)
            || self.closed.borrow().is_some()
            || self.closed.has_changed().is_err()
    }

    /// 닫기를 알리고 끊는다 (컨트롤러가 닫기에 답할 때까지 조금 기다린다).
    pub async fn close(mut self) {
        let _ = self.outbox.send(Outgoing::Close).await;
        let _ = tokio::time::timeout(Duration::from_secs(1), &mut self.reader).await;
    }

    /// 닫기를 기다리지 않고 끊는다 (상대가 조용히 죽었거나, 이벤트를 놓쳐 이 연결을 믿을 수 없을 때): 닫기를 보내고
    /// 받는 작업을 멈춘다. 상태와 이벤트를 받는 쪽은 끝나고, 답을 기다리던 쪽은 끊겼다는 오류를 받는다.
    pub fn abort(&self) {
        self.aborted.store(true, Ordering::Release);
        let _ = self.outbox.try_send(Outgoing::Close);
        self.reader.abort();
        lock(&self.pending).clear();
    }

    fn closed_error(&self) -> Error {
        Error::Closed(self.closed().unwrap_or_else(|| "연결이 끊겼다".to_owned()))
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        self.reader.abort();
    }
}

fn refused(reply: Reply) -> Error {
    Error::Refused {
        code: reply.code,
        detail: reply.detail.unwrap_or_default(),
    }
}

fn lock<T>(mutex: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

type Sink = futures_util::stream::SplitSink<
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
    WsMessage,
>;
type Stream = futures_util::stream::SplitStream<
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
>;

/// 보내는 작업: 차례 번호를 매겨 봉투에 넣어 보낸다.
async fn write(mut sink: Sink, mut outbox: mpsc::Receiver<Outgoing>) {
    let mut seq = 0u64;
    while let Some(out) = outbox.recv().await {
        match out {
            Outgoing::Message { id, command } => {
                let envelope = Envelope {
                    id,
                    seq,
                    t: now_ms(),
                    msg: *command,
                };
                seq += 1;
                let Ok(text) = serde_json::to_string(&envelope) else {
                    continue;
                };
                if sink.send(WsMessage::Text(text.into())).await.is_err() {
                    return;
                }
            }
            Outgoing::Close => {
                let _ = sink.send(WsMessage::Close(None)).await;
                return;
            }
        }
    }
}

/// 받는 작업: 답은 기다리는 쪽에, 상태는 가장 새것 한 칸에, 이벤트는 차례대로 쌓는다. 끊기면 까닭을 남긴다.
async fn read(
    mut stream: Stream,
    pending: Pending,
    events: broadcast::Sender<Event>,
    state: watch::Sender<Option<Arc<StateAt>>>,
    closed: watch::Sender<Option<String>>,
) {
    let why = loop {
        match stream.next().await {
            None => break "연결이 끊겼다".to_owned(),
            Some(Err(error)) => break format!("연결이 끊겼다: {error}"),
            Some(Ok(WsMessage::Text(text))) => {
                match serde_json::from_str::<Envelope<FromController>>(text.as_str()) {
                    Ok(envelope) => match envelope.msg {
                        FromController::Reply(reply) => {
                            if let Some(id) = envelope.id
                                && let Some(waiter) = lock(&pending).remove(&id)
                            {
                                let _ = waiter.send(reply);
                            }
                        }
                        FromController::State(body) => {
                            state.send_replace(Some(Arc::new(StateAt {
                                t_ms: envelope.t,
                                state: *body,
                            })));
                        }
                        FromController::Event(event) => {
                            let _ = events.send(event);
                        }
                    },
                    Err(error) => {
                        break format!("컨트롤러가 보낸 메시지를 읽지 못했다: {error}");
                    }
                }
            }
            Some(Ok(WsMessage::Close(frame))) => {
                break match frame {
                    Some(frame) if !frame.reason.is_empty() => {
                        format!("컨트롤러가 연결을 닫았다: {}", frame.reason)
                    }
                    _ => "컨트롤러가 연결을 닫았다".to_owned(),
                };
            }
            Some(Ok(_)) => {}
        }
    };
    closed.send_replace(Some(why));
    // 기다리던 답은 끊겼다고 알린다 (보내는 쪽을 버리면 기다리는 쪽이 깬다)
    lock(&pending).clear();
}
