//! 버스의 로봇 모듈 (docs/decisions/0050-application-path.md): 응용과 컨트롤러 사이의 다리 (0046의 2, 5).
//!
//! - 버스(Zenoh)에서 응용은 이 모듈의 키(`robot/<로봇>/…`, `cell/…`)로 말하고, 이 모듈은 컨트롤러 API(WSS)에 로봇
//!   모듈 손님으로 붙는다. 버스의 자세와 장면은 셀 좌표계, 컨트롤러는 베이스 좌표계다 (설치 설정의 `[base]`).
//! - 라우터에는 손님으로 붙고 자동 찾기는 끈다 (0046의 2). 여러 벌을 같이 돌릴 때는 이름 공간으로 가른다.
//! - 컨트롤러가 끊기면 [`LINK_RETRY`]마다 다시 붙는다. 붙을 때 판을 맞춘다: API 판(컨트롤러가 인사에서 본다), 로봇
//!   이름, 부딪힘 형상 지문(이 모듈이 읽은 형상 자료와 컨트롤러의 것). 맞지 않으면 끝난다 (0046의 9).
//! - 로봇 정보는 바뀔 때 내고 물으면 답한다. 상태는 컨트롤러 상태를 받는 대로 셀 좌표계로 바꿔 내고, 컨트롤러
//!   이벤트는 그대로 낸다. 셀 시계는 실물이면 PC 벽시계로 [`CLOCK_PERIOD_MS`]마다, 시뮬레이션이면 상태마다
//!   시뮬레이션 시각으로 낸다 (0050의 11).
//! - 명령은 [`requests`], 임대·정지·사람 확인은 [`control`], 장면은 [`scene_requests`], 이동·길·그리퍼·응용 자세와
//!   끝 이벤트는 [`moves`], 쉬러 보내기와 일어나기는 [`lifecycle`]에 있다.

mod bus;
mod control;
mod lifecycle;
mod link;
mod moves;
mod requests;
mod scene_requests;
mod shared;

use std::future::Future;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use horibot_api::bus::{BusEnvelope, CLOCK_PERIOD_MS, FromRobot, ToRobot};
use tokio::sync::mpsc;
use zenoh::Wait;
use zenoh::sample::Sample;

pub use bus::Clock;
pub use shared::program;

/// 컨트롤러에 다시 붙는 간격
pub const LINK_RETRY: Duration = Duration::from_secs(1);
/// 컨트롤러 상태를 받는 주기 [Hz]: 실행 루프의 박자(10 ms)마다 (0050의 2의 상태 키)
pub const STATE_HZ: f64 = 100.0;

/// 버스 정의 파일 (`schema/horibot-bus.json`): 지문을 로봇 정보에 싣는다 (0050의 14).
const BUS_SCHEMA: &str = include_str!("../../../../schema/horibot-bus.json");

/// 띄우는 값.
#[derive(Debug, Clone)]
pub struct Options {
    /// 로봇 이름 (설치 설정의 `robot`, 버스 키에 든다). 컨트롤러의 인사와 다르면 끝난다
    pub robot: String,
    /// 라우터 주소 (`tcp/127.0.0.1:7447`)
    pub router: String,
    /// Zenoh 이름 공간 (여러 벌을 같이 돌릴 때)
    pub namespace: Option<String>,
    /// 컨트롤러 API 주소 (`ws://127.0.0.1:5700/api`)
    pub controller: String,
    /// 부딪힘 형상 자료 폴더 (`data/collision`): 컨트롤러의 지문과 같아야 한다
    pub collision: PathBuf,
}

/// 버스 정의 파일의 지문: 글(줄바꿈 LF)의 SHA-256 앞 8자리 (`horibot_bus.bus.SCHEMA_HASH`와 같다).
pub fn schema_hash() -> String {
    horibot_kinematics::short_hash(BUS_SCHEMA)
}

/// 작업들이 같이 쓰는 것: 버스와, 컨트롤러 연결·임대·장면. 복제는 같은 것을 가리킨다 (뒤에서 끝을 기다리는 작업이
/// 들고 간다).
#[derive(Clone)]
pub struct Core {
    bus: Arc<bus::Bus>,
    shared: Arc<shared::Shared>,
    /// 줄의 차례: 줄의 명령과 쉬러 보내기·일어나기의 뒤 걸음이 하나씩 돈다 (뒤 걸음이 줄 사이에 끼어들어 그리퍼
    /// 명령보다 먼저 검사한 이동을 세우지 않는다)
    turn: Arc<tokio::sync::Mutex<()>>,
}

/// 흘림 키로 받은 봉투 (임대 신호, 정지, 사람 확인). 읽지 못하면 없다.
fn streamed(sample: &Sample) -> Option<BusEnvelope<ToRobot>> {
    match serde_json::from_slice(&sample.payload().to_bytes()) {
        Ok(envelope) => Some(envelope),
        Err(e) => {
            eprintln!("{}에서 읽지 못한 것을 버렸다: {e}", sample.key_expr());
            None
        }
    }
}

/// 로봇 모듈을 돌린다: `stop`이 끝나면 멈추고, 판이 맞지 않으면 오류로 끝난다.
pub async fn run(options: Options, stop: impl Future<Output = ()>) -> Result<(), String> {
    let collision_hash = horibot_collision::fingerprint(&options.collision)?;
    let bus = Arc::new(
        bus::Bus::open(
            &options.router,
            options.namespace.as_deref(),
            &options.robot,
        )
        .await?,
    );
    let shared = Arc::new(shared::Shared::new(&options.robot, &schema_hash()));
    let core = Arc::new(Core {
        bus: Arc::clone(&bus),
        shared,
        turn: Arc::new(tokio::sync::Mutex::new(())),
    });
    let declared = |e: zenoh::Error| format!("버스 키를 열지 못했다: {e}");
    let session = bus.session();
    // 로봇 정보: 내용 없이 물으면 지금 것을 답한다
    let info = {
        let core = Arc::clone(&core);
        session
            .declare_queryable(&bus.keys.info)
            .callback(move |query| {
                let info = FromRobot::Info(Box::new(core.shared.info()));
                let payload = core.bus.envelope(&core.bus.keys.info, None, info);
                if let Err(e) = query.reply(query.key_expr().clone(), payload).wait() {
                    eprintln!("로봇 정보 물음에 답하지 못했다: {e}");
                }
            })
            .await
            .map_err(declared)?
    };
    // 장면: 내용 없이 물으면 지금 것을 답한다
    let scene_state = {
        let core = Arc::clone(&core);
        session
            .declare_queryable(&bus.keys.scene_state)
            .callback(move |query| {
                let scene = FromRobot::Scene(Box::new(core.shared.scene_state()));
                let payload = core.bus.envelope(&core.bus.keys.scene_state, None, scene);
                if let Err(e) = query.reply(query.key_expr().clone(), payload).wait() {
                    eprintln!("장면 물음에 답하지 못했다: {e}");
                }
            })
            .await
            .map_err(declared)?
    };
    // 명령: 팔과 장면을 바꾸는 것은 줄 하나로 차례대로
    let (lane, lane_rx) = mpsc::unbounded_channel();
    let lane_task = tokio::spawn(requests::lane(Arc::clone(&core), lane_rx));
    let mut queryables = Vec::new();
    for key in [&bus.keys.request, &bus.keys.scene] {
        let (core, lane) = (Arc::clone(&core), lane.clone());
        let runtime = tokio::runtime::Handle::current();
        queryables.push(
            session
                .declare_queryable(key)
                .callback(move |query| {
                    let _guard = runtime.enter();
                    requests::receive(&core, &lane, query);
                })
                .await
                .map_err(declared)?,
        );
    }
    // 흘림: 임대 신호, 정지, 사람 확인
    let mut subscribers = Vec::new();
    {
        let core = Arc::clone(&core);
        subscribers.push(
            session
                .declare_subscriber(&bus.keys.lease)
                .callback(move |sample| {
                    if let Some(envelope) = streamed(&sample)
                        && matches!(envelope.msg, ToRobot::Lease)
                    {
                        core.on_lease(&envelope.sender);
                    }
                })
                .await
                .map_err(declared)?,
        );
    }
    // 키마다 받는 갈래가 하나다: 사람 확인은 라우터가 백엔드만 쓰게 막은 사람 확인 키로 온 것만 넘긴다 (정지 키로 온
    // 사람 확인은 버린다, 0050의 7)
    for (key, confirm_key) in [
        (&bus.keys.stop, false),
        (&bus.keys.cell_stop, false),
        (&bus.keys.confirm, true),
        (&bus.keys.cell_confirm, true),
    ] {
        let core = Arc::clone(&core);
        let runtime = tokio::runtime::Handle::current();
        subscribers.push(
            session
                .declare_subscriber(key)
                .callback(move |sample| {
                    let Some(envelope) = streamed(&sample) else {
                        return;
                    };
                    let core = Arc::clone(&core);
                    let sender = envelope.sender;
                    match (envelope.msg, confirm_key) {
                        (ToRobot::Stop, false) => {
                            runtime.spawn(async move { core.on_stop(&sender).await });
                        }
                        (ToRobot::Confirm(confirm), true) => {
                            runtime.spawn(async move { core.on_confirm(confirm).await });
                        }
                        _ => eprintln!(
                            "{}에는 {}만 받는다: 버렸다 ({sender})",
                            sample.key_expr(),
                            if confirm_key {
                                "사람 확인"
                            } else {
                                "정지"
                            },
                        ),
                    }
                })
                .await
                .map_err(declared)?,
        );
    }
    bus.put(
        &bus.keys.info,
        FromRobot::Info(Box::new(core.shared.info())),
        false,
    )
    .await;
    let clock = tokio::spawn(clock_loop(Arc::clone(&bus)));
    let lease = {
        let core = Arc::clone(&core);
        tokio::spawn(async move { core.watch_lease().await })
    };
    let result = tokio::select! {
        result = link::run(Arc::clone(&core), options, collision_hash) => result,
        () = stop => Ok(()),
    };
    clock.abort();
    lease.abort();
    lane_task.abort();
    for subscriber in subscribers {
        let _ = subscriber.undeclare().await;
    }
    for queryable in queryables {
        let _ = queryable.undeclare().await;
    }
    let _ = info.undeclare().await;
    let _ = scene_state.undeclare().await;
    bus.close().await;
    result
}

/// 실물 컨트롤러에 붙은 동안의 셀 시계: PC 벽시계로 [`CLOCK_PERIOD_MS`]마다.
async fn clock_loop(bus: Arc<bus::Bus>) {
    let mut ticker = tokio::time::interval(Duration::from_millis(CLOCK_PERIOD_MS));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    loop {
        ticker.tick().await;
        if bus.clock.is_wall() {
            bus.put(&bus.keys.clock, FromRobot::Clock, true).await;
        }
    }
}
