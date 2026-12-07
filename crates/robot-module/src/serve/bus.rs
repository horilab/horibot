//! 버스(Zenoh) 쪽: 세션, 이 로봇의 키, 봉투, 버스 시각 (docs/decisions/0050-application-path.md의 2, 3, 11).

use std::collections::HashMap;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU8, AtomicU64, Ordering};

use horibot_api::bus::{BusEnvelope, FromRobot, keys};
use horibot_client::now_ms;
use zenoh::Session;
use zenoh::qos::CongestionControl;

/// 버스 시각 (0050의 11): 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 컨트롤러 상태에 실린 시뮬레이션 시각 [ms].
/// 어느 쪽인지는 컨트롤러 인사의 `backend`로 안다. 처음 붙기 전에는 모르므로 셀 시계 키를 내지 않는다 (붙은 뒤에
/// 시뮬레이션 시각으로 바뀌면 시각이 거꾸로 간다).
pub struct Clock {
    /// [`UNKNOWN`], [`WALL`], [`SIM`]
    mode: AtomicU8,
    sim_ms: AtomicU64,
}

const UNKNOWN: u8 = 0;
const WALL: u8 = 1;
const SIM: u8 = 2;

impl Default for Clock {
    fn default() -> Self {
        Self {
            mode: AtomicU8::new(UNKNOWN),
            sim_ms: AtomicU64::new(0),
        }
    }
}

impl Clock {
    /// 지금 버스 시각 [ms]. 모를 때는 벽시계다 (봉투에만 쓴다).
    pub fn now(&self) -> u64 {
        if self.mode.load(Ordering::Relaxed) == SIM {
            self.sim_ms.load(Ordering::Relaxed)
        } else {
            now_ms()
        }
    }

    /// 붙은 컨트롤러가 시뮬레이션인지.
    pub fn set_sim(&self, sim: bool) {
        self.mode
            .store(if sim { SIM } else { WALL }, Ordering::Relaxed);
    }

    pub fn is_sim(&self) -> bool {
        self.mode.load(Ordering::Relaxed) == SIM
    }

    /// 벽시계로 셀 시계를 낸다 (실물 컨트롤러에 붙은 적이 있다).
    pub fn is_wall(&self) -> bool {
        self.mode.load(Ordering::Relaxed) == WALL
    }

    /// 시뮬레이션 시각을 상태의 시각으로 옮긴다 (거꾸로는 가지 않는다).
    pub fn advance(&self, t_ms: u64) {
        self.sim_ms.fetch_max(t_ms, Ordering::Relaxed);
    }
}

/// 이 로봇의 키 (꼴에 로봇 이름을 넣었다, 0050의 2).
pub struct Keys {
    pub info: String,
    pub state: String,
    pub events: String,
    pub request: String,
    pub lease: String,
    pub stop: String,
    pub confirm: String,
    pub record: String,
    pub scene: String,
    pub scene_state: String,
    pub cell_stop: String,
    pub cell_confirm: String,
    pub clock: String,
}

impl Keys {
    pub fn new(robot: &str) -> Self {
        let key = |pattern| keys::for_robot(pattern, robot);
        Self {
            info: key(keys::INFO),
            state: key(keys::STATE),
            events: key(keys::EVENTS),
            request: key(keys::REQUEST),
            lease: key(keys::LEASE),
            stop: key(keys::STOP),
            confirm: key(keys::CONFIRM),
            record: key(keys::RECORD),
            scene: keys::SCENE.to_owned(),
            scene_state: keys::SCENE_STATE.to_owned(),
            cell_stop: keys::CELL_STOP.to_owned(),
            cell_confirm: keys::CELL_CONFIRM.to_owned(),
            clock: keys::CLOCK.to_owned(),
        }
    }
}

/// 라우터에 붙은 세션과 내는 쪽.
pub struct Bus {
    session: Session,
    /// 봉투의 `sender`: `robot-module/<로봇>`
    sender: String,
    pub keys: Keys,
    pub clock: Clock,
    /// 키마다 다음 차례 번호
    seq: Mutex<HashMap<String, u64>>,
}

/// 세션 설정 한 줄 (`insert_json5`).
fn set(config: &mut zenoh::Config, key: &str, value: &str) -> Result<(), String> {
    config
        .insert_json5(key, value)
        .map_err(|e| format!("Zenoh 설정 {key} = {value}: {e}"))
}

impl Bus {
    /// 라우터에 손님으로 붙는다. 같은 랜의 다른 셀에 붙지 않게 자동 찾기를 끈다 (0046의 2). 이름 공간을 주면 이
    /// 세션이 내고 받는 키 앞에 붙는다 (여러 벌을 같이 돌릴 때).
    pub async fn open(router: &str, namespace: Option<&str>, robot: &str) -> Result<Self, String> {
        let json = |v: &str| serde_json::to_string(v).expect("글은 JSON으로 쓴다");
        let mut config = zenoh::Config::default();
        set(&mut config, "mode", &json("client"))?;
        set(
            &mut config,
            "connect/endpoints",
            &format!("[{}]", json(router)),
        )?;
        set(&mut config, "scouting/multicast/enabled", "false")?;
        if let Some(namespace) = namespace {
            set(&mut config, "namespace", &json(namespace))?;
        }
        let session = zenoh::open(config)
            .await
            .map_err(|e| format!("라우터 {router}에 붙지 못했다: {e}"))?;
        Ok(Self {
            session,
            sender: format!("robot-module/{robot}"),
            keys: Keys::new(robot),
            clock: Clock::default(),
            seq: Mutex::new(HashMap::new()),
        })
    }

    pub fn session(&self) -> &Session {
        &self.session
    }

    /// 봉투에 싸서 JSON으로. 차례 번호는 키마다 0부터 하나씩 센다. `id`는 답과 끝 이벤트가 가리키는 명령 번호다.
    pub fn envelope(&self, key: &str, id: Option<u64>, msg: FromRobot) -> Vec<u8> {
        let seq = {
            let mut map = self
                .seq
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let next = map.entry(key.to_owned()).or_insert(0);
            let seq = *next;
            *next += 1;
            seq
        };
        let envelope = BusEnvelope {
            sender: self.sender.clone(),
            id,
            seq,
            t: self.clock.now(),
            msg,
        };
        serde_json::to_vec(&envelope).expect("버스 메시지는 JSON으로 쓴다")
    }

    /// 낸다 (흘림). 잃어도 되는 것(상태, 시계, `lossy`)은 막히면 버리고, 나머지는 자리가 날 때까지 기다린다. 묶어
    /// 보내지 않는다 (늦음이 먼저다).
    pub async fn put(&self, key: &str, msg: FromRobot, lossy: bool) {
        let payload = self.envelope(key, None, msg);
        let congestion = if lossy {
            CongestionControl::Drop
        } else {
            CongestionControl::Block
        };
        let result = self
            .session
            .put(key, payload)
            .congestion_control(congestion)
            .express(true)
            .await;
        if let Err(e) = result {
            eprintln!("{key}에 내지 못했다: {e}");
        }
    }

    /// 세션을 닫는다.
    pub async fn close(&self) {
        if let Err(e) = self.session.close().await {
            eprintln!("Zenoh 세션을 닫지 못했다: {e}");
        }
    }
}
