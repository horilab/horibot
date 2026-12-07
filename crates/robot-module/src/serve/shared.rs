//! 작업들이 같이 보는 것: 컨트롤러 연결과 인사, 받은 로봇 모델, 마지막 상태, 셀 좌표계, 임대, 장면, 줄에 세운 응용
//! 명령 (0050의 4, 11).
//!
//! 잠그는 동안에는 기다리지 않는다 (짧게 읽고 쓴다): 버스의 묻고 답 콜백과 컨트롤러 쪽 작업이 같이 쓴다.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use horibot_api::bus::{ControllerInfo, LeaseHolder, RobotInfo, RobotState, SceneState};
use horibot_api::{API_VERSION, State};
use horibot_client::{Robot, Welcome};
use horibot_collision::{Model, RobotFile};

use crate::frames::{CellFrame, Rigid};
use crate::scene::BusScene;

/// 붙은 컨트롤러 하나의 것.
pub struct Link {
    pub robot: Arc<Robot>,
    pub welcome: Welcome,
    /// 컨트롤러에서 받은 로봇 모델 (기구학, 한계, 자세, 부딪힘 기준)
    pub model: Arc<RobotFile>,
    /// 부딪힘 검사: 컨트롤러와 같은 형상·기구학·쓸고 간 손가락 (여유는 컨트롤러의 여유). 이동의 길을 본다. 장면의
    /// 물체와 견줄 손가락 폭은 [`Model::with_fingers`]로 바꾼다
    pub collision: Arc<Model>,
    /// 길 물음의 모형: `collision`에 계획 여유([`crate::path::EXTRA_MARGIN_MM`])를 더했다
    pub planning: Arc<Model>,
    /// 셀 좌표계에서 본 베이스
    pub frame: CellFrame,
}

impl Link {
    /// 관절 각 [rad]에서 링크 6의 자세 (셀 좌표계, 부딪힘 검사와 같은 셈).
    pub fn link6_in_cell(&self, q: &[f64; 6]) -> Rigid {
        let (rotation, translation_mm) = self.collision.link_pose(q, 6);
        self.frame.rigid_to_cell(&Rigid {
            rotation,
            translation_mm,
        })
    }
}

/// 상태의 관절 각 [rad]: 여섯 관절을 다 읽었을 때만.
pub fn joints(state: &State) -> Option<[f64; 6]> {
    let mut q = [0.0; 6];
    for (slot, value) in q.iter_mut().zip(state.q_deg) {
        *slot = value?.to_radians();
    }
    Some(q)
}

/// 줄이 비었을 때 손가락이 있을 수 있는 폭: 지금 폭 ± 이만큼 [mm] (버티는 동안의 흔들림과 상태가 늦은 몫)
pub const FINGER_SLACK_MM: f64 = 1.0;

/// 끝을 기다리는 응용 명령 하나 (계획 실행, 그리퍼).
#[derive(Debug, Clone, PartialEq)]
pub struct Waiting {
    /// 보낸 모듈
    pub module: String,
    /// 버스 명령 번호 (그 봉투의 `id`)
    pub request: u64,
}

/// 줄에 세운 응용 명령 (0050의 4): 끝 이벤트의 짝(컨트롤러 연결 번호와 명령 번호마다), 줄의 끝 자세, 줄 동안
/// 손가락이 있을 수 있는 폭. 짝이 다 빠지면(줄이 비면) 끝 자세와 폭은 지금 것이다.
#[derive(Default)]
struct Line {
    waiting: HashMap<(u64, u64), Waiting>,
    /// 줄에 선 마지막 이동의 끝 자세 [rad]
    end: Option<[f64; 6]>,
    /// 줄 동안 손가락이 있을 수 있는 폭 [mm]
    fingers: Option<(f64, f64)>,
}

struct Inner {
    /// 붙어 있으면 있다
    link: Option<Arc<Link>>,
    /// 마지막으로 붙었던 컨트롤러의 인사 (끊긴 동안에도 로봇 정보에 싣는다)
    welcome: Option<Welcome>,
    /// 마지막으로 받은 상태 (셀 좌표계)
    last: Option<State>,
    /// 조종권(임대)을 쥔 응용
    lease: Option<LeaseHolder>,
    /// 마지막으로 조종권을 받아 준 응용: 이 모듈이 임대를 끝내거나 받기를 새로 시작할 때까지 둔다. 늦게 온 조종권
    /// 바뀜 이벤트로 지운 임대를 뒤따르는 "내 것"에서 되살린다 ([`Shared::control_changed`])
    taken: Option<LeaseHolder>,
    /// 그 임대의 마지막 신호 (벽시계)
    lease_seen: Instant,
    /// 컨트롤러에 붙지 않은 동안 누른 정지 키 (보낸 모듈): 다시 붙으면 잠금부터 건다
    missed_stop: Option<String>,
    /// 장면 (셀 좌표계)
    scene: BusScene,
    /// 줄에 세운 응용 명령
    line: Line,
}

/// 손가락이 지금 있을 수 있는 폭 [mm]. 그리퍼가 없거나 아직 상태를 받지 못했으면 없다.
fn live_fingers(inner: &Inner) -> Option<(f64, f64)> {
    let width = inner.last.as_ref()?.gripper.as_ref()?.width_mm;
    Some((width - FINGER_SLACK_MM, width + FINGER_SLACK_MM))
}

/// 같이 보는 것.
pub struct Shared {
    robot: String,
    /// 로봇 정보의 `module`: 이 프로그램과 커밋
    module: String,
    /// 버스 정의 파일의 지문
    schema_hash: String,
    inner: Mutex<Inner>,
}

/// 이 프로그램 판: 이름, 판 번호, 빌드한 커밋 (컨트롤러의 `system::version`과 같은 꼴).
pub fn program() -> String {
    let uncommitted = match env!("HORIBOT_UNCOMMITTED") {
        "true" => ", 커밋하지 않은 변경 있음",
        "false" => "",
        _ => ", 변경 여부 모름",
    };
    format!(
        "horibot-robot-module {} (커밋 {}{uncommitted})",
        env!("CARGO_PKG_VERSION"),
        env!("HORIBOT_COMMIT")
    )
}

impl Shared {
    pub fn new(robot: &str, schema_hash: &str) -> Self {
        Self {
            robot: robot.to_owned(),
            module: program(),
            schema_hash: schema_hash.to_owned(),
            inner: Mutex::new(Inner {
                link: None,
                welcome: None,
                last: None,
                lease: None,
                taken: None,
                lease_seen: Instant::now(),
                missed_stop: None,
                scene: BusScene::default(),
                line: Line::default(),
            }),
        }
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// 로봇 이름 (버스 키에 든다).
    pub fn robot(&self) -> &str {
        &self.robot
    }

    /// 붙은 컨트롤러. 끊겼으면 없다.
    pub fn link(&self) -> Option<Arc<Link>> {
        self.lock().link.clone()
    }

    pub fn connected(&self, link: Link) {
        let mut inner = self.lock();
        inner.welcome = Some(link.welcome.clone());
        inner.link = Some(Arc::new(link));
    }

    /// 컨트롤러 연결이 끊겼다: 임대도 풀린다 (컨트롤러가 팔을 세우고 조종권을 놓았다, 0047의 3). 끝을 기다리던
    /// 응용 명령을 돌려준다 (끝 이벤트가 오지 않는다).
    pub fn disconnected(&self) -> Vec<Waiting> {
        let mut inner = self.lock();
        inner.link = None;
        inner.lease = None;
        inner.taken = None;
        let line = std::mem::take(&mut inner.line);
        line.waiting.into_values().collect()
    }

    /// 응용 명령의 끝을 기다린다 (컨트롤러에 보내기 바로 전에, 그 연결과 명령 번호로). 줄이 비었으면 줄의 끝 자세와
    /// 손가락 폭을 지금 것으로 새로 잡는다. `widen`은 이 명령이 손가락을 데려갈 수 있는 폭 [mm]이다 (그리퍼 명령).
    pub fn expect_end(
        &self,
        session: u64,
        controller_id: u64,
        waiting: Waiting,
        widen: Option<(f64, f64)>,
    ) {
        let mut inner = self.lock();
        if inner.line.waiting.is_empty() {
            let live = live_fingers(&inner);
            inner.line.end = None;
            inner.line.fingers = live;
        }
        if let (Some((low, high)), Some((a, b))) = (inner.line.fingers, widen) {
            inner.line.fingers = Some((low.min(a.min(b)), high.max(a.max(b))));
        }
        inner.line.waiting.insert((session, controller_id), waiting);
    }

    /// 끝난 명령의 짝을 꺼낸다. 응용 명령이 아니면 없다.
    pub fn take_end(&self, session: u64, controller_id: u64) -> Option<Waiting> {
        self.lock().line.waiting.remove(&(session, controller_id))
    }

    /// 줄에 끝을 기다리는 응용 명령이 있다.
    pub fn line_busy(&self) -> bool {
        !self.lock().line.waiting.is_empty()
    }

    /// 이동을 줄에 세웠다: 줄의 끝 자세 [rad]. 그새 끝났으면(줄이 비었으면) 두지 않는다.
    pub fn queued_move(&self, end: [f64; 6]) {
        let mut inner = self.lock();
        if !inner.line.waiting.is_empty() {
            inner.line.end = Some(end);
        }
    }

    /// 다음 길의 시작 [rad]: 줄에 선 이동이 있으면 그 끝 자세, 없으면 지금 자세(토크가 켜졌으면 실행 루프의 목표,
    /// 꺼졌으면 읽은 각: 컨트롤러가 계획을 시작하는 자세). 관절 각을 다 읽지 못했으면 없다.
    pub fn line_start(&self) -> Option<[f64; 6]> {
        let inner = self.lock();
        if !inner.line.waiting.is_empty()
            && let Some(end) = inner.line.end
        {
            return Some(end);
        }
        let state = inner.last.as_ref()?;
        match state.target_deg {
            Some(target) => Some(target.map(f64::to_radians)),
            None => joints(state),
        }
    }

    /// 줄 동안 손가락이 있을 수 있는 폭 [mm]: 줄이 비었으면 지금 폭 ± [`FINGER_SLACK_MM`]. 그리퍼가 없거나 아직
    /// 상태가 없으면 없다.
    pub fn line_fingers(&self) -> Option<(f64, f64)> {
        let inner = self.lock();
        if inner.line.waiting.is_empty() {
            live_fingers(&inner)
        } else {
            inner.line.fingers.or_else(|| live_fingers(&inner))
        }
    }

    /// 로봇 정보 (0050의 11).
    pub fn info(&self) -> RobotInfo {
        let inner = self.lock();
        RobotInfo {
            robot: self.robot.clone(),
            api_version: API_VERSION.to_owned(),
            schema_hash: self.schema_hash.clone(),
            module: self.module.clone(),
            connected: inner.link.is_some(),
            controller: inner.welcome.as_ref().map(controller_info),
        }
    }

    /// 받은 상태를 셀 좌표계로 바꿔 두고, 버스에 낼 로봇 상태를 만든다.
    pub fn on_state(&self, state: &State) -> RobotState {
        let mut inner = self.lock();
        let frame = inner
            .link
            .as_ref()
            .map_or(CellFrame::IDENTITY, |link| link.frame);
        inner.last = Some(to_cell(&frame, state));
        robot_state(&inner)
    }

    /// 지금 로봇 상태 (끊긴 뒤에 한 번 낸다).
    pub fn robot_state(&self) -> RobotState {
        robot_state(&self.lock())
    }

    /// 조종권(임대)을 쥔 응용.
    pub fn lease(&self) -> Option<LeaseHolder> {
        self.lock().lease.clone()
    }

    /// 조종권 받기를 시작한다 (컨트롤러에 보내기 전에): 앞서 받아 준 응용을 잊는다.
    pub fn begin_take(&self) {
        self.lock().taken = None;
    }

    /// 임대를 연다 (조종권을 받았다): 신호를 지금 받은 것으로 센다.
    pub fn take_lease(&self, holder: LeaseHolder) {
        let mut inner = self.lock();
        inner.lease = Some(holder.clone());
        inner.taken = Some(holder);
        inner.lease_seen = Instant::now();
    }

    /// 이 모듈이 임대를 끝낸다 (돌려주기, 정지 키): 되살리지 않는다. 임대가 있었으면 참이다.
    pub fn end_lease(&self) -> bool {
        let mut inner = self.lock();
        inner.taken = None;
        inner.lease.take().is_some()
    }

    /// 컨트롤러의 조종권이 바뀌었다 (이벤트, 받은 차례대로): 이 모듈의 것이 아니면 임대를 푼다. 이 모듈의 것이면
    /// 늦게 온 바뀜으로 푼 임대를 되살린다. 컨트롤러는 한 박자의 답을 이벤트보다 먼저 보내서, 끊긴 임대의 정지로 난
    /// "주인 없음"이 그 뒤 조종권 받기의 답보다 늦게 오고 "내 것"이 뒤따른다. 임대가 바뀌었으면 참이다.
    pub fn control_changed(&self, ours: bool) -> bool {
        let mut inner = self.lock();
        if !ours {
            return inner.lease.take().is_some();
        }
        if inner.lease.is_none()
            && let Some(holder) = inner.taken.clone()
        {
            inner.lease = Some(holder);
            inner.lease_seen = Instant::now();
            return true;
        }
        false
    }

    /// 붙지 않은 동안 누른 정지 키를 적어 둔다.
    pub fn miss_stop(&self, sender: &str) {
        self.lock().missed_stop = Some(sender.to_owned());
    }

    /// 붙지 않은 동안 누른 정지 키 (보낸 모듈). 잠금을 걸 때까지 둔다.
    pub fn missed_stop(&self) -> Option<String> {
        self.lock().missed_stop.clone()
    }

    /// 다시 붙어 잠금을 걸었다.
    pub fn clear_missed_stop(&self) {
        self.lock().missed_stop = None;
    }

    /// 임대 신호: 쥔 모듈이 보낸 것만 센다.
    pub fn saw_lease(&self, sender: &str) {
        let mut inner = self.lock();
        if inner.lease.as_ref().is_some_and(|h| h.module == sender) {
            inner.lease_seen = Instant::now();
        }
    }

    /// 임대 신호가 `timeout` 넘게 오지 않았으면 임대를 풀고 쥐었던 모듈을 돌려준다.
    pub fn lease_expired(&self, timeout: Duration) -> Option<String> {
        let mut inner = self.lock();
        if inner.lease.is_some() && inner.lease_seen.elapsed() > timeout {
            inner.taken = None;
            inner.lease.take().map(|holder| holder.module)
        } else {
            None
        }
    }

    /// 장면.
    pub fn scene(&self) -> BusScene {
        self.lock().scene.clone()
    }

    /// 장면을 바꾼다 (틀리면 그대로 둔다).
    pub fn set_scene(&self, scene: BusScene) {
        self.lock().scene = scene;
    }

    /// 마지막 상태 (셀 좌표계).
    pub fn last_state(&self) -> Option<State> {
        self.lock().last.clone()
    }

    /// 버스에 낼 장면: 붙인 물체는 마지막 상태의 팔 자세 자리에 둔다.
    pub fn scene_state(&self) -> SceneState {
        let inner = self.lock();
        let link6 = match (&inner.link, inner.last.as_ref().and_then(joints)) {
            (Some(link), Some(q)) => Some(link.link6_in_cell(&q)),
            _ => None,
        };
        inner.scene.state(link6.as_ref())
    }
}

fn robot_state(inner: &Inner) -> RobotState {
    RobotState {
        connected: inner.link.is_some(),
        controller: inner.last.clone(),
        lease: inner.lease.clone(),
        scene: inner.scene.fingerprint(),
    }
}

/// 로봇 정보의 컨트롤러 쪽 (인사의 답에서).
fn controller_info(welcome: &Welcome) -> ControllerInfo {
    let limits = welcome.limits.as_ref();
    ControllerInfo {
        controller: welcome.controller.clone(),
        backend: welcome.backend,
        base: welcome.base.clone().unwrap_or(horibot_api::Pose {
            xyz_mm: [0.0; 3],
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        }),
        kinematics_hash: welcome.kinematics_hash.clone(),
        collision_hash: welcome.collision_hash.clone(),
        installation_hash: welcome.installation_hash.clone(),
        calibration_hash: welcome.calibration_hash.clone(),
        tool: welcome.tool.clone(),
        poses: welcome.poses.clone(),
        temp_warn_c: limits.map_or(f64::NAN, |l| l.temp_warn_c),
        temp_rest_c: limits.map_or(f64::NAN, |l| l.temp_rest_c),
        gripper_max_width_mm: limits.and_then(|l| l.gripper_max_width_mm),
    }
}

/// 상태의 자세(끝점, 링크, 플랜지)를 셀 좌표계로.
pub fn to_cell(frame: &CellFrame, state: &State) -> State {
    let mut out = state.clone();
    out.tcp = state.tcp.as_ref().map(|p| frame.to_cell(p));
    out.flange = state.flange.as_ref().map(|p| frame.to_cell(p));
    out.links = state.links.as_ref().map(|links| {
        let mut cell = links.clone();
        for link in &mut cell {
            *link = frame.to_cell(link);
        }
        cell
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn holder(module: &str) -> LeaseHolder {
        LeaseHolder {
            module: module.to_owned(),
            app: "jenga".to_owned(),
        }
    }

    /// 끊긴 임대의 정지로 난 "주인 없음"이 다시 받은 조종권의 답보다 늦게 와도 새 임대는 "내 것"에서 되살아난다.
    /// 사람 쪽이 가져가거나 이 모듈이 끝낸 임대는 되살리지 않는다.
    #[test]
    fn a_late_control_event_does_not_end_a_new_lease() {
        let shared = Shared::new("horibot", "hash");
        shared.begin_take();
        shared.take_lease(holder("jenga-game"));
        assert!(shared.control_changed(false), "늦게 온 주인 없음");
        assert_eq!(shared.lease(), None);
        assert!(shared.control_changed(true), "뒤따르는 내 것");
        assert_eq!(shared.lease(), Some(holder("jenga-game")));
        // 사람 쪽이 가져갔다: 받기를 새로 시작하면 앞선 것은 되살리지 않는다
        assert!(shared.control_changed(false));
        shared.begin_take();
        assert!(!shared.control_changed(true));
        assert_eq!(shared.lease(), None);
        // 이 모듈이 끝낸 임대 (돌려주기, 정지 키, 신호 끊김)
        shared.take_lease(holder("jenga-game"));
        assert!(shared.end_lease());
        assert!(!shared.control_changed(true));
        assert_eq!(shared.lease(), None);
        shared.take_lease(holder("jenga-game"));
        // 신호가 끊긴 임대: 받은 뒤 시간이 흘러야 끝난다 (같은 순간에 물으면 흐른 시간이 0이다)
        std::thread::sleep(Duration::from_millis(2));
        assert_eq!(
            shared.lease_expired(Duration::from_millis(1)).as_deref(),
            Some("jenga-game")
        );
        assert!(!shared.control_changed(true));
    }

    /// 끝 이벤트의 짝은 연결 번호까지 맞아야 꺼낸다 (다시 붙은 연결은 명령 번호가 1부터다).
    #[test]
    fn an_end_pairs_with_the_session_and_the_command() {
        let shared = Shared::new("horibot", "hash");
        let waiting = Waiting {
            module: "jenga-game".to_owned(),
            request: 7,
        };
        shared.expect_end(1, 5, waiting.clone(), None);
        assert!(shared.line_busy());
        assert_eq!(shared.take_end(2, 5), None);
        assert_eq!(shared.take_end(1, 5), Some(waiting));
        assert!(!shared.line_busy());
    }
}
