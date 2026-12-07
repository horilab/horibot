//! 임대, 정지, 사람 확인 (0050의 7, 12, 0046의 8).
//!
//! - 임대 신호: 조종권을 쥔 모듈이 [`LEASE_PERIOD_MS`]마다 낸다. [`LEASE_TIMEOUT_MS`] 동안 오지 않으면 정지를 보내고
//!   (컨트롤러가 팔을 세우고 줄을 비우며 조종권을 푼다) `lease_lost`를 낸다. 시간은 벽시계로 잰다: 신호를 내는 쪽도
//!   벽시계로 낸다 (시뮬레이션이 빨라도 끊김을 잘못 보지 않는다).
//! - 정지 키(로봇, 셀): 누구나 낸다. 사람이 누른 것이라 잠금을 먼저 걸고(응용이 조종하던 움직임이 서고 줄을 버린다)
//!   정지를 보낸다. 정지는 조종권을 풀고, 잠금이 있어 응용이 다시 받아도 사람이 확인하기 전에는 움직이지 못한다
//!   (0050의 7). 응용이 스스로 서는 것은 정지 키가 아니라 줄 비우기와 멈춤이다.
//! - 사람 확인 키(로봇, 셀): 라우터의 접근 규칙으로 백엔드만 낸다. 컨트롤러에 사람 확인을 넘기는 곳은 이 파일의
//!   [`Core::on_confirm`] 하나다.
//! - 사람 쪽이 조종권을 가져가면(조종권 바뀜 이벤트의 새 주인이 이 모듈이 아니다) 임대를 푼다. 컨트롤러가 잠금을
//!   걸고 도는 명령을 버린다.

use std::time::Duration;

#[cfg(doc)]
use horibot_api::bus::LEASE_PERIOD_MS;
use horibot_api::bus::{FromRobot, LEASE_TIMEOUT_MS, RobotEvent};
use horibot_api::{Confirm, Event, Lock, ReplyCode, ToController};

use super::Core;

/// 임대 지킴이가 보는 간격
const LEASE_CHECK: Duration = Duration::from_millis(50);

impl Core {
    /// 임대 신호를 받았다: 쥔 모듈이 보낸 것만 센다.
    pub fn on_lease(&self, sender: &str) {
        self.shared.saw_lease(sender);
    }

    /// 임대 지킴이: 끊긴 임대를 세우고 놓는다.
    pub async fn watch_lease(&self) {
        let timeout = Duration::from_millis(LEASE_TIMEOUT_MS);
        let mut ticker = tokio::time::interval(LEASE_CHECK);
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            ticker.tick().await;
            if let Some(module) = self.shared.lease_expired(timeout) {
                eprintln!(
                    "{module}의 임대 신호가 {} s 오지 않아 팔을 세우고 조종권을 놓는다",
                    timeout.as_secs_f64()
                );
                self.send_or_log(ToController::Stop, "정지").await;
                self.bus
                    .put(
                        &self.bus.keys.events,
                        FromRobot::Event(RobotEvent::LeaseLost { module }),
                        false,
                    )
                    .await;
                self.publish_state().await;
            }
        }
    }

    /// 정지 키: 잠금을 걸고 정지를 보낸다. 임대도 풀린다 (정지가 조종권을 푼다).
    pub async fn on_stop(&self, sender: &str) {
        let lock = Lock {
            reason: format!("정지 키를 눌렀다 ({sender})"),
        };
        self.send_or_log(ToController::Lock(lock), "잠금").await;
        self.send_or_log(ToController::Stop, "정지").await;
        if self.shared.lease().is_some() {
            self.shared.set_lease(None);
            self.publish_state().await;
        }
    }

    /// 사람 확인 키: 컨트롤러에 사람 확인을 넘긴다 (컨트롤러는 로봇 모듈 손님에게서만 받는다, 0050의 7). 넘기는
    /// 곳은 여기 하나다.
    pub async fn on_confirm(&self, confirm: Confirm) {
        self.send_or_log(ToController::RelayConfirm(confirm), "사람 확인")
            .await;
    }

    /// 컨트롤러 이벤트를 옮기기 전에 본다: 사람 쪽이 조종권을 가져갔으면 임대를 푼다.
    pub async fn on_controller_event(&self, event: &Event, session: u64) {
        if let Event::ControlChanged { owner } = event {
            let ours = owner
                .as_ref()
                .is_some_and(|client| client.session == Some(session));
            if !ours && self.shared.lease().is_some() {
                self.shared.set_lease(None);
                self.publish_state().await;
            }
        }
    }

    /// 컨트롤러에 보낸다. 받지 않았거나 붙지 않았으면 남기기만 한다 (흘림 키에는 답할 곳이 없다).
    async fn send_or_log(&self, command: ToController, what: &str) {
        let Some(link) = self.shared.link() else {
            eprintln!("컨트롤러에 붙지 않아 {what}을 보내지 못했다");
            return;
        };
        match link.robot.request(command).await {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => {}
            Ok((_, reply)) => eprintln!(
                "컨트롤러가 {what}을 받지 않았다: {}",
                reply.detail.unwrap_or_default()
            ),
            Err(e) => eprintln!("{what}을 보내지 못했다: {e}"),
        }
    }

    /// 지금 로봇 상태를 낸다 (임대나 장면이 바뀌었을 때).
    pub async fn publish_state(&self) {
        self.bus
            .put(
                &self.bus.keys.state,
                FromRobot::State(Box::new(self.shared.robot_state())),
                false,
            )
            .await;
    }
}
