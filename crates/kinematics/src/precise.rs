//! 정밀하게 서기의 운용 규칙 (docs/decisions/0049-wrist-camera-calibration.md의 운용 규칙, 0050의 4): 같은 자리로
//! 돌아올 때 흩어짐을 줄이는 같은 마지막 움직임과, 서 있는 동안 서보가 헌팅하거나 위로·아래로 다르게 서는 버팀
//! 토크 띠. 컨트롤러의 계획만 받기와 로봇 모듈의 길 찾기가 같이 쓴다 (한 벌만 둔다).

use crate::Kinematics;
use crate::statics::{Masses, Payload};

/// 같은 마지막 움직임: 정밀하게 서는 자세에는 J1 ~ J5를 모두 이만큼 [°] 아래인 자리에서 곧게 다가간다 (2026-12-04
/// 넷째 판: 같은 마지막 움직임으로 선 사진의 흩어짐이 보드에서 0.26 mm, 다른 마지막 움직임은 0.88 mm)
pub const APPROACH_DEG: f64 = 4.0;
/// J3이 헌팅하는 버팀 토크 띠 [N·m]: |τ3|가 이보다 작으면 0.44 ~ 0.62°를 0.25초 주기로 오갔다 (넷째 판, 설계 토크
/// −81 ~ +64 mN·m)
pub const J3_HUNTING_NM: f64 = 0.10;
/// J2가 위로·아래로 다가갈 때 0.5° 다르게 서는 버팀 토크 띠 [N·m] (넷째 판, 토크 0 둘레의 틈)
pub const J2_GAP_NM: (f64, f64) = (-0.15, 0.25);

/// 정밀하게 서는 자세에 다가가는 자리 [rad]: J1 ~ J5를 [`APPROACH_DEG`] 아래로. 관절의 아래 한계 밖이면 없다.
pub fn approach_point(to: &[f64; 6], lower: &[f64; 6]) -> Option<[f64; 6]> {
    let mut pre = *to;
    for (k, angle) in pre.iter_mut().enumerate().take(5) {
        *angle -= APPROACH_DEG.to_radians();
        if *angle < lower[k] {
            return None;
        }
    }
    Some(pre)
}

/// 버팀 토크 띠에 든 관절 하나.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InBand {
    /// 관절 (1 ~ 6)
    pub joint: u8,
    /// 그 자세의 버팀 토크 [N·m]
    pub torque: f64,
    /// 띠 [N·m]: 이 사이다
    pub band: (f64, f64),
}

impl InBand {
    /// 사람이 읽는 글.
    pub fn describe(&self) -> String {
        if self.joint == 3 {
            format!(
                "J3 버팀 토크 {:+.0} mN·m가 헌팅 띠(±{:.0}) 안이다: 서 있는 동안 0.5°쯤 오간다",
                self.torque * 1e3,
                self.band.1 * 1e3
            )
        } else {
            format!(
                "J{} 버팀 토크 {:+.0} mN·m가 틈 띠({:+.0} ~ {:+.0}) 안이다: 다가가는 쪽에 따라 0.5° 다르게 선다",
                self.joint,
                self.torque * 1e3,
                self.band.0 * 1e3,
                self.band.1 * 1e3
            )
        }
    }
}

/// 자세 `q` [rad]의 버팀 토크가 든 띠 (없으면 빈 목록). `kinematics`는 설계 기구학이다 (축 기울기는 보지 않는다).
pub fn bands(
    masses: &Masses,
    kinematics: &Kinematics,
    q: &[f64; 6],
    payload: Option<Payload>,
) -> Vec<InBand> {
    let tau = masses.holding_torques(kinematics, q, payload);
    let mut found = Vec::new();
    if tau[1] > J2_GAP_NM.0 && tau[1] < J2_GAP_NM.1 {
        found.push(InBand {
            joint: 2,
            torque: tau[1],
            band: J2_GAP_NM,
        });
    }
    if tau[2].abs() < J3_HUNTING_NM {
        found.push(InBand {
            joint: 3,
            torque: tau[2],
            band: (-J3_HUNTING_NM, J3_HUNTING_NM),
        });
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_approach_point_is_four_degrees_below_on_j1_to_j5() {
        let to = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
        let pre = approach_point(&to, &[-1.0; 6]).unwrap();
        for k in 0..5 {
            assert!((to[k] - pre[k] - APPROACH_DEG.to_radians()).abs() < 1e-12);
        }
        assert_eq!(pre[5], to[5]);
        // 아래 한계에 닿으면 없다
        assert!(approach_point(&to, &[0.1; 6]).is_none());
    }
}
