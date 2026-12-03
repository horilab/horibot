//! 무게 모형과 버팀 토크 (docs/decisions/0049의 5): 자세마다 관절이 중력을 버티려고 내야 하는 토크.
//!
//! 관절 각 보정이 쓴다: 서보가 읽은 각과 실제 각의 차는 관절이 버티는 토크를 따른다. 무게 모형은 링크마다 질량과
//! 무게 중심 하나다 (`data/masses.json`, 설계 코드 `horibot_design.masses`가 쓴다). 토크는 설계 기구학(축 기울기
//! 없이)으로 셈한다: 표를 맞춘 풀이와 같은 셈이다 (`horibot_camera_calibration.correction`).

use crate::{Kinematics, Vec3, add, cross, dot, mat_vec, sub};

/// 무게 모형: 링크 1 ~ 6의 질량 [kg]과 링크 좌표계에서 본 무게 중심 [m].
#[derive(Debug, Clone, PartialEq)]
pub struct Masses {
    /// 중력 가속도 [m/s²]
    pub gravity: f64,
    pub mass: [f64; 6],
    pub center: [Vec3; 6],
}

/// 링크 6에 든 짐: 질량 [kg]과 링크 6 좌표계에서 본 자리 [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Payload {
    pub mass: f64,
    pub center: Vec3,
}

impl Masses {
    /// 값을 검사해 만든다.
    pub fn new(gravity: f64, mass: [f64; 6], center: [Vec3; 6]) -> Result<Self, String> {
        if !(gravity.is_finite() && gravity > 0.0) {
            return Err(format!("중력 가속도는 0보다 큰 수다: {gravity}"));
        }
        for k in 0..6 {
            if !(mass[k].is_finite() && mass[k] >= 0.0) {
                return Err(format!(
                    "링크 {}의 질량은 0 이상의 수다: {}",
                    k + 1,
                    mass[k]
                ));
            }
            if !center[k].iter().all(|v| v.is_finite() && v.abs() < 2.0) {
                return Err(format!(
                    "링크 {}의 무게 중심이 수가 아니거나 2 m 밖이다: {:?}",
                    k + 1,
                    center[k]
                ));
            }
        }
        Ok(Self {
            gravity,
            mass,
            center,
        })
    }

    /// 자세 `q` [rad]에서 관절마다 버티는 토크 [N·m] (관절 축 방향 기준). `kinematics`의 축 기울기는 보지 않는다.
    pub fn holding_torques(
        &self,
        kinematics: &Kinematics,
        q: &[f64; 6],
        payload: Option<Payload>,
    ) -> [f64; 6] {
        let frames = kinematics.untilted().link_frames(q);
        let axes = kinematics.axes();
        let joint_axes: [Vec3; 6] = std::array::from_fn(|k| mat_vec(&frames[k].rotation, &axes[k]));
        let mut out = [0.0; 6];
        let mut push = |link: usize, center: &Vec3, mass: f64| {
            if mass <= 0.0 {
                return;
            }
            let frame = &frames[link];
            let position = add(frame.position, mat_vec(&frame.rotation, center));
            let force = [0.0, 0.0, -self.gravity * mass];
            // 관절 i는 링크 i부터 끝까지를 움직여, 그 뒤에 달린 질량만 관절 i에 걸린다
            for i in 0..=link {
                out[i] -= dot(
                    joint_axes[i],
                    cross(sub(position, frames[i].position), force),
                );
            }
        };
        for k in 0..6 {
            push(k, &self.center[k], self.mass[k]);
        }
        if let Some(payload) = payload {
            push(5, &payload.center, payload.mass);
        }
        out
    }
}
