//! 부딪힘 검사 (docs/decisions/0041-collision-checking.md). 검사는 로봇 모듈과 같이 쓰려고 뗀
//! `horibot-collision` 크레이트이고 (0046의 7), 여기에는 로봇 설정에서 검사에 드는 값을 꺼내 읽는 일만 있다.
//! 경로는 그대로 `crate::collision`이다.

use std::path::Path;

pub use horibot_collision::*;

use crate::settings::Settings;

/// 로봇 설정 옆의 `collision/`을 읽는다. 로봇 설정에 `[collision]`이 있어야 한다. 그리퍼는 로봇 설정에 있을 때만
/// 넣고, 손가락은 `fingers`대로 둔다.
pub fn load(dir: &Path, settings: &Settings, fingers: Fingers) -> Result<Model, String> {
    let collision = settings
        .collision
        .as_ref()
        .ok_or("로봇 설정에 [collision]이 없다 (0041)")?;
    let robot = Robot {
        kinematics: &settings.kinematics,
        collision,
        poses: &settings.poses,
        gripper_max_width: settings.gripper.as_ref().map(|gripper| gripper.max_width),
    };
    Model::load(dir, &robot, fingers)
}
