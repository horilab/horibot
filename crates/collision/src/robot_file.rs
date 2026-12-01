//! 로봇 모델 파일: 컨트롤러가 로봇 설정과 설치 설정에서 꺼내 PC의 모듈에 내주는 값 (docs/decisions/0046의 5, 9,
//! 0023의 1). 로봇 모듈(장면과 길 찾기)과 카메라 캘리브레이션 모듈이 이 파일 하나로 같은 로봇 모델을 쓴다:
//! 모듈이 로봇 설정을 따로 읽으면 모델이 두 벌이 된다.
//!
//! 컨트롤러의 `model` 명령이 쓴다 (`cargo run -p horibot-controller -- model --out <파일>`). 길이는 m, 각은 rad,
//! 여유와 평면은 mm다. 나중에 로봇 모듈이 컨트롤러에 붙으면 같은 값을 인사에서 받는다.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use horibot_kinematics::Kinematics;
use serde::{Deserialize, Serialize};

use crate::{CollisionSettings, Fingers, Model, RestContact, Robot, SafetyPlane};

/// 로봇 모델 파일.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotFile {
    /// 기구학의 지문 (API 인사의 `kinematics_hash`와 같다)
    pub kinematics_hash: String,
    /// 관절마다 부모 좌표계에서 본 원점 [m] (영점 자세에서 모든 링크 좌표계가 베이스와 같은 방향)
    pub origins_m: [[f64; 3]; 6],
    /// 관절 축 (부모 좌표계)
    pub axes: [[f64; 3]; 6],
    /// 플랜지: J6 좌표계에서 본 회전(행이 먼저)과 위치 [m]
    pub flange_rotation: [[f64; 3]; 3],
    pub flange_position_m: [f64; 3],
    /// 도구 끝점: 플랜지 좌표계에서 본 위치 [m] (설치 설정)
    pub tool_m: [f64; 3],
    /// 관절마다 소프트 한계 [아래, 위] [rad]
    pub limits_rad: [[f64; 2]; 6],
    /// 이름 붙은 자세 [rad]
    pub poses_rad: BTreeMap<String, [f64; 6]>,
    /// 부딪힘 검사의 여유 [mm]
    pub margin_mm: f64,
    /// 안전 평면 (설치 설정)
    pub planes: Vec<PlaneFile>,
    /// 쉬는 자세의 닿음
    pub rest_contact: Option<RestContactFile>,
    /// 달린 그리퍼의 다 벌린 열림 폭 [mm]. 그리퍼가 없으면 없다
    pub gripper_max_width_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlaneFile {
    pub name: String,
    pub normal: [f64; 3],
    pub offset_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RestContactFile {
    pub groups: [String; 2],
    pub to: String,
    pub within_rad: f64,
}

impl RobotFile {
    /// 기구학, 부딪힘 검사의 기준, 한계, 자세, 그리퍼 폭으로 만든다 (컨트롤러가 부른다).
    pub fn new(
        kinematics: &Kinematics,
        collision: &CollisionSettings,
        limits: [[f64; 2]; 6],
        poses: &BTreeMap<String, [f64; 6]>,
        gripper_max_width: Option<f64>,
    ) -> Self {
        Self {
            kinematics_hash: kinematics.fingerprint(),
            origins_m: *kinematics.origins(),
            axes: kinematics.axes(),
            flange_rotation: kinematics.flange_rotation(),
            flange_position_m: kinematics.flange_position(),
            tool_m: kinematics.tool(),
            limits_rad: limits,
            poses_rad: poses.clone(),
            margin_mm: collision.margin_mm,
            planes: collision
                .planes
                .iter()
                .map(|p| PlaneFile {
                    name: p.name.clone(),
                    normal: p.normal,
                    offset_mm: p.offset_mm,
                })
                .collect(),
            rest_contact: collision.rest_contact.as_ref().map(|c| RestContactFile {
                groups: c.groups.clone(),
                to: c.to.clone(),
                within_rad: c.within,
            }),
            gripper_max_width_mm: gripper_max_width,
        }
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        let file: Self =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let kinematics = file.kinematics()?;
        if kinematics.fingerprint() != file.kinematics_hash {
            return Err(format!(
                "{}: 기구학 지문이 {}인데 값으로 셈하면 {}다",
                path.display(),
                file.kinematics_hash,
                kinematics.fingerprint()
            ));
        }
        Ok(file)
    }

    pub fn kinematics(&self) -> Result<Kinematics, String> {
        Ok(Kinematics::new(
            self.origins_m,
            self.axes,
            self.flange_rotation,
            self.flange_position_m,
        )?
        .with_tool(self.tool_m))
    }

    pub fn collision(&self) -> CollisionSettings {
        CollisionSettings {
            margin_mm: self.margin_mm,
            planes: self
                .planes
                .iter()
                .map(|p| SafetyPlane {
                    name: p.name.clone(),
                    normal: p.normal,
                    offset_mm: p.offset_mm,
                })
                .collect(),
            rest_contact: self.rest_contact.as_ref().map(|c| RestContact {
                groups: c.groups.clone(),
                to: c.to.clone(),
                within: c.within_rad,
            }),
        }
    }

    /// 형상 자료(`dir`, 보통 `data/collision`)로 부딪힘 검사를 만든다.
    pub fn model(&self, dir: &Path, fingers: Fingers) -> Result<Model, String> {
        let kinematics = self.kinematics()?;
        let collision = self.collision();
        Model::load(
            dir,
            &Robot {
                kinematics: &kinematics,
                collision: &collision,
                poses: &self.poses_rad,
                gripper_max_width: self.gripper_max_width_mm,
            },
            fingers,
        )
    }

    /// 이름 붙은 자세 [rad].
    pub fn pose(&self, name: &str) -> Option<[f64; 6]> {
        self.poses_rad.get(name).copied()
    }
}
