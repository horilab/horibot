//! 설치 설정 (`installation.toml`, docs/decisions/0044-controller-structure.md의 3, 0047-controller-service.md의 7):
//! 로봇을 놓는 자리나 단 도구가 바뀔 때 바꾸는 값이다. 로봇을 고쳐 만들 때 바뀌는 로봇 설정(`data/robot.toml`)과
//! 따로 둔다.
//!
//! - 셀 안에서 이 로봇을 부르는 이름과, 셀 좌표계에서 본 베이스 자리 ([0046]의 2의 셀). 컨트롤러는 쓰지 않고 알리기만
//!   한다: 컨트롤러 API의 자세는 베이스 기준이고, 셀 기준으로 바꾸는 것은 로봇 모듈이다.
//! - 지금 단 도구의 이름과 끝점 (0043의 4, 0044의 4). 끝점은 기구학(로봇 모델 한 곳)에 단다 ([`Settings::install`]).
//! - 사람이 서는 쪽 (0043): 직교 조그(베이스 기준)의 왼쪽·오른쪽·멀리·가까이가 이 기준이다.
//! - 안전 평면 (0023의 1): 팔과 도구가 넘지 않을 면. 부딪힘 검사가 본다 (0041).
//! - 화면이 볼 카메라 (0048의 5): 이름, 단 자리, 미리보기를 내는 카메라 파이. 인사의 답에 싣기만 한다.
//! - 준비 자세 (적지 않아도 된다): 컨트롤러 서비스가 일어날 때 가는 자세 (쉬러 갈 때는 곧은 길이 막힐 때만 거친다).
//!   없으면 로봇 설정의 홈 자세다. 책상에 놓은 물체가 홈 자세에 가까울 때 그 설치에서만 바꾼다.
//!
//! 레포의 `data/installation.toml`(로봇 설정 옆)이 처음 값이자 PC 시뮬레이션이 쓰는 값이다. 컨트롤러 파이에는 처음
//! 설정이 [`PI_PATH`]로 한 번 깔고, 배포는 덮지 않는다 ([`default_path`]). 지문은 줄바꿈을 LF로 맞춘 내용의 SHA-256
//! 앞 8자리다: 기록과 인사의 답에 남겨 바뀐 것을 알아본다 (0023). 모르는 키가 있으면 읽을 때 실패하고, 문제가
//! 여럿이면 한 번에 모두 알린다.
//!
//! [0046]: https://github.com/horilab/horibot/blob/main/docs/decisions/0046-software-foundation.md

use std::fs;
use std::path::{Path, PathBuf};

use horibot_api::CameraInfo;
use serde::Deserialize;

use crate::settings::SafetyPlane;
#[cfg(doc)]
use crate::settings::Settings;

/// 컨트롤러 파이의 설치 설정. 처음 설정이 레포의 처음 값을 한 번 깔고, 배포는 덮지 않는다
pub const PI_PATH: &str = "/var/lib/horilab/settings/installation.toml";
/// 처음 값의 파일 이름: 로봇 설정과 같은 폴더에 있다 (레포와 판 폴더의 `data/`)
pub const FILE_NAME: &str = "installation.toml";

/// 도구 끝점이 플랜지에서 이보다 멀면 받지 않는다 [mm]: 단위를 잘못 적은 값을 막는다 (그리퍼 끝점은 90 mm 남짓)
const MAX_TCP_MM: f64 = 500.0;

/// 읽고 검사한 설치 설정.
#[derive(Debug, Clone, PartialEq)]
pub struct Installation {
    /// 셀 안에서 이 로봇을 부르는 이름 (버스 키에 쓴다)
    pub robot: String,
    /// 셀 좌표계에서 본 베이스 좌표계의 원점 [mm]
    pub base_xyz_mm: [f64; 3],
    /// 셀 좌표계에서 본 베이스 좌표계의 회전 사원수 (x, y, z, w)
    pub base_quat_xyzw: [f64; 4],
    /// 지금 단 도구의 이름
    pub tool: String,
    /// 도구 끝점: 플랜지 좌표계(z가 J6 축의 바깥쪽)에서 본 위치 [m]
    pub tcp: [f64; 3],
    /// 사람이 팔을 보는 방향 [rad]: 베이스 x에서 z 둘레로 잰 각
    pub facing: f64,
    /// 안전 평면 (베이스 좌표계)
    pub planes: Vec<SafetyPlane>,
    /// 화면이 볼 카메라
    pub cameras: Vec<CameraInfo>,
    /// 준비 자세 (J1 ~ J6) [rad]: 있으면 컨트롤러 서비스가 일어날 때 홈 자세 대신 여기로 간다. 쉬러 갈 때는 곧은 길이
    /// 막힐 때만 홈 자세 대신 여기를 거친다. 책상의 물체가 홈 자세에 가까울 때 쓴다 (2026-12-02: 다이얼 받침이 홈
    /// 자세에서 28 mm라 J1을 돌린 대기 자세로 일어나게 했다). 소프트 한계는 서비스가 로봇 설정과 맞춰 본다
    pub ready: Option<[f64; 6]>,
    /// 지문: 줄바꿈을 LF로 맞춘 내용의 SHA-256 앞 8자리 (16진수)
    pub fingerprint: String,
    /// 읽은 글 그대로 (기록에 남긴다)
    pub text: String,
}

/// `--installation`을 주지 않았을 때 읽을 파일: 컨트롤러 파이에 깔린 것이 있으면 그것, 없으면 로봇 설정 옆의 처음
/// 값 (부딪힘 검사의 형상 `collision/`을 찾는 것과 같다).
pub fn default_path(robot_settings: &Path) -> PathBuf {
    let pi = Path::new(PI_PATH);
    if pi.is_file() {
        pi.to_path_buf()
    } else {
        robot_settings
            .parent()
            .map_or_else(|| PathBuf::from(FILE_NAME), |dir| dir.join(FILE_NAME))
    }
}

/// 내용의 지문: 줄바꿈을 LF로 맞춘 글의 SHA-256 앞 8자리 (16진수). 같은 내용이면 어느 PC에서 읽어도 같다.
pub fn fingerprint(text: &str) -> String {
    horibot_kinematics::short_hash(text)
}

/// 카메라 파이 이름: 주소의 맨 앞 이름(`hori2.home.…`)에 그대로 쓰므로 소문자, 숫자, `-`만 받고 63자 안이며
/// `-`로 시작하거나 끝나지 않는다.
fn valid_host(host: &str) -> bool {
    !host.is_empty()
        && host.len() <= 63
        && !host.starts_with('-')
        && !host.ends_with('-')
        && host
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
}

/// 로봇 이름: 버스 키와 폴더 이름에 그대로 쓰므로 소문자, 숫자, `-`, `_`만 받고 소문자나 숫자로 시작한다.
fn valid_name(name: &str) -> bool {
    let mut chars = name.chars();
    chars
        .next()
        .is_some_and(|c| c.is_ascii_lowercase() || c.is_ascii_digit())
        && chars.all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == '_')
}

impl Installation {
    /// 파일을 읽어 검사한다.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// 글을 읽어 검사한다.
    pub fn parse(text: &str) -> Result<Self, String> {
        let file: InstallationFile = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut problems = Vec::new();
        if !valid_name(&file.robot) {
            problems.push(format!(
                "robot은 소문자나 숫자로 시작하고 소문자, 숫자, -, _만 쓴다 (버스 키에 쓴다): {:?}",
                file.robot
            ));
        }
        if !file.base.xyz_mm.iter().all(|v| v.is_finite()) {
            problems.push(format!(
                "base.xyz_mm에 수가 아닌 값이 있다: {:?}",
                file.base.xyz_mm
            ));
        }
        let size = file
            .base
            .quat_xyzw
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        if !(size.is_finite() && (size - 1.0).abs() < 1e-6) {
            problems.push(format!(
                "base.quat_xyzw는 크기 1인 사원수다: {:?}",
                file.base.quat_xyzw
            ));
        }
        if file.tool.name.trim().is_empty() {
            problems.push("tool.name이 비었다".to_owned());
        }
        let reach = file.tool.tcp_mm.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(reach.is_finite() && reach <= MAX_TCP_MM) {
            problems.push(format!(
                "tool.tcp_mm는 플랜지에서 {MAX_TCP_MM} mm 안의 점이다: {:?}",
                file.tool.tcp_mm
            ));
        }
        if !file.operator.facing_deg.is_finite() {
            problems.push(format!(
                "operator.facing_deg가 수가 아니다: {}",
                file.operator.facing_deg
            ));
        }
        let mut planes: Vec<SafetyPlane> = Vec::new();
        for plane in &file.planes {
            if plane.name.trim().is_empty() {
                problems.push("planes: 이름이 빈 평면이 있다".to_owned());
            } else if planes.iter().any(|known| known.name == plane.name) {
                problems.push(format!("planes {}: 같은 이름의 평면이 또 있다", plane.name));
            }
            let size = plane.normal.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !(size.is_finite() && (size - 1.0).abs() < 1e-6) {
                problems.push(format!(
                    "planes {}: normal은 단위 벡터다: {:?}",
                    plane.name, plane.normal
                ));
            }
            if !plane.offset_mm.is_finite() {
                problems.push(format!("planes {}: offset_mm가 수가 아니다", plane.name));
            }
            planes.push(SafetyPlane {
                name: plane.name.clone(),
                normal: plane.normal,
                offset_mm: plane.offset_mm,
            });
        }
        for (k, camera) in file.cameras.iter().enumerate() {
            if camera.name.trim().is_empty() {
                problems.push("cameras: 이름이 빈 카메라가 있다".to_owned());
            } else if file.cameras[..k].iter().any(|c| c.name == camera.name) {
                problems.push(format!(
                    "cameras {}: 같은 이름의 카메라가 또 있다",
                    camera.name
                ));
            }
            if !valid_host(&camera.host) {
                problems.push(format!(
                    "cameras {}: host는 카메라 파이 이름이다 (소문자, 숫자, -): {:?}",
                    camera.name, camera.host
                ));
            }
            if let Some(url) = &camera.url
                && !(url.starts_with("ws://") || url.starts_with("wss://"))
            {
                problems.push(format!(
                    "cameras {}: url은 ws:// 나 wss://로 시작한다: {url:?}",
                    camera.name
                ));
            }
        }
        if let Some(ready) = &file.ready
            && !ready.pose_deg.iter().all(|v| v.is_finite())
        {
            problems.push(format!(
                "ready.pose_deg에 수가 아닌 값이 있다: {:?}",
                ready.pose_deg
            ));
        }
        if !problems.is_empty() {
            return Err(format!(
                "고칠 것 {}가지\n- {}",
                problems.len(),
                problems.join("\n- ")
            ));
        }
        Ok(Self {
            robot: file.robot,
            base_xyz_mm: file.base.xyz_mm,
            base_quat_xyzw: file.base.quat_xyzw,
            tool: file.tool.name,
            tcp: file.tool.tcp_mm.map(|v| v * 1e-3),
            facing: file.operator.facing_deg.to_radians(),
            planes,
            cameras: file.cameras,
            ready: file.ready.map(|ready| ready.pose_deg.map(f64::to_radians)),
            fingerprint: fingerprint(text),
            text: text.to_owned(),
        })
    }

    /// 사람이 볼 요약.
    pub fn summary(&self) -> String {
        let mm = |v: f64| (v * 1e4).round() / 10.0 + 0.0; // + 0.0: -0을 0으로
        let planes: Vec<String> = self
            .planes
            .iter()
            .map(|p| {
                format!(
                    "{} (normal {:?}, {} mm)",
                    p.name,
                    p.normal.map(|v| v + 0.0),
                    p.offset_mm + 0.0
                )
            })
            .collect();
        let cameras: Vec<String> = self
            .cameras
            .iter()
            .map(|c| match &c.url {
                Some(url) => format!("{} ({url})", c.name),
                None => format!("{} ({})", c.name, c.host),
            })
            .collect();
        let [x, y, z] = self.base_xyz_mm.map(|v| v + 0.0);
        let ready = match self.ready {
            Some(q) => format!(
                "{:?}° (일어날 때 간다)",
                q.map(|v| (v.to_degrees() * 10.0).round() / 10.0 + 0.0)
            ),
            None => "홈 자세".to_owned(),
        };
        format!(
            "로봇 이름 {} | 셀 안 베이스 ({x}, {y}, {z}) mm, 회전 {:?}\n도구 {}: 끝점 플랜지에서 ({}, {}, {}) mm | \
             사람이 팔을 보는 방향 {}°\n안전 평면: {}\n카메라: {}\n준비 자세: {ready}\n",
            self.robot,
            self.base_quat_xyzw.map(|v| v + 0.0),
            self.tool,
            mm(self.tcp[0]),
            mm(self.tcp[1]),
            mm(self.tcp[2]),
            ((self.facing.to_degrees() * 10.0).round() / 10.0) + 0.0,
            if planes.is_empty() {
                "없다".to_owned()
            } else {
                planes.join(", ")
            },
            if cameras.is_empty() {
                "없다".to_owned()
            } else {
                cameras.join(", ")
            }
        )
    }
}

/// 파일 그대로의 모양. 읽은 뒤 검사해 [`Installation`]으로 바꾼다.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct InstallationFile {
    robot: String,
    base: BaseFile,
    tool: ToolFile,
    operator: OperatorFile,
    #[serde(default)]
    planes: Vec<PlaneFile>,
    #[serde(default)]
    cameras: Vec<CameraInfo>,
    #[serde(default)]
    ready: Option<ReadyFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ReadyFile {
    pose_deg: [f64; 6],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BaseFile {
    xyz_mm: [f64; 3],
    quat_xyzw: [f64; 4],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ToolFile {
    name: String,
    tcp_mm: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct OperatorFile {
    facing_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PlaneFile {
    name: String,
    normal: [f64; 3],
    offset_mm: f64,
}

/// 시험용 설치 설정: 레포의 처음 값(data/installation.toml)과 같은 값 (평행 그리퍼, 책상과 벽).
#[cfg(test)]
pub(crate) const TEST_INSTALLATION: &str = r#"robot = "horibot"

[base]
xyz_mm = [0, 0, 0]
quat_xyzw = [0, 0, 0, 1]

[tool]
name = "평행 그리퍼"
tcp_mm = [0, 0, 90.4]

[operator]
facing_deg = 180

[[planes]]
name = "책상"
normal = [0, 0, 1]
offset_mm = 0

[[planes]]
name = "벽"
normal = [1, 0, 0]
offset_mm = -211

[[cameras]]
name = "손목"
kind = "wrist"
host = "hori2"

[[cameras]]
name = "셀"
kind = "cell"
host = "hori3"
"#;

#[cfg(test)]
mod tests {
    use super::*;

    fn error(text: &str) -> String {
        Installation::parse(text).expect_err("읽히면 안 된다")
    }

    #[test]
    fn reads_the_test_installation() {
        let installation = Installation::parse(TEST_INSTALLATION).unwrap();
        assert_eq!(installation.robot, "horibot");
        assert_eq!(installation.tool, "평행 그리퍼");
        assert!((installation.tcp[2] - 0.0904).abs() < 1e-12);
        assert!((installation.facing - std::f64::consts::PI).abs() < 1e-12);
        let names: Vec<&str> = installation
            .planes
            .iter()
            .map(|p| p.name.as_str())
            .collect();
        assert_eq!(names, ["책상", "벽"]);
        assert_eq!(installation.planes[1].offset_mm, -211.0);
        assert_eq!(installation.fingerprint.len(), 8);
        let summary = installation.summary();
        assert!(summary.contains("로봇 이름 horibot"), "{summary}");
        assert!(
            summary.contains("끝점 플랜지에서 (0, 0, 90.4) mm"),
            "{summary}"
        );
        assert!(
            summary.contains("벽 (normal [1.0, 0.0, 0.0], -211 mm)"),
            "{summary}"
        );
        let hosts: Vec<(&str, &str)> = installation
            .cameras
            .iter()
            .map(|c| (c.name.as_str(), c.host.as_str()))
            .collect();
        assert_eq!(hosts, [("손목", "hori2"), ("셀", "hori3")]);
        assert_eq!(installation.cameras[0].kind, horibot_api::CameraKind::Wrist);
        assert!(
            summary.contains("카메라: 손목 (hori2), 셀 (hori3)"),
            "{summary}"
        );
    }

    /// 준비 자세는 적지 않으면 홈 자세이고, 적으면 도로 읽어 라디안으로 둔다. 수가 아닌 값은 받지 않는다.
    #[test]
    fn the_ready_pose_is_optional() {
        let plain = Installation::parse(TEST_INSTALLATION).unwrap();
        assert_eq!(plain.ready, None);
        assert!(plain.summary().contains("준비 자세: 홈 자세"));
        let text = format!("{TEST_INSTALLATION}\n[ready]\npose_deg = [-25, 15, 110, 145, 90, 0]\n");
        let installation = Installation::parse(&text).unwrap();
        let ready = installation.ready.unwrap();
        assert!((ready[0] - (-25.0_f64).to_radians()).abs() < 1e-12);
        assert!((ready[4] - 90.0_f64.to_radians()).abs() < 1e-12);
        let summary = installation.summary();
        assert!(
            summary.contains("준비 자세: [-25.0, 15.0, 110.0, 145.0, 90.0, 0.0]°"),
            "{summary}"
        );
        let message = error(&text.replace("pose_deg = [-25,", "pose_deg = [nan,"));
        assert!(
            message.contains("ready.pose_deg에 수가 아닌 값"),
            "{message}"
        );
    }

    #[test]
    fn cameras_need_a_unique_name_a_pi_name_and_a_websocket_url() {
        let text = TEST_INSTALLATION
            .replace(
                "host = \"hori3\"",
                "host = \"hori3.home\"\nurl = \"http://hori3/preview\"",
            )
            .replace("name = \"셀\"", "name = \"손목\"");
        let message = error(&text);
        assert!(message.starts_with("고칠 것 3가지"), "{message}");
        for expected in [
            "cameras 손목: 같은 이름의 카메라가 또 있다",
            "host는 카메라 파이 이름이다",
            "url은 ws:// 나 wss://로 시작한다",
        ] {
            assert!(message.contains(expected), "{expected}: {message}");
        }
        // 주소를 따로 주면 요약에 그 주소를 쓰고, 카메라가 없어도 된다
        let local = TEST_INSTALLATION.replace(
            "host = \"hori3\"",
            "host = \"hori3\"\nurl = \"ws://127.0.0.1:5801/preview\"",
        );
        let summary = Installation::parse(&local).unwrap().summary();
        assert!(
            summary.contains("셀 (ws://127.0.0.1:5801/preview)"),
            "{summary}"
        );
        let start = TEST_INSTALLATION.find("[[cameras]]").unwrap();
        let bare = Installation::parse(&TEST_INSTALLATION[..start]).unwrap();
        assert!(bare.summary().contains("카메라: 없다"));
    }

    #[test]
    fn the_fingerprint_ignores_line_endings_and_follows_the_content() {
        let lf = Installation::parse(TEST_INSTALLATION).unwrap();
        let crlf = Installation::parse(&TEST_INSTALLATION.replace('\n', "\r\n")).unwrap();
        assert_eq!(lf.fingerprint, crlf.fingerprint);
        let moved = Installation::parse(&TEST_INSTALLATION.replace("-211", "-212")).unwrap();
        assert_ne!(lf.fingerprint, moved.fingerprint);
        // 같은 내용은 Python hashlib.sha256(...).hexdigest()[:8]과 같은 값이다
        assert_eq!(fingerprint("abc"), "ba7816bf");
    }

    #[test]
    fn every_problem_is_reported_at_once() {
        let text = TEST_INSTALLATION
            .replace("robot = \"horibot\"", "robot = \"Hori Bot\"")
            .replace("quat_xyzw = [0, 0, 0, 1]", "quat_xyzw = [0, 0, 0, 2]")
            .replace("tcp_mm = [0, 0, 90.4]", "tcp_mm = [0, 0, 904]")
            .replace("normal = [1, 0, 0]", "normal = [1, 1, 0]")
            .replace("name = \"벽\"", "name = \"책상\"");
        let message = error(&text);
        assert!(message.starts_with("고칠 것 5가지"), "{message}");
        for expected in [
            "robot은 소문자나 숫자로 시작하고",
            "base.quat_xyzw는 크기 1인 사원수다",
            "tool.tcp_mm는 플랜지에서 500 mm 안의 점이다",
            "planes 책상: 같은 이름의 평면이 또 있다",
            "planes 책상: normal은 단위 벡터다",
        ] {
            assert!(message.contains(expected), "{expected}: {message}");
        }
    }

    #[test]
    fn unknown_keys_and_missing_tables_are_refused() {
        let message = error(&format!("{TEST_INSTALLATION}\n[jog]\nspeed = 1\n"));
        assert!(message.contains("jog"), "{message}");
        let message = error(&TEST_INSTALLATION.replace("[operator]\nfacing_deg = 180\n", ""));
        assert!(message.contains("operator"), "{message}");
        // 평면은 없어도 된다 (책상 위가 아닌 시험대 등)
        let start = TEST_INSTALLATION.find("[[planes]]").unwrap();
        let end = TEST_INSTALLATION.find("[[cameras]]").unwrap();
        let text = format!(
            "{}{}",
            &TEST_INSTALLATION[..start],
            &TEST_INSTALLATION[end..]
        );
        let installation = Installation::parse(&text).unwrap();
        assert!(installation.planes.is_empty());
        assert!(installation.summary().contains("안전 평면: 없다"));
    }

    #[test]
    fn robot_names_fit_bus_keys() {
        for good in ["horibot", "arm-2", "ur3e_left", "2arm"] {
            assert!(valid_name(good), "{good}");
        }
        for bad in ["", "Horibot", "hori bot", "a/b", "-arm", "로봇", "arm*"] {
            assert!(!valid_name(bad), "{bad}");
        }
    }
}
