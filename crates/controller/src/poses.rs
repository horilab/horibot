//! 응용 자세 (docs/decisions/0050-application-path.md의 6): 응용과 펜던트가 이름으로 가는 관절 자세.
//!
//! - 동작 층([`crate::arm`])이 메모리에 들고 이동의 이름 붙은 자세를 푼다. 넣고 고치고 지우는 것은 조종권을 쥔
//!   손님만 하고(움직이지는 않는다), 목록은 누구나 묻는다. 이름 규칙은 [`check_name`]이다.
//! - 파일: 컨트롤러 파이는 설정 폴더의 [`PI_PATH`]이고 `--poses`로 바꾼다. 시뮬레이션과 설정 폴더가 없는 컴퓨터는
//!   `--poses`가 없으면 파일 없이 메모리에만 둔다: 판마다 빈 채로 시작하고, 바뀜은 그 실행의 기록(이벤트와 글)에
//!   남는다.
//! - 쓰기는 실행 루프 밖의 저장 스레드가 한다: 동작 층은 바뀐 목록 전체의 글을 넘기기만 하고 기다리지 않는다
//!   ([`AppPoses::flush`]). 저장 스레드는 쌓인 것 가운데 마지막 것만 임시 파일에 다 쓰고 디스크에 확정한 뒤 이름을
//!   바꾼다 (0044의 3). 쓰지 못하면 살필 것에 올리고, 다음에 쓰면 내린다. 넘기는 쪽이 없어지면(서비스가 끝난다)
//!   남은 것을 쓰고 끝난다: 끝내는 스레드가 파이를 끄기 전에 기다린다.
//! - 읽지 못한 파일(손으로 고치다 틀린 것)은 옆으로 옮겨 두고([`aside_path`]) 빈 채로 시작해 살필 것에 올린다:
//!   자세 파일 때문에 컨트롤러가 뜨지 않으면 토크가 켜진 채 다시 뜬 팔을 이어받지 못한다. 옮기지도 못하면 그 실행은
//!   파일에 쓰지 않는다 (틀린 파일을 덮지 않는다).

use std::collections::BTreeMap;
use std::collections::btree_map;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::thread::{self, JoinHandle};
use std::time::{SystemTime, UNIX_EPOCH};

use horibot_api::NamedPose;
use serde::{Deserialize, Serialize};

use crate::server;
use crate::system;
use crate::upkeep::Upkeep;

/// 컨트롤러 파이의 응용 자세 파일 (설정 폴더, 0047의 7)
pub const PI_PATH: &str = "/var/lib/horilab/settings/poses.toml";
/// 이름의 길이 상한 [글자]
pub const NAME_MAX: usize = 128;
/// 저장 스레드로 넘기는 줄: 차면 다음 박자에 다시 넘기고, 저장 스레드는 쌓인 것 가운데 마지막 것만 쓴다
const SAVE_QUEUE: usize = 8;
/// 파일 머리의 글
const HEADER: &str = "\
# 응용 자세 (docs/decisions/0050-application-path.md의 6). 컨트롤러가 쓴다: 손으로 고칠 때는 컨트롤러 서비스를
# 멈춘 뒤에 고친다 (도는 동안 고치면 다음에 자세가 바뀔 때 덮인다). 관절 각은 관절 각 보정이 든 실제 관절 각 [°]이다.
";

/// 응용 자세 하나.
#[derive(Debug, Clone, PartialEq)]
pub struct AppPose {
    /// 관절 각 [°] (관절 각 보정이 든 실제 관절 각): 파일과 API에 쓰는 값 그대로
    pub q_deg: [f64; 6],
    /// 넣거나 고친 쪽 (손님의 이름)
    pub by: String,
    /// 넣거나 고친 때 [ms] (유닉스 시각)
    pub at_ms: u64,
    /// 그때의 관절 각 보정 지문
    pub calibration_hash: String,
}

impl AppPose {
    /// 관절 각 [rad]
    pub fn q(&self) -> [f64; 6] {
        self.q_deg.map(f64::to_radians)
    }

    /// API의 이름 붙은 자세.
    pub fn named(&self, name: &str) -> NamedPose {
        NamedPose {
            name: name.to_owned(),
            q_deg: self.q_deg,
            common: false,
            by: Some(self.by.clone()),
            at_ms: Some(self.at_ms),
            calibration_hash: Some(self.calibration_hash.clone()),
        }
    }
}

/// 응용 자세들: 동작 층이 쥔다.
#[derive(Debug)]
pub struct AppPoses {
    poses: BTreeMap<String, AppPose>,
    /// 저장 스레드로 넘기는 줄. 없으면 메모리에만 둔다
    saver: Option<SyncSender<String>>,
    /// 마지막 바뀜을 아직 넘기지 못했다 (줄이 찼다): 다음 박자에 다시 넘긴다
    unsaved: bool,
    /// 어디에 두는지 (사람이 읽는 글: 기록의 글과 서비스가 뜰 때 찍는 글)
    source: String,
}

impl AppPoses {
    /// 파일 없이 메모리에만 둔다 (빈 채로 시작한다).
    pub fn memory() -> Self {
        Self {
            poses: BTreeMap::new(),
            saver: None,
            unsaved: false,
            source: "파일 없이 메모리에만 둔다".to_owned(),
        }
    }

    pub fn get(&self, name: &str) -> Option<&AppPose> {
        self.poses.get(name)
    }

    /// 이름 차례.
    pub fn iter(&self) -> btree_map::Iter<'_, String, AppPose> {
        self.poses.iter()
    }

    pub fn len(&self) -> usize {
        self.poses.len()
    }

    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }

    /// 어디에 두는지 (사람이 읽는 글).
    pub fn source(&self) -> &str {
        &self.source
    }

    /// 넣거나 고친다 (이름은 [`check_name`]으로 본 뒤). 고쳤으면 참이다.
    pub fn set(&mut self, name: String, pose: AppPose) -> bool {
        let replaced = self.poses.insert(name, pose).is_some();
        self.changed();
        replaced
    }

    /// 지운다. 없었으면 없다.
    pub fn remove(&mut self, name: &str) -> Option<AppPose> {
        let removed = self.poses.remove(name);
        if removed.is_some() {
            self.changed();
        }
        removed
    }

    fn changed(&mut self) {
        if self.saver.is_some() {
            self.unsaved = true;
            self.flush();
        }
    }

    /// 바뀐 목록을 저장 스레드로 넘긴다 (동작 층이 박자마다 부른다: 넘길 것이 없으면 아무것도 하지 않는다). 기다리지
    /// 않는다: 줄이 찼으면 다음 박자에 다시 넘긴다.
    pub fn flush(&mut self) {
        if !self.unsaved {
            return;
        }
        let Some(saver) = &self.saver else {
            self.unsaved = false;
            return;
        };
        match saver.try_send(to_text(&self.poses)) {
            Ok(()) => self.unsaved = false,
            Err(TrySendError::Full(_)) => {}
            Err(TrySendError::Disconnected(_)) => {
                // 저장 스레드가 멈췄다 (쓰지 못한 것은 저장 스레드가 이미 알렸다)
                self.saver = None;
                self.unsaved = false;
            }
        }
    }
}

/// 연 응용 자세.
#[derive(Debug)]
pub struct Opened {
    pub poses: AppPoses,
    /// 저장 스레드 (파일에 쓰면): 서비스가 끝날 때 기다린다
    pub saver: Option<JoinHandle<()>>,
}

/// 응용 자세를 연다: 파일이 있으면 읽고 저장 스레드를 띄운다. `path`가 없으면 메모리에만 둔다. 파일을 읽지 못해도
/// 오류가 아니다 (옆으로 옮기고 살필 것에 올린다). 저장 스레드를 띄우지 못하면 오류다.
pub fn open(path: Option<&Path>, upkeep: Option<&Arc<Upkeep>>) -> Result<Opened, String> {
    let Some(path) = path else {
        return Ok(Opened {
            poses: AppPoses::memory(),
            saver: None,
        });
    };
    let (poses, source, writable) = match read(path) {
        Ok(None) => (
            BTreeMap::new(),
            format!("{} (아직 없다: 처음 넣을 때 만든다)", path.display()),
            true,
        ),
        Ok(Some(poses)) => (poses, path.display().to_string(), true),
        Err(why) => {
            let (text, writable) = match move_aside(path) {
                Ok(aside) => (
                    format!(
                        "응용 자세 파일을 읽지 못해 {}로 옮기고 빈 채로 시작했다: {why}",
                        aside.display()
                    ),
                    true,
                ),
                Err(error) => (
                    format!(
                        "응용 자세 파일을 읽지 못했고 옆으로 옮기지도 못해, 이번에는 파일에 쓰지 않는다: {why} \
                         ({error})"
                    ),
                    false,
                ),
            };
            server::log(&text);
            if let Some(upkeep) = upkeep {
                upkeep.poses_unreadable(&text);
            }
            (BTreeMap::new(), path.display().to_string(), writable)
        }
    };
    if !writable {
        return Ok(Opened {
            poses: AppPoses {
                poses,
                saver: None,
                unsaved: false,
                source: format!("{source} (읽지 못해 메모리에만 둔다)"),
            },
            saver: None,
        });
    }
    let (sender, saver) = spawn_saver(path.to_path_buf(), upkeep.cloned())?;
    Ok(Opened {
        poses: AppPoses {
            poses,
            saver: Some(sender),
            unsaved: false,
            source,
        },
        saver: Some(saver),
    })
}

/// 응용 자세 이름을 본다 (0050의 6): `<응용>/<자세>`. 응용 이름은 [`check_app`], 자세는 `/`로 나눈 여러 마디여도
/// 되지만 빈 마디(앞뒤의 `/`, `//`), 앞뒤가 빈칸인 마디, 제어 문자는 받지 않는다. [`NAME_MAX`]자까지다.
pub fn check_name(name: &str) -> Result<(), String> {
    if name.chars().count() > NAME_MAX {
        return Err(format!(
            "응용 자세 이름은 {NAME_MAX}자까지다 ({}자)",
            name.chars().count()
        ));
    }
    let Some((app, pose)) = name.split_once('/') else {
        return Err(format!(
            "응용 자세 이름은 <응용>/<자세>다 (공통 자세와 준비 자세는 바꾸지 않는다): {name}"
        ));
    };
    check_app(app)?;
    for segment in pose.split('/') {
        if segment.is_empty() {
            return Err(format!(
                "응용 자세 이름에 빈 마디가 있다 (앞뒤의 /, //): {name}"
            ));
        }
        if segment.trim() != segment {
            return Err(format!(
                "응용 자세 이름의 마디 앞뒤에 빈칸이 있다: {name:?}"
            ));
        }
        if segment.chars().any(char::is_control) {
            return Err(format!("응용 자세 이름에 제어 문자가 있다: {name:?}"));
        }
    }
    Ok(())
}

/// 응용 이름을 본다: 소문자, 숫자, `-`, `_` (0050의 6).
pub fn check_app(app: &str) -> Result<(), String> {
    let allowed = |c: char| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == '_';
    if app.is_empty() || !app.chars().all(allowed) {
        return Err(format!("응용 이름은 소문자, 숫자, -, _이다: {app:?}"));
    }
    Ok(())
}

/// 지금 [ms] (유닉스 시각).
pub fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

/// 관절 각을 사람이 읽는 글로 (`[-90.000, 5.000, …]°`).
pub fn degrees_text(q_deg: &[f64; 6]) -> String {
    let values: Vec<String> = q_deg.iter().map(|v| format!("{v:.3}")).collect();
    format!("[{}]°", values.join(", "))
}

/// 파일의 꼴.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct FileData {
    #[serde(default, rename = "pose")]
    poses: Vec<Entry>,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    name: String,
    q_deg: [f64; 6],
    by: String,
    at_ms: u64,
    calibration_hash: String,
}

/// 파일을 읽는다. 없으면 없다.
fn read(path: &Path) -> Result<Option<BTreeMap<String, AppPose>>, String> {
    match fs::read_to_string(path) {
        Ok(text) => parse(&text).map(Some),
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(format!("{}를 읽지 못했다: {error}", path.display())),
    }
}

/// 파일의 글을 읽는다: 이름 규칙, 수인 관절 각, 같은 이름이 없는지 본다. 소프트 한계는 보지 않는다 (로봇 설정이
/// 바뀌어 밖이 된 자세도 지우지 않는다: 그 자세로 가는 이동은 계획이 받지 않는다).
fn parse(text: &str) -> Result<BTreeMap<String, AppPose>, String> {
    let file: FileData = toml::from_str(text).map_err(|e| e.to_string())?;
    let mut poses = BTreeMap::new();
    for entry in file.poses {
        check_name(&entry.name)?;
        if entry.q_deg.iter().any(|v| !v.is_finite()) {
            return Err(format!("{}: 관절 각에 수가 아닌 값이 있다", entry.name));
        }
        let pose = AppPose {
            q_deg: entry.q_deg,
            by: entry.by,
            at_ms: entry.at_ms,
            calibration_hash: entry.calibration_hash,
        };
        if poses.insert(entry.name.clone(), pose).is_some() {
            return Err(format!("같은 이름이 둘이다: {}", entry.name));
        }
    }
    Ok(poses)
}

/// 파일의 글 (이름 차례).
fn to_text(poses: &BTreeMap<String, AppPose>) -> String {
    let file = FileData {
        poses: poses
            .iter()
            .map(|(name, pose)| Entry {
                name: name.clone(),
                q_deg: pose.q_deg,
                by: pose.by.clone(),
                at_ms: pose.at_ms,
                calibration_hash: pose.calibration_hash.clone(),
            })
            .collect(),
    };
    let body = toml::to_string(&file).expect("문자열과 수만 있는 표는 TOML로 쓴다");
    format!("{HEADER}\n{body}")
}

/// 읽지 못한 파일을 옮길 자리: 같은 폴더의 `<이름>.bad-<날짜>-<시각>.toml` (있으면 뒤에 `-2`, `-3`, …).
pub fn aside_path(path: &Path) -> PathBuf {
    let stem = path
        .file_stem()
        .map_or_else(|| "poses".to_owned(), |s| s.to_string_lossy().into_owned());
    let stamp = chrono::Local::now().format("%Y%m%d-%H%M%S");
    let mut candidate = path.with_file_name(format!("{stem}.bad-{stamp}.toml"));
    let mut number = 2;
    while candidate.exists() {
        candidate = path.with_file_name(format!("{stem}.bad-{stamp}-{number}.toml"));
        number += 1;
    }
    candidate
}

fn move_aside(path: &Path) -> Result<PathBuf, String> {
    let aside = aside_path(path);
    fs::rename(path, &aside).map_err(|e| e.to_string())?;
    Ok(aside)
}

/// 저장 스레드를 띄운다: 넘겨받은 글 가운데 마지막 것을 쓴다. 넘기는 쪽이 다 없어지면 남은 것을 쓰고 끝난다.
fn spawn_saver(
    path: PathBuf,
    upkeep: Option<Arc<Upkeep>>,
) -> Result<(SyncSender<String>, JoinHandle<()>), String> {
    let (sender, receiver) = mpsc::sync_channel::<String>(SAVE_QUEUE);
    let handle = thread::Builder::new()
        .name("poses".to_owned())
        .spawn(move || {
            system::make_background_thread();
            while let Ok(mut text) = receiver.recv() {
                while let Ok(newer) = receiver.try_recv() {
                    text = newer;
                }
                let result = write_atomic(&path, &text);
                if let Err(why) = &result {
                    server::log(&format!("응용 자세: {why}"));
                }
                if let Some(upkeep) = &upkeep {
                    upkeep.poses_saved(result.map_err(|why| {
                        format!(
                            "바뀐 응용 자세를 파일에 쓰지 못했다 (이 실행 동안만 남는다): {why}"
                        )
                    }));
                }
            }
        })
        .map_err(|e| format!("응용 자세 저장 스레드를 띄우지 못했다: {e}"))?;
    Ok((sender, handle))
}

/// 임시 파일에 다 쓰고 디스크에 확정한 뒤 이름을 바꾼다 (0044의 3): 중간에 끊겨도 반쯤 쓴 파일이 남지 않는다.
fn write_atomic(path: &Path, text: &str) -> Result<(), String> {
    let temporary = path.with_extension("toml.tmp");
    let write = || -> io::Result<()> {
        if let Some(dir) = path.parent().filter(|dir| !dir.as_os_str().is_empty()) {
            fs::create_dir_all(dir)?;
        }
        let mut file = File::create(&temporary)?;
        file.write_all(text.as_bytes())?;
        file.sync_all()?;
        drop(file);
        fs::rename(&temporary, path)?;
        sync_dir(path)
    };
    write().map_err(|e| format!("{}를 쓰지 못했다: {e}", path.display()))
}

/// 이름 바꾸기를 디스크에 확정한다 (리눅스: 폴더를 확정한다).
#[cfg(unix)]
fn sync_dir(path: &Path) -> io::Result<()> {
    let dir = path
        .parent()
        .filter(|dir| !dir.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    File::open(dir)?.sync_all()
}

#[cfg(not(unix))]
fn sync_dir(_path: &Path) -> io::Result<()> {
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(q_deg: [f64; 6]) -> AppPose {
        AppPose {
            q_deg,
            by: "폰".to_owned(),
            at_ms: 1_764_800_000_000,
            calibration_hash: "1a2b3c4d".to_owned(),
        }
    }

    fn temp_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "horibot-poses-{name}-{}-{}",
            std::process::id(),
            now_ms()
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn names_are_app_slash_pose() {
        for good in ["jenga/대기", "jenga/쌓기/05/+1", "my-app_2/a b", "a/b/c/d"] {
            assert!(check_name(good).is_ok(), "{good}");
        }
        for bad in [
            "rest",
            "ready",
            "/대기",
            "jenga/",
            "jenga//대기",
            "jenga/대기/",
            "Jenga/대기",
            "젠가/대기",
            "jenga app/대기",
            "jenga/ 대기",
            "jenga/대기 ",
            "jenga/대\n기",
        ] {
            assert!(check_name(bad).is_err(), "{bad}");
        }
        let long = format!("jenga/{}", "가".repeat(NAME_MAX));
        assert!(check_name(&long).is_err());
        assert!(check_app("jenga").is_ok());
        assert!(check_app("").is_err() && check_app("a/b").is_err());
    }

    #[test]
    fn the_file_reads_back_what_it_wrote() {
        let mut poses = BTreeMap::new();
        poses.insert(
            "jenga/대기".to_owned(),
            pose([-90.0, 5.0, 0.0, 200.0, 90.0, 0.0]),
        );
        poses.insert(
            "jenga/쌓기/05/+1".to_owned(),
            pose([-35.123_4, 20.5, 140.0, 329.0, 0.0, -12.345_678_9]),
        );
        let text = to_text(&poses);
        assert!(text.starts_with("# 응용 자세"), "{text}");
        assert_eq!(parse(&text).unwrap(), poses);
        // 빈 목록도 읽힌다
        assert!(parse(&to_text(&BTreeMap::new())).unwrap().is_empty());
        assert!(parse("").unwrap().is_empty());
    }

    #[test]
    fn a_wrong_file_is_refused() {
        let entry = |name: &str| {
            format!(
                "[[pose]]\nname = \"{name}\"\nq_deg = [0, 0, 0, 0, 0, 0]\nby = \"폰\"\nat_ms = 1\n\
                 calibration_hash = \"none\"\n"
            )
        };
        assert!(parse(&entry("jenga/대기")).is_ok());
        assert!(parse(&entry("rest")).is_err());
        assert!(parse(&format!("{}{}", entry("a/b"), entry("a/b"))).is_err());
        assert!(parse("[[pose]]\nname = \"a/b\"\n").is_err());
        assert!(parse("[[pose]]\nname = \"a/b\"\nq_deg = [0, 0, 0, 0, 0, 0]\nby = \"폰\"\nat_ms = 1\ncalibration_hash = \"none\"\nextra = 1\n").is_err());
        assert!(parse("이건 TOML이 아니다").is_err());
    }

    #[test]
    fn saving_writes_the_last_list_and_reopens() {
        let dir = temp_dir("save");
        let path = dir.join("settings").join("poses.toml");
        let opened = open(Some(&path), None).unwrap();
        assert!(opened.poses.is_empty());
        assert!(opened.poses.source().contains("아직 없다"));
        let mut poses = opened.poses;
        assert!(!poses.set(
            "jenga/대기".to_owned(),
            pose([-90.0, 5.0, 0.0, 200.0, 90.0, 0.0])
        ));
        assert!(poses.set(
            "jenga/대기".to_owned(),
            pose([-80.0, 5.0, 0.0, 200.0, 90.0, 0.0])
        ));
        poses.set("jenga/b".to_owned(), pose([1.0; 6]));
        assert!(poses.remove("jenga/b").is_some());
        assert!(poses.remove("jenga/b").is_none());
        // 넘기는 쪽이 없어지면 남은 것을 쓰고 끝난다
        drop(poses);
        opened.saver.unwrap().join().unwrap();
        assert!(!path.with_extension("toml.tmp").exists());
        let again = open(Some(&path), None).unwrap();
        assert_eq!(again.poses.len(), 1);
        assert_eq!(again.poses.get("jenga/대기").unwrap().q_deg[0], -80.0);
        drop(again.poses);
        again.saver.unwrap().join().unwrap();
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn an_unreadable_file_is_moved_aside_and_kept() {
        let dir = temp_dir("bad");
        let path = dir.join("poses.toml");
        fs::write(&path, "[[pose]]\nname = \"틀린 이름\"\n").unwrap();
        let opened = open(Some(&path), None).unwrap();
        assert!(opened.poses.is_empty());
        assert!(!path.exists());
        let aside: Vec<PathBuf> = fs::read_dir(&dir)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .collect();
        assert_eq!(aside.len(), 1, "{aside:?}");
        let name = aside[0].file_name().unwrap().to_string_lossy().into_owned();
        assert!(
            name.starts_with("poses.bad-") && name.ends_with(".toml"),
            "{name}"
        );
        assert_eq!(
            fs::read_to_string(&aside[0]).unwrap(),
            "[[pose]]\nname = \"틀린 이름\"\n"
        );
        // 빈 채로 시작해 새로 쓴다
        let mut poses = opened.poses;
        poses.set("jenga/대기".to_owned(), pose([0.0; 6]));
        drop(poses);
        opened.saver.unwrap().join().unwrap();
        assert_eq!(read(&path).unwrap().unwrap().len(), 1);
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn memory_poses_keep_nothing_on_disk() {
        let mut poses = open(None, None).unwrap().poses;
        poses.set("jenga/대기".to_owned(), pose([0.0; 6]));
        poses.flush();
        assert_eq!(poses.len(), 1);
        assert!(poses.source().contains("메모리"));
    }
}
