//! 살림 (docs/decisions/0048-pendant-screen.md의 6, 8, 0026의 5): 서비스 상태의 기록 칸과 살필 것.
//!
//! 컨트롤러 파이는 쓸 때만 켜고 알림이 없어서, 켰을 때 꺼짐 화면이 손볼 일을 한 줄씩 보인다 (0048의 6). 이 모듈이
//! 그 목록과 기록 칸을 쥔다. 실행 루프는 여기에 아무것도 하지 않는다 (0047의 1): 기록 스레드가 기록을 열고 닫은
//! 것을 알리고, 살림 스레드(코어 3을 피한 가장 낮은 우선순위)가 [`SCAN_EVERY`]마다 남은 공간, 시계, 못 올린 기록을
//! 다시 재고, API 스레드가 상태를 만들 때 읽는다 ([`Upkeep::snapshot`]).
//!
//! - 남은 공간: 기록 폴더가 있는 파일 시스템. [`LOW_SPACE`] 아래면 기록 파일을 열지 않는다 (기록 스레드, 실행 명령).
//!   제어는 그대로 돈다.
//! - 못 올린 기록: 업로드 유닛은 성공할 때마다 그 올리기를 시작한 유닉스 시각 [s]을 한 줄로 파일에 쓴다
//!   (`serve --upload-status`). 업로드는 [`UPLOAD_MIN_AGE`] 넘게 안 바뀐 파일만 올리므로, "시작 시각 − 2분"보다
//!   나중에 바뀐 파일이 든 세션(`records/<종류>/<세션>/`)을 못 올린 것으로 센다. 지금 서비스가 쓰는 세션은 빼다.
//! - 올리기가 끊김: 못 올린 세션 가운데 가장 새 파일이 [`UPLOAD_STALL`] 넘게 묵었다 (서비스가 그만큼 지켜본 뒤:
//!   켠 직후에는 어제 못 올린 기록도 타이머가 올릴 틈이 있어야 한다).
//! - 시계: 기록 폴더를 시계가 맞기 전에 열어 이름에 표시했거나, 시계가 시각 서버에 맞지 않는다.
//! - 부팅 설정: 실물 서비스가 뜰 때 본 부팅 인자 (selfcheck의 코어 3 떼어 두기).
//! - 인증서 (0048의 7, [`crate::tls`]): HTTPS를 열지 못했거나, 인증서가 갱신 때를 한참 지나도록 그대로거나(남은
//!   기간이 기간의 [`CERT_LATE_FRACTION`] 아래), 만료됐다. 만료되면 폰의 브라우저가 화면을 아예 열지 않아서, 그
//!   전에 PC의 평문 화면이나 명령 줄 도구로 보이게 한다. 시계가 맞지 않으면 세지 않는다.
//! - 응용 자세 파일 (0050의 6, [`crate::poses`]): 뜰 때 읽지 못해 옆으로 옮겼거나, 바뀐 자세를 쓰지 못했다 (저장
//!   스레드가 알린다).
//!
//! 살필 것은 그 일이 풀리면 목록에서 빠지고, 이어지는 동안은 처음 생긴 때를 지킨다. 새 종류는 [`derive`]에 더한다.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use chrono::{Local, TimeZone};
use horibot_api::{Notice, NoticeKind, RecordsStatus, UploadStatus, Urgency};

use crate::rt;
use crate::system;
use crate::tls::Standing;

/// 이 아래면 기록 파일을 열지 않는다 [바이트] (0026의 5: SD 카드가 차서 파이가 멈추지 않게 5 GB를 남긴다)
pub const LOW_SPACE: u64 = 5_000_000_000;
/// 인증서의 남은 기간이 기간의 이 몫 아래로 줄면 갱신이 늦은 것으로 본다. NAS는 남은 기간이 1/3쯤일 때(또는 Let's
/// Encrypt가 알려 주는 때) 갱신하고 하루에 한 번 보며(`tools/nas/tls-renew.sh`), 파이는 켤 때 받아 온다. 1/4이면
/// 90일 인증서로 7일 넘게 늦었다
pub const CERT_LATE_FRACTION: u64 = 4;
/// 하루 [ms]
const DAY_MS: u64 = 86_400_000;
/// 살림 스레드가 남은 공간, 시계, 못 올린 기록을 다시 보는 간격. 남은 공간이 모자라 열지 않은 기록을 기록 스레드가
/// 다시 열어 보는 간격도 같다 (켠 뒤 2분에 도는 업로드가 30일 지난 기록을 지우면 공간이 생긴다)
pub const SCAN_EVERY: Duration = Duration::from_secs(60);
/// 업로드가 고르는 파일의 나이: 이만큼 넘게 안 바뀐 파일만 올린다 (`tools/sync.py`의 `PI_UPLOAD_MIN_AGE`, 0026의 5)
pub const UPLOAD_MIN_AGE: Duration = Duration::from_secs(120);
/// 못 올린 기록이 이만큼 그대로면 올리기가 끊긴 것으로 본다. 업로드 타이머는 끝난 지 5분마다 돌고 2분 넘게 안 바뀐
/// 파일만 올려서(0026의 5), 닫힌 기록은 늦어도 7분 남짓에 올라간다. 초당 2 MB 상한으로 큰 기록(한 시간 파일 24 MB,
/// 0047의 6)을 올리는 시간과 한두 번 실패해 다시 도는 것을 넉넉히 덮는다
pub const UPLOAD_STALL: Duration = Duration::from_secs(30 * 60);
/// 살림 스레드가 멈추라는 표시를 들여다보는 간격
const STOP_POLL: Duration = Duration::from_millis(100);

/// 시계가 시각 서버에 맞았나. 모르면 없다
pub type ClockProbe = Arc<dyn Fn() -> Option<bool> + Send + Sync>;
/// 그 경로가 있는 파일 시스템의 남은 공간 [바이트]. 재지 못하면 없다
pub type SpaceProbe = Arc<dyn Fn(&Path) -> Option<u64> + Send + Sync>;

/// 컴퓨터를 재는 것: 시계와 남은 공간. 시험은 바꿔 끼운다.
#[derive(Clone)]
pub struct Probes {
    pub clock: ClockProbe,
    pub free_space: SpaceProbe,
}

impl Probes {
    /// 이 컴퓨터: 리눅스에서만 잰다 ([`rt::clock_synchronized`], [`rt::free_space`]). 아직 없는 경로는 있는 가장
    /// 가까운 윗 폴더로 잰다 (기록의 뿌리를 처음 쓸 때).
    pub fn host() -> Self {
        Self {
            clock: Arc::new(rt::clock_synchronized),
            free_space: Arc::new(|path: &Path| {
                // 상대 경로(기본 `records`)도 아직 없으면 지금 폴더 쪽으로 올라가며 찾는다
                let path = std::path::absolute(path).ok()?;
                let existing = path.ancestors().find(|p| p.exists())?;
                rt::free_space(existing).ok()
            }),
        }
    }
}

/// 남은 공간이 모자라 기록 파일을 열지 않을 까닭 ([`LOW_SPACE`] 아래). 재지 못하면 연다 (PC).
pub fn space_problem(free: Option<u64>) -> Option<String> {
    free.filter(|&bytes| bytes < LOW_SPACE)
        .map(|bytes| format!("남은 공간 {}: 기록을 열지 않는다 (5 GB 아래)", gb(bytes)))
}

/// 사람이 읽는 남은 공간: 0.1 GB에서 버린다 (기준 바로 밑이 "5.0 GB"로 보이지 않게).
fn gb(bytes: u64) -> String {
    format!("{:.1} GB", (bytes as f64 / 1e8).floor() / 10.0)
}

/// 지금 유닉스 시각 [ms].
fn unix_ms(time: SystemTime) -> u64 {
    time.duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

/// 못 올린 기록을 센 것.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Unsent {
    /// 마지막으로 성공한 올리기를 시작한 때 [s]. 아직 한 번도 올리지 못했으면 없다
    pub last_ok_s: Option<u64>,
    /// 못 올린 세션 수
    pub sessions: u32,
    /// 못 올린 파일 가운데 가장 이른 바뀐 때 [ms]
    pub oldest_ms: Option<u64>,
    /// 못 올린 세션마다 가장 새 파일의 때 가운데 가장 이른 것 [ms]: 가장 오래 기다린 세션이 이때부터 그대로다
    pub waiting_since_ms: Option<u64>,
}

/// 업로드 유닛이 쓴 파일: 마지막으로 성공한 올리기를 시작한 유닉스 시각 [s] 한 줄. 없거나 읽지 못하면 없다.
pub fn read_last_ok(path: &Path) -> Option<u64> {
    fs::read_to_string(path).ok()?.trim().parse().ok()
}

/// 파일마다 바뀐 때 [ms]를 `found`에 넘긴다 (링크는 따라가지 않는다).
fn walk(path: &Path, found: &mut impl FnMut(u64)) {
    let Ok(meta) = fs::symlink_metadata(path) else {
        return;
    };
    if meta.is_dir() {
        for entry in fs::read_dir(path).into_iter().flatten().flatten() {
            walk(&entry.path(), found);
        }
    } else if let Ok(modified) = meta.modified() {
        found(unix_ms(modified));
    }
}

/// 못 올린 기록을 센다: `root/<종류>/<세션>`마다, 마지막으로 성공한 올리기의 시작 − [`UPLOAD_MIN_AGE`]보다 나중에
/// 바뀐 파일이 있으면 못 올린 세션이다 (그 올리기가 고르지 않았다). `skip`(지금 쓰는 세션)은 빼다. 뿌리 바로 밑의
/// 파일은 그 하나를 세션으로 본다.
pub fn count_unsent(root: &Path, last_ok_s: Option<u64>, skip: Option<&Path>) -> Unsent {
    let threshold_ms = last_ok_s.map(|s| {
        s.saturating_sub(UPLOAD_MIN_AGE.as_secs())
            .saturating_mul(1000)
    });
    let mut found = Unsent {
        last_ok_s,
        ..Unsent::default()
    };
    let mut sessions = Vec::new();
    for kind in fs::read_dir(root).into_iter().flatten().flatten() {
        let path = kind.path();
        if fs::symlink_metadata(&path).is_ok_and(|m| m.is_dir()) {
            sessions.extend(
                fs::read_dir(&path)
                    .into_iter()
                    .flatten()
                    .flatten()
                    .map(|e| e.path()),
            );
        } else {
            sessions.push(path);
        }
    }
    for session in sessions {
        if skip == Some(session.as_path()) {
            continue;
        }
        let mut newest: Option<u64> = None;
        let mut oldest_unsent: Option<u64> = None;
        walk(&session, &mut |modified| {
            newest = Some(newest.map_or(modified, |n| n.max(modified)));
            if threshold_ms.is_none_or(|t| modified > t) {
                oldest_unsent = Some(oldest_unsent.map_or(modified, |o| o.min(modified)));
            }
        });
        if let (Some(oldest), Some(newest)) = (oldest_unsent, newest) {
            found.sessions += 1;
            found.oldest_ms = Some(found.oldest_ms.map_or(oldest, |o| o.min(oldest)));
            found.waiting_since_ms = Some(found.waiting_since_ms.map_or(newest, |w| w.min(newest)));
        }
    }
    found
}

/// 기록과 컴퓨터의 지금 모양 (살필 것을 이것으로 가른다).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Status {
    /// 기록 파일을 쓰고 있다
    pub recording: bool,
    /// 쓰지 않는 까닭
    pub note: Option<String>,
    /// 이 서비스의 기록 폴더
    pub folder: Option<PathBuf>,
    /// 기록 폴더 이름을 짓기 전에 시계를 기다린다
    pub waiting: bool,
    /// 시계가 맞기 전에 폴더를 열어 이름에 표시했다
    pub marked: bool,
    /// 남은 공간이 모자라 기록 파일을 열지 않았다
    pub refused: bool,
    /// 남은 공간 [바이트]
    pub free: Option<u64>,
    /// 시계가 시각 서버에 맞았나
    pub clock: Option<bool>,
    /// 못 올린 기록 (올리기를 보면)
    pub unsent: Option<Unsent>,
    /// 부팅 설정에 빠진 것
    pub boot: Option<String>,
    /// HTTPS와 인증서
    pub tls: Standing,
    /// 응용 자세 파일을 읽지 못한 까닭 (뜰 때, [`crate::poses`])
    pub poses_read: Option<String>,
    /// 응용 자세 파일을 쓰지 못한 까닭 (다음에 쓰면 지운다)
    pub poses_write: Option<String>,
}

/// 언제를 사람이 읽는 말로 ("40분 전", "3시간 전", "6일 전").
fn ago(now_ms: u64, then_ms: u64) -> String {
    let s = now_ms.saturating_sub(then_ms) / 1000;
    if s < 3600 {
        format!("{}분 전", s / 60)
    } else if s < 2 * 86_400 {
        format!("{}시간 전", s / 3600)
    } else {
        format!("{}일 전", s / 86_400)
    }
}

/// 날짜를 사람이 읽는 말로 ("11-29", 이 컴퓨터의 시간대).
fn day(ms: u64) -> String {
    i64::try_from(ms)
        .ok()
        .and_then(|ms| Local.timestamp_millis_opt(ms).single())
        .map_or_else(|| "?".to_owned(), |t| t.format("%m-%d").to_string())
}

/// 인증서의 살필 것: 급한 정도와 글. 괜찮으면 없다.
fn certificate(standing: &Standing, clock: Option<bool>, now_ms: u64) -> Option<(Urgency, String)> {
    match standing {
        Standing::Off => None,
        Standing::Failed(why) => Some((Urgency::Warning, format!("HTTPS를 열지 못했다: {why}"))),
        // 시계가 맞지 않으면 남은 날을 셀 수 없다 (시계는 따로 알린다)
        Standing::Serving { .. } if clock == Some(false) => None,
        Standing::Serving {
            not_before_ms,
            not_after_ms,
        } => {
            let until = day(*not_after_ms);
            if now_ms >= *not_after_ms {
                return Some((
                    Urgency::Critical,
                    format!(
                        "인증서가 만료됐다 ({until}): 폰이 화면을 열지 못한다. NAS의 갱신을 보고 파이를 다시 켠다"
                    ),
                ));
            }
            let left = not_after_ms - now_ms;
            let lifetime = not_after_ms.saturating_sub(*not_before_ms);
            (left < lifetime / CERT_LATE_FRACTION).then(|| {
                (
                    Urgency::Warning,
                    format!(
                        "인증서가 {}일 남았다 ({until}까지): NAS의 갱신을 보고 파이를 다시 켠다",
                        left / DAY_MS
                    ),
                )
            })
        }
    }
}

/// 살필 것을 가른다: (종류, 급한 정도, 글). `watched`는 서비스가 지켜본 시간, `now_ms`는 지금 유닉스 시각이다. 글은
/// 0048의 6의 표를 따른다.
pub fn derive(
    status: &Status,
    watched: Duration,
    now_ms: u64,
) -> Vec<(NoticeKind, Urgency, String)> {
    let mut found = Vec::new();
    if let Some(unsent) = &status.unsent
        && unsent.sessions > 0
    {
        let stall_ms = u64::try_from(UPLOAD_STALL.as_millis()).unwrap_or(u64::MAX);
        let stalled = watched >= UPLOAD_STALL
            && unsent
                .waiting_since_ms
                .is_some_and(|since| now_ms.saturating_sub(since) >= stall_ms);
        if stalled {
            let last = match unsent.last_ok_s {
                Some(s) => format!(
                    "마지막으로 올린 것이 {}이다",
                    ago(now_ms, s.saturating_mul(1000))
                ),
                None => "아직 한 번도 올리지 못했다".to_owned(),
            };
            found.push((
                NoticeKind::UploadStalled,
                Urgency::Warning,
                format!(
                    "기록 {}개가 30분 넘게 올라가지 않았다: {last}. NAS에 닿는지 본다",
                    unsent.sessions
                ),
            ));
        } else {
            let oldest = unsent
                .oldest_ms
                .map(|ms| format!(" (가장 오래된 것 {})", day(ms)))
                .unwrap_or_default();
            found.push((
                NoticeKind::UnsentRecords,
                Urgency::Info,
                format!(
                    "기록 {}개를 아직 못 올렸다{oldest}. 올리는 중",
                    unsent.sessions
                ),
            ));
        }
    }
    if status.refused {
        let free = status.free.map(gb).unwrap_or_else(|| "?".to_owned());
        found.push((
            NoticeKind::LowSpace,
            Urgency::Critical,
            format!("남은 공간 {free}: 기록을 열지 않았다"),
        ));
    } else if let Some(free) = status.free.filter(|&b| b < LOW_SPACE) {
        found.push((
            NoticeKind::LowSpace,
            Urgency::Warning,
            format!(
                "남은 공간 {}: 다음 기록 파일은 열지 않는다 (5 GB 아래)",
                gb(free)
            ),
        ));
    }
    if status.marked {
        if status.clock == Some(true) {
            found.push((
                NoticeKind::Clock,
                Urgency::Info,
                "시계를 맞추기 전에 기록을 열어 이름에 표시했다 (지금은 맞았다)".to_owned(),
            ));
        } else {
            found.push((
                NoticeKind::Clock,
                Urgency::Warning,
                "시계를 못 맞췄다. 기록 이름에 표시했다".to_owned(),
            ));
        }
    } else if !status.waiting && status.clock == Some(false) {
        found.push((
            NoticeKind::Clock,
            Urgency::Warning,
            "시계가 시각 서버에 맞지 않는다".to_owned(),
        ));
    }
    if let Some(boot) = &status.boot {
        found.push((
            NoticeKind::BootConfig,
            Urgency::Warning,
            format!("코어 3 떼어 두기가 빠졌다: {boot} (setup을 다시 돌린다)"),
        ));
    }
    if let Some((urgency, detail)) = certificate(&status.tls, status.clock, now_ms) {
        found.push((NoticeKind::Certificate, urgency, detail));
    }
    let poses: Vec<&str> = [&status.poses_read, &status.poses_write]
        .into_iter()
        .flatten()
        .map(String::as_str)
        .collect();
    if !poses.is_empty() {
        found.push((NoticeKind::Poses, Urgency::Warning, poses.join(". ")));
    }
    // 급한 것이 먼저
    found.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    found
}

/// 살필 것 하나와 생긴 때 (지켜보기 시작한 뒤, 단조 시계).
#[derive(Debug)]
struct Arose {
    kind: NoticeKind,
    urgency: Urgency,
    detail: String,
    since: Duration,
}

/// 쥔 모양과 그로 가른 살필 것.
#[derive(Debug, Default)]
struct Held {
    status: Status,
    notices: Vec<Arose>,
    /// 지켜보기 시작한 때의 벽시계 [ms] ([`Upkeep::anchor_ms`])
    anchor_ms: Option<u64>,
}

/// 기록 칸과 살필 것. 기록 스레드와 살림 스레드가 고치고 API 스레드가 읽는다.
pub struct Upkeep {
    /// 기록의 뿌리 (기록을 남기지 않으면 없다)
    root: Option<PathBuf>,
    /// 업로드 유닛이 성공할 때마다 쓰는 파일 (올리기를 보지 않으면 없다)
    upload_status: Option<PathBuf>,
    probes: Probes,
    /// 지켜보기 시작한 때: 올리기가 끊겼다고 보려면 이만큼은 지켜봤어야 한다
    started: Instant,
    held: Mutex<Held>,
}

impl Upkeep {
    /// `root`는 기록의 뿌리(기록을 남기지 않으면 없다), `upload_status`는 업로드 유닛이 쓰는 파일, `boot`은 부팅
    /// 설정에 빠진 것이다. 기록을 남기면 폴더를 열 때까지 시계를 기다리는 것으로 시작한다.
    pub fn new(
        root: Option<PathBuf>,
        upload_status: Option<PathBuf>,
        boot: Option<String>,
        probes: Probes,
    ) -> Self {
        let status = Status {
            waiting: root.is_some(),
            note: Some(if root.is_some() {
                "기록 폴더를 아직 열지 않았다".to_owned()
            } else {
                "기록을 남기지 않는다".to_owned()
            }),
            boot,
            ..Status::default()
        };
        let upkeep = Self {
            root,
            upload_status,
            probes,
            started: Instant::now(),
            held: Mutex::new(Held::default()),
        };
        upkeep.change(|s| *s = status);
        upkeep
    }

    fn lock(&self) -> MutexGuard<'_, Held> {
        self.held.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// 모양을 고치고 살필 것을 다시 가른다: 이어지는 살필 것은 처음 생긴 때를 지킨다.
    fn change(&self, edit: impl FnOnce(&mut Status)) {
        let now_ms = unix_ms(SystemTime::now());
        let watched = self.started.elapsed();
        let mut held = self.lock();
        edit(&mut held.status);
        let fresh = derive(&held.status, watched, now_ms);
        let notices = fresh
            .into_iter()
            .map(|(kind, urgency, detail)| Arose {
                since: held
                    .notices
                    .iter()
                    .find(|n| n.kind == kind)
                    .map_or(watched, |n| n.since),
                kind,
                urgency,
                detail,
            })
            .collect();
        held.notices = notices;
    }

    /// 지켜보기 시작한 때의 벽시계 [ms]: 벽시계가 1초 넘게 뛰었을 때만(시각 서버에 맞았다) 다시 잰다. 살필 것이
    /// 생긴 때는 단조 시계로 쥐고 이것으로 옮겨서, 켠 직후 맞지 않던 시계로 생긴 것도 맞은 뒤에는 맞게 보인다.
    fn anchor_ms(&self, held: &mut Held) -> u64 {
        let measured = unix_ms(SystemTime::now())
            .saturating_sub(u64::try_from(self.started.elapsed().as_millis()).unwrap_or(0));
        match held.anchor_ms {
            Some(anchor) if anchor.abs_diff(measured) <= 1000 => anchor,
            _ => {
                held.anchor_ms = Some(measured);
                measured
            }
        }
    }

    /// 기록 폴더 이름을 짓기 전에 시계를 기다린다.
    pub fn waiting_for_clock(&self, limit: Duration) {
        self.change(|s| {
            s.waiting = true;
            s.recording = false;
            s.note = Some(format!(
                "시계가 맞기를 기다린다 ({:.0}초까지): 기록은 폴더를 열면 쓴다",
                limit.as_secs_f64()
            ));
        });
    }

    /// HTTPS의 모양을 둔다 (서비스가 뜰 때).
    pub fn https(&self, standing: Standing) {
        self.change(|s| s.tls = standing);
    }

    /// 응용 자세 파일을 읽지 못했다 (서비스가 뜰 때): 서비스가 끝날 때까지 남는다.
    pub fn poses_unreadable(&self, why: &str) {
        self.change(|s| s.poses_read = Some(why.to_owned()));
    }

    /// 응용 자세 파일을 쓴 결과 (저장 스레드): 쓰지 못한 까닭은 다음에 쓰면 지운다.
    pub fn poses_saved(&self, result: Result<(), String>) {
        self.change(|s| s.poses_write = result.err());
    }

    /// 기록 파일을 열었다. `marked`면 시계가 맞기 전에 열어 폴더 이름에 표시했다.
    pub fn opened(&self, folder: &Path, marked: bool, free: Option<u64>) {
        self.change(|s| {
            s.waiting = false;
            s.recording = true;
            s.note = None;
            s.folder = Some(folder.to_path_buf());
            s.marked = marked;
            s.refused = false;
            if free.is_some() {
                s.free = free;
            }
        });
    }

    /// 폴더 이름은 지었다 (열지 못해도 이름은 바꾸지 않는다).
    pub fn named(&self, marked: bool) {
        self.change(|s| {
            s.waiting = false;
            s.marked = marked;
        });
    }

    /// 남은 공간이 모자라 기록 파일을 열지 않았다 (다시 열어 본다).
    pub fn refused(&self, free: u64) {
        self.change(|s| {
            s.waiting = false;
            s.recording = false;
            s.refused = true;
            s.free = Some(free);
            s.note = Some(format!(
                "남은 공간 {}: 기록을 열지 않았다 (5 GB 아래, 1분마다 다시 본다)",
                gb(free)
            ));
        });
    }

    /// 기록을 쓰지 못해 그 뒤로는 버린다.
    pub fn failed(&self, why: &str) {
        self.change(|s| {
            s.waiting = false;
            s.recording = false;
            s.note = Some(format!("기록을 쓰지 못해 그 뒤로는 버린다: {why}"));
        });
    }

    /// 기록을 닫았다 (서비스가 끝난다).
    pub fn closed(&self) {
        self.change(|s| {
            s.waiting = false;
            if s.recording {
                s.recording = false;
                s.note = Some("기록을 닫았다".to_owned());
            }
        });
    }

    /// 올리기를 보는가 (`--upload-status`가 있고 기록을 남긴다).
    pub fn watches_upload(&self) -> bool {
        self.upload_status.is_some() && self.root.is_some()
    }

    /// 다시 잰다: 남은 공간, 시계, 못 올린 기록 (살림 스레드가 [`SCAN_EVERY`]마다 부른다). 재는 동안은 쥐지 않는다.
    pub fn scan(&self) {
        let free = self
            .root
            .as_deref()
            .and_then(|r| (self.probes.free_space)(r));
        let clock = (self.probes.clock)();
        let skip = self.lock().status.folder.clone();
        let unsent = self.count(skip.as_deref());
        self.change(|s| {
            s.free = free.or(s.free);
            s.clock = clock;
            if unsent.is_some() {
                s.unsent = unsent;
            }
        });
    }

    /// 못 올린 기록을 센다 (`skip`은 빼다). 올리기를 보지 않으면 없다.
    fn count(&self, skip: Option<&Path>) -> Option<Unsent> {
        let (Some(root), Some(status)) = (&self.root, &self.upload_status) else {
            return None;
        };
        Some(count_unsent(root, read_last_ok(status), skip))
    }

    /// 끄기에서 남은 기록을 올린 뒤 못 올린 기록 수 ("꺼도 된다"에 싣는다). 다 올렸으면 0이고, 올리기를 보지 않으면
    /// 없다. 기록을 닫은 뒤라 지금 세션도 센다.
    pub fn unsent_after_upload(&self, uploaded: bool) -> Option<u32> {
        if !self.watches_upload() {
            return None;
        }
        if uploaded {
            return Some(0);
        }
        self.count(None).map(|unsent| unsent.sessions)
    }

    /// 기록의 뿌리 아래 경로 (`controller/<세션>`). 뿌리 밖이면 그대로.
    fn relative(&self, folder: &Path) -> String {
        self.root
            .as_deref()
            .and_then(|root| folder.strip_prefix(root).ok())
            .map_or_else(
                || folder.display().to_string(),
                |rel| {
                    rel.components()
                        .map(|c| c.as_os_str().to_string_lossy().into_owned())
                        .collect::<Vec<_>>()
                        .join("/")
                },
            )
    }

    /// 상태에 싣는 기록 칸과 살필 것 (API 스레드가 상태를 만들 때 부른다).
    pub fn snapshot(&self) -> (RecordsStatus, Vec<Notice>) {
        let mut held = self.lock();
        let anchor = self.anchor_ms(&mut held);
        let s = &held.status;
        let records = RecordsStatus {
            recording: s.recording,
            note: s.note.clone(),
            folder: s.folder.as_deref().map(|f| self.relative(f)),
            free_gb: s.free.map(|b| (b as f64 / 1e7).round() / 100.0),
            clock_synced: s.clock,
            upload: s.unsent.as_ref().map(|u| UploadStatus {
                last_ms: u.last_ok_s.map(|s| s.saturating_mul(1000)),
                unsent: u.sessions,
                oldest_unsent_ms: u.oldest_ms,
            }),
        };
        let notices = held
            .notices
            .iter()
            .map(|arose| Notice {
                kind: arose.kind,
                urgency: arose.urgency,
                detail: arose.detail.clone(),
                since_ms: anchor
                    .saturating_add(u64::try_from(arose.since.as_millis()).unwrap_or(u64::MAX)),
            })
            .collect();
        (records, notices)
    }

    /// 살림 스레드를 띄운다: 바로 한 번 재고, 그 뒤로 `every`마다 잰다. `stop`이 서면 끝난다.
    pub fn spawn(
        self: &Arc<Self>,
        every: Duration,
        stop: Arc<AtomicBool>,
    ) -> Result<JoinHandle<()>, String> {
        let upkeep = Arc::clone(self);
        thread::Builder::new()
            .name("upkeep".to_owned())
            .spawn(move || {
                system::make_background_thread();
                let mut next = Instant::now();
                while !stop.load(Ordering::Relaxed) {
                    if Instant::now() >= next {
                        upkeep.scan();
                        next = Instant::now() + every;
                    }
                    thread::sleep(STOP_POLL.min(every));
                }
            })
            .map_err(|e| format!("살림 스레드를 띄우지 못했다: {e}"))
    }
}

#[cfg(test)]
mod tests {
    use std::fs::File;

    use super::*;

    fn temp_root(name: &str) -> PathBuf {
        let root = std::env::temp_dir().join(format!(
            "horibot-upkeep-{name}-{}-{:?}",
            std::process::id(),
            thread::current().id()
        ));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();
        root
    }

    /// 파일을 만들고 바뀐 때를 `unix_s`로 둔다.
    fn file_at(path: &Path, unix_s: u64) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        let file = File::create(path).unwrap();
        file.set_modified(UNIX_EPOCH + Duration::from_secs(unix_s))
            .unwrap();
    }

    fn probes(free: Option<u64>, clock: Option<bool>) -> Probes {
        Probes {
            clock: Arc::new(move || clock),
            free_space: Arc::new(move |_| free),
        }
    }

    /// 응용 자세 파일 (0050의 6): 쓰지 못한 것은 다음에 쓰면 내리고, 뜰 때 읽지 못한 것은 끝까지 남는다.
    #[test]
    fn a_poses_file_problem_is_noticed_until_it_is_written() {
        let upkeep = Upkeep::new(None, None, None, probes(None, None));
        let poses = |upkeep: &Upkeep| -> Vec<(Urgency, String)> {
            upkeep
                .snapshot()
                .1
                .into_iter()
                .filter(|n| n.kind == NoticeKind::Poses)
                .map(|n| (n.urgency, n.detail))
                .collect()
        };
        assert!(poses(&upkeep).is_empty());
        upkeep.poses_saved(Err("쓰지 못했다".to_owned()));
        assert_eq!(
            poses(&upkeep),
            [(Urgency::Warning, "쓰지 못했다".to_owned())]
        );
        upkeep.poses_saved(Ok(()));
        assert!(poses(&upkeep).is_empty());
        upkeep.poses_unreadable("옆으로 옮겼다");
        upkeep.poses_saved(Err("또 쓰지 못했다".to_owned()));
        upkeep.poses_saved(Ok(()));
        assert_eq!(
            poses(&upkeep),
            [(Urgency::Warning, "옆으로 옮겼다".to_owned())]
        );
    }

    #[test]
    fn sessions_changed_after_the_last_upload_minus_two_minutes_are_unsent() {
        let root = temp_root("unsent");
        let last_ok = 1_800_000_000;
        // 올린 세션: 모든 파일이 시작 − 2분보다 앞이다
        file_at(&root.join("run/a/meta.json"), last_ok - 600);
        file_at(&root.join("run/a/samples.csv"), last_ok - 121);
        // 못 올린 세션: 한 파일이 시작 − 2분 뒤에 바뀌었다 (업로드가 고르지 않았다)
        file_at(&root.join("run/b/meta.json"), last_ok - 3000);
        file_at(&root.join("run/b/samples.csv"), last_ok - 60);
        // 올린 뒤에 생긴 세션 둘 (하나는 안에 폴더가 있다)
        file_at(&root.join("servo/c/meta.json"), last_ok + 100);
        file_at(&root.join("controller/d/sub/001.mcap"), last_ok + 500);
        // 지금 쓰는 세션은 빼다
        file_at(&root.join("controller/now/001.mcap"), last_ok + 900);
        // 빈 세션은 올릴 것이 없다
        fs::create_dir_all(root.join("bench/empty")).unwrap();
        let skip = root.join("controller/now");
        let found = count_unsent(&root, Some(last_ok), Some(&skip));
        assert_eq!(found.sessions, 3, "{found:?}");
        assert_eq!(found.last_ok_s, Some(last_ok));
        // 못 올린 파일 가운데 가장 이른 것 (b의 samples.csv)
        assert_eq!(found.oldest_ms, Some((last_ok - 60) * 1000));
        // 가장 오래 기다린 세션은 b: 가장 새 파일이 그때 바뀌었다
        assert_eq!(found.waiting_since_ms, Some((last_ok - 60) * 1000));
        // 한 번도 올리지 못했으면 모두 못 올린 것이다 (지금 세션만 빼다)
        let never = count_unsent(&root, None, Some(&skip));
        assert_eq!(never.sessions, 4);
        assert_eq!(never.oldest_ms, Some((last_ok - 3000) * 1000));
        assert_eq!(never.last_ok_s, None);
        // 뿌리가 없으면 없다
        let none = count_unsent(&root.join("없음"), Some(last_ok), None);
        assert_eq!(none.sessions, 0);
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn the_upload_status_file_is_one_integer_line() {
        let root = temp_root("last-ok");
        let path = root.join("last-ok");
        assert_eq!(read_last_ok(&path), None);
        fs::write(&path, "1796010000\n").unwrap();
        assert_eq!(read_last_ok(&path), Some(1_796_010_000));
        fs::write(&path, "어제").unwrap();
        assert_eq!(read_last_ok(&path), None);
        fs::remove_dir_all(&root).unwrap();
    }

    fn kinds(found: &[(NoticeKind, Urgency, String)]) -> Vec<(NoticeKind, Urgency)> {
        found.iter().map(|(k, u, _)| (*k, *u)).collect()
    }

    #[test]
    fn the_certificate_is_told_when_renewal_is_late_or_it_has_run_out() {
        let start = 1_800_000_000_000;
        let serving = Standing::Serving {
            not_before_ms: start,
            not_after_ms: start + 90 * DAY_MS,
        };
        let at = |days: u64, clock| {
            let status = Status {
                tls: serving.clone(),
                clock,
                ..Status::default()
            };
            derive(&status, Duration::ZERO, start + days * DAY_MS)
        };
        // NAS는 30일쯤 남았을 때 갱신한다: 그 뒤 일주일까지는 조용하다
        assert!(at(60, Some(true)).is_empty());
        assert!(at(67, Some(true)).is_empty());
        let late = at(70, Some(true));
        assert_eq!(kinds(&late), [(NoticeKind::Certificate, Urgency::Warning)]);
        assert!(late[0].2.contains("20일 남았다"), "{}", late[0].2);
        let gone = at(91, None);
        assert_eq!(kinds(&gone), [(NoticeKind::Certificate, Urgency::Critical)]);
        assert!(gone[0].2.contains("만료"), "{}", gone[0].2);
        // 시계가 맞지 않으면 세지 않는다 (시계를 알린다)
        assert!(
            at(91, Some(false))
                .iter()
                .all(|(kind, _, _)| *kind != NoticeKind::Certificate)
        );
        let failed = Status {
            tls: Standing::Failed("파일이 없다".to_owned()),
            ..Status::default()
        };
        let found = derive(&failed, Duration::ZERO, start);
        assert_eq!(kinds(&found), [(NoticeKind::Certificate, Urgency::Warning)]);
        assert!(found[0].2.contains("HTTPS를 열지 못했다: 파일이 없다"));
        assert!(derive(&Status::default(), Duration::ZERO, start).is_empty());
    }

    #[test]
    fn unsent_records_turn_into_a_stall_after_thirty_minutes_of_watching() {
        let now_ms = 1_800_000_000_000;
        let minute = 60_000;
        let status = |since_min: u64, last_ok_min: Option<u64>| Status {
            unsent: Some(Unsent {
                last_ok_s: last_ok_min.map(|m| (now_ms - m * minute) / 1000),
                sessions: 3,
                oldest_ms: Some(now_ms - 3 * 86_400_000),
                waiting_since_ms: Some(now_ms - since_min * minute),
            }),
            ..Status::default()
        };
        // 10분째 그대로: 올리는 중
        let found = derive(&status(10, Some(20)), UPLOAD_STALL * 2, now_ms);
        assert_eq!(kinds(&found), [(NoticeKind::UnsentRecords, Urgency::Info)]);
        assert!(
            found[0]
                .2
                .starts_with("기록 3개를 아직 못 올렸다 (가장 오래된 것 ")
        );
        assert!(found[0].2.ends_with("올리는 중"), "{}", found[0].2);
        // 40분째 그대로면 끊겼다
        let found = derive(&status(40, Some(6 * 1440)), UPLOAD_STALL * 2, now_ms);
        assert_eq!(
            kinds(&found),
            [(NoticeKind::UploadStalled, Urgency::Warning)]
        );
        assert!(
            found[0].2.contains("마지막으로 올린 것이 6일 전"),
            "{}",
            found[0].2
        );
        let found = derive(&status(40, None), UPLOAD_STALL * 2, now_ms);
        assert!(
            found[0].2.contains("아직 한 번도 올리지 못했다"),
            "{}",
            found[0].2
        );
        // 켠 직후에는 어제 것이 오래 묵었어도 타이머가 올릴 틈을 준다
        let found = derive(&status(40, None), Duration::from_secs(300), now_ms);
        assert_eq!(kinds(&found), [(NoticeKind::UnsentRecords, Urgency::Info)]);
        // 다 올렸으면 없다
        let mut all_sent = status(40, Some(5));
        all_sent.unsent.as_mut().unwrap().sessions = 0;
        assert!(derive(&all_sent, UPLOAD_STALL * 2, now_ms).is_empty());
    }

    #[test]
    fn space_clock_and_boot_notices_follow_the_table() {
        let now_ms = 1_800_000_000_000;
        let refused = Status {
            refused: true,
            free: Some(4_290_000_000),
            ..Status::default()
        };
        let found = derive(&refused, Duration::ZERO, now_ms);
        assert_eq!(kinds(&found), [(NoticeKind::LowSpace, Urgency::Critical)]);
        assert_eq!(found[0].2, "남은 공간 4.2 GB: 기록을 열지 않았다");
        // 쓰는 중에 모자라졌다: 다음 파일을 열지 않는다
        let low = Status {
            recording: true,
            free: Some(4_999_999_999),
            ..Status::default()
        };
        let found = derive(&low, Duration::ZERO, now_ms);
        assert_eq!(kinds(&found), [(NoticeKind::LowSpace, Urgency::Warning)]);
        assert!(found[0].2.starts_with("남은 공간 4.9 GB"), "{}", found[0].2);
        let plenty = Status {
            free: Some(LOW_SPACE),
            ..Status::default()
        };
        assert!(derive(&plenty, Duration::ZERO, now_ms).is_empty());
        // 시계: 표시를 달았으면 시계가 맞을 때까지 손볼 일, 맞으면 알아 두기
        let marked = Status {
            marked: true,
            clock: Some(false),
            ..Status::default()
        };
        let found = derive(&marked, Duration::ZERO, now_ms);
        assert_eq!(kinds(&found), [(NoticeKind::Clock, Urgency::Warning)]);
        assert_eq!(found[0].2, "시계를 못 맞췄다. 기록 이름에 표시했다");
        let later = Status {
            clock: Some(true),
            ..marked.clone()
        };
        assert_eq!(
            kinds(&derive(&later, Duration::ZERO, now_ms)),
            [(NoticeKind::Clock, Urgency::Info)]
        );
        // 기다리는 동안은 아직 살필 것이 아니다
        let waiting = Status {
            waiting: true,
            clock: Some(false),
            ..Status::default()
        };
        assert!(derive(&waiting, Duration::ZERO, now_ms).is_empty());
        // 모르는 시계(PC)는 살피지 않는다
        assert!(derive(&Status::default(), Duration::ZERO, now_ms).is_empty());
        let boot = Status {
            boot: Some("부팅 인자에 irqaffinity=0-2가 없다".to_owned()),
            ..refused
        };
        let found = derive(&boot, Duration::ZERO, now_ms);
        // 급한 것이 먼저
        assert_eq!(
            kinds(&found),
            [
                (NoticeKind::LowSpace, Urgency::Critical),
                (NoticeKind::BootConfig, Urgency::Warning)
            ]
        );
        assert_eq!(
            found[1].2,
            "코어 3 떼어 두기가 빠졌다: 부팅 인자에 irqaffinity=0-2가 없다 (setup을 다시 돌린다)"
        );
    }

    #[test]
    fn the_snapshot_carries_the_records_field_and_keeps_when_a_notice_arose() {
        let root = temp_root("snapshot");
        let status = root.join("upload/last-ok");
        let now_s = unix_ms(SystemTime::now()) / 1000;
        fs::create_dir_all(status.parent().unwrap()).unwrap();
        // 업로드 유닛은 기록의 뿌리 밖에 쓴다 (파이는 /var/lib/horilab/upload/)
        let records = root.join("records");
        file_at(&records.join("run/old/meta.json"), now_s - 3600);
        fs::write(&status, format!("{}\n", now_s - 7200)).unwrap();
        let upkeep = Upkeep::new(
            Some(records.clone()),
            Some(status.clone()),
            Some("부팅 인자에 isolcpus=3가 없다".to_owned()),
            probes(Some(4_200_000_000), Some(false)),
        );
        let (field, notices) = upkeep.snapshot();
        assert!(!field.recording);
        assert_eq!(field.note.as_deref(), Some("기록 폴더를 아직 열지 않았다"));
        assert_eq!(field.upload, None, "아직 재지 않았다");
        assert_eq!(notices.len(), 1, "{notices:?}");
        let boot_since = notices[0].since_ms;
        upkeep.scan();
        let (field, notices) = upkeep.snapshot();
        assert_eq!(field.free_gb, Some(4.2));
        assert_eq!(field.clock_synced, Some(false));
        let upload = field.upload.unwrap();
        assert_eq!(upload.last_ms, Some((now_s - 7200) * 1000));
        assert_eq!(upload.unsent, 1);
        let got: Vec<NoticeKind> = notices.iter().map(|n| n.kind).collect();
        assert_eq!(
            got,
            [
                NoticeKind::LowSpace,
                NoticeKind::BootConfig,
                NoticeKind::UnsentRecords
            ]
        );
        // 이어지는 살필 것은 처음 생긴 때를 지킨다
        assert_eq!(notices[1].since_ms, boot_since);
        // 폴더를 열면 기록 칸에 뿌리 아래 경로가 보이고 그 세션은 세지 않는다
        let folder = records.join("controller/2026-12-01_093012-unsynced_serve-hori1");
        file_at(&folder.join("001.mcap"), now_s);
        upkeep.opened(&folder, true, None);
        upkeep.scan();
        let (field, notices) = upkeep.snapshot();
        assert!(field.recording && field.note.is_none());
        assert_eq!(
            field.folder.as_deref(),
            Some("controller/2026-12-01_093012-unsynced_serve-hori1")
        );
        assert_eq!(field.upload.unwrap().unsent, 1);
        assert!(notices.iter().any(|n| n.kind == NoticeKind::Clock));
        // 끄기: 다 올렸으면 0, 못 올렸으면 지금 세션까지 센다
        assert_eq!(upkeep.unsent_after_upload(true), Some(0));
        assert_eq!(upkeep.unsent_after_upload(false), Some(2));
        upkeep.closed();
        assert_eq!(upkeep.snapshot().0.note.as_deref(), Some("기록을 닫았다"));
        // 올리기를 보지 않으면(PC) 기록 칸에 올리기가 없다
        let pc = Upkeep::new(Some(records), None, None, probes(None, None));
        pc.scan();
        let (field, notices) = pc.snapshot();
        assert_eq!(
            (field.upload, field.free_gb, field.clock_synced),
            (None, None, None)
        );
        assert!(notices.is_empty());
        assert_eq!(pc.unsent_after_upload(false), None);
        fs::remove_dir_all(&root).unwrap();
    }

    /// 켠 직후 맞지 않던 벽시계로 생긴 살필 것도, 시계가 맞으면(1초 넘게 뛰면) 생긴 때가 맞게 옮겨진다. 작은
    /// 흔들림에는 그대로라 상태마다 같은 값이다.
    #[test]
    fn when_a_notice_arose_follows_the_wall_clock_once_it_is_set() {
        let upkeep = Upkeep::new(
            None,
            None,
            Some("부팅 인자에 isolcpus=3가 없다".to_owned()),
            probes(None, None),
        );
        let first = upkeep.snapshot().1[0].since_ms;
        let now = unix_ms(SystemTime::now());
        assert!(now.abs_diff(first) < 5_000, "{first} {now}");
        assert_eq!(upkeep.snapshot().1[0].since_ms, first);
        // 지켜보기 시작할 때 벽시계가 한 시간 늦었던 것으로 둔다: 다시 재면 맞게 옮겨진다
        upkeep.lock().anchor_ms = Some(first - 3_600_000);
        assert!(upkeep.snapshot().1[0].since_ms.abs_diff(first) < 1_000);
        // 1초 안의 차이는 흔들림으로 보고 그대로 둔다
        let kept = upkeep.lock().anchor_ms.unwrap() + 500;
        upkeep.lock().anchor_ms = Some(kept);
        assert_eq!(upkeep.lock().anchor_ms, Some(kept));
        let since = upkeep.snapshot().1[0].since_ms;
        assert_eq!(upkeep.lock().anchor_ms, Some(kept));
        assert!(since >= kept);
    }

    #[test]
    fn low_space_is_a_reason_not_to_open_records() {
        assert_eq!(space_problem(None), None);
        assert_eq!(space_problem(Some(LOW_SPACE)), None);
        assert_eq!(
            space_problem(Some(3_050_000_000)).as_deref(),
            Some("남은 공간 3.0 GB: 기록을 열지 않는다 (5 GB 아래)")
        );
    }

    #[test]
    fn times_read_like_people_say_them() {
        let now = 10 * 86_400_000;
        assert_eq!(ago(now, now - 40 * 60_000), "40분 전");
        assert_eq!(ago(now, now - 3 * 3_600_000), "3시간 전");
        assert_eq!(ago(now, now - 6 * 86_400_000), "6일 전");
        assert_eq!(gb(4_290_000_000), "4.2 GB");
    }
}
