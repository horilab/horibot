//! 서비스의 기록 (docs/decisions/0047-controller-service.md의 6): 서비스가 뜰 때마다 폴더 하나
//! (`records/controller/<날짜시각>_serve-<컴퓨터>/`)에 MCAP 파일(`001.mcap`, `002.mcap`, …)을 쓴다. 메시지는 JSON이고
//! 덩어리마다 zstd로 압축한다.
//!
//! - 실행 루프 스레드와 API 스레드는 [`Records::put`]으로 넣기만 한다: 줄은 길이를 정해 두고, 차면 버리고 센다
//!   (넣는 쪽은 기다리지 않는다). 실행 루프는 날 값만 넘기고(힙을 쓰지 않는 [`Tick`]), JSON과 압축은 기록 스레드
//!   하나가 한다 (0047의 1: nice 19, 코어 3을 피한다). 기록 스레드는 줄을 잠들어 기다리지 않고 [`POLL`]마다
//!   들여다본다.
//! - 토픽: [`JOINTS`](관절 값: 토크가 켜졌으면 박자마다, 꺼짐이면 [`OFF_EVERY`]마다), [`SEGMENTS`](구간: 이동
//!   하나, 그리퍼 명령 하나, 조그 한 판, 일어나기, 쉬러 가기. 끝날 때 하나), [`EVENTS`](이벤트, 손님이 없어도),
//!   [`RECEIVED`](API가 받은 글 그대로), [`REPLIES`](보낸 답), [`SESSIONS`](연결이 열리고, 인사하고, 닫힘),
//!   [`NOTES`](동작 층의 글: 게임패드 입력, 조그의 안내, 고른 길).
//! - 메시지의 시각(log time)은 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각이다 (API 메시지와 같다).
//!   관절 값과 구간의 `t`, `start`, `end`는 서비스가 뜬 뒤의 단조 시계 [s]다 (벽시계는 파이가 켜진 뒤 시각 서버에
//!   맞으며 뛴다, 0026).
//! - 파일마다 처음에 메타데이터 `service`(프로그램, 컴퓨터, 서보 버스, 실행 루프 스레드)와 `settings`(로봇 설정과
//!   설치 설정의 글, 지문)를, 닫을 때 `summary`(그 파일 동안의 박자 시간, 버린 기록)를 쓴다. 파일 하나로도 읽힌다.
//! - [`SYNC`]마다 덩어리를 닫고 디스크에 확정한다 (실행 명령의 기록과 같다, 0026의 7): 전원이 끊겨도 그 앞까지는
//!   남는다. [`FILE_AGE`]나 [`FILE_BYTES`]마다 새 파일을 연다. 닫힌 파일은 업로드 타이머가 올린다 (0026의 5: 2분
//!   넘게 안 바뀐 파일만 올려서, 쓰는 중인 파일은 올리지 않는다).
//! - 쓰지 못하면(디스크가 찼다) 알리고 그 뒤로는 버린다. 제어는 그대로 돈다.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, BufWriter, Seek, SeekFrom, Write};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use chrono::{DateTime, Local};
use horibot_api::{ClientKind, Event, Reply};
use mcap::records::{MessageHeader, Metadata};
use mcap::{Compression, WriteOptions, Writer};
use serde_json::{Map, Value, json};

use crate::arm::{Activity, MoveSpeed, Reading};
use crate::record::{self, SERVO_FIELDS};
use crate::server;
use crate::system::{self, LoopStats, WAKE_LIMIT_US};

/// 기록 폴더의 종류 (`records/controller/`)
pub const KIND: &str = "controller";
/// 기록 폴더 이름의 명령 (`<날짜시각>_serve-<컴퓨터>`)
pub const COMMAND: &str = "serve";
/// 기록 줄: 박자마다 하나라 10초 몫이다 (실행 명령과 같다). 차면 넣는 쪽이 버리고 센다
pub const QUEUE: usize = 1000;
/// 기록 스레드가 줄을 들여다보는 간격
pub const POLL: Duration = Duration::from_millis(10);
/// 덩어리를 닫고 디스크에 확정하는 간격 (0026의 7)
pub const SYNC: Duration = Duration::from_secs(1);
/// 이만큼 쓰면 새 파일을 연다
pub const FILE_AGE: Duration = Duration::from_secs(3600);
/// 파일이 이만큼 커지면 새 파일을 연다 [바이트]
pub const FILE_BYTES: u64 = 256 << 20;
/// 꺼짐에서 관절 값을 남기는 간격 [s]
pub const OFF_EVERY: f64 = 1.0;

/// 토픽: 관절 값
pub const JOINTS: &str = "/joints";
/// 토픽: 구간
pub const SEGMENTS: &str = "/segments";
/// 토픽: 이벤트
pub const EVENTS: &str = "/events";
/// 토픽: API가 받은 글
pub const RECEIVED: &str = "/api/received";
/// 토픽: 보낸 답
pub const REPLIES: &str = "/api/replies";
/// 토픽: 연결
pub const SESSIONS: &str = "/api/sessions";
/// 토픽: 동작 층의 글
pub const NOTES: &str = "/notes";
const TOPICS: [&str; 7] = [JOINTS, SEGMENTS, EVENTS, RECEIVED, REPLIES, SESSIONS, NOTES];

/// 실행 루프의 박자 하나 (힙을 쓰지 않는다).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tick {
    /// 서비스가 뜬 뒤 [s] (단조 시계)
    pub t: f64,
    /// 메시지의 시각 [ns]: 실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    pub log_ns: u64,
    /// 이 기록이 덮는 박자들의 박자 시간: 토크가 켜졌으면 이 박자 하나, 꺼짐이면 지난 기록 뒤의 박자들
    pub stats: LoopStats,
    pub reading: Reading,
}

/// 구간이 끝난 모양.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ending {
    /// 마쳤다 (이동의 끝 이벤트, 일어나 준비가 됨, 쉬러 가서 꺼짐, 조그를 끝냄)
    Done,
    /// 명령이 실패했다
    Failed,
    /// 줄에서 취소됐다
    Cancelled,
    /// 마치지 못하고 섰다 (정지, 보호 정지, 길이 막힘, 서비스를 멈춤)
    Stopped,
}

impl Ending {
    fn name(self) -> &'static str {
        match self {
            Self::Done => "done",
            Self::Failed => "failed",
            Self::Cancelled => "cancelled",
            Self::Stopped => "stopped",
        }
    }
}

/// 끝난 구간 하나.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    pub activity: Activity,
    /// 서비스가 뜬 뒤 [s]: 시작한 박자, 끝난 박자 (끝난 박자는 다음 것에 든다)
    pub start: f64,
    pub end: f64,
    /// 끝난 박자의 메시지 시각 [ns]
    pub log_ns: u64,
    pub ending: Ending,
}

/// 연결에 생긴 일.
#[derive(Debug, Clone, PartialEq)]
pub enum SessionChange {
    Opened {
        peer: SocketAddr,
    },
    Hello {
        client: ClientKind,
        name: String,
        api_version: String,
        /// 받지 않은 까닭
        refused: Option<String>,
    },
    Closed {
        reason: String,
    },
}

/// 기록 스레드에 넣는 것.
#[derive(Debug, Clone, PartialEq)]
pub enum Entry {
    Tick(Tick),
    Segment(Segment),
    /// API가 받은 글 그대로
    Received {
        log_ns: u64,
        session: u64,
        text: String,
    },
    /// 손님에게 보낸 답
    Replied {
        log_ns: u64,
        session: u64,
        id: u64,
        reply: Reply,
    },
    /// 이벤트 (모든 손님에게 간다)
    Event {
        log_ns: u64,
        event: Event,
    },
    Session {
        log_ns: u64,
        session: u64,
        change: SessionChange,
    },
    /// 동작 층의 글
    Note {
        log_ns: u64,
        text: String,
    },
}

/// 넣는 쪽의 손잡이 (실행 루프와 API 스레드가 하나씩 쥔다).
#[derive(Debug, Clone)]
pub struct Records {
    tx: SyncSender<Entry>,
    dropped: Arc<AtomicU64>,
}

impl Records {
    /// 넣는다. 줄이 찼거나 기록 스레드가 끝났으면 버리고 센다: 기다리지 않는다.
    pub fn put(&self, entry: Entry) {
        if self.tx.try_send(entry).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// 시험: 파일 없이 넣은 것을 받는 줄.
    #[cfg(test)]
    pub(crate) fn channel() -> (Self, Receiver<Entry>) {
        let (tx, rx) = mpsc::sync_channel(QUEUE);
        (
            Self {
                tx,
                dropped: Arc::new(AtomicU64::new(0)),
            },
            rx,
        )
    }
}

/// 기록이 끝난 모양.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordsEnd {
    pub folder: PathBuf,
    /// 쓴 파일 수
    pub files: u32,
    /// 버린 기록 수 (줄이 찼거나 쓰지 못했다)
    pub dropped: u64,
    /// 쓰지 못한 까닭 (그 뒤로는 버렸다)
    pub error: Option<String>,
}

/// 파일에 쓰는 끝: 쓴 자리를 세고(파일 크기), flush는 디스크에 확정까지 한다 (MCAP은 덩어리를 닫을 때 부른다).
struct DiskFile {
    inner: BufWriter<File>,
    position: u64,
    size: Arc<AtomicU64>,
}

impl Write for DiskFile {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(buf)?;
        self.position += n as u64;
        self.size.fetch_max(self.position, Ordering::Relaxed);
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()?;
        self.inner.get_ref().sync_data()
    }
}

impl Seek for DiskFile {
    fn seek(&mut self, pos: SeekFrom) -> io::Result<u64> {
        self.position = self.inner.seek(pos)?;
        Ok(self.position)
    }
}

/// 연 파일 하나.
struct Open {
    writer: Writer<DiskFile>,
    path: PathBuf,
    size: Arc<AtomicU64>,
    opened: Instant,
    /// 토픽마다 채널 번호와 다음 차례 번호 ([`TOPICS`] 순서)
    channels: [(u16, u32); TOPICS.len()],
    /// 이 파일 동안의 박자 시간
    stats: LoopStats,
}

/// MCAP 메타데이터 하나: 이름과 값들
pub type MetadataRecord = (String, BTreeMap<String, String>);

/// 기록 스레드에 넘길 것: 첫 파일을 열어 두었다.
pub struct Recorder {
    rx: Receiver<Entry>,
    files: Files,
}

/// 기록 폴더를 만들고 첫 파일을 열어 `metadata`를 쓴다 (못 열면 서비스를 띄우지 않는다). 넣는 쪽의 손잡이와 기록
/// 스레드에 넘길 것을 낸다. `names`는 서보 ID와 기록의 이름이다 (팔은 j1 ~ j6, 그리퍼는 gripper).
pub fn open(
    root: &Path,
    started: &DateTime<Local>,
    names: Vec<(u8, String)>,
    metadata: Vec<MetadataRecord>,
) -> Result<(Records, Recorder), String> {
    let folder = record::new_record_dir(root, KIND, COMMAND, started)?;
    let dropped = Arc::new(AtomicU64::new(0));
    let mut files = Files {
        folder,
        number: 1,
        open: None,
        names,
        metadata,
        dropped: Arc::clone(&dropped),
    };
    let first = open_file(&files.folder, 1)?;
    files.start(first)?;
    let (tx, rx) = mpsc::sync_channel(QUEUE);
    Ok((Records { tx, dropped }, Recorder { rx, files }))
}

fn file_name(number: u32) -> String {
    format!("{number:03}.mcap")
}

fn open_file(folder: &Path, number: u32) -> Result<Open, String> {
    let path = folder.join(file_name(number));
    let file =
        File::create(&path).map_err(|e| format!("{}를 만들지 못했다: {e}", path.display()))?;
    let size = Arc::new(AtomicU64::new(0));
    let sink = DiskFile {
        inner: BufWriter::new(file),
        position: 0,
        size: Arc::clone(&size),
    };
    let mut writer = WriteOptions::new()
        .compression(Some(Compression::Zstd))
        // 압축은 기록 스레드 하나로 한다 (0047의 6). 기본은 코어 수만큼 압축 스레드를 띄운다
        .compression_threads(0)
        .library(format!("horibot-controller {}", env!("CARGO_PKG_VERSION")))
        .create(sink)
        .map_err(|e| format!("{}를 열지 못했다: {e}", path.display()))?;
    let mut channels = [(0, 0); TOPICS.len()];
    for (slot, topic) in channels.iter_mut().zip(TOPICS) {
        let id = writer
            .add_channel(0, topic, "json", &BTreeMap::new())
            .map_err(|e| format!("{}에 채널을 쓰지 못했다: {e}", path.display()))?;
        *slot = (id, 0);
    }
    Ok(Open {
        writer,
        path,
        size,
        opened: Instant::now(),
        channels,
        stats: LoopStats::default(),
    })
}

impl Recorder {
    /// 기록 폴더.
    pub fn folder(&self) -> &Path {
        &self.files.folder
    }

    /// 기록 스레드를 띄운다. `more`는 이제야 아는 메타데이터다 (실행 루프 스레드의 실시간 설정): 지금 파일에 쓰고,
    /// 다음 파일부터는 처음 메타데이터와 같이 쓴다. `stop`이 서거나 넣는 쪽이 다 없어지면 줄에 남은 것을 쓰고
    /// 파일을 닫은 뒤 끝난다.
    pub fn spawn(
        self,
        more: Vec<MetadataRecord>,
        stop: Arc<AtomicBool>,
    ) -> Result<JoinHandle<RecordsEnd>, String> {
        thread::Builder::new()
            .name("records".to_owned())
            .spawn(move || {
                system::make_background_thread();
                self.run(more, &stop)
            })
            .map_err(|e| format!("기록 스레드를 띄우지 못했다: {e}"))
    }

    fn run(self, more: Vec<MetadataRecord>, stop: &AtomicBool) -> RecordsEnd {
        let Self {
            rx,
            files: mut writer,
        } = self;
        let folder = writer.folder.clone();
        let dropped = Arc::clone(&writer.dropped);
        let mut error = writer.add_metadata(more).err();
        if let Some(why) = &error {
            server::log(&format!("기록을 쓰지 못해 그 뒤로는 버린다: {why}"));
            writer.abandon();
        }
        let mut synced = Instant::now();
        loop {
            let stopping = stop.load(Ordering::Relaxed);
            let mut ended = false;
            loop {
                match rx.try_recv() {
                    Ok(entry) => {
                        if error.is_none() {
                            error = writer.write(entry).err();
                            if let Some(why) = &error {
                                server::log(&format!(
                                    "기록을 쓰지 못해 그 뒤로는 버린다: {why} ({})",
                                    folder.display()
                                ));
                                writer.abandon();
                            }
                        } else {
                            dropped.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        ended = true;
                        break;
                    }
                }
            }
            if ended || stopping {
                break;
            }
            if error.is_none() && synced.elapsed() >= SYNC {
                synced = Instant::now();
                error = writer.sync().err();
                if let Some(why) = &error {
                    server::log(&format!(
                        "기록을 디스크에 확정하지 못해 그 뒤로는 버린다: {why}"
                    ));
                    writer.abandon();
                }
            }
            thread::sleep(POLL);
        }
        if error.is_none() {
            error = writer.finish("서비스가 끝났다").err();
        }
        RecordsEnd {
            folder,
            files: writer.number,
            dropped: dropped.load(Ordering::Relaxed),
            error,
        }
    }
}

/// 기록 스레드가 쥔 파일들.
struct Files {
    folder: PathBuf,
    /// 지금 파일의 번호 (1부터)
    number: u32,
    open: Option<Open>,
    names: Vec<(u8, String)>,
    /// 파일마다 처음에 쓰는 메타데이터
    metadata: Vec<MetadataRecord>,
    dropped: Arc<AtomicU64>,
}

fn mcap_error(path: &Path, error: impl std::fmt::Display) -> String {
    format!("{}: {error}", path.display())
}

impl Files {
    /// 연 파일에 처음 메타데이터와 파일 번호를 쓰고 쥔다.
    fn start(&mut self, mut open: Open) -> Result<(), String> {
        let mut file = BTreeMap::new();
        file.insert("file".to_owned(), self.number.to_string());
        let records = self
            .metadata
            .iter()
            .cloned()
            .chain([("file".to_owned(), file)]);
        for (name, metadata) in records {
            open.writer
                .write_metadata(&Metadata { name, metadata })
                .map_err(|e| mcap_error(&open.path, e))?;
        }
        self.open = Some(open);
        Ok(())
    }

    /// 메타데이터를 더한다: 지금 파일에 쓰고, 다음 파일부터는 처음에 쓴다.
    fn add_metadata(&mut self, more: Vec<MetadataRecord>) -> Result<(), String> {
        if let Some(open) = self.open.as_mut() {
            for (name, metadata) in more.iter().cloned() {
                open.writer
                    .write_metadata(&Metadata { name, metadata })
                    .map_err(|e| mcap_error(&open.path, e))?;
            }
        }
        self.metadata.extend(more);
        Ok(())
    }

    fn write(&mut self, entry: Entry) -> Result<(), String> {
        let due = self.open.as_ref().is_some_and(|open| {
            open.opened.elapsed() >= FILE_AGE || open.size.load(Ordering::Relaxed) >= FILE_BYTES
        });
        if due {
            self.rotate()?;
        }
        let Some(open) = self.open.as_mut() else {
            return Ok(());
        };
        let (topic, log_ns, body) = match entry {
            Entry::Tick(tick) => {
                open.stats.merge(&tick.stats);
                (JOINTS, tick.log_ns, joints_json(&tick, &self.names))
            }
            Entry::Segment(segment) => (SEGMENTS, segment.log_ns, segment_json(&segment)),
            Entry::Received {
                log_ns,
                session,
                text,
            } => {
                let body = match serde_json::from_str::<Value>(&text) {
                    Ok(message) => json!({ "session": session, "message": message }),
                    Err(_) => json!({ "session": session, "text": text }),
                };
                (RECEIVED, log_ns, body)
            }
            Entry::Replied {
                log_ns,
                session,
                id,
                reply,
            } => (
                REPLIES,
                log_ns,
                json!({ "session": session, "id": id, "reply": reply }),
            ),
            Entry::Event { log_ns, event } => (
                EVENTS,
                log_ns,
                serde_json::to_value(&event).map_err(|e| e.to_string())?,
            ),
            Entry::Session {
                log_ns,
                session,
                change,
            } => (SESSIONS, log_ns, session_json(session, &change)),
            Entry::Note { log_ns, text } => (NOTES, log_ns, json!({ "text": text })),
        };
        let data = serde_json::to_vec(&body).map_err(|e| e.to_string())?;
        let k = TOPICS
            .iter()
            .position(|known| *known == topic)
            .expect("토픽은 TOPICS에 있다");
        let (channel_id, sequence) = open.channels[k];
        open.channels[k].1 = sequence.wrapping_add(1);
        open.writer
            .write_to_known_channel(
                &MessageHeader {
                    channel_id,
                    sequence,
                    log_time: log_ns,
                    publish_time: log_ns,
                },
                &data,
            )
            .map_err(|e| mcap_error(&open.path, e))
    }

    /// 덩어리를 닫고 디스크에 확정한다.
    fn sync(&mut self) -> Result<(), String> {
        match self.open.as_mut() {
            Some(open) => open.writer.flush().map_err(|e| mcap_error(&open.path, e)),
            None => Ok(()),
        }
    }

    /// 지금 파일을 닫고 다음 파일을 연다.
    fn rotate(&mut self) -> Result<(), String> {
        self.finish("다음 파일로 이어진다")?;
        self.number += 1;
        let open = open_file(&self.folder, self.number)?;
        self.start(open)
    }

    /// 그 파일 동안의 박자 시간과 버린 기록을 쓰고 닫는다 (색인과 요약을 쓴다).
    fn finish(&mut self, end: &str) -> Result<(), String> {
        let Some(mut open) = self.open.take() else {
            return Ok(());
        };
        let stats = open.stats;
        let summary: BTreeMap<String, String> = [
            ("end", end.to_owned()),
            ("ticks", stats.ticks.to_string()),
            ("wake_max_us", stats.wake_max_us.to_string()),
            ("tick_max_us", stats.tick_max_us.to_string()),
            ("wake_limit_us", WAKE_LIMIT_US.to_string()),
            ("wake_over_limit", stats.wake_over.to_string()),
            ("late_ticks", stats.late.to_string()),
            (
                "dropped_records",
                self.dropped.load(Ordering::Relaxed).to_string(),
            ),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_owned(), v))
        .collect();
        open.writer
            .write_metadata(&Metadata {
                name: "summary".to_owned(),
                metadata: summary,
            })
            .and_then(|()| open.writer.finish().map(|_| ()))
            .map_err(|e| mcap_error(&open.path, e))
    }

    /// 쓰지 못한 파일을 놓는다 (닫아 보고, 못 닫아도 그대로 둔다: 앞의 덩어리는 읽힌다).
    fn abandon(&mut self) {
        if let Some(mut open) = self.open.take() {
            let _ = open.writer.finish();
        }
    }
}

/// 관절 값: 실행 루프 상태(`mode`, 토크가 꺼졌으면 null), 박자 시간, 서보 이름, 값마다 배열 (0047의 6).
fn joints_json(tick: &Tick, names: &[(u8, String)]) -> Value {
    let reading = &tick.reading;
    let count = reading.count;
    let mut body = Map::new();
    body.insert("t".to_owned(), json!((tick.t * 1e6).round() / 1e6));
    body.insert("mode".to_owned(), json!(reading.mode));
    body.insert("wake_us".to_owned(), json!(tick.stats.wake_max_us));
    body.insert("tick_us".to_owned(), json!(tick.stats.tick_max_us));
    let servo_names: Vec<String> = reading.ids[..count]
        .iter()
        .map(|id| {
            names
                .iter()
                .find(|(known, _)| known == id)
                .map_or_else(|| format!("id{id}"), |(_, name)| name.clone())
        })
        .collect();
    body.insert("names".to_owned(), json!(servo_names));
    for (k, field) in SERVO_FIELDS.iter().enumerate() {
        let values: Vec<i32> = reading.values[..count].iter().map(|row| row[k]).collect();
        body.insert((*field).to_owned(), json!(values));
    }
    Value::Object(body)
}

fn rounded(value: f64, digits: i32) -> f64 {
    let scale = 10f64.powi(digits);
    (value * scale).round() / scale
}

/// 구간: 종류, 시작과 끝 [s], 끝난 모양, 명령(연결 번호와 명령 번호), 이동의 빠르기, 그리퍼의 폭.
fn segment_json(segment: &Segment) -> Value {
    let mut body = Map::new();
    let kind = match segment.activity {
        Activity::Idle => "idle",
        Activity::Move { .. } => "move",
        Activity::Grip { .. } => "grip",
        Activity::Jog => "jog",
        Activity::Wake => "wake",
        Activity::Rest => "rest",
    };
    body.insert("kind".to_owned(), json!(kind));
    body.insert("start".to_owned(), json!(rounded(segment.start, 6)));
    body.insert("end".to_owned(), json!(rounded(segment.end, 6)));
    body.insert("ending".to_owned(), json!(segment.ending.name()));
    let cmd = match segment.activity {
        Activity::Move { cmd, .. } | Activity::Grip { cmd, .. } => cmd,
        _ => None,
    };
    if let Some(cmd) = cmd {
        body.insert("session".to_owned(), json!(cmd.session));
        body.insert("id".to_owned(), json!(cmd.id));
    }
    match segment.activity {
        Activity::Move {
            speed: MoveSpeed::Joint(share),
            ..
        } => {
            body.insert("speed_percent".to_owned(), json!(rounded(share * 100.0, 6)));
        }
        Activity::Move {
            speed: MoveSpeed::Line(speed),
            ..
        } => {
            body.insert("line".to_owned(), json!(true));
            body.insert(
                "speed_mm_s".to_owned(),
                json!(speed.map(|v| rounded(v * 1e3, 6))),
            );
        }
        Activity::Grip { width, grasp, .. } => {
            body.insert("width_mm".to_owned(), json!(rounded(width, 3)));
            body.insert("grasp".to_owned(), json!(grasp));
        }
        _ => {}
    }
    Value::Object(body)
}

fn session_json(session: u64, change: &SessionChange) -> Value {
    match change {
        SessionChange::Opened { peer } => {
            json!({ "session": session, "what": "opened", "peer": peer.to_string() })
        }
        SessionChange::Hello {
            client,
            name,
            api_version,
            refused,
        } => json!({
            "session": session,
            "what": "hello",
            "client": client,
            "name": name,
            "api_version": api_version,
            "refused": refused,
        }),
        SessionChange::Closed { reason } => {
            json!({ "session": session, "what": "closed", "reason": reason })
        }
    }
}

#[cfg(test)]
mod tests {
    use horibot_api::{CommandRef, Phase, ReplyCode};
    use mcap::MessageStream;

    use super::*;
    use crate::arm::RECORD_SERVOS;

    fn reading(mode: Option<i32>, count: usize) -> Reading {
        let mut ids = [0; RECORD_SERVOS];
        let mut values = [[0; SERVO_FIELDS.len()]; RECORD_SERVOS];
        for k in 0..count {
            ids[k] = if k < 6 { k as u8 + 1 } else { 11 };
            for (n, value) in values[k].iter_mut().enumerate() {
                *value = (k * 100 + n) as i32;
            }
        }
        Reading {
            mode,
            count,
            ids,
            values,
        }
    }

    fn names() -> Vec<(u8, String)> {
        let mut names: Vec<(u8, String)> = (1..=6).map(|id| (id, format!("j{id}"))).collect();
        names.push((11, "gripper".to_owned()));
        names
    }

    fn temp_root(name: &str) -> PathBuf {
        let root = std::env::temp_dir().join(format!(
            "horibot-recorder-{name}-{}-{:?}",
            std::process::id(),
            thread::current().id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        root
    }

    /// 파일의 메시지: (토픽, 시각, JSON)
    fn messages(path: &Path) -> Vec<(String, u64, Value)> {
        let bytes = std::fs::read(path).unwrap();
        MessageStream::new(&bytes)
            .unwrap()
            .map(|message| {
                let message = message.unwrap();
                (
                    message.channel.topic.clone(),
                    message.log_time,
                    serde_json::from_slice(&message.data).unwrap(),
                )
            })
            .collect()
    }

    fn metadata(path: &Path) -> BTreeMap<String, BTreeMap<String, String>> {
        let bytes = std::fs::read(path).unwrap();
        let mut found = BTreeMap::new();
        for record in mcap::read::LinearReader::new(&bytes).unwrap() {
            if let mcap::records::Record::Metadata(metadata) = record.unwrap() {
                found.insert(metadata.name, metadata.metadata);
            }
        }
        found
    }

    fn one(name: &str, key: &str, value: &str) -> MetadataRecord {
        let mut values = BTreeMap::new();
        values.insert(key.to_owned(), value.to_owned());
        (name.to_owned(), values)
    }

    #[test]
    fn entries_become_json_messages_on_their_topics() {
        let root = temp_root("topics");
        let service = one("service", "host", "시험");
        let (records, recorder) = open(&root, &Local::now(), names(), vec![service]).unwrap();
        let folder = recorder.folder().to_path_buf();
        let stop = Arc::new(AtomicBool::new(false));
        let thread = recorder
            .spawn(vec![one("loop", "thread", "보통")], Arc::clone(&stop))
            .unwrap();
        let mut stats = LoopStats::default();
        stats.add(35, 400, 10_000);
        records.put(Entry::Tick(Tick {
            t: 1.234_567_8,
            log_ns: 5_000_000,
            stats,
            reading: reading(Some(1), 7),
        }));
        records.put(Entry::Tick(Tick {
            t: 2.0,
            log_ns: 6_000_000,
            stats,
            reading: reading(None, 0),
        }));
        let cmd = CommandRef { session: 3, id: 7 };
        records.put(Entry::Segment(Segment {
            activity: Activity::Move {
                cmd: Some(cmd),
                speed: MoveSpeed::Joint(0.25),
            },
            start: 1.0,
            end: 2.5,
            log_ns: 7_000_000,
            ending: Ending::Done,
        }));
        records.put(Entry::Segment(Segment {
            activity: Activity::Move {
                cmd: Some(cmd),
                speed: MoveSpeed::Line(Some(0.02)),
            },
            start: 3.0,
            end: 4.0,
            log_ns: 8_000_000,
            ending: Ending::Stopped,
        }));
        records.put(Entry::Received {
            log_ns: 9_000_000,
            session: 3,
            text: r#"{"id":7,"type":"wake"}"#.to_owned(),
        });
        records.put(Entry::Received {
            log_ns: 9_000_000,
            session: 3,
            text: "{틀린".to_owned(),
        });
        records.put(Entry::Replied {
            log_ns: 10_000_000,
            session: 3,
            id: 7,
            reply: Reply {
                code: ReplyCode::Ok,
                detail: None,
                result: None,
            },
        });
        records.put(Entry::Event {
            log_ns: 11_000_000,
            event: Event::PhaseChanged {
                phase: Phase::Ready,
                detail: None,
            },
        });
        records.put(Entry::Session {
            log_ns: 12_000_000,
            session: 3,
            change: SessionChange::Opened {
                peer: "127.0.0.1:5000".parse().unwrap(),
            },
        });
        records.put(Entry::Note {
            log_ns: 13_000_000,
            text: "일어나기: 길 1".to_owned(),
        });
        stop.store(true, Ordering::Relaxed);
        drop(records);
        let end = thread.join().unwrap();
        assert_eq!(end.error, None);
        assert_eq!((end.files, end.dropped), (1, 0));
        let path = folder.join("001.mcap");
        let found = messages(&path);
        let topics: Vec<&str> = found.iter().map(|(topic, _, _)| topic.as_str()).collect();
        assert_eq!(
            topics,
            [
                JOINTS, JOINTS, SEGMENTS, SEGMENTS, RECEIVED, RECEIVED, REPLIES, EVENTS, SESSIONS,
                NOTES
            ]
        );
        let (_, log_time, on) = &found[0];
        assert_eq!(*log_time, 5_000_000);
        assert_eq!(on["t"], json!(1.234_568));
        assert_eq!(on["mode"], json!(1));
        assert_eq!(
            (on["wake_us"].clone(), on["tick_us"].clone()),
            (json!(35), json!(400))
        );
        assert_eq!(
            on["names"],
            json!(["j1", "j2", "j3", "j4", "j5", "j6", "gripper"])
        );
        // 값마다 배열: 서보 k의 n번째 값은 k * 100 + n
        assert_eq!(on["position"], json!([1, 101, 201, 301, 401, 501, 601]));
        assert_eq!(on["target"], json!([9, 109, 209, 309, 409, 509, 609]));
        let off = &found[1].2;
        assert_eq!(off["mode"], Value::Null);
        assert_eq!(off["position"], json!([]));
        assert_eq!(
            found[2].2,
            json!({"kind": "move", "start": 1.0, "end": 2.5, "ending": "done", "session": 3, "id": 7,
                   "speed_percent": 25.0})
        );
        assert_eq!(found[3].2["line"], json!(true));
        assert_eq!(found[3].2["speed_mm_s"], json!(20.0));
        assert_eq!(found[4].2["message"]["type"], json!("wake"));
        assert_eq!(found[5].2["text"], json!("{틀린"));
        assert_eq!(found[6].2["reply"]["code"], json!("ok"));
        assert_eq!(found[7].2["kind"], json!("phase_changed"));
        assert_eq!(found[8].2["peer"], json!("127.0.0.1:5000"));
        assert_eq!(found[9].2["text"], json!("일어나기: 길 1"));
        let meta = metadata(&path);
        assert_eq!(meta["service"]["host"], "시험");
        assert_eq!(meta["loop"]["thread"], "보통");
        assert_eq!(meta["file"]["file"], "1");
        assert_eq!(meta["summary"]["ticks"], "2");
        assert_eq!(meta["summary"]["wake_max_us"], "35");
        assert_eq!(meta["summary"]["end"], "서비스가 끝났다");
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_full_queue_drops_and_counts_without_waiting() {
        let root = temp_root("full");
        let (records, recorder) = open(&root, &Local::now(), names(), Vec::new()).unwrap();
        // 기록 스레드를 띄우지 않으면 줄이 찬다
        for _ in 0..QUEUE + 5 {
            records.put(Entry::Note {
                log_ns: 0,
                text: String::new(),
            });
        }
        assert_eq!(records.dropped.load(Ordering::Relaxed), 5);
        let stop = Arc::new(AtomicBool::new(true));
        let end = recorder.spawn(Vec::new(), stop).unwrap().join().unwrap();
        assert_eq!(end.dropped, 5);
        assert_eq!(end.error, None);
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_full_file_continues_in_the_next() {
        let root = temp_root("rotate");
        let service = one("service", "host", "시험");
        let (_records, recorder) = open(&root, &Local::now(), names(), vec![service]).unwrap();
        let mut files = recorder.files;
        let folder = files.folder.clone();
        files
            .add_metadata(vec![one("loop", "thread", "보통")])
            .unwrap();
        let tick = |t: f64| {
            Entry::Tick(Tick {
                t,
                log_ns: (t * 1e9) as u64,
                stats: LoopStats {
                    ticks: 1,
                    ..LoopStats::default()
                },
                reading: reading(Some(0), 7),
            })
        };
        files.write(tick(0.0)).unwrap();
        // 파일이 다 찬 것으로 둔다: 다음 기록은 새 파일에 간다 (한 시간이 지났을 때와 같은 갈래)
        files
            .open
            .as_ref()
            .unwrap()
            .size
            .store(FILE_BYTES, Ordering::Relaxed);
        files.write(tick(0.01)).unwrap();
        files.write(tick(0.02)).unwrap();
        files.finish("끝").unwrap();
        assert_eq!(files.number, 2);
        let first = folder.join("001.mcap");
        let second = folder.join("002.mcap");
        assert_eq!(messages(&first).len(), 1);
        assert_eq!(messages(&second).len(), 2);
        let (meta1, meta2) = (metadata(&first), metadata(&second));
        assert_eq!(meta1["summary"]["end"], "다음 파일로 이어진다");
        assert_eq!(meta1["summary"]["ticks"], "1");
        assert_eq!(meta2["file"]["file"], "2");
        assert_eq!(
            meta2["service"]["host"], "시험",
            "파일마다 처음 메타데이터를 쓴다"
        );
        assert_eq!(meta2["loop"]["thread"], "보통");
        assert_eq!(meta2["summary"]["ticks"], "2");
        std::fs::remove_dir_all(&root).unwrap();
    }
}
