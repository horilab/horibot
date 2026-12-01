//! HTTPS (docs/decisions/0048-pendant-screen.md의 7, 9, 0047의 10): 펜던트 화면과 API(wss)를 TLS로도 낸다. 폰의
//! 브라우저는 화면 켜 두기를 HTTPS에서만 준다 (0048의 2).
//!
//! - 인증서는 열쇠와 인증서 사슬을 묶은 PEM 파일 하나다 ([`load`]). 컨트롤러 파이에서는 NAS에서 받아 온
//!   `/var/lib/horilab/tls/home.pem`이다 (`pi/controller/horilab-tls.service`, NAS 쪽은 `tools/nas/tls-renew.sh`).
//! - 받아 오기를 기다려 뜨지 않는다: 망이 늦게 잡히면 컨트롤러(게임패드도)가 그만큼 늦게 뜬다. 대신 파일을
//!   [`RELOAD_EVERY`]마다 보고, 바뀌었으면 다시 읽어 새 연결부터 쓴다 ([`watch_file`]). 그래서 켤 때 받아 온 새
//!   인증서도, 오래 켜 둔 동안 받아 온 것도 30초 안에 쓴다. 아직 없거나 읽지 못하면 HTTPS 연결은 받자마자 닫고 살필
//!   것에 올린다: 팔과 집 랜의 API(5700)는 인증서에 기대지 않는다.
//! - 받는 쪽은 axum이 쓰는 hyper 위에 직접 짰다 ([`serve`], 0047의 10): TLS 악수는 연결마다 따로 돌리고
//!   [`HANDSHAKE`] 안에 끝나지 않으면 끊는다 (느린 손님 하나가 다른 연결을 막지 않게). ALPN은 http/1.1만 둔다
//!   (웹소켓을 HTTP/1.1로 연다). 연결마다 상대 주소와 TLS로 왔다는 것을 요청에 붙인다 ([`Peer`]): 출처 검사가 쓴다.
//! - 암호는 aws-lc-rs다. 공급자는 rustls의 기본을 고르지 않고 직접 넘긴다 (워크스페이스의 bench가 ring도 켠다).
//! - 살필 것: 읽은 인증서의 기간을 알린다 ([`Standing`]). 글은 [`crate::upkeep`]이 짓는다.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, SystemTime};

use axum::Router;
use axum::extract::ConnectInfo;
use chrono::NaiveDate;
use hyper::body::Incoming;
use hyper_util::rt::TokioIo;
use hyper_util::service::TowerToHyperService;
use rustls::ServerConfig;
use rustls::pki_types::pem::PemObject;
use rustls::pki_types::{CertificateDer, PrivateKeyDer};
use tokio::net::TcpListener;
use tokio::sync::watch;
use tokio_rustls::TlsAcceptor;
use tower::ServiceExt;

use crate::server::{Peer, log};

/// TLS 악수를 기다리는 상한
pub const HANDSHAKE: Duration = Duration::from_secs(10);
/// 인증서 파일이 바뀌었는지 보는 간격
pub const RELOAD_EVERY: Duration = Duration::from_secs(30);
/// 연결을 받지 못했을 때(파일 수 한도 등) 다시 받기 전에 쉬는 시간
const ACCEPT_BACKOFF: Duration = Duration::from_millis(100);

/// HTTPS의 모양 (살필 것, 0048의 6).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum Standing {
    /// 열지 않는다 (`serve --tls`가 없다: PC 시뮬레이션)
    #[default]
    Off,
    /// 열지 못했다: 까닭
    Failed(String),
    /// 연다: 인증서의 기간 [유닉스 ms]
    Serving {
        not_before_ms: u64,
        not_after_ms: u64,
    },
}

/// 서비스에 넘기는 HTTPS (`serve --https --tls`).
#[derive(Debug, Default)]
pub enum Setup {
    /// 열지 않는다
    #[default]
    Off,
    /// 주소를 열지 못했다: 까닭 (살필 것에 올리고 HTTPS 없이 뜬다)
    Failed(String),
    /// 연다: 묶은 소켓과 인증서 파일 (API 스레드가 읽고 지켜본다)
    Serving {
        listener: std::net::TcpListener,
        path: PathBuf,
    },
}

/// 지금 쓰는 TLS 설정 (아직 읽은 인증서가 없으면 없다). [`watch_file`]이 바꾸고 [`serve`]가 연결마다 읽는다.
pub type Current = watch::Receiver<Option<Arc<ServerConfig>>>;

/// 읽은 인증서.
#[derive(Debug)]
pub struct Certificate {
    pub config: Arc<ServerConfig>,
    /// 인증서의 기간: 처음 [유닉스 ms]
    pub not_before_ms: u64,
    /// 인증서의 기간: 끝 [유닉스 ms]
    pub not_after_ms: u64,
}

impl Certificate {
    /// 살필 것에 넘기는 모양.
    pub fn standing(&self) -> Standing {
        Standing::Serving {
            not_before_ms: self.not_before_ms,
            not_after_ms: self.not_after_ms,
        }
    }
}

/// 열쇠와 인증서 사슬을 묶은 PEM 파일을 읽는다. 사슬의 첫 인증서가 이 컴퓨터의 것이어야 하고, 열쇠가 그와 맞아야
/// 한다 (rustls가 본다).
pub fn load(path: &Path) -> Result<Certificate, String> {
    let pem = fs::read(path).map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
    let chain = CertificateDer::pem_slice_iter(&pem)
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| format!("인증서를 읽지 못했다: {e}"))?;
    let leaf = chain.first().ok_or("파일에 인증서가 없다")?;
    let (not_before_ms, not_after_ms) = validity(leaf).ok_or("인증서의 기간을 읽지 못했다")?;
    let key =
        PrivateKeyDer::from_pem_slice(&pem).map_err(|e| format!("열쇠를 읽지 못했다: {e}"))?;
    let provider = Arc::new(rustls::crypto::aws_lc_rs::default_provider());
    let mut config = ServerConfig::builder_with_provider(provider)
        .with_safe_default_protocol_versions()
        .map_err(|e| format!("TLS 설정을 만들지 못했다: {e}"))?
        .with_no_client_auth()
        .with_single_cert(chain, key)
        .map_err(|e| format!("열쇠와 인증서를 쓸 수 없다: {e}"))?;
    config.alpn_protocols = vec![b"http/1.1".to_vec()];
    Ok(Certificate {
        config: Arc::new(config),
        not_before_ms,
        not_after_ms,
    })
}

/// DER 한 칸: (태그, 값, 나머지).
fn der(input: &[u8]) -> Option<(u8, &[u8], &[u8])> {
    let (&tag, rest) = input.split_first()?;
    let (&first, rest) = rest.split_first()?;
    let (length, rest) = if first < 0x80 {
        (usize::from(first), rest)
    } else {
        let count = usize::from(first & 0x7f);
        if count == 0 || count > 4 || rest.len() < count {
            return None;
        }
        let (bytes, rest) = rest.split_at(count);
        (
            bytes
                .iter()
                .fold(0usize, |acc, &b| (acc << 8) | usize::from(b)),
            rest,
        )
    };
    if rest.len() < length {
        return None;
    }
    let (value, rest) = rest.split_at(length);
    Some((tag, value, rest))
}

/// 인증서(DER)의 기간: notBefore와 notAfter [유닉스 ms] (RFC 5280의 4.1).
fn validity(certificate: &[u8]) -> Option<(u64, u64)> {
    let (0x30, certificate, _) = der(certificate)? else {
        return None;
    };
    let (0x30, tbs, _) = der(certificate)? else {
        return None;
    };
    let mut rest = tbs;
    // version([0])은 없을 수도 있다
    if rest.first() == Some(&0xa0) {
        rest = der(rest)?.2;
    }
    // serialNumber, signature, issuer
    for _ in 0..3 {
        rest = der(rest)?.2;
    }
    let (0x30, validity, _) = der(rest)? else {
        return None;
    };
    let (before_tag, before, rest) = der(validity)?;
    let (after_tag, after, _) = der(rest)?;
    Some((time_ms(before_tag, before)?, time_ms(after_tag, after)?))
}

/// UTCTime(`YYMMDDHHMMSSZ`, 50 ~ 99는 19xx년)과 GeneralizedTime(`YYYYMMDDHHMMSSZ`) [유닉스 ms].
fn time_ms(tag: u8, value: &[u8]) -> Option<u64> {
    let text = std::str::from_utf8(value).ok()?.strip_suffix('Z')?;
    let (year, rest) = match tag {
        0x17 => {
            let short: i32 = text.get(..2)?.parse().ok()?;
            (
                if short >= 50 {
                    1900 + short
                } else {
                    2000 + short
                },
                text.get(2..)?,
            )
        }
        0x18 => (text.get(..4)?.parse().ok()?, text.get(4..)?),
        _ => return None,
    };
    if rest.len() != 10 || !rest.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let two = |at: usize| rest.get(at..at + 2)?.parse::<u32>().ok();
    let time =
        NaiveDate::from_ymd_opt(year, two(0)?, two(2)?)?.and_hms_opt(two(4)?, two(6)?, two(8)?)?;
    u64::try_from(time.and_utc().timestamp_millis()).ok()
}

/// `done`이 설 때까지 (보내는 쪽이 사라져도 선 것으로 본다).
async fn stopped(done: &mut watch::Receiver<bool>) {
    let _ = done.wait_for(|done| *done).await;
}

/// 파일의 바뀐 때와 크기 (없으면 없다).
fn stamp(path: &Path) -> Option<(SystemTime, u64)> {
    let meta = fs::metadata(path).ok()?;
    Some((meta.modified().ok()?, meta.len()))
}

/// 인증서 파일을 지켜본다: 처음 불렸을 때 기다리지 않고 한 번 읽고, 그 뒤로는 `every`마다 파일의 바뀐 때와 크기를
/// 보고 달라졌으면 다시 읽는다. 읽으면 `current`를 바꾸고 `report`로 기간을 알린다. 읽지 못하면 쓰던 것을 그대로
/// 쓰고, 쓰던 것이 없을 때만 까닭을 알린다 (같은 까닭은 한 번만 남긴다). `done`이 서면 돌아온다.
///
/// 첫 읽기를 타이머 앞에 둔다: tokio의 interval은 첫 박자도 실행기의 시계가 한 번 돈 뒤에 올 수 있어서, 뜨자마자 온
/// 연결이 인증서 없이 받혀 닫혔다 (2026-12-01 시험이 세 번에 한 번 걸렸다).
pub async fn watch_file(
    path: PathBuf,
    every: Duration,
    current: watch::Sender<Option<Arc<ServerConfig>>>,
    report: impl Fn(Standing),
    mut done: watch::Receiver<bool>,
) {
    let mut seen = None;
    let mut last_error = None;
    let mut first = true;
    loop {
        if !first {
            tokio::select! {
                () = tokio::time::sleep(every) => {}
                () = stopped(&mut done) => return,
            }
        }
        first = false;
        let now = stamp(&path);
        if now.is_some() && now == seen {
            continue;
        }
        seen = now;
        match load(&path) {
            Ok(certificate) => {
                let until = chrono::DateTime::from_timestamp_millis(
                    i64::try_from(certificate.not_after_ms).unwrap_or(i64::MAX),
                )
                .map_or_else(|| "?".to_owned(), |t| t.format("%Y-%m-%d").to_string());
                log(&format!("HTTPS: 인증서를 읽었다 ({until}까지)"));
                report(certificate.standing());
                current.send_replace(Some(certificate.config));
                last_error = None;
            }
            Err(why) => {
                if last_error.as_ref() != Some(&why) {
                    log(&format!("HTTPS: {why}"));
                    if current.borrow().is_none() {
                        report(Standing::Failed(why.clone()));
                    }
                    last_error = Some(why);
                }
            }
        }
    }
}

/// HTTPS로 받는다: 연결마다 그때의 인증서로 맺는다 (아직 없으면 바로 닫는다). `done`이 서면 새 연결을 받지 않고,
/// 열린 연결은 하던 요청을 마친 뒤 닫게 하고 돌아온다 (남은 연결 작업은 실행기가 닫힐 때 같이 끝난다).
pub async fn serve(
    listener: TcpListener,
    current: Current,
    app: Router,
    mut done: watch::Receiver<bool>,
) {
    loop {
        let (tcp, address) = tokio::select! {
            accepted = listener.accept() => match accepted {
                Ok(pair) => pair,
                Err(error) => {
                    log(&format!("HTTPS: 연결을 받지 못했다: {error}"));
                    tokio::time::sleep(ACCEPT_BACKOFF).await;
                    continue;
                }
            },
            () = stopped(&mut done) => break,
        };
        let Some(config) = current.borrow().clone() else {
            continue;
        };
        let acceptor = TlsAcceptor::from(config);
        let peer = Peer {
            address,
            secure: true,
        };
        let app = app.clone();
        let mut done = done.clone();
        tokio::spawn(async move {
            let stream = match tokio::time::timeout(HANDSHAKE, acceptor.accept(tcp)).await {
                Ok(Ok(stream)) => stream,
                Ok(Err(error)) => {
                    // 브라우저가 인증서를 받지 않으면 여기로 온다 (폰이 화면을 열지 못할 때 본다). 열다 만 연결(미리
                    // 열어 둔 연결 등)은 TLS 오류가 아니라 남기지 않는다
                    if let Some(tls) = error
                        .get_ref()
                        .and_then(|e| e.downcast_ref::<rustls::Error>())
                    {
                        log(&format!(
                            "HTTPS: {} 연결을 맺지 못했다: {tls}",
                            peer.address
                        ));
                    }
                    return;
                }
                Err(_) => return,
            };
            let service = TowerToHyperService::new(tower::service_fn(
                move |mut request: hyper::Request<Incoming>| {
                    request.extensions_mut().insert(ConnectInfo(peer));
                    app.clone().oneshot(request.map(axum::body::Body::new))
                },
            ));
            let connection = hyper::server::conn::http1::Builder::new()
                .serve_connection(TokioIo::new(stream), service)
                .with_upgrades();
            let mut connection = std::pin::pin!(connection);
            tokio::select! {
                _ = connection.as_mut() => {}
                () = stopped(&mut done) => {
                    connection.as_mut().graceful_shutdown();
                    let _ = connection.as_mut().await;
                }
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use rcgen::{CertificateParams, KeyPair, date_time_ymd};

    use super::*;

    /// 시험 인증서와 열쇠의 PEM (기간을 준다).
    fn pem(names: &[&str], from: (i32, u8, u8), to: (i32, u8, u8)) -> (String, String) {
        let mut params =
            CertificateParams::new(names.iter().map(|n| (*n).to_owned()).collect::<Vec<_>>())
                .unwrap();
        params.not_before = date_time_ymd(from.0, from.1, from.2);
        params.not_after = date_time_ymd(to.0, to.1, to.2);
        let key = KeyPair::generate().unwrap();
        let cert = params.self_signed(&key).unwrap();
        (cert.pem(), key.serialize_pem())
    }

    fn ms(y: i32, m: u32, d: u32) -> u64 {
        u64::try_from(
            NaiveDate::from_ymd_opt(y, m, d)
                .unwrap()
                .and_hms_opt(0, 0, 0)
                .unwrap()
                .and_utc()
                .timestamp_millis(),
        )
        .unwrap()
    }

    fn temp(name: &str, text: &str) -> std::path::PathBuf {
        let path = std::env::temp_dir().join(format!(
            "horibot-tls-{name}-{}-{:?}.pem",
            std::process::id(),
            std::thread::current().id()
        ));
        fs::write(&path, text).unwrap();
        path
    }

    #[test]
    fn reads_the_key_and_chain_from_one_file_with_its_dates() {
        // lego의 .pem처럼 인증서 사슬 뒤에 열쇠가 온다. 2050년부터는 GeneralizedTime이다
        for (to, label) in [((2027, 3, 1), "utc"), ((2051, 6, 30), "generalized")] {
            let (cert, key) = pem(&["hori1.home.example.test"], (2026, 12, 1), to);
            let path = temp(label, &format!("{cert}{key}"));
            let loaded = load(&path).unwrap();
            assert_eq!(loaded.not_before_ms, ms(2026, 12, 1));
            assert_eq!(
                loaded.not_after_ms,
                ms(to.0, u32::from(to.1), u32::from(to.2))
            );
            assert_eq!(loaded.config.alpn_protocols, vec![b"http/1.1".to_vec()]);
            assert_eq!(
                loaded.standing(),
                Standing::Serving {
                    not_before_ms: ms(2026, 12, 1),
                    not_after_ms: ms(to.0, u32::from(to.1), u32::from(to.2)),
                }
            );
            fs::remove_file(path).unwrap();
        }
    }

    #[test]
    fn a_key_that_does_not_match_or_a_missing_part_is_refused() {
        let (cert, _) = pem(&["a.example.test"], (2026, 1, 1), (2027, 1, 1));
        let (_, other_key) = pem(&["a.example.test"], (2026, 1, 1), (2027, 1, 1));
        let cases = [
            ("mismatch", format!("{cert}{other_key}"), "쓸 수 없다"),
            ("no-key", cert.clone(), "열쇠"),
            ("no-cert", other_key.clone(), "인증서가 없다"),
        ];
        for (label, text, expected) in cases {
            let path = temp(label, &text);
            let error = load(&path).unwrap_err();
            assert!(error.contains(expected), "{label}: {error}");
            fs::remove_file(path).unwrap();
        }
        let missing = std::env::temp_dir().join("horibot-tls-no-such-file.pem");
        assert!(load(&missing).unwrap_err().contains("읽지 못했다"));
    }

    #[test]
    fn a_new_file_is_read_again_and_a_broken_one_keeps_the_old() {
        let path = std::env::temp_dir().join(format!(
            "horibot-tls-watch-{}-{:?}.pem",
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_file(&path);
        let reports = Arc::new(std::sync::Mutex::new(Vec::new()));
        let seen = Arc::clone(&reports);
        let (current_tx, current) = watch::channel(None);
        let (done_tx, done) = watch::channel(false);
        let every = Duration::from_millis(20);
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let last = || reports.lock().unwrap().last().cloned();
        let count = || reports.lock().unwrap().len();
        runtime.block_on(async {
            let watcher = tokio::spawn(watch_file(
                path.clone(),
                every,
                current_tx,
                move |standing| seen.lock().unwrap().push(standing),
                done,
            ));
            let settle = || tokio::time::sleep(every * 5);
            // 아직 없다 (켤 때 받아 오는 중): 까닭을 한 번 알리고 연결은 맺지 않는다
            settle().await;
            assert!(current.borrow().is_none());
            assert_eq!(count(), 1);
            assert!(matches!(last(), Some(Standing::Failed(_))), "{:?}", last());
            // 생기면 읽는다
            let (cert, key) = pem(&["localhost"], (2026, 12, 1), (2027, 3, 1));
            fs::write(&path, format!("{cert}{key}")).unwrap();
            settle().await;
            assert!(current.borrow().is_some());
            let first = Standing::Serving {
                not_before_ms: ms(2026, 12, 1),
                not_after_ms: ms(2027, 3, 1),
            };
            assert_eq!(last(), Some(first));
            // 바뀌면 다시 읽는다 (NAS에서 새로 받아 왔다)
            let (cert, key) = pem(&["localhost"], (2027, 2, 1), (2027, 5, 2));
            fs::write(&path, format!("{cert}{key}\n")).unwrap();
            settle().await;
            let second = Standing::Serving {
                not_before_ms: ms(2027, 2, 1),
                not_after_ms: ms(2027, 5, 2),
            };
            assert_eq!(last(), Some(second.clone()));
            // 깨진 파일은 쓰던 것을 그대로 쓴다 (쓰던 것이 있어 살필 것에도 올리지 않는다)
            let before = count();
            fs::write(&path, "깨진 파일").unwrap();
            settle().await;
            assert!(current.borrow().is_some());
            assert_eq!(count(), before);
            assert_eq!(last(), Some(second));
            done_tx.send_replace(true);
            tokio::time::timeout(Duration::from_secs(2), watcher)
                .await
                .unwrap()
                .unwrap();
        });
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn broken_der_gives_no_dates() {
        assert_eq!(validity(&[]), None);
        assert_eq!(validity(&[0x30, 0x05, 0x30]), None);
        assert_eq!(time_ms(0x17, b"2701010000Z"), None, "UTCTime은 12자리");
        assert_eq!(time_ms(0x17, b"270101000000Z"), Some(ms(2027, 1, 1)));
        assert_eq!(time_ms(0x17, b"990101000000Z"), Some(ms(1999, 1, 1)));
        assert_eq!(time_ms(0x18, b"20510101000000Z"), Some(ms(2051, 1, 1)));
        assert_eq!(time_ms(0x18, b"20511301000000Z"), None, "13월");
        assert_eq!(time_ms(0x04, b"20510101000000Z"), None, "모르는 태그");
    }
}
