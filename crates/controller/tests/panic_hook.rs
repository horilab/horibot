//! 죽을 때(패닉) 남기는 것 (docs/decisions/0026-pi-runtime-deploy-records.md의 3): 서비스가 죽으면 로그(표준 오류,
//! 컨트롤러 파이는 journald)에 소스 파일과 줄, 줄 번호가 있는 역추적이 남는다. 패닉 훅은 프로세스 하나에 하나라
//! 이 시험은 따로 된 시험 실행 파일이다.

use std::sync::{Arc, Mutex};
use std::thread;

use horibot_controller::system;

#[test]
fn a_panic_leaves_its_file_line_and_a_backtrace_with_lines() {
    let seen = Arc::new(Mutex::new(String::new()));
    let sink = Arc::clone(&seen);
    system::install_panic_hook_with(move |text| sink.lock().unwrap().push_str(text));
    let line = line!() + 3;
    let died = thread::Builder::new()
        .name("runloop".to_owned())
        .spawn(|| panic!("시험으로 죽는다: {}", 42))
        .unwrap()
        .join();
    assert!(died.is_err());
    let text = seen.lock().unwrap().clone();
    // 로그에 남는 모양 (`-- --nocapture`로 본다)
    println!("{text}");
    // 죽은 스레드와 자리, 글
    assert!(text.contains("죽었다 (패닉): 스레드 'runloop'"), "{text}");
    assert!(text.contains(&format!("panic_hook.rs:{line}:")), "{text}");
    assert!(text.contains("시험으로 죽는다: 42"), "{text}");
    // 환경 변수 없이도 역추적이 남고, 그 안에도 이 시험의 소스 줄이 있다 (자리 줄 말고 하나 더)
    let (_, backtrace) = text.split_once("역추적:\n").expect("역추적이 있어야 한다");
    assert!(backtrace.contains("panic_hook.rs:"), "{backtrace}");
}
