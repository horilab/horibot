//! 실행 파일에 빌드한 커밋을 넣는다: 로봇 정보(`info`)의 로봇 모듈 판에 싣고, 응용의 판 기록에 남는다 (0046의 9).
//! 컨트롤러의 build.rs와 같은 값이다. git 폴더는 `git rev-parse`로 찾는다 (따로 된 작업 폴더에서는 `.git`이 파일이다).

use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let output = Command::new("git").args(args).output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

fn main() {
    let commit = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "unknown".to_owned());
    // git status가 색인 파일을 고쳐 쓰지 않게 한다. 고쳐 쓰면 아래 감시 때문에 빌드마다 다시 돈다.
    let uncommitted = match git(&["--no-optional-locks", "status", "--porcelain"]) {
        Some(status) if status.is_empty() => "false",
        Some(_) => "true",
        None => "unknown",
    };
    println!("cargo:rustc-env=HORIBOT_COMMIT={commit}");
    println!("cargo:rustc-env=HORIBOT_UNCOMMITTED={uncommitted}");
    // 이 크레이트의 코드, 커밋, 색인이 바뀌면 다시 읽는다.
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src");
    for (what, file) in [("--git-dir", "logs/HEAD"), ("--git-dir", "index")] {
        if let Some(dir) = git(&["rev-parse", what]) {
            println!("cargo:rerun-if-changed={dir}/{file}");
        }
    }
}
