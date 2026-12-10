//! End-to-end tests of the `ahand` binary against simulated servos.

use assert_cmd::Command;
use predicates::str::contains;

fn ahand() -> Command {
    let mut c = Command::cargo_bin("ahand").unwrap();
    c.env_remove("AHAND_PORT").env_remove("AHAND_CONFIG");
    c
}

#[test]
fn lists_gestures() {
    ahand()
        .arg("gestures")
        .assert()
        .success()
        .stdout(contains("victory"))
        .stdout(contains("nonono"));
}

#[test]
fn scans_simulated_hand() {
    ahand()
        .args(["--sim", "scan"])
        .assert()
        .success()
        .stdout(contains("8 servo(s): [1, 2, 3, 4, 5, 6, 7, 8]"));
}

#[test]
fn plays_pose_and_reads_back() {
    ahand().args(["--sim", "pose", "open"]).assert().success();
    ahand()
        .args(["--sim", "goto", "3", "--", "-20"])
        .assert()
        .success()
        .stdout(contains("-19.9 deg"));
}

#[test]
fn info_reports_readings() {
    ahand()
        .args(["--sim", "info", "1"])
        .assert()
        .success()
        .stdout(contains("5.0 V"));
}

#[test]
fn unknown_gesture_fails_cleanly() {
    ahand()
        .args(["--sim", "pose", "wave"])
        .assert()
        .failure()
        .stderr(contains("unknown gesture"));
}

#[test]
fn missing_port_is_explained() {
    ahand()
        .args(["ping", "1"])
        .assert()
        .failure()
        .stderr(contains("--port"));
}

#[test]
fn config_init_both_and_check() {
    let dir = std::env::temp_dir().join(format!("ahand-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("both.toml");
    let _ = std::fs::remove_file(&file);
    ahand()
        .args(["config", "init", "both", "-o"])
        .arg(&file)
        .assert()
        .success();
    ahand()
        .args(["config", "check"])
        .arg(&file)
        .assert()
        .success()
        .stdout(contains("side = \"left\""));
    ahand()
        .arg("--sim")
        .arg("-c")
        .arg(&file)
        .args(["--side", "left", "scan", "--to", "30"])
        .assert()
        .success()
        .stdout(contains("16 servo(s)"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn calibrate_writes_config() {
    let dir = std::env::temp_dir().join(format!("ahand-cal-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("hand.toml");
    ahand()
        .args(["--sim", "calibrate", "--no-wait", "-o"])
        .arg(&file)
        .assert()
        .success()
        .stdout(contains("saved"));
    assert!(std::fs::read_to_string(&file)
        .unwrap()
        .contains("middle_deg"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn reads_sts_hand_with_sync_read() {
    ahand()
        .args(["--sim", "--model", "STS3215", "read"])
        .assert()
        .success()
        .stdout(contains("servo   8:"));
}

#[test]
fn set_middle_needs_sts() {
    ahand()
        .args(["--sim", "--model", "STS3215", "set-middle", "2"])
        .assert()
        .success()
        .stdout(contains("now reads 0.0 deg"));
    ahand()
        .args(["--sim", "set-middle", "2"])
        .assert()
        .failure()
        .stderr(contains("cannot store a middle offset"));
}

#[test]
fn ping_shows_raw_bytes() {
    ahand()
        .args(["--sim", "ping", "1"])
        .assert()
        .success()
        .stdout(contains("sent:     ff ff 01 02 01 fb"))
        .stdout(contains("answered, status 0x00"));
}

#[test]
fn ping_of_missing_servo_fails_and_says_silent() {
    ahand()
        .args(["--sim", "ping", "40"])
        .assert()
        .failure()
        .stdout(contains("silent"));
}

#[test]
fn sniff_dumps_reply() {
    ahand()
        .args(["--sim", "sniff", "--id", "2"])
        .assert()
        .success()
        .stdout(contains("received: ff ff 02 02 00 fb (6 bytes)"));
}

#[test]
fn scan_reports_silent_count() {
    ahand()
        .args(["--sim", "scan", "--to", "10"])
        .assert()
        .success()
        .stdout(contains("8 servo(s): [1, 2, 3, 4, 5, 6, 7, 8] (3 silent)"));
}

#[test]
fn replay_demo_dry_run_reports() {
    ahand()
        .args(["replay", "demo", "--dry-run"])
        .assert()
        .success()
        .stdout(contains("calibration: stored with the session"))
        .stdout(contains("frames sent"))
        .stdout(contains("end: finished"));
}

#[test]
fn imu_demo_session_replays_and_writes_ticks() {
    let dir = std::env::temp_dir().join(format!("ahand-imu-{}", std::process::id()));
    let session = dir.join("session");
    ahand().arg("imu-demo").arg(&session).assert().success();
    for f in ["wrist.csv", "index.csv", "thumb.csv", "session.json"] {
        assert!(session.join(f).exists(), "{f}");
    }
    let csv = dir.join("ticks.csv");
    ahand()
        .arg("replay")
        .arg(&session)
        .args(["--dry-run", "--no-spread", "--csv"])
        .arg(&csv)
        .assert()
        .success()
        .stdout(contains("check against the collector's angles, index"))
        .stdout(contains("end: finished"));
    let ticks = std::fs::read_to_string(&csv).unwrap();
    assert!(ticks.starts_with("t,phase,sent,index_curl,index_spread"));
    assert!(ticks.lines().count() > 500);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn replay_runs_on_the_simulated_hand() {
    ahand()
        .args([
            "--sim",
            "replay",
            "demo",
            "--no-wait",
            "--hold-unsensed",
            "20",
        ])
        .assert()
        .success()
        .stdout(contains("end: finished"));
}

#[test]
fn replay_on_real_servos_is_refused_for_now() {
    ahand()
        .args(["replay", "demo"])
        .assert()
        .failure()
        .stderr(contains("SERVO-SETUP"));
}

#[test]
fn replay_of_a_missing_session_fails_cleanly() {
    ahand()
        .args(["replay", "no-such-session-folder", "--dry-run"])
        .assert()
        .failure()
        .stderr(contains("reading session"));
}
