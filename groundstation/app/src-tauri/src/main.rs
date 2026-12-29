#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::net::TcpStream;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::Duration;
use tauri::Manager;

struct DaemonProcessHandle(Mutex<Option<Child>>);

fn locate_gsd_binary() -> Option<PathBuf> {
    if let Ok(explicit) = std::env::var("AR_FPV_GSD_BIN") {
        let p = PathBuf::from(explicit);
        if p.exists() {
            return Some(p);
        }
    }
    let candidates = [
        PathBuf::from("../../../build/groundstation/daemon/ar_fpv_gsd"),
        PathBuf::from("../../build/groundstation/daemon/ar_fpv_gsd"),
        PathBuf::from("./ar_fpv_gsd"),
    ];
    for c in candidates {
        if c.exists() {
            return Some(c);
        }
    }
    None
}

fn ensure_daemon_running(port: u16) -> Option<Child> {
    if TcpStream::connect_timeout(
        &format!("127.0.0.1:{port}").parse().unwrap(),
        Duration::from_millis(120),
    )
    .is_ok()
    {
        return None;
    }
    let bin = locate_gsd_binary()?;
    Command::new(bin)
        .args(["--host", "127.0.0.1", "--port", &port.to_string()])
        .stdout(Stdio::inherit())
        .stderr(Stdio::inherit())
        .spawn()
        .ok()
}

fn main() {
    let child = ensure_daemon_running(8765);

    tauri::Builder::default()
        .manage(DaemonProcessHandle(Mutex::new(child)))
        .on_window_event(|window, event| {
            if let tauri::WindowEvent::Destroyed = event {
                let state = window.state::<DaemonProcessHandle>();
                if let Ok(mut guard) = state.0.lock() {
                    if let Some(mut proc) = guard.take() {
                        let _ = proc.kill();
                        let _ = proc.wait();
                    }
                }
            }
        })
        .run(tauri::generate_context!())
        .expect("error while running WorldLock Groundstation Tauri shell");
}
