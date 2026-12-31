#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tauri::Manager;

#[cfg(windows)]
mod win_job {
    use std::ffi::c_void;
    use std::os::windows::io::AsRawHandle;
    use std::process::Child;

    type Handle = *mut c_void;
    type Bool = i32;

    const JOB_OBJECT_EXTENDED_LIMIT_INFORMATION_CLASS: i32 = 9;
    const JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE: u32 = 0x0000_2000;

    #[repr(C)]
    #[derive(Default)]
    struct IoCounters {
        read_operation_count: u64,
        write_operation_count: u64,
        other_operation_count: u64,
        read_transfer_count: u64,
        write_transfer_count: u64,
        other_transfer_count: u64,
    }

    #[repr(C)]
    #[derive(Default)]
    struct JobObjectBasicLimitInformation {
        per_process_user_time_limit: i64,
        per_job_user_time_limit: i64,
        limit_flags: u32,
        minimum_working_set_size: usize,
        maximum_working_set_size: usize,
        active_process_limit: u32,
        affinity: usize,
        priority_class: u32,
        scheduling_class: u32,
    }

    #[repr(C)]
    #[derive(Default)]
    struct JobObjectExtendedLimitInformation {
        basic_limit_information: JobObjectBasicLimitInformation,
        io_info: IoCounters,
        process_memory_limit: usize,
        job_memory_limit: usize,
        peak_process_memory_used: usize,
        peak_job_memory_used: usize,
    }

    extern "system" {
        fn CreateJobObjectW(security_attrs: *mut c_void, name: *const u16) -> Handle;
        fn SetInformationJobObject(
            job: Handle,
            info_class: i32,
            info: *const c_void,
            info_len: u32,
        ) -> Bool;
        fn AssignProcessToJobObject(job: Handle, process: Handle) -> Bool;
        fn CloseHandle(handle: Handle) -> Bool;
    }

    pub struct KillOnCloseJob(Handle);
    unsafe impl Send for KillOnCloseJob {}

    impl KillOnCloseJob {
        pub fn bind(child: &Child) -> Option<Self> {
            unsafe {
                let job = CreateJobObjectW(std::ptr::null_mut(), std::ptr::null());
                if job.is_null() {
                    return None;
                }
                let mut info = JobObjectExtendedLimitInformation::default();
                info.basic_limit_information.limit_flags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
                let ok_set = SetInformationJobObject(
                    job,
                    JOB_OBJECT_EXTENDED_LIMIT_INFORMATION_CLASS,
                    (&info as *const JobObjectExtendedLimitInformation).cast::<c_void>(),
                    std::mem::size_of::<JobObjectExtendedLimitInformation>() as u32,
                );
                if ok_set == 0 {
                    CloseHandle(job);
                    return None;
                }
                let proc_handle = child.as_raw_handle() as Handle;
                if AssignProcessToJobObject(job, proc_handle) == 0 {
                    CloseHandle(job);
                    return None;
                }
                Some(Self(job))
            }
        }
    }

    impl Drop for KillOnCloseJob {
        fn drop(&mut self) {
            if !self.0.is_null() {
                unsafe {
                    CloseHandle(self.0);
                }
            }
        }
    }
}

struct ManagedDaemon {
    child: Child,
    port: u16,
    shutdown_token: String,
    #[cfg(windows)]
    _job: Option<win_job::KillOnCloseJob>,
}

struct DaemonProcessHandle(Mutex<Option<ManagedDaemon>>);

fn gsd_exe_name() -> &'static str {
    if cfg!(windows) {
        "ar_fpv_gsd.exe"
    } else {
        "ar_fpv_gsd"
    }
}

fn generate_shutdown_token() -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    format!("wlgsd_{:x}_{:x}", std::process::id(), nanos)
}

fn locate_gsd_binary() -> Option<PathBuf> {
    if let Ok(explicit) = std::env::var("AR_FPV_GSD_BIN") {
        let p = PathBuf::from(explicit);
        if p.is_file() {
            return Some(p);
        }
    }

    let bin_name = gsd_exe_name();
    if let Ok(curr_exe) = std::env::current_exe() {
        if let Some(exe_dir) = curr_exe.parent() {
            // 1. Portable Windows/Linux subfolder (`<app_root>/bin/ar_fpv_gsd(.exe)`)
            let sub_bin = exe_dir.join("bin").join(bin_name);
            if sub_bin.is_file() {
                return Some(sub_bin);
            }
            // 2. Side-by-side Tauri externalBin (`/usr/bin/ar_fpv_gsd`, `Contents/MacOS/ar_fpv_gsd`)
            let sibling_bin = exe_dir.join(bin_name);
            if sibling_bin.is_file() {
                return Some(sibling_bin);
            }
        }
    }

    // 3. Developer workspace fallbacks
    let dev_candidates = [
        PathBuf::from("../../../build/groundstation/daemon").join(bin_name),
        PathBuf::from("../../build/groundstation/daemon").join(bin_name),
        PathBuf::from("./bin").join(bin_name),
        PathBuf::from(".").join(bin_name),
    ];
    for c in dev_candidates {
        if c.is_file() {
            return Some(c);
        }
    }
    None
}

fn configure_platform_command(cmd: &mut Command, gsd_bin: &Path) {
    #[cfg(target_os = "linux")]
    {
        let _ = gsd_bin;
        // Scrub AppImage-injected LD_LIBRARY_PATH segments so host NVIDIA/Mesa Vulkan ICDs load cleanly
        if let Ok(appdir) = std::env::var("APPDIR") {
            if let Ok(ld_path) = std::env::var("LD_LIBRARY_PATH") {
                let cleaned: Vec<&str> = ld_path
                    .split(':')
                    .filter(|seg| !seg.is_empty() && !seg.starts_with(&appdir))
                    .collect();
                cmd.env("LD_LIBRARY_PATH", cleaned.join(":"));
            }
        }
    }

    #[cfg(target_os = "macos")]
    {
        // Point Vulkan loader at bundled MoltenVK_icd.json inside Contents/Resources/vulkan/icd.d/
        if std::env::var_os("VK_ICD_FILENAMES").is_none() {
            if let Some(macos_dir) = gsd_bin.parent() {
                let bundled_icd = macos_dir
                    .join("../Resources/vulkan/icd.d/MoltenVK_icd.json");
                if bundled_icd.is_file() {
                    cmd.env("VK_ICD_FILENAMES", bundled_icd);
                }
            }
        }
    }

    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);

        // Prepend daemon `bin/` directory to PATH so co-located FFmpeg/runtime DLLs resolve
        if let Some(bin_dir) = gsd_bin.parent() {
            let existing_path = std::env::var_os("PATH").unwrap_or_default();
            let mut paths = vec![bin_dir.to_path_buf()];
            paths.extend(std::env::split_paths(&existing_path));
            if let Ok(joined) = std::env::join_paths(paths) {
                cmd.env("PATH", joined);
            }
        }

        // Route background daemon stdout/stderr to %LOCALAPPDATA%\WorldLockFPV\logs\gsd.log
        if let Ok(local_app) = std::env::var("LOCALAPPDATA") {
            let log_dir = PathBuf::from(local_app).join("WorldLockFPV").join("logs");
            let _ = std::fs::create_dir_all(&log_dir);
            if let Ok(log_file) = std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(log_dir.join("gsd.log"))
            {
                if let Ok(err_file) = log_file.try_clone() {
                    cmd.stdout(Stdio::from(log_file));
                    cmd.stderr(Stdio::from(err_file));
                    return;
                }
            }
        }
        cmd.stdout(Stdio::null());
        cmd.stderr(Stdio::null());
    }

    #[cfg(not(windows))]
    {
        cmd.stdout(Stdio::inherit());
        cmd.stderr(Stdio::inherit());
    }
}

fn probe_daemon_health(port: u16) -> bool {
    let addr = match format!("127.0.0.1:{port}").parse() {
        Ok(a) => a,
        Err(_) => return false,
    };
    let mut stream = match TcpStream::connect_timeout(&addr, Duration::from_millis(100)) {
        Ok(s) => s,
        Err(_) => return false,
    };
    let _ = stream.set_read_timeout(Some(Duration::from_millis(150)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(150)));
    let req = format!(
        "GET /api/v1/health HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n"
    );
    if stream.write_all(req.as_bytes()).is_err() {
        return false;
    }
    let mut resp = String::new();
    let _ = stream.read_to_string(&mut resp);
    resp.contains("200 OK") && resp.contains("ar_fpv_gsd")
}

fn request_graceful_shutdown(port: u16, token: &str) {
    let addr = match format!("127.0.0.1:{port}").parse() {
        Ok(a) => a,
        Err(_) => return,
    };
    if let Ok(mut stream) = TcpStream::connect_timeout(&addr, Duration::from_millis(150)) {
        let _ = stream.set_read_timeout(Some(Duration::from_millis(250)));
        let _ = stream.set_write_timeout(Some(Duration::from_millis(250)));
        let req = format!(
            "POST /api/v1/system/shutdown HTTP/1.1\r\n\
             Host: 127.0.0.1:{port}\r\n\
             X-WorldLock-Shutdown-Token: {token}\r\n\
             Content-Length: 2\r\n\
             Content-Type: application/json\r\n\
             Connection: close\r\n\r\n{{}}"
        );
        let _ = stream.write_all(req.as_bytes());
        let mut buf = [0u8; 256];
        let _ = stream.read(&mut buf);
    }
}

fn ensure_daemon_running(port: u16) -> Option<ManagedDaemon> {
    if probe_daemon_health(port) {
        return None;
    }
    let bin = locate_gsd_binary()?;
    let token = generate_shutdown_token();

    let mut cmd = Command::new(&bin);
    cmd.args(["--host", "127.0.0.1", "--port", &port.to_string()])
        .env("AR_FPV_GSD_SHUTDOWN_TOKEN", &token);
    configure_platform_command(&mut cmd, &bin);

    let mut child = cmd.spawn().ok()?;

    #[cfg(windows)]
    let job = win_job::KillOnCloseJob::bind(&child);

    // Wait up to 2.5 s for loopback HTTP readiness so the WebView never races daemon boot
    let deadline = Instant::now() + Duration::from_millis(2500);
    while Instant::now() < deadline {
        if probe_daemon_health(port) {
            break;
        }
        if let Ok(Some(_)) = child.try_wait() {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }

    Some(ManagedDaemon {
        child,
        port,
        shutdown_token: token,
        #[cfg(windows)]
        _job: job,
    })
}

fn shutdown_managed_daemon(mut managed: ManagedDaemon) {
    request_graceful_shutdown(managed.port, &managed.shutdown_token);
    let deadline = Instant::now() + Duration::from_millis(1500);
    while Instant::now() < deadline {
        if let Ok(Some(_)) = managed.child.try_wait() {
            return;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    let _ = managed.child.kill();
    let _ = managed.child.wait();
}

fn main() {
    let managed = ensure_daemon_running(8765);

    tauri::Builder::default()
        .manage(DaemonProcessHandle(Mutex::new(managed)))
        .on_window_event(|window, event| {
            if let tauri::WindowEvent::Destroyed = event {
                let proc_opt = {
                    let state = window.state::<DaemonProcessHandle>();
                    let taken = match state.0.lock() {
                        Ok(mut guard) => guard.take(),
                        Err(_) => None,
                    };
                    taken
                };
                if let Some(proc) = proc_opt {
                    shutdown_managed_daemon(proc);
                }
            }
        })
        .run(tauri::generate_context!())
        .expect("error while running WorldLock Groundstation Tauri shell");
}
