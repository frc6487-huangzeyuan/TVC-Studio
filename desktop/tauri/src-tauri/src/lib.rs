use std::{
    fs::File,
    io::{Read, Write},
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    process::{Child, Command, Stdio},
    sync::Mutex,
    thread,
    time::{Duration, Instant, UNIX_EPOCH},
};

#[cfg(target_os = "windows")]
use std::os::windows::process::CommandExt;

use tauri::{webview::NewWindowResponse, Manager, RunEvent, Url, WebviewUrl, WebviewWindowBuilder};

const STUDIO_PORT: u16 = 18768;
const CREATE_NO_WINDOW: u32 = 0x08000000;

#[cfg(target_os = "windows")]
#[link(name = "user32")]
unsafe extern "system" {
    fn MessageBoxW(owner: *mut std::ffi::c_void, text: *const u16, title: *const u16, kind: u32) -> i32;
}

fn startup_error(message: &str) {
    #[cfg(target_os = "windows")]
    {
        let text: Vec<u16> = message.encode_utf16().chain(Some(0)).collect();
        let title: Vec<u16> = "TVC Studio".encode_utf16().chain(Some(0)).collect();
        unsafe { MessageBoxW(std::ptr::null_mut(), text.as_ptr(), title.as_ptr(), 0x10); }
    }
    #[cfg(not(target_os = "windows"))]
    eprintln!("{message}");
}

struct BackendProcess(Mutex<Option<Child>>);

fn studio_request(method: &str, path: &str) -> std::io::Result<String> {
    let address = SocketAddr::from(([127, 0, 0, 1], STUDIO_PORT));
    let mut stream = TcpStream::connect_timeout(&address, Duration::from_secs(2))?;
    stream.set_read_timeout(Some(Duration::from_secs(3)))?;
    write!(stream, "{method} {path} HTTP/1.0\r\nHost: 127.0.0.1:{STUDIO_PORT}\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")?;
    let mut response = String::new();
    stream.read_to_string(&mut response)?;
    Ok(response)
}

fn studio_root() -> PathBuf {
    std::env::var_os("TVC_STUDIO_ROOT")
        .map(PathBuf::from)
        .or_else(|| {
            let exe = std::env::current_exe().ok()?;
            let root = exe.parent()?;
            root.join("app/server.py").is_file().then(|| root.to_owned())
        })
        .unwrap_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../.."))
}

fn studio_url() -> String {
    let index = studio_root().join("frontend/dist/index.html");
    match std::fs::metadata(index).and_then(|metadata| metadata.modified()) {
        Ok(modified) => {
            let build = modified
                .duration_since(UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or_default();
            format!("http://127.0.0.1:{STUDIO_PORT}/?build={build}")
        }
        Err(_) => format!("http://127.0.0.1:{STUDIO_PORT}/"),
    }
}

fn is_allowed_popup_url(url: &Url) -> bool {
    if url.as_str() == "about:blank" {
        return true;
    }
    let local_host = matches!(url.host_str(), Some("127.0.0.1") | Some("localhost"));
    url.scheme() == "http" && local_host && url.port() == Some(STUDIO_PORT)
}

fn start_backend() -> Result<Child, String> {
    let root = studio_root();
    let python = root.join(r"runtime\python\python.exe");
    if !python.is_file() {
        return Err(format!("找不到打包 Python：{}", python.display()));
    }

    std::fs::create_dir_all(root.join("reports")).map_err(|e| e.to_string())?;
    let log_path = root.join("reports/tauri-studio.log");
    let stdout = File::create(&log_path)
        .map_err(|error| format!("无法创建启动日志 {}：{error}", log_path.display()))?;
    let stderr = stdout
        .try_clone()
        .map_err(|error| format!("无法复制启动日志句柄：{error}"))?;

    let server_code = format!(
        "import uvicorn\nfrom app.server import app\nserver=uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port={STUDIO_PORT}, log_level='warning'))\napp.state.uvicorn_server=server\nserver.run()\n"
    );
    let mut command = Command::new(&python);
    command
        .arg("-c")
        .arg(server_code)
        .current_dir(&root)
        .env("PYTHONPATH", &root)
        .env("PYTHONUNBUFFERED", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::from(stdout))
        .stderr(Stdio::from(stderr));

    #[cfg(target_os = "windows")]
    command.creation_flags(CREATE_NO_WINDOW);

    command
        .spawn()
        .map_err(|error| format!("无法启动 TVC Studio 后端：{error}"))
}

fn wait_for_backend(timeout: Duration) -> Result<(), String> {
    let address = SocketAddr::from(([127, 0, 0, 1], STUDIO_PORT));
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if TcpStream::connect_timeout(&address, Duration::from_millis(500)).is_ok() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(300));
    }
    Err(format!(
        "TVC Studio 后端未在 {} 秒内监听 127.0.0.1:{STUDIO_PORT}",
        timeout.as_secs()
    ))
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    std::panic::set_hook(Box::new(|info| {
        let message = format!("Tauri 启动异常：{info}");
        let _ = std::fs::write(studio_root().join("reports/tauri-error.log"), &message);
        startup_error(&message);
    }));
    let app = tauri::Builder::default()
        .plugin(tauri_plugin_single_instance::init(|app, _args, _cwd| {
            if let Some(window) = app.get_webview_window("main") {
                let _ = window.unminimize();
                let _ = window.show();
                let _ = window.set_focus();
            }
        }))
        .setup(|app| {
            let address = SocketAddr::from(([127, 0, 0, 1], STUDIO_PORT));
            let backend = if TcpStream::connect_timeout(&address, Duration::from_millis(500)).is_ok() {
                let response = studio_request("GET", "/api/bootstrap").map_err(std::io::Error::other)?;
                if !response.starts_with("HTTP/1.1 200") || !response.contains("\"project\"") {
                    return Err(std::io::Error::other("端口 18768 已被其他程序占用").into());
                }
                None
            } else {
                Some(start_backend().map_err(std::io::Error::other)?)
            };
            app.manage(BackendProcess(Mutex::new(backend)));
            wait_for_backend(Duration::from_secs(60)).map_err(std::io::Error::other)?;

            WebviewWindowBuilder::new(
                app,
                "main",
                WebviewUrl::External(
                    studio_url().parse().expect("TVC Studio 地址应有效"),
                ),
            )
            .title("TVC Studio 0.1.2")
            .inner_size(1580.0, 1000.0)
            .min_inner_size(1100.0, 720.0)
            .devtools(true)
            .on_new_window(|url, _features| {
                if !is_allowed_popup_url(&url) {
                    NewWindowResponse::Deny
                } else {
                    NewWindowResponse::Allow
                }
            })
            .build()?;

            Ok(())
        })
        .build(tauri::generate_context!())
        .unwrap_or_else(|error| {
            startup_error(&format!("TVC Studio 启动失败：{error}"));
            std::process::exit(1);
        });

    app.run(|app_handle, event| {
        if matches!(event, RunEvent::Exit | RunEvent::ExitRequested { .. }) {
            if let Some(backend) = app_handle.try_state::<BackendProcess>() {
                if let Ok(mut process) = backend.0.lock() {
                    if process.is_some() {
                        // 后端会在录制或编译时拒绝关闭，避免窗口关闭时丢失任务。
                        let _ = studio_request("POST", "/api/shutdown");
                    }
                    *process = None;
                }
            }
        }
    });
}
