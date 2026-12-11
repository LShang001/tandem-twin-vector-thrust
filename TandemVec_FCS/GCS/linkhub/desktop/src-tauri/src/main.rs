// UniGNC LinkHub 桌面壳（Tauri）：窗口即服务生命周期。
// 壳只负责三件事：拉起 Python 链路服务子进程、等服务就绪后显示窗口、
// 关窗时杀子进程释放串口。前端一行不改，仍由 Python 服务提供（局域网平板/手机同地址可用）。
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use tauri::{AppHandle, Manager, RunEvent, WindowEvent};

const HTTP_PORT: u16 = 8093;

// 子进程句柄放在托管状态里，关窗/退出时统一回收
struct Service(Mutex<Option<Child>>);

/// 从 exe 位置向上找 GCS 目录（含 linkhub/core.py 的那一层），不写死开发机路径
fn find_gcs() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let mut dir = exe.parent()?.to_path_buf();
    for _ in 0..8 {
        if dir.join("linkhub").join("core.py").exists() {
            return Some(dir);
        }
        if !dir.pop() {
            break;
        }
    }
    None
}

/// 日志落盘：子进程 stdout/stderr 接管道（避免 NULL 句柄下 Python 起不来），逐行写日志
fn drain_log<R: std::io::Read + Send + 'static>(stream: R, path: PathBuf) {
    std::thread::spawn(move || {
        let reader = BufReader::new(stream);
        let mut file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path);
        for line in reader.lines() {
            match line {
                Ok(text) => {
                    if let Ok(f) = file.as_mut() {
                        let _ = writeln!(f, "{}", text);
                        let _ = f.flush();
                    }
                }
                Err(_) => break,
            }
        }
    });
}

/// 启动日志单份上限；超过就在启动时轮转成 .1（只留一份旧日志），避免只追加无限增长
const LOG_MAX_BYTES: u64 = 5 * 1024 * 1024;

fn log_path() -> PathBuf {
    let base = std::env::var("APPDATA")
        .map(PathBuf::from)
        .unwrap_or_else(|_| std::env::temp_dir());
    let dir = base.join("UniGNC").join("linkhub");
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("desktop-service.log");
    if std::fs::metadata(&path).is_ok_and(|m| m.len() > LOG_MAX_BYTES) {
        let _ = std::fs::rename(&path, dir.join("desktop-service.log.1"));
    }
    path
}

fn spawn_service(app: &AppHandle) -> Result<Child, String> {
    let resources = app.path().resource_dir().map_err(|e| e.to_string())?;
    let bundled = resources.join("resources/linkhub-service/linkhub-service.exe");
    let mut cmd = if bundled.is_file() {
        Command::new(bundled)
    } else {
        let gcs = find_gcs().ok_or("缺少 LinkHub 服务资源。请重新安装或解压完整便携目录。")?;
        let mut cmd = Command::new("py");
        cmd.args(["-3.12", "-m", "linkhub.server"]).current_dir(gcs);
        cmd
    };
    let offline = std::env::args_os().any(|arg| arg == "--offline");
    cmd.args([
        "--http-port",
        &HTTP_PORT.to_string(),
        "--host",
        if offline { "127.0.0.1" } else { "0.0.0.0" },
    ]);
    if offline {
        cmd.arg("--offline");
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    // CREATE_NO_WINDOW：不弹黑色控制台；句柄走管道而非 NULL
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("拉起 Python 服务失败: {e}"))?;
    let log = log_path();
    if let Some(out) = child.stdout.take() {
        drain_log(out, log.clone());
    }
    if let Some(err) = child.stderr.take() {
        drain_log(err, log);
    }
    Ok(child)
}

/// 等服务端口就绪（最多 15s），期间窗口保持隐藏，避免闪一下错误页
fn wait_ready(service: &Service) -> bool {
    let deadline = Instant::now() + Duration::from_secs(15);
    while Instant::now() < deadline {
        if !service.0.lock().is_ok_and(|mut guard| {
            guard
                .as_mut()
                .is_some_and(|child| matches!(child.try_wait(), Ok(None)))
        }) {
            return false;
        }
        if TcpStream::connect_timeout(
            &std::net::SocketAddr::from(([127, 0, 0, 1], HTTP_PORT)),
            Duration::from_millis(200),
        )
        .is_ok()
        {
            return true;
        }
        std::thread::sleep(Duration::from_millis(150));
    }
    false
}

/// 请服务自行退出：POST /api/shutdown 让它先关录制文件与串口
fn request_shutdown() -> bool {
    let addr = std::net::SocketAddr::from(([127, 0, 0, 1], HTTP_PORT));
    let Ok(mut stream) = TcpStream::connect_timeout(&addr, Duration::from_millis(300)) else {
        return false;
    };
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));
    let req = format!(
        "POST /api/shutdown HTTP/1.1\r\nHost: 127.0.0.1:{HTTP_PORT}\r\n\
         Content-Type: application/json\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{{}}"
    );
    stream.write_all(req.as_bytes()).is_ok()
}

/// 关窗回收服务：先请求优雅退出，最多等 3 s，仍未退出才强杀
fn kill_service(state: &Service) {
    if let Ok(mut guard) = state.0.lock() {
        if let Some(mut child) = guard.take() {
            if matches!(child.try_wait(), Ok(None)) && request_shutdown() {
                let deadline = Instant::now() + Duration::from_secs(3);
                while Instant::now() < deadline {
                    if !matches!(child.try_wait(), Ok(None)) {
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(50));
                }
            }
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

#[cfg(windows)]
fn show_startup_error(message: &str) {
    #[link(name = "user32")]
    extern "system" {
        fn MessageBoxW(window: isize, text: *const u16, title: *const u16, flags: u32) -> i32;
    }
    let text: Vec<_> = message.encode_utf16().chain([0]).collect();
    let title: Vec<_> = "UniGNC LinkHub".encode_utf16().chain([0]).collect();
    unsafe {
        MessageBoxW(0, text.as_ptr(), title.as_ptr(), 0x10);
    }
}

#[cfg(not(windows))]
fn show_startup_error(message: &str) {
    eprintln!("{message}");
}

/// 把界面交给系统默认浏览器：标签页/多窗口/开发者工具/扩展是浏览器宿主的能力，
/// 壳只负责生命周期。只允许本机回环地址，避免被页面内容诱导打开外站。
#[tauri::command]
fn open_external(url: String) -> Result<(), String> {
    if !(url.starts_with("http://127.0.0.1:") || url.starts_with("http://localhost:")) {
        return Err("只允许打开本机 LinkHub 地址".into());
    }
    // 不能经 cmd /c start 转交：URL 里的 & | ^ 会被 cmd 当成命令分隔符执行。
    // explorer 直接收参数，不经命令解释器，由系统按默认浏览器打开。
    if url.chars().any(|c| c.is_control() || c == '"') {
        return Err("地址含非法字符".into());
    }
    Command::new("explorer")
        .arg(&url)
        .spawn()
        .map_err(|e| e.to_string())?;
    Ok(())
}

fn main() {
    tauri::Builder::default()
        .invoke_handler(tauri::generate_handler![open_external])
        .plugin(tauri_plugin_single_instance::init(|app, _args, _cwd| {
            // 第二次启动：把已有窗口带到前台，不再起第二个服务
            if let Some(w) = app.get_webview_window("main").filter(|w| w.is_visible().unwrap_or(false)) {
                let _ = w.unminimize();
                let _ = w.set_focus();
            }
        }))
        .manage(Service(Mutex::new(None)))
        .setup(|app| {
            let handle = app.handle().clone();
            let window = app
                .get_webview_window("main")
                .ok_or("主窗口创建失败")?;
            // wry 默认关掉右键菜单；这里直接改 WebView2 设置：
            // 右键复制菜单 + F12 开发者工具 + 浏览器快捷键（Ctrl+C/F5 等）
            #[cfg(windows)]
            {
                let _ = window.with_webview(|platform| unsafe {
                    let controller = platform.controller();
                    if let Ok(core) = controller.CoreWebView2() {
                        if let Ok(settings) = core.Settings() {
                            let _ = settings.SetAreDefaultContextMenusEnabled(true);
                            let _ = settings.SetAreDevToolsEnabled(true);
                        }
                    }
                });
            }
            // 服务就绪在后台等，不阻塞 UI 线程
            let win = window.clone();
            let h = handle.clone();
            std::thread::spawn(move || {
                let service = h.state::<Service>();
                let result = if TcpStream::connect_timeout(
                    &([127, 0, 0, 1], HTTP_PORT).into(), Duration::from_millis(200),
                ).is_ok() {
                    Err("本机端口 8093 已占用。关闭占用该端口的服务后重新启动 LinkHub。".to_owned())
                } else {
                    spawn_service(&h).and_then(|child| {
                        *service.0.lock().unwrap() = Some(child);
                        if wait_ready(&service) {
                            Ok(())
                        } else {
                            kill_service(&service);
                            Err("内置服务未能启动。请查看 %APPDATA%\\UniGNC\\linkhub\\desktop-service.log。".to_owned())
                        }
                    })
                };
                if let Err(error) = result {
                    show_startup_error(&error);
                    h.exit(1);
                    return;
                }
                let url = format!("http://127.0.0.1:{HTTP_PORT}/").parse().unwrap();
                let _ = win.navigate(url);
                let _ = win.show();
                let _ = win.set_focus();
            });
            Ok(())
        })
        .on_window_event(|window, event| {
            if window.label() == "main" && matches!(event, WindowEvent::CloseRequested { .. }) {
                kill_service(&window.state::<Service>());
                window.app_handle().exit(0);
            }
        })
        .build(tauri::generate_context!())
        .expect("Tauri 应用构建失败")
        .run(|app, event| {
            if let RunEvent::Exit = event {
                kill_service(&app.state::<Service>());
            }
        });
}
