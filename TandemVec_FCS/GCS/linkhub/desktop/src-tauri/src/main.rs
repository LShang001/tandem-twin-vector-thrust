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

use tauri::{Manager, RunEvent, WindowEvent};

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

fn log_path() -> PathBuf {
    let base = std::env::var("APPDATA")
        .map(PathBuf::from)
        .unwrap_or_else(|_| std::env::temp_dir());
    let dir = base.join("UniGNC").join("linkhub");
    let _ = std::fs::create_dir_all(&dir);
    dir.join("desktop-service.log")
}

fn spawn_service() -> Result<Child, String> {
    let gcs = find_gcs().ok_or("找不到 GCS 目录（exe 需放在 linkhub/desktop 产物目录内）")?;
    let mut cmd = Command::new("py");
    cmd.args([
        "-3.12",
        "-m",
        "linkhub.server",
        "--http-port",
        &HTTP_PORT.to_string(),
        "--host",
        "0.0.0.0",
    ])
    .current_dir(gcs)
    .stdout(Stdio::piped())
    .stderr(Stdio::piped());
    // CREATE_NO_WINDOW：不弹黑色控制台；句柄走管道而非 NULL
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let mut child = cmd.spawn().map_err(|e| format!("拉起 Python 服务失败: {e}"))?;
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
fn wait_ready() -> bool {
    let deadline = Instant::now() + Duration::from_secs(15);
    while Instant::now() < deadline {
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

fn kill_service(state: &Service) {
    if let Ok(mut guard) = state.0.lock() {
        if let Some(mut child) = guard.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// 把界面交给系统默认浏览器：标签页/多窗口/开发者工具/扩展是浏览器宿主的能力，
/// 壳只负责生命周期。只允许本机回环地址，避免被页面内容诱导打开外站。
#[tauri::command]
fn open_external(url: String) -> Result<(), String> {
    if !(url.starts_with("http://127.0.0.1:") || url.starts_with("http://localhost:")) {
        return Err("只允许打开本机 LinkHub 地址".into());
    }
    let mut cmd = Command::new("cmd");
    cmd.args(["/c", "start", "", &url]);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // 不闪黑窗
    }
    cmd.spawn().map_err(|e| e.to_string())?;
    Ok(())
}

fn main() {
    tauri::Builder::default()
        .invoke_handler(tauri::generate_handler![open_external])
        .plugin(tauri_plugin_single_instance::init(|app, _args, _cwd| {
            // 第二次启动：把已有窗口带到前台，不再起第二个服务
            if let Some(w) = app.get_webview_window("main") {
                let _ = w.show();
                let _ = w.set_focus();
            }
        }))
        .manage(Service(Mutex::new(None)))
        .setup(|app| {
            let handle = app.handle().clone();
            let child = spawn_service().map_err(|e| {
                eprintln!("{e}");
                e
            })?;
            *handle.state::<Service>().0.lock().unwrap() = Some(child);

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
                if wait_ready() {
                    let _ = win.eval("location.reload()");
                    let _ = win.show();
                    let _ = win.set_focus();
                } else {
                    kill_service(&h.state::<Service>());
                    let _ = win.eval(
                        "document.body.innerHTML='<div style=\"padding:40px;font:14px sans-serif;color:#e9eefb\">服务启动失败：端口 8093 可能被已有实例占用，或 Python 环境缺失。详见 %APPDATA%\\\\UniGNC\\\\linkhub\\\\desktop-service.log</div>'",
                    );
                    let _ = win.show();
                }
            });
            Ok(())
        })
        .on_window_event(|window, event| {
            if let WindowEvent::CloseRequested { .. } = event {
                kill_service(&window.state::<Service>());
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
