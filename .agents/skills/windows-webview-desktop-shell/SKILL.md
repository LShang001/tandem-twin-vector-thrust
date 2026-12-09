---
name: "windows-webview-desktop-shell"
description: "把本地 Web 服务（GCS/监控面板/内部工具）包成 Windows 桌面壳时的实测手法：pywebview 与 Tauri(wry/WebView2) 的文本框选复制、右键菜单、devtools 开关；子进程与串口生命周期验收；单实例；Cargo.lock 被根 .gitignore *.lock 误挡的修法；以及用全屏 OCR 验证独立 HWND 弹窗、ctypes 读剪贴板核对复制结果。触发词：桌面壳、Tauri、pywebview、WebView2、不能框选复制、右键没有复制、关窗后端口/串口没释放。"
---

# Windows WebView 桌面壳

## When to Use
- 给本机跑的 Web 服务（地面站、遥测面板、内部工具）套一个可双击启动、能出安装包的桌面窗口。
- 用户反馈「文字不能框选复制」「右键没有复制」「按不出 F12」——这类问题绝大多数在**壳配置**，不在前端。
- 需要确认「关窗即停服务」：端口释放、子进程无残留、串口能被别的程序重新打开。
- 换壳选型讨论（pywebview ↔ Tauri）时用来给出有依据的收益边界。

## Prerequisites
- pywebview 路线：Python + pywebview（Windows 后端就是 WebView2）。
- Tauri 路线：rustc/cargo、node、pnpm 齐全；先 `cargo -V; node -v; pnpm -v` 确认，缺了再谈装。
- 验证手段：Windows Computer Use（click / keypress / ocr）、`Test-NetConnection` 或 netstat、串口占用探测。
- 临时探针脚本、构建日志一律写项目内 `tmp/`，不写 %TEMP%、不新建盘符根目录。

## Procedure

### 1. 先定位是哪一层禁掉了交互
- pywebview：`text_select=False` 会全局禁止框选；右键菜单和 devtools **只在 debug 模式开**。改 `text_select=True`，并显式打开右键菜单/F12，不要靠默认值。
- Tauri/wry：默认**关闭右键菜单**，且 `AreBrowserAcceleratorKeysEnabled` 不在基础 Settings 接口上——要通过 `with_webview` 拿到原生 WebView2 controller 再改设置，别在 tauri.conf.json 里找不存在的字段。
- `frontendDist` 的相对路径基准是 `src-tauri/`，不是仓库根，写错就白屏。

### 2. 给一条最短复制路径（可选但很值）
数值类元素（指标格、键值、姿态角、状态格、图例值）**单击即复制**并弹「已复制 xxx」。必须判断当前是否正在框选，正在拖选时不触发单击复制，否则用户选一段就被打断。

### 3. 换壳的收益要说清楚
Windows 上 Tauri 用的仍是同一个 WebView2 引擎，**换壳不会让前端更现代**。真实收益在壳层：安装包（NSIS，可设简体中文/当前用户安装）、单实例（第二次启动只把已有窗口带前台）、原生菜单、devtools、子进程管理。前端一行不改也能全部拿到。保留原 pywebview 入口与 .vbs 启动器作无 Rust 环境回退。

### 4. 生命周期与产物验收（缺一不可）
- 进程链：exe → py → python 子进程持有服务端口，逐层确认。
- 关窗后：端口空、无残留进程、**串口能被重新打开**（串口真释放才算干净退出，只看进程消失不够）。
- 复制端到端：Ctrl+A → Ctrl+C 后读系统剪贴板核对字数/内容；单击复制则核对具体数值字符串。
- 首次 release 编译约 3 分钟量级，放后台跑并留构建日志到 tmp/。

### 5. 提交前查 ignore
仓库根 `.gitignore` 里的 `*.lock` 会把 `Cargo.lock` 一起挡掉。**二进制应用必须锁依赖版本**，在子目录 .gitignore 加否定规则放行后补提交。用 `git check-ignore -v <路径>` 确认是哪条规则挡的，别凭猜。

## Pitfalls
- **右键菜单是独立弹窗 HWND**，对主窗口 PrintWindow 截图截不到它。要判定菜单项存在，改用**全屏 OCR**（captureMethod=screen），按关键词 query 命中行与坐标。
- ctypes 读剪贴板必须设 64 位 `restype`，否则句柄被截断、读到空或崩。
- OCR 中文会有错字（如「指向庐腌文本的链接」），只用它做「有没有这一项」的存在性判定，不要把 OCR 文本当页面原文引用。
- 派发型输入（sendinput）返回 sent 只代表已投递，必须再做一次观察（OCR/剪贴板/端口）才算验证通过。
- 别把「换框架」当成前端现代化手段向用户汇报收益，会被当成没搞清根因。
- 清理 tmp 探针残留属删除操作，先列清单等用户点头，不要顺手删。
- **壳内多窗口**：`window.open` 默认被 wry/Tauri 拒绝，⧉ 弹出独立面板会静默无效。配置 `app.windows[].onNewWindow = {"action":"allowTauriWindow","urls":[本机地址/*]}`；新建窗 label 为 `main-created-N`，capability 的 `windows` 必须写 `["main","main-created-*"]`，否则子窗没有任何权限。
- **自定义 #[tauri::command] 的 ACL**：capability 里写 `allow-<command>` 之前，必须先在 build.rs 用 `tauri_build::Attributes::new().app_manifest(tauri_build::AppManifest::new().commands(&["cmd"]))` 声明（注意是 AppManifest 不是 InlinedPlugin），否则构建报 "Permission allow-xxx not found"；运行期未声明则 invoke 报 "not allowed by ACL"。
- **壳内验收走 CDP**：给进程设 `WEBVIEW2_ADDITIONAL_BROWSER_ARGUMENTS=--remote-debugging-port=9222` 后 Playwright `connect_over_cdp` 可直接驱动壳内 DOM（点菜单、求值 `window.__TAURI__`），比 OCR 猜坐标可靠；UIA/PrintWindow 都看不到 WebView 内 DOM 文字与浮层菜单。
- **bat 启动器编码**：cmd 按当前码表逐行解析 bat，GBK 中文 + 中途 `chcp 65001` 都会把行解析弄坏（报 "'xxx' is not recognized"）。bat 骨架纯 ASCII 最稳；中文界面文案放 Web/控制台输出之外不要进 bat 行。
- **浏览器版形态**：`server --open-browser --host 0.0.0.0` + 可见控制台当服务管理器（关控制台即停服务释放串口），界面交给系统默认浏览器；不做"关标签后空闲自退"，relay 的 UDP 消费者不可探测会误杀中转。

## Verification
- 框选 + Ctrl+C 后剪贴板确有页面文本；单击数值后剪贴板等于该数值。
- 全屏 OCR 在右键位置命中「复制」。
- 关窗后端口无监听、进程链全消、串口可重开。
- `git show HEAD --stat` 里能看到 Cargo.lock 真的入库，而不是只看 commit 成功。
