//! hilmon —— 飞控 HIL 串口监视器（Rust 练手工具）
//!
//! @file    main.rs
//! @brief   读飞控 USB 调试口，解析 [NAVP] 导航打点与 DBG 控制台文本
//! @details 三条子命令：
//!          - `monitor`：持续读串口，按行解析 [NAVP]，统计打点间隔与耗时分布，
//!            输出人类可读摘要或 JSON（--json），供与 Python 版对拍。
//!          - `dbg`：进入 DBG 控制台并回收若干命令的输出（仅在固件编译了
//!            BFS_DBG_USB_SERIAL8 或接的是 Serial6 数传口时可用）。
//!          - `selftest`：用内置样例自证解析器，不碰串口。
//! @note    线缆单位沿用固件：NAVP 各字段为微秒；打印周期 2000 ms，
//!          每次打印后固件清零分桶（见 navigation_task.cpp printNavProfileIfDue）。
//! @ref     TandemVec_FCS/src/navigation_task.cpp、tools/dbg_console.py

use anyhow::{bail, Context, Result};
use std::collections::BTreeMap;
use std::env;
use std::io::{Read, Write};
use std::process::ExitCode;
use std::thread::sleep;
use std::time::{Duration, Instant};

/// 飞控 Serial6/Serial8 统一波特率（唯一权威源：固件 SERIAL6_BAUDRATE）
const BAUD_DEFAULT: u32 = 4_000_000;
/// 固件 NAVP 打印周期（ms），用于判断是否丢打印
const NAVP_PERIOD_MS: f64 = 2000.0;
/// 单行缓冲上限，防止二进制噪声把内存吃满
const LINE_CAP: usize = 64 * 1024;

/// 内置样例：与实机 COM13 抓到的一行逐字一致
const SAMPLE_LINE: &str = "[NAVP] geo_avg=37 geo_max=73 geo_cnt=400 mech_avg=16 mech_max=46 mech_cnt=400 lin_avg=166 lin_max=207 lin_cnt=400 cov_avg=1054 cov_max=1192 cov_cnt=400 stab_avg=4 stab_max=88 stab_cnt=400 time_avg=2144 time_max=2508 time_cnt=400 aid_avg=76 aid_max=593 aid_cnt=400 out_avg=36 out_max=112 out_cnt=400 total_avg=2257 total_max=2963 total_cnt=400 z_bias=0.0015 b_innov=15.505 b_fused=0 b_nis_r=121.84 zf=30 zr=0 zs=0 zres_max=0.000 zscale_avg=1.00";

/// 一次 NAVP 打点（键值表保留全字段，统计只取常用项）
type NavpMap = BTreeMap<String, f64>;

/// 从一行文本里提取 [NAVP] 后的 key=value 字段
///
/// 解析规则刻意宽松：缺等号或值不是数字的 token 直接跳过，
/// 这样固件新增诊断字段时旧工具不会整体失败。
fn parse_navp_line(line: &str) -> Option<NavpMap> {
    const MARKER: &str = "[NAVP]";
    let idx = line.find(MARKER)?;
    let rest = &line[idx + MARKER.len()..];
    let mut map = NavpMap::new();
    for token in rest.split_whitespace() {
        if let Some((key, val)) = token.split_once('=') {
            if let Ok(x) = val.parse::<f64>() {
                map.insert(key.to_string(), x);
            }
        }
    }
    if map.is_empty() {
        None
    } else {
        Some(map)
    }
}

/// 取字段，缺省按 NaN 处理（统计时跳过）
fn get(map: &NavpMap, key: &str) -> Option<f64> {
    map.get(key).copied()
}

/// 均值 / 极值三元组
#[derive(Default)]
struct Agg {
    sum: f64,
    min: Option<f64>,
    max: Option<f64>,
    n: usize,
}

impl Agg {
    fn push(&mut self, v: f64) {
        if !v.is_finite() {
            return;
        }
        self.sum += v;
        self.min = Some(self.min.map_or(v, |m| m.min(v)));
        self.max = Some(self.max.map_or(v, |m| m.max(v)));
        self.n += 1;
    }

    fn mean(&self) -> f64 {
        if self.n == 0 {
            f64::NAN
        } else {
            self.sum / self.n as f64
        }
    }
}

/// 监视器累计状态
struct Monitor {
    bytes_total: usize,
    lines_total: usize,
    navp_count: usize,
    first_navp_at: Option<Instant>,
    last_navp_at: Option<Instant>,
    intervals_ms: Agg,
    total_avg_us: Agg,
    total_max_us: Agg,
    total_cnt: Agg,
    over_threshold: usize,
    threshold_us: f64,
    last_map: Option<NavpMap>,
}

impl Monitor {
    fn new(threshold_us: f64) -> Self {
        Self {
            bytes_total: 0,
            lines_total: 0,
            navp_count: 0,
            first_navp_at: None,
            last_navp_at: None,
            intervals_ms: Agg::default(),
            total_avg_us: Agg::default(),
            total_max_us: Agg::default(),
            total_cnt: Agg::default(),
            over_threshold: 0,
            threshold_us,
            last_map: None,
        }
    }

    /// 喂一行文本；返回是否解析出 NAVP
    fn feed_line(&mut self, line: &str) -> bool {
        self.lines_total += 1;
        let Some(map) = parse_navp_line(line) else {
            return false;
        };
        let now = Instant::now();
        if let Some(prev) = self.last_navp_at {
            self.intervals_ms
                .push(now.duration_since(prev).as_secs_f64() * 1000.0);
        }
        self.first_navp_at.get_or_insert(now);
        self.last_navp_at = Some(now);
        self.navp_count += 1;

        if let Some(v) = get(&map, "total_avg") {
            self.total_avg_us.push(v);
            if v > self.threshold_us {
                self.over_threshold += 1;
            }
        }
        if let Some(v) = get(&map, "total_max") {
            self.total_max_us.push(v);
        }
        if let Some(v) = get(&map, "total_cnt") {
            self.total_cnt.push(v);
        }
        self.last_map = Some(map);
        true
    }

    /// 输出人类可读摘要
    fn report(&self, port: &str, baud: u32, seconds: f64) {
        println!("hilmon 0.1.0  {port} @ {baud}");
        println!(
            "窗口 {seconds:.1}s  字节={}  行={}  NAVP={}",
            self.bytes_total, self.lines_total, self.navp_count
        );
        if self.navp_count == 0 {
            println!("没收到 NAVP 打点：确认端口是飞控调试口、波特率 2000000。");
            return;
        }
        let span = match (self.first_navp_at, self.last_navp_at) {
            (Some(a), Some(b)) => b.duration_since(a).as_secs_f64(),
            _ => 0.0,
        };
        let expected = if span > 0.0 {
            span * 1000.0 / NAVP_PERIOD_MS + 1.0
        } else {
            1.0
        };
        println!(
            "打点间隔 ms: 均值 {:.1} 最小 {:.1} 最大 {:.1}（周期 {:.0}，期望 {} 次，实收 {}）",
            self.intervals_ms.mean(),
            self.intervals_ms.min.unwrap_or(f64::NAN),
            self.intervals_ms.max.unwrap_or(f64::NAN),
            NAVP_PERIOD_MS,
            expected.round() as usize,
            self.navp_count
        );
        println!(
            "total_avg_us: 均值 {:.0} 最小 {:.0} 最大 {:.0}",
            self.total_avg_us.mean(),
            self.total_avg_us.min.unwrap_or(f64::NAN),
            self.total_avg_us.max.unwrap_or(f64::NAN)
        );
        println!(
            "total_max_us: 均值 {:.0} 峰值 {:.0}",
            self.total_max_us.mean(),
            self.total_max_us.max.unwrap_or(f64::NAN)
        );
        println!(
            "total_cnt: 均值 {:.0}（每桶计数，正常应接近主循环频率×2s）",
            self.total_cnt.mean()
        );
        println!(
            "超过 {:.0} us 的打点: {}/{}",
            self.threshold_us, self.over_threshold, self.navp_count
        );
        if let Some(last) = &self.last_map {
            let mut parts = Vec::new();
            for key in [
                "geo_avg", "mech_avg", "lin_avg", "cov_avg", "stab_avg", "time_avg", "aid_avg",
                "out_avg",
            ] {
                if let Some(v) = get(last, key) {
                    parts.push(format!("{key}={v:.0}"));
                }
            }
            println!("最近一桶分段 avg: {}", parts.join(" "));
            for key in ["zf", "zr", "zs", "zres_max", "zscale_avg"] {
                if let Some(v) = get(last, key) {
                    println!("  {key}={v}");
                }
            }
        }
    }

    /// 输出 JSON（手写，字段固定，供 Python 对拍）
    fn report_json(&self, port: &str, baud: u32, seconds: f64) {
        let jnum = |v: f64| {
            if v.is_finite() {
                format!("{v:.3}")
            } else {
                "null".to_string()
            }
        };
        let opt = |o: Option<f64>| o.map(|v| format!("{v:.3}")).unwrap_or("null".into());
        let last = self
            .last_map
            .as_ref()
            .map(|m| {
                let mut kv = Vec::new();
                for (k, v) in m {
                    kv.push(format!("\"{k}\":{}", jnum(*v)));
                }
                format!("{{{}}}", kv.join(","))
            })
            .unwrap_or("null".into());
        println!(
            "{{\"port\":\"{port}\",\"baud\":{baud},\"seconds\":{seconds:.2},\"bytes\":{},\"lines\":{},\"navp\":{},\"intervals_ms\":{{\"mean\":{},\"min\":{},\"max\":{}}},\"total_avg_us\":{{\"mean\":{},\"min\":{},\"max\":{}}},\"total_max_us\":{{\"mean\":{},\"peak\":{}}},\"threshold_us\":{},\"over_threshold\":{},\"last\":{last}}}",
            self.bytes_total,
            self.lines_total,
            self.navp_count,
            jnum(self.intervals_ms.mean()),
            opt(self.intervals_ms.min),
            opt(self.intervals_ms.max),
            jnum(self.total_avg_us.mean()),
            opt(self.total_avg_us.min),
            opt(self.total_avg_us.max),
            jnum(self.total_max_us.mean()),
            opt(self.total_max_us.max),
            jnum(self.threshold_us),
            self.over_threshold
        );
    }
}

/// 串口读取循环：按 \n 切行喂给 Monitor
fn run_monitor(port_name: &str, baud: u32, seconds: f64, threshold_us: f64, json: bool) -> Result<()> {
    let mut port = serialport::new(port_name, baud)
        .timeout(Duration::from_millis(200))
        .open()
        .with_context(|| format!("打开串口 {port_name} 失败（被占用或不存在？）"))?;

    let mut mon = Monitor::new(threshold_us);
    let mut buf = [0u8; 4096];
    let mut pending: Vec<u8> = Vec::with_capacity(LINE_CAP);
    let start = Instant::now();
    let dur = Duration::from_secs_f64(seconds.max(0.1));
    let mut dropped_overlong = 0usize;

    while start.elapsed() < dur {
        match port.read(&mut buf) {
            Ok(0) => {}
            Ok(n) => {
                mon.bytes_total += n;
                pending.extend_from_slice(&buf[..n]);
                // 逐行切分；超长行丢弃，避免二进制噪声无限累积
                loop {
                    let Some(pos) = pending.iter().position(|&b| b == b'\n') else {
                        break;
                    };
                    let line: Vec<u8> = pending.drain(..=pos).collect();
                    let text = String::from_utf8_lossy(&line);
                    let clean = text.trim_end_matches(['\r', '\n']);
                    if !clean.is_empty() {
                        mon.feed_line(clean);
                    }
                }
                if pending.len() > LINE_CAP {
                    dropped_overlong += 1;
                    pending.clear();
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
            Err(e) => bail!("串口读失败: {e}"),
        }
    }

    // 读窗口结束后把残留半行也尝试解析一次
    if !pending.is_empty() {
        let text = String::from_utf8_lossy(&pending);
        let clean = text.trim_end_matches(['\r', '\n']);
        if !clean.is_empty() {
            mon.feed_line(clean);
        }
    }

    if json {
        mon.report_json(port_name, baud, seconds);
    } else {
        mon.report(port_name, baud, seconds);
    }
    if dropped_overlong > 0 {
        eprintln!("警告: 丢弃超长行 {dropped_overlong} 次（疑似二进制噪声）");
    }
    Ok(())
}

/// 进入 DBG 控制台并回收命令输出（对齐 tools/dbg_console.py 的行为）
/// 读到数据流静默 idle_ms 后返回，或达到 max_seconds 上限。
/// 2026-12-05：原先用固定时长 drain（每条命令 sleep 350ms + 满额读 1s = 1.35s），
/// 而 4M 下真实响应只有 13ms。改为「有数据就续，静默即收」。
/// ★ 关键：serialport 的 read 超时返回 Err 而不是 Ok(0)，idle 判定必须放在
///    循环顶部，否则数据流结束后会一直走 Err 分支直到 max_seconds。
fn drain_idle(port: &mut Box<dyn serialport::SerialPort>, max_seconds: f64, idle_ms: u128) -> String {
    let mut out: Vec<u8> = Vec::new();
    let start = Instant::now();
    let mut last_data = Instant::now();
    let mut buf = [0u8; 8192];
    while start.elapsed().as_secs_f64() < max_seconds {
        // 收到过数据且静默够久 → 结束；一个字节都没收到则最多等 300 ms
        if out.is_empty() {
            if start.elapsed().as_millis() >= 300 {
                break;
            }
        } else if last_data.elapsed().as_millis() >= idle_ms {
            break;
        }
        match port.read(&mut buf) {
            Ok(n) if n > 0 => {
                out.extend_from_slice(&buf[..n]);
                last_data = Instant::now();
            }
            _ => sleep(Duration::from_millis(2)),
        }
    }
    String::from_utf8_lossy(&out).to_string()
}

/// 自动查找能进 DBG 的串口：遍历系统串口，逐个发 `DBG\n` 看是否有 `[DBG]` 响应。
/// 命中后补发 exit 避免占着调试态。找不到就报错并列出扫描数量。
fn find_dbg_port(baud: u32) -> Result<String> {
    use std::io::{Read, Write};
    let ports = serialport::available_ports().context("枚举串口失败")?;
    let total = ports.len();
    eprintln!("[自动查找] 扫描 {total} 个串口（{baud} 8N1）...");
    for p in &ports {
        let name = p.port_name.clone();
        let mut port = match serialport::new(&name, baud)
            .timeout(Duration::from_millis(150))
            .open()
        {
            Ok(p) => p,
            Err(_) => continue,
        };
        let _ = port.write_all(b"DBG\n");
        let _ = port.flush();
        std::thread::sleep(Duration::from_millis(250));
        let mut buf = [0u8; 512];
        let n = port.read(&mut buf).unwrap_or(0);
        let text = String::from_utf8_lossy(&buf[..n]);
        if text.contains("[DBG]") || text.contains("Debug mode") {
            let _ = port.write_all(b"exit\n");
            eprintln!("[自动查找] 命中 {name}");
            return Ok(name);
        }
    }
    anyhow::bail!("没找到能进 DBG 的串口（已扫 {total} 个，波特率 {baud}；可显式给 --port COMx）")
}

fn run_dbg(port_name: &str, baud: u32, cmds: &[String]) -> Result<()> {
    let mut port = serialport::new(port_name, baud)
        .timeout(Duration::from_millis(20))
        .open()
        .with_context(|| format!("打开串口 {port_name} 失败"))?;

    // 只有驱动缓冲里真有残留才清；正常打开时缓冲为空，省掉一次固定等待
    if port.bytes_to_read().unwrap_or(0) > 0 {
        let _ = drain_idle(&mut port, 0.05, 20);
    }
    port.write_all(b"DBG\n").context("发送 DBG 失败")?;
    println!("===== enter DBG =====");
    // 欢迎语到达后静默 50 ms 即返回；若已在 DBG 模式，等 300 ms 无输出也返回
    print!("{}", drain_idle(&mut port, 0.5, 50));

    for cmd in cmds {
        port.write_all(format!("{cmd}\n").as_bytes())
            .context("发送命令失败")?;
        println!("===== {cmd} =====");
        let head = cmd.split_whitespace().next().unwrap_or("");
        // vars list 是多拍分片输出，需要更宽的静默窗；大输出命令给更长上限
        // 2026-12-05：Flash 擦除类命令（param save/erase、magcal save/erase、flash）
        // 中段会有 1-2 秒完全无输出，默认 45ms 静默窗会提前截断、看不到结果行。
        let slow = cmd.contains(" save") || cmd.contains(" erase") || head == "flash";
        let (max_s, idle_ms) = if slow {
            (15.0, 3500)
        } else {
            match head {
                "datalog" | "flowdump" => (5.5, 400),
                "vars" => (1.2, 80),
                _ => (1.2, 45),
            }
        };
        print!("{}", drain_idle(&mut port, max_s, idle_ms));
    }

    // exit 不等待：固件收到后立即恢复遥测，继续读只会等满上限
    let _ = port.write_all(b"exit\n");
    Ok(())
}

// ============================================================================
//  AnoCom 二进制帧（UART8 参数/变量链路，与固件 lib/AnoComProtocol 逐字节一致）
//  帧格式：AB | 05 | FF | func | len_lo len_hi | data[len] | SC | AC
//  SC = body 逐字节和 & 0xFF；AC = 逐字节累加 SC & 0xFF
// ============================================================================
const ANO_HEAD: u8 = 0xAB;
const ANO_LOCAL: u8 = 0x05;
const ANO_GND: u8 = 0xFF;

/// 计算 SC/AC 双校验
fn ano_checksums(body: &[u8]) -> (u8, u8) {
    let mut sc: u8 = 0;
    let mut ac: u8 = 0;
    for &b in body {
        sc = sc.wrapping_add(b);
        ac = ac.wrapping_add(sc);
    }
    (sc, ac)
}

/// 构造完整发送帧
fn ano_encode(func: u8, payload: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(6 + payload.len());
    body.push(ANO_HEAD);
    body.push(ANO_LOCAL);
    body.push(ANO_GND);
    body.push(func);
    body.push((payload.len() & 0xFF) as u8);
    body.push(((payload.len() >> 8) & 0xFF) as u8);
    body.extend_from_slice(payload);
    let (sc, ac) = ano_checksums(&body);
    body.push(sc);
    body.push(ac);
    body
}

/// 从混有 DBG 文本的字节流里切出全部 AnoCom 帧
fn ano_extract(buf: &[u8]) -> Vec<(u8, Vec<u8>)> {
    let mut out = Vec::new();
    let mut i = 0usize;
    while i + 8 <= buf.len() {
        if buf[i] == ANO_HEAD && buf[i + 1] == ANO_LOCAL && buf[i + 2] == ANO_GND {
            let func = buf[i + 3];
            let len = buf[i + 4] as usize | ((buf[i + 5] as usize) << 8);
            if i + 6 + len + 2 <= buf.len() {
                out.push((func, buf[i + 6..i + 6 + len].to_vec()));
                i += 6 + len + 2;
                continue;
            }
        }
        i += 1;
    }
    out
}

/// 读掉当前缓冲里的残留帧，避免把上一轮的 0x00 校验帧误当成新应答
fn drain_input(port: &mut Box<dyn serialport::SerialPort>) {
    let mut junk = [0u8; 4096];
    // 串口读超时 100 ms，读两次足以清掉已经到达的字节
    for _ in 0..2 {
        match port.read(&mut junk) {
            Ok(0) | Err(_) => break,
            Ok(_) => {}
        }
    }
}

/// 发一帧并等指定 func 的应答；跳过 0x00 心跳帧。
///
/// 重试 3 次：USB CDC 重开瞬间偶发丢首帧（实测连续调用时约 2/5 概率），
/// 固件侧 AnoComUsb 半帧自愈窗口 100 ms，重发比拉长单次等待更可靠。
fn ano_roundtrip(
    port: &mut Box<dyn serialport::SerialPort>,
    req_func: u8,
    payload: &[u8],
    expect_func: u8,
) -> Result<Vec<u8>> {
    let mut last_total = 0usize;
    for attempt in 1..=3 {
        drain_input(port);
        port.write_all(&ano_encode(req_func, payload))
            .context("发送 AnoCom 帧失败")?;
        let mut buf: Vec<u8> = Vec::new();
        let mut tmp = [0u8; 4096];
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(600) {
            match port.read(&mut tmp) {
                Ok(0) => {}
                Ok(n) => buf.extend_from_slice(&tmp[..n]),
                Err(_) => {}
            }
        }
        let frames = ano_extract(&buf);
        last_total = frames.len();
        for (func, p) in frames {
            if func == expect_func {
                return Ok(p);
            }
        }
        if attempt < 3 {
            sleep(Duration::from_millis(80));
        }
    }
    bail!(
        "未收到 func=0x{expect_func:02X} 应答（3 次重试共 {last_total} 帧；USB 口是否编译了 BFS_ANOCOM_ON_USB？）"
    )
}

/// 从字符串参数解 u16 编号
fn parse_u16(s: Option<&String>, what: &str) -> Result<u16> {
    let s = s.with_context(|| format!("缺 {what}"))?;
    s.parse::<u16>()
        .with_context(|| format!("{what} 不是 0-65535: {s}"))
}

/// UART8 的 AnoCom 子命令：参数/变量读写
fn run_anocom(port_name: &str, baud: u32, sub: &str, args: &[String]) -> Result<()> {
    let mut port = serialport::new(port_name, baud)
        .timeout(Duration::from_millis(100))
        .open()
        .with_context(|| format!("打开串口 {port_name} 失败"))?;
    // 让板子从上一帧的发送中恢复，并读掉串口重开瞬间的残留字节
    sleep(Duration::from_millis(250));
    {
        let mut junk = [0u8; 4096];
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_millis(300) {
            let _ = port.read(&mut junk);
        }
    }

    match sub {
        "params" => {
            let p = ano_roundtrip(&mut port, 0xE0, &[0x01, 0x00, 0x00], 0xE0)?;
            if p.len() < 3 {
                bail!("参数个数应答过短: {p:?}");
            }
            println!("param_count={}", u16::from_le_bytes([p[1], p[2]]));
        }
        "param-info" => {
            let id = parse_u16(args.first(), "参数 ID")?;
            let p = ano_roundtrip(
                &mut port,
                0xE0,
                &[0x03, (id & 0xFF) as u8, (id >> 8) as u8],
                0xE2,
            )?;
            if p.len() < 4 {
                bail!("参数信息应答过短: {p:?}");
            }
            let got_id = u16::from_le_bytes([p[0], p[1]]);
            let ty = p[2];
            let name_end = p[3..].iter().position(|&b| b == 0).unwrap_or(p.len() - 3);
            let name = String::from_utf8_lossy(&p[3..3 + name_end]);
            println!("param id={got_id} type={ty} name={name}");
        }
        "param-get" => {
            let id = parse_u16(args.first(), "参数 ID")?;
            let p = ano_roundtrip(
                &mut port,
                0xE0,
                &[0x02, (id & 0xFF) as u8, (id >> 8) as u8],
                0xE1,
            )?;
            if p.len() < 6 {
                bail!("参数值应答过短: {p:?}");
            }
            let got_id = u16::from_le_bytes([p[0], p[1]]);
            let val = f32::from_le_bytes([p[2], p[3], p[4], p[5]]);
            println!("param id={got_id} value={val:.6}");
        }
        "param-set" => {
            let id = parse_u16(args.first(), "参数 ID")?;
            let raw = args.get(1).with_context(|| "缺参数值")?;
            let val: f32 = raw.parse().with_context(|| format!("参数值不是数字: {raw}"))?;
            let lo = (id & 0xFF) as u8;
            let hi = (id >> 8) as u8;
            let mut payload = vec![lo, hi];
            payload.extend_from_slice(&val.to_le_bytes());
            // 固件对 0xE1 只回 0x00 校验帧确认接收（ano_params.cpp），不回 0xE1；
            // 写是否真正落入注册表，用随后的 0xE0 读回证明。
            let _ack = ano_roundtrip(&mut port, 0xE1, &payload, 0x00)?;
            let p = ano_roundtrip(&mut port, 0xE0, &[0x02, lo, hi], 0xE1)?;
            if p.len() < 6 {
                bail!("写后读回应答过短: {p:?}");
            }
            let echo = f32::from_le_bytes([p[2], p[3], p[4], p[5]]);
            let ok = (echo - val).abs() <= 1e-4 * val.abs().max(1.0);
            println!(
                "param id={id} write_{} target={val:.6} readback={echo:.6}",
                if ok { "ok" } else { "MISMATCH" }
            );
            if !ok {
                bail!("写后读回不一致（固件拒绝或该参数只读）");
            }
        }
        "vars" => {
            let p = ano_roundtrip(&mut port, 0xF3, &[0x01], 0xF3)?;
            if p.len() < 3 {
                bail!("变量个数应答过短: {p:?}");
            }
            println!("var_count={}", u16::from_le_bytes([p[1], p[2]]));
        }
        "var-info" => {
            let id = parse_u16(args.first(), "变量 ID")?;
            let p = ano_roundtrip(
                &mut port,
                0xF3,
                &[0x02, (id & 0xFF) as u8, (id >> 8) as u8],
                0xF3,
            )?;
            if p.len() < 5 {
                bail!("变量信息应答过短: {p:?}");
            }
            let got_id = u16::from_le_bytes([p[1], p[2]]);
            let ty = p[3];
            let name_end = p[4..].iter().position(|&b| b == 0).unwrap_or(p.len() - 4);
            let name = String::from_utf8_lossy(&p[4..4 + name_end]);
            println!("var id={got_id} type={ty} name={name}");
        }
        other => bail!(
            "未知 anocom 子命令 {other}（可用: params / param-info / param-get / param-set / vars / var-info）"
        ),
    }
    Ok(())
}

/// 解析器自证：样例必须解出已知值，非 NAVP 行必须拒绝
fn run_selftest() -> Result<()> {
    let map = parse_navp_line(SAMPLE_LINE).context("样例行解析失败")?;
    let checks: &[(&str, f64, f64)] = &[
        ("geo_avg", 37.0, 0.0),
        ("cov_avg", 1054.0, 0.0),
        ("total_avg", 2257.0, 0.0),
        ("total_max", 2963.0, 0.0),
        ("zres_max", 0.0, 1e-9),
        ("b_innov", 15.505, 1e-6),
    ];
    for (key, expect, tol) in checks {
        let got = get(&map, key).with_context(|| format!("缺字段 {key}"))?;
        if (got - expect).abs() > *tol {
            bail!("字段 {key} 期望 {expect} 实得 {got}");
        }
    }
    if parse_navp_line("[TASK] imu 1000").is_some() {
        bail!("非 NAVP 行不应解析");
    }
    if parse_navp_line("[NAVP] total_avg=abc").is_some() {
        bail!("非法数值不应入库");
    }
    println!("selftest OK: {} 字段，6 项断言通过", map.len());

    // ---- AnoCom 编解码自证：编码回环 + 校验和 ----
    let frame = ano_encode(0xE0, &[0x01, 0x00, 0x00]);
    if frame.len() != 11 {
        bail!("AnoCom 帧长应为 11，实得 {}", frame.len());
    }
    let (sc, ac) = ano_checksums(&frame[..9]);
    if frame[9] != sc || frame[10] != ac {
        bail!("AnoCom 校验和编码不一致");
    }
    let got = ano_extract(&frame);
    if got.len() != 1 || got[0].0 != 0xE0 || got[0].1 != vec![0x01, 0x00, 0x00] {
        bail!("AnoCom 编码回环失败: {got:?}");
    }
    // 混流场景：文本前缀 + 帧 + 尾巴，应只切出一帧
    let mut mixed = b"[NAVP] junk\n".to_vec();
    mixed.extend_from_slice(&frame);
    let got = ano_extract(&mixed);
    if got.len() != 1 {
        bail!("混流切帧失败，实得 {} 帧", got.len());
    }
    println!("selftest OK: AnoCom 帧编解码回环通过（混流切帧 1/1）");
    Ok(())
}

/// 极简参数解析：--key value / 位置参数
fn parse_args() -> Result<(String, BTreeMap<String, String>, Vec<String>)> {
    let argv: Vec<String> = env::args().skip(1).collect();
    if argv.is_empty() {
        bail!(
            "用法:\n  hilmon monitor --port COM13 [--baud 921600] [--seconds 10] [--json] [--threshold-us 2500]\n  hilmon dbg --port COM6 \"health\" [\"tasks\" ..]\n  hilmon anocom --port COM13 params|param-info <id>|param-get <id>|param-set <id> <val>|vars|var-info <id>\n  hilmon selftest"
        );
    }
    let cmd = argv[0].clone();
    let mut opts = BTreeMap::new();
    let mut positional = Vec::new();
    let mut i = 1;
    while i < argv.len() {
        let a = &argv[i];
        if let Some(key) = a.strip_prefix("--") {
            if key == "json" {
                opts.insert("json".to_string(), "1".to_string());
                i += 1;
                continue;
            }
            let val = argv.get(i + 1).with_context(|| format!("--{key} 缺少取值"))?;
            opts.insert(key.to_string(), val.clone());
            i += 2;
        } else {
            positional.push(a.clone());
            i += 1;
        }
    }
    Ok((cmd, opts, positional))
}

/// 常驻 DBG 会话：串口只打开一次，从 stdin 逐行读命令执行。
/// quit/exit、EOF、或空闲超过 idle_timeout 均退出，退出前发 exit 恢复遥测。
/// 相比每次 `hilmon dbg` 调用，省掉串口打开、清残留与 DBG 握手（约 150–200 ms/条）。
fn run_session(port_name: &str, baud: u32, idle_timeout: Duration) -> Result<()> {
    use std::io::{BufRead, Write};
    use std::sync::mpsc;
    use std::thread;

    let mut port = serialport::new(port_name, baud)
        .timeout(Duration::from_millis(20))
        .open()
        .with_context(|| format!("打开串口 {port_name} 失败"))?;
    if port.bytes_to_read().unwrap_or(0) > 0 {
        let _ = drain_idle(&mut port, 0.05, 20);
    }
    port.write_all(b"DBG\n").context("发送 DBG 失败")?;
    if idle_timeout.is_zero() {
        eprintln!("===== session 已进入 DBG（quit/exit 退出，空闲超时已关闭）=====");
    } else {
        eprintln!(
            "===== session 已进入 DBG（quit/exit 退出，{} 秒无输入自动退出）=====",
            idle_timeout.as_secs()
        );
    }
    print!("{}", drain_idle(&mut port, 0.5, 50));

    // stdin 独立线程：主线程要同时等命令和做空闲计时，不能阻塞在读 stdin 上
    let (tx, rx) = mpsc::channel::<String>();
    thread::spawn(move || {
        for line in std::io::stdin().lock().lines() {
            match line {
                Ok(l) => {
                    if tx.send(l).is_err() {
                        break;
                    }
                }
                Err(_) => break,
            }
        }
    });

    loop {
        let recv = if idle_timeout.is_zero() {
            rx.recv().map_err(|_| mpsc::RecvTimeoutError::Disconnected)
        } else {
            rx.recv_timeout(idle_timeout)
        };
        match recv {
            Ok(raw) => {
                let cmd = raw.trim();
                if cmd.is_empty() {
                    continue;
                }
                if cmd == "quit" || cmd == "exit" {
                    break;
                }
                port.write_all(format!("{cmd}\n").as_bytes())
                    .context("发送命令失败")?;
                let head = cmd.split_whitespace().next().unwrap_or("");
                let slow = cmd.contains(" save") || cmd.contains(" erase") || head == "flash";
                let (max_s, idle_ms) = if slow {
                    (15.0, 3500)
                } else {
                    match head {
                        "datalog" | "flowdump" => (5.5, 400),
                        "vars" => (1.2, 80),
                        _ => (1.2, 45),
                    }
                };
                print!("{}", drain_idle(&mut port, max_s, idle_ms));
                std::io::stdout().flush().ok();
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                eprintln!(
                    "[空闲 {} 秒无输入，自动退出并恢复遥测]",
                    idle_timeout.as_secs()
                );
                break;
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    // 三条退出路径都发 exit，确保固件回到遥测
    let _ = port.write_all(b"exit\n");
    Ok(())
}

fn main() -> ExitCode {
    let run = || -> Result<()> {
        let (cmd, opts, positional) = parse_args()?;
        // anocom 的第 1 个位置参数是子命令，不能当端口名
        let port = opts
            .get("port")
            .cloned()
            .or_else(|| {
                // dbg/session 的位置参数是命令不是端口；anocom 同理是子命令
                if cmd == "anocom" || cmd == "dbg" || cmd == "session" {
                    None
                } else {
                    positional.first().cloned()
                }
            })
            .unwrap_or_else(|| "AUTO".to_string()); // AUTO = 扫描找能进 DBG 的串口（仅 dbg）
        let baud: u32 = opts
            .get("baud")
            .map(|s| s.parse())
            .transpose()
            .context("--baud 不是整数")?
            .unwrap_or(BAUD_DEFAULT);

        match cmd.as_str() {
            "monitor" => {
                let seconds: f64 = opts
                    .get("seconds")
                    .map(|s| s.parse())
                    .transpose()
                    .context("--seconds 不是数字")?
                    .unwrap_or(10.0);
                let threshold: f64 = opts
                    .get("threshold-us")
                    .map(|s| s.parse())
                    .transpose()
                    .context("--threshold-us 不是数字")?
                    .unwrap_or(2500.0);
                run_monitor(&port, baud, seconds, threshold, opts.contains_key("json"))
            }
            "dbg" => {
                if positional.is_empty() {
                    bail!("dbg 至少需要一条命令，例如: hilmon dbg \"health\"");
                }
                let port = if port == "AUTO" { find_dbg_port(baud)? } else { port };
                run_dbg(&port, baud, &positional)
            }
            "session" => {
                let idle_secs: u64 = opts
                    .get("idle-timeout")
                    .map(|s| s.parse())
                    .transpose()
                    .context("--idle-timeout 不是整数秒")?
                    .unwrap_or(300);
                let port = if port == "AUTO" { find_dbg_port(baud)? } else { port };
                run_session(&port, baud, Duration::from_secs(idle_secs))
            }
            "anocom" => {
                let sub = positional.first().cloned().unwrap_or_default();
                if sub.is_empty() {
                    bail!(
                        "anocom 需要子命令: params / param-info <id> / param-get <id> / param-set <id> <val> / vars / var-info <id>"
                    );
                }
                let rest: Vec<String> = positional.iter().skip(1).cloned().collect();
                run_anocom(&port, baud, &sub, &rest)
            }
            "selftest" => run_selftest(),
            other => bail!("未知子命令 {other}（可用: monitor / dbg / selftest）"),
        }
    };

    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("hilmon 错误: {e:#}");
            ExitCode::FAILURE
        }
    }
}