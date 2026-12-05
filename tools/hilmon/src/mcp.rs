//! hilmon-mcp —— 飞控 UART8 调试通道的 MCP server（stdio 传输，即用即开）
//!
//! @file    mcp.rs
//! @brief   把荣耀机上 hilmon.exe 的 UART8 调试能力包装成 MCP 工具，供 DSH 直接调用
//! @details DSH 在工具调用时按需 spawn 本进程，会话结束即销毁，无常驻服务。
//!          每个工具内部执行一次 `ssh magicbook <hilmon.exe ...>`，解析其固定格式输出，
//!          返回结构化 JSON（MCP content）。
//! @note    串口在荣耀机的 COM13（板载 CH343，UART8/USB-C）；固件需编译
//!          -DBFS_DBG_USB_SERIAL8 与 -DBFS_ANOCOM_ON_USB（env CoaxialVTVL_ICM45686_Dbg）。
//! @ref     TandemVec_FCS/platformio.ini、TandemVec_FCS/src/communication.cpp

use std::io::{BufRead, Write};
use std::process::Command;

use serde_json::{json, Value};

const HILMON: &str = "C:/Users/12631/hilmon/hilmon.exe";
const SSH_HOST: &str = "magicbook";
const PORT: &str = "COM13";

/// 工具清单（inputSchema 使用 JSON Schema 子集）
fn tool_list() -> Value {
    json!([
        {
            "name": "fcs_health",
            "description": "飞控一键健康巡检：机型/解锁/CPU/IMU/GNSS/EKF/链路。走 UART8 DBG 控制台。",
            "inputSchema": {"type": "object", "properties": {}, "additionalProperties": false}
        },
        {
            "name": "fcs_dbg",
            "description": "执行任意 DBG 控制台命令（health/tasks/ver/param list/vars list/i2cscan/magcal/ubxstat/ekfbias/imuraw/flash 等）。多条命令用数组传入。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "commands": {
                        "type": "array",
                        "items": {"type": "string"},
                        "description": "每条为一个完整命令，如 \"vars list\"、\"param get 0\""
                    }
                },
                "required": ["commands"],
                "additionalProperties": false
            }
        },
        {
            "name": "fcs_param_count",
            "description": "读固件参数注册表条数（AnoCom 0xE0 CMD 0x01）。",
            "inputSchema": {"type": "object", "properties": {}, "additionalProperties": false}
        },
        {
            "name": "fcs_param_info",
            "description": "按 ID 读参数名称与类型（AnoCom 0xE0 CMD 0x03）。",
            "inputSchema": {
                "type": "object",
                "properties": {"id": {"type": "integer", "minimum": 0, "maximum": 65535}},
                "required": ["id"],
                "additionalProperties": false
            }
        },
        {
            "name": "fcs_param_get",
            "description": "按 ID 读参数当前值（AnoCom 0xE0 CMD 0x02）。",
            "inputSchema": {
                "type": "object",
                "properties": {"id": {"type": "integer", "minimum": 0, "maximum": 65535}},
                "required": ["id"],
                "additionalProperties": false
            }
        },
        {
            "name": "fcs_param_set",
            "description": "按 ID 写参数并读回验证（AnoCom 0xE1）。写入下一拍生效，重启不持久化。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "id": {"type": "integer", "minimum": 0, "maximum": 65535},
                    "value": {"type": "number"}
                },
                "required": ["id", "value"],
                "additionalProperties": false
            }
        },
        {
            "name": "fcs_vars_count",
            "description": "读 AnoVars 变量注册表条数（AnoCom 0xF3 CMD 0x01）。",
            "inputSchema": {"type": "object", "properties": {}, "additionalProperties": false}
        },
        {
            "name": "fcs_var_info",
            "description": "按 ID 读变量名称与类型（AnoCom 0xF3 CMD 0x02）。",
            "inputSchema": {
                "type": "object",
                "properties": {"id": {"type": "integer", "minimum": 0, "maximum": 65535}},
                "required": ["id"],
                "additionalProperties": false
            }
        },
        {
            "name": "fcs_monitor",
            "description": "采集窗口内 [NAVP] 导航打点：间隔抖动、单拍耗时均值/峰值、超阈值次数。",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "seconds": {"type": "number", "minimum": 1, "maximum": 120, "default": 10},
                    "threshold_us": {"type": "number", "minimum": 100, "default": 2500}
                },
                "additionalProperties": false
            }
        }
    ])
}

/// 调一次 ssh + hilmon，返回 stdout
fn run_hilmon(args: &[String]) -> Result<String, String> {
    let quoted: Vec<String> = args
        .iter()
        .map(|a| {
            if a.contains(' ') || a.contains('"') {
                format!("\"{}\"", a.replace('"', ""))
            } else {
                a.clone()
            }
        })
        .collect();
    let remote = format!("{HILMON} {}", quoted.join(" "));
    let out = Command::new("ssh")
        .args([
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=6",
            SSH_HOST,
            &remote,
        ])
        .output()
        .map_err(|e| format!("ssh 启动失败: {e}"))?;
    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    if !out.status.success() && stdout.trim().is_empty() {
        return Err(format!(
            "hilmon 失败(exit {}): {}",
            out.status.code().unwrap_or(-1),
            stderr.trim()
        ));
    }
    Ok(stdout)
}

/// 取 `key=value` 里的值
fn kv<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let pat = format!("{key}=");
    let idx = line.find(&pat)?;
    let rest = &line[idx + pat.len()..];
    Some(rest.split_whitespace().next().unwrap_or(""))
}

/// 解析 `param id=0 type=8 name=att_roll.kp`
fn parse_param_info(s: &str) -> Result<Value, String> {
    Ok(json!({
        "id": kv(s, "id").and_then(|v| v.parse::<u32>().ok()),
        "type": kv(s, "type").and_then(|v| v.parse::<u32>().ok()),
        "name": s.split("name=").nth(1).map(|v| v.trim().to_string()),
    }))
}

fn tool_call(name: &str, args: &Value) -> Result<String, String> {
    // 注意：--port 与端口号必须是两个独立 argv；拼成 "--port COM13" 一个参数会被
    // hilmon 当成未知选项，端口值被误吞成子命令（2026-12-05 实测踩到）。
    let base = |sub: &str| vec![sub.to_string(), "--port".to_string(), PORT.to_string()];
    match name {
        "fcs_health" => {
            let mut a = base("dbg");
            a.push("health".into());
            run_hilmon(&a)
        }
        "fcs_dbg" => {
            let cmds = args
                .get("commands")
                .and_then(|v| v.as_array())
                .ok_or("commands 必须是字符串数组")?;
            let mut a = base("dbg");
            for c in cmds {
                a.push(c.as_str().ok_or("commands 元素必须是字符串")?.to_string());
            }
            run_hilmon(&a)
        }
        "fcs_param_count" => {
            let mut a = base("anocom");
            a.push("params".into());
            let out = run_hilmon(&a)?;
            let n = kv(out.trim(), "param_count")
                .and_then(|v| v.parse::<u32>().ok())
                .ok_or_else(|| format!("无法解析参数条数: {out}"))?;
            Ok(format!("参数注册表 {n} 条"))
        }
        "fcs_param_info" => {
            let id = args.get("id").and_then(|v| v.as_u64()).ok_or("缺 id")?;
            let mut a = base("anocom");
            a.push("param-info".into());
            a.push(id.to_string());
            let out = run_hilmon(&a)?;
            let parsed = parse_param_info(out.trim())?;
            Ok(serde_json::to_string(&parsed).unwrap_or(out))
        }
        "fcs_param_get" => {
            let id = args.get("id").and_then(|v| v.as_u64()).ok_or("缺 id")?;
            let mut a = base("anocom");
            a.push("param-get".into());
            a.push(id.to_string());
            let out = run_hilmon(&a)?;
            let v = kv(out.trim(), "value")
                .and_then(|v| v.parse::<f64>().ok())
                .ok_or_else(|| format!("无法解析参数值: {out}"))?;
            Ok(format!("param id={id} value={v}"))
        }
        "fcs_param_set" => {
            let id = args.get("id").and_then(|v| v.as_u64()).ok_or("缺 id")?;
            let val = args.get("value").and_then(|v| v.as_f64()).ok_or("缺 value")?;
            let mut a = base("anocom");
            a.push("param-set".into());
            a.push(id.to_string());
            a.push(format!("{val}"));
            run_hilmon(&a)
        }
        "fcs_vars_count" => {
            let mut a = base("anocom");
            a.push("vars".into());
            let out = run_hilmon(&a)?;
            let n = kv(out.trim(), "var_count")
                .and_then(|v| v.parse::<u32>().ok())
                .ok_or_else(|| format!("无法解析变量条数: {out}"))?;
            Ok(format!("变量注册表 {n} 条"))
        }
        "fcs_var_info" => {
            let id = args.get("id").and_then(|v| v.as_u64()).ok_or("缺 id")?;
            let mut a = base("anocom");
            a.push("var-info".into());
            a.push(id.to_string());
            let out = run_hilmon(&a)?;
            let parsed = json!({
                "id": kv(out.trim(), "id").and_then(|v| v.parse::<u32>().ok()),
                "type": kv(out.trim(), "type").and_then(|v| v.parse::<u32>().ok()),
                "name": out.trim().split("name=").nth(1).map(|v| v.trim().to_string()),
            });
            Ok(serde_json::to_string(&parsed).unwrap_or(out))
        }
        "fcs_monitor" => {
            let secs = args
                .get("seconds")
                .and_then(|v| v.as_f64())
                .unwrap_or(10.0)
                .clamp(1.0, 120.0);
            let thr = args
                .get("threshold_us")
                .and_then(|v| v.as_f64())
                .unwrap_or(2500.0);
            let mut a = base("monitor");
            a.push("--seconds".into());
            a.push(format!("{secs}"));
            a.push("--threshold-us".into());
            a.push(format!("{thr}"));
            a.push("--json".into());
            run_hilmon(&a)
        }
        other => Err(format!("未知工具 {other}")),
    }
}

fn send(out: &mut impl Write, msg: &Value) {
    let line = serde_json::to_string(msg).unwrap_or_else(|_| "{}".to_string());
    let _ = writeln!(out, "{line}");
    let _ = out.flush();
}

fn reply(out: &mut impl Write, id: Value, result: Value) {
    send(
        out,
        &json!({"jsonrpc": "2.0", "id": id, "result": result}),
    );
}

fn reply_error(out: &mut impl Write, id: Value, code: i64, message: &str) {
    send(
        out,
        &json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": message}}),
    );
}

fn main() {
    let stdin = std::io::stdin();
    let mut stdout = std::io::stdout();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let Ok(req) = serde_json::from_str::<Value>(&line) else {
            continue;
        };
        let method = req.get("method").and_then(|v| v.as_str()).unwrap_or("");
        let id = req.get("id").cloned();

        match method {
            "initialize" => {
                if let Some(id) = id {
                    reply(
                        &mut stdout,
                        id,
                        json!({
                            "protocolVersion": "2024-11-05",
                            "capabilities": {"tools": {}},
                            "serverInfo": {"name": "fcs-u8", "version": "0.1.0"}
                        }),
                    );
                }
            }
            "notifications/initialized" | "initialized" => {}
            "ping" => {
                if let Some(id) = id {
                    reply(&mut stdout, id, json!({}));
                }
            }
            "tools/list" => {
                if let Some(id) = id {
                    reply(&mut stdout, id, json!({"tools": tool_list()}));
                }
            }
            "tools/call" => {
                let Some(id) = id else { continue };
                let name = req
                    .pointer("/params/name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let args = req
                    .pointer("/params/arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                match tool_call(name, &args) {
                    Ok(text) => reply(
                        &mut stdout,
                        id,
                        json!({"content": [{"type": "text", "text": text}], "isError": false}),
                    ),
                    Err(e) => reply(
                        &mut stdout,
                        id,
                        json!({"content": [{"type": "text", "text": e}], "isError": true}),
                    ),
                }
            }
            _ => {
                if let Some(id) = id {
                    reply_error(&mut stdout, id, -32601, "method not found");
                }
            }
        }
    }
}