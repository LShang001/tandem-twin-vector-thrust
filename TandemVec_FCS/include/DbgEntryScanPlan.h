/**
 * @file    DbgEntryScanPlan.h
 * @module  固件/通信/DBG入口扫描
 * @brief   将 AnoCom 100ms 半帧超时复位前移到 receiveData 与 DBG 文本扫描之前，统一同拍执行顺序
 * @frame   N/A
 * @units   时间 ms
 *
 * @details 不变量与设计取舍（2026-12-29 真板 LR24 数传注入实验修正）：
 *   - DBG 模式或 MAVLink 模式不触发 AnoCom 复位，也不跑 DBG 文本扫描；
 *   - 超时阈值保持原设计的 100 ms，不缩短为 20 ms：LR24 无线电台按约 20~30 ms 窗口聚合
 *     上行字节，正常参数帧分包间隔可能达到 20~30 ms，20 ms 会误清正常跨包参数帧；
 *   - 超时判定只看 rx_stalled 连续保持时长，不看当前 available：因为 handleAnoCom 以
 *     200 Hz 调用 receiveData()，串口可读字节每拍即被消费，若半帧连续 100 ms 未凑齐即代表断流；
 *   - 超时复位必须在 DBG 文本扫描与随后的 AnoCom.receiveData() 之前执行：原实现放在末尾
 *     receiveData() 之后，导致刚满 100 ms 的边界拍上 DBG\n 先被 receiveData() 读进残帧销毁。
 *     前移到最前面后，超时同拍先清残帧，随后 DBG 扫描即可捕获同包/刚到的 DBG\n；
 *   - 未超时窗口内与半帧同包到达的首包 DBG\n 受参数帧完整性保护限制可能未触发进入，
 *     由上位机进 DBG 时的 ver 探针确认 + 120 ms 间隔自动重发兜底（重发跨过 100 ms 残帧超时）。
 *
 * @ref TandemVec_FCS/test_host/test_dbg_entry_scan_plan.cpp
 */

#pragma once
#include <cstdint>

namespace bfs {
namespace comm {

constexpr uint32_t kAnoRxStallTimeoutMs = 100;

struct DbgScanArbitration
{
    bool reset_rx = false;
    uint32_t next_stall_since_ms = 0;
    bool run_dbg_scan = false;
};

inline DbgScanArbitration arbitrateAnoRxStall(bool dbg_mode, bool mav_active, bool rx_stalled,
                                              uint32_t now_ms, uint32_t stall_since_ms,
                                              uint32_t timeout_ms = kAnoRxStallTimeoutMs)
{
    DbgScanArbitration out{};
    if (dbg_mode || mav_active)
    {
        return out;
    }

    if (!rx_stalled)
    {
        out.run_dbg_scan = true;
        out.next_stall_since_ms = 0;
        return out;
    }

    uint32_t since = stall_since_ms;
    if (since == 0)
    {
        since = now_ms;
        // now_ms 本身恰为 0 时存 0 下拍重入仍等价（起点差最多 1ms，远小于 100ms 阈值）
    }
    out.next_stall_since_ms = since;
    if (static_cast<uint32_t>(now_ms - since) >= timeout_ms)
    {
        out.reset_rx = true;
        out.run_dbg_scan = true;
        out.next_stall_since_ms = 0;
    }
    return out;
}

} // namespace comm
} // namespace bfs
