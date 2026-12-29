/**
 * @file    test_dbg_entry_scan_plan.cpp
 * @module  固件测试/DBG入口仲裁
 * @brief   锁定 AnoCom 半帧 100ms 超时保护跨包参数帧、超时后同拍先复位再扫 DBG 的确定性顺序
 */
#include "DbgEntryScanPlan.h"
#include <cassert>
#include <cstdio>

using bfs::comm::arbitrateAnoRxStall;
using bfs::comm::kAnoRxStallTimeoutMs;

int main()
{
    static_assert(kAnoRxStallTimeoutMs == 100, "必须保留 100ms 超时，禁止缩到 20ms 误杀 LR24 跨包参数帧");
    // 1. 正常态：无半帧 -> 立即允许 DBG 扫描，不复位
    {
        auto r = arbitrateAnoRxStall(false, false, false, 1000, 0);
        assert(!r.reset_rx && r.run_dbg_scan && r.next_stall_since_ms == 0);
    }
    // 2. 半帧卡死：20ms/50ms/99ms（LR24 跨包窗口）不 reset 且扫 DBG 关闭；满 100ms 同拍先 reset 且立即扫 DBG
    {
        auto s = arbitrateAnoRxStall(false, false, true, 2000, 0);
        uint32_t t0 = s.next_stall_since_ms;
        assert(t0 != 0);
        for (uint32_t d = 1; d < 100; d += 19) {
            auto mid = arbitrateAnoRxStall(false, false, true, t0 + d, t0);
            assert(!mid.reset_rx && !mid.run_dbg_scan && mid.next_stall_since_ms == t0);
        }
        auto due = arbitrateAnoRxStall(false, false, true, t0 + kAnoRxStallTimeoutMs, t0);
        assert(due.reset_rx && due.run_dbg_scan && due.next_stall_since_ms == 0);
    }
    // 3. DBG 模式与 MAVLink 模式不碰 AnoCom 状态、不跑 DBG 扫描
    {
        assert(!arbitrateAnoRxStall(true, false, true, 9999, 9000).run_dbg_scan);
        assert(!arbitrateAnoRxStall(false, true, true, 9999, 9000).run_dbg_scan);
        assert(!arbitrateAnoRxStall(true, false, true, 9999, 9000).reset_rx);
        assert(!arbitrateAnoRxStall(false, true, true, 9999, 9000).reset_rx);
        assert(!arbitrateAnoRxStall(true, false, false, 9999, 0).run_dbg_scan);
    }
    // 4. now_ms == 0 边界哨兵不混乱
    {
        auto a0 = arbitrateAnoRxStall(false, false, true, 0, 0);
        assert(!a0.reset_rx && a0.next_stall_since_ms == 0);
        // 下拍（5ms 后）仍传 0 哨兵，函数以当前 now=5 重新锚定 since=5，后续不会提前超时
        auto a5 = arbitrateAnoRxStall(false, false, true, 5, a0.next_stall_since_ms);
        assert(!a5.reset_rx && a5.next_stall_since_ms == 5);
        assert(!arbitrateAnoRxStall(false, false, true, 5 + 99, a5.next_stall_since_ms).reset_rx);
        assert(arbitrateAnoRxStall(false, false, true, 5 + 100, a5.next_stall_since_ms).reset_rx);
    }
    // 5. millis() 32 位无符号回绕仍正确判定
    {
        auto s1 = arbitrateAnoRxStall(false, false, true, 0xFFFFFFF0u, 0);
        auto s2 = arbitrateAnoRxStall(false, false, true, 120u, s1.next_stall_since_ms); // 136ms
        assert(s2.reset_rx && s2.run_dbg_scan);
    }
    std::printf("[PASS] test_dbg_entry_scan_plan: 5 组 100ms 半帧保护与同拍复位仲裁用例全部通过\n");
    return 0;
}
