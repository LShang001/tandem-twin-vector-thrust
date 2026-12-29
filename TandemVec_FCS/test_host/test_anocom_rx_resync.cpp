/**
 * @file    test_anocom_rx_resync.cpp
 * @module  固件测试/AnoCom 接收状态机
 * @brief   验证 AnoCom 超长长度字段立即丢弃，防电台字节干扰卡死残帧吞后续参数与 DBG 命令
 * @frame   N/A
 * @units   字节
 */
#include "AnoComProtocol.h"
#include <cassert>
#include <cstdio>

static int g_rx_cnt = 0;
static uint8_t g_last_func = 0;
static void on_rx(uint8_t func, uint8_t *, uint16_t, uint8_t, uint8_t) {
    ++g_rx_cnt;
    g_last_func = func;
}

class FeedSerial : public Stream {
public:
    uint8_t data[1024]{};
    int n = 0, pos = 0;
    void push(const uint8_t *b, int k) { for (int i = 0; i < k; ++i) data[n++] = b[i]; }
    int available() override { return n - pos; }
    int read() override { return pos < n ? data[pos++] : -1; }
    size_t write(const uint8_t *, size_t len) override { return len; }
};

int main() {
    FeedSerial ser;
    AnoComProtocol ano(&ser);
    ano.setRxCallback(on_rx);

    uint8_t payload[4] = {1, 0, 2, 0};
    uint8_t frame[32];
    uint16_t len = ano.buildFrame(frame, 0, 0x05, 0x03, payload, 4);

    // 1. 合法帧正常进入回调
    ser.push(frame, len);
    ano.receiveData();
    assert(g_rx_cnt == 1 && g_last_func == 0x03);

    // 2. 高字节污染导致 len > 256（0x0505 = 1285）：第 6 字节到达立即复位 _rxIndex
    uint8_t bad[] = {0xAB, 0x05, 0xFF, 0xE1, 0x05, 0x05};
    ser.push(bad, 6);
    ano.receiveData();
    assert(!ano.rxStalled() && "len > 256 must reset at byte 6");

    // 0x0101 刚越过上限，高字节等于 1 也必须拒绝，防止吞掉后续 0x60/0x61。
    bad[4] = bad[5] = 1;
    ser.push(bad, 6);
    ano.receiveData();
    assert(!ano.rxStalled());

    // 紧随其后的完整合法帧必须完整进入回调（不依赖 100ms 断流超时）
    ser.push(frame, len);
    ano.receiveData();
    assert(g_rx_cnt == 2 && g_last_func == 0x03);

    // 3. len == 256 上限合法帧跨拍续传：前 6 字节在流 -> 补剩余 258 字节跨 2 拍 receiveData（单拍上限 256B）收全
    uint8_t big[264];
    uint8_t bd[256] = {0};
    uint16_t blen = ano.buildFrame(big, 0, 0xFF, 0xF1, bd, 256); // dest=0xFF 与 hdr256 一致
    uint8_t hdr256[6];
    for (int i = 0; i < 6; ++i) hdr256[i] = big[i];
    assert(big[4] == 0x00 && big[5] == 0x01); // 0x0100 = 256
    ser.push(hdr256, 6);
    ano.receiveData();
    assert(ano.rxStalled() && "len == 256 is valid and must keep half-frame");
    ser.push(big + 6, blen - 6);
    ano.receiveData(); // 第 1 拍最多读 256 字节（累计 6+250=256，剩 8 字节在串口）
    assert(ano.rxStalled() && "single-call 256B cap leaves last 8 bytes for next tick");
    ano.receiveData(); // 第 2 拍读余下 8 字节完成组帧
    assert(g_rx_cnt == 3 && g_last_func == 0xF1 && !ano.rxStalled());

    std::printf("[PASS] test_anocom_rx_resync: byte-6 oversized reset + immediate next frame recovery + len=256 boundary passed\n");
    return 0;
}
