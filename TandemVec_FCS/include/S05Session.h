/**
 * @file S05Session.h
 * @module 飞控/共轴机载制导/握手
 * @brief 一次允许、一次请求、首帧确认和失效退出。只消费导航任务已经出队的物理 GNSS 历元。
 * @details 没有串口写入或执行器操作。接收诊断回显不会改变授权及指令时间。
 * @frame FRD、位置 NEU、指令 UEN @units ms、µs、m、m/s、m/s²
 * @ref TandemVec_FCS/docs/S05-机载制导协议.md、VER-014
 */
#pragma once
#include "S05Protocol.h"

namespace s05 {
constexpr uint32_t kPeerAgeMs=350u;
constexpr unsigned kHistory=20;

/// 周内时不能用 UTC 日内时间代替。按近 20 帧最早到达的基准估算附加排队时间。
struct Timeline {
  struct Stamp { uint32_t tow,us; } history[kHistory]{};
  unsigned next=0, count=0;
  bool accept(uint32_t tow,uint32_t us,uint32_t &lag) {
    if (tow>=kWeekMs) return false;
    if (count) {
      const auto prev=history[next ? next-1 : kHistory-1];
      if (prev.tow==tow) return false;
      if (us-prev.us>=1000000u) count=next=0;
      else if ((tow+kWeekMs-prev.tow)%kWeekMs>1000u) return false;
    }
    lag=0;
    for (unsigned i=0;i<count;++i) {
      // @formula Δ排队 = max(0, Δ接收时刻 - ΔiTOW)，GPS 周回绕后仍比较正向间隔。
      // @ref S05-机载制导协议 §3。时标单位统一为微秒，差值只对相邻历史窗口有效。
      const uint32_t elapsed=us-history[i].us;
      const uint32_t expected=((tow+kWeekMs-history[i].tow)%kWeekMs)*1000u;
      if (elapsed>expected && elapsed-expected>lag) lag=elapsed-expected;
    }
    history[next]={tow,us};
    if (++next==kHistory) next=0;
    if (count<kHistory) ++count;
    return true;
  }
};

enum class Phase : uint8_t { Locked, Ready, Requesting, Advertised, Tracking };
struct Session {
  Timeline timeline{};
  Epoch epoch{};
  Parser rx{};
  Accel echo{};
  uint32_t receivedMs=0,lagUs=0,lastNav=0,advertisedAt=0,lastCommand=0;
  uint32_t txStates=0,txNav=0,txSkipped=0,observations=0,denied=0,timeouts=0,badEpochs=0;
  bool pending=false, usable=false, hasNav=false, canAuto=false, filtered=false;
  Phase phase=Phase::Locked;

  // 只在收到一个完整的已配对 PVT/EOE 时覆盖副本。既不消费队列又不重读 UBX 正在拼装的字段。
  void capture(const Epoch &sample,bool accepted,uint32_t now,uint32_t nowUs) {
    if (!sane(sample) || !timeline.accept(sample.tow,sample.receiveUs,lagUs)) {
      ++badEpochs;
      usable=false;
      pending=false;
      return;
    }
    epoch=sample;
    const uint32_t queueUs=nowUs-sample.receiveUs;
    receivedMs=now-queueUs/1000u;
    pending=true;
    usable=accepted && sample.fix>=3 && lagUs<kFreshUs && queueUs<kFreshUs-lagUs;
  }
  bool fresh(uint32_t ms,uint32_t us) const {
    return pending && usable && ms-receivedMs<100u && us-epoch.receiveUs<kFreshUs-lagUs;
  }
  bool fixed(uint32_t now) const {
    return usable && epoch.fix==6 && now-receivedMs<kPeerAgeMs &&
        (now-receivedMs)*1000u+lagUs<kPeerAgeMs*1000u;
  }
  bool navDue(uint32_t now) const { return pending || !hasNav || now-lastNav>=kKeepaliveMs; }
  bool requested() const {return phase==Phase::Requesting || phase==Phase::Advertised || phase==Phase::Tracking;}
  bool tracking() const {return phase==Phase::Tracking;}
  void cancel() {
    // 上锁时允许分片的 0xAB 跨控制拍进入回显，任何授权边沿仍丢弃此前的指令半包。
    if (phase!=Phase::Locked) rx.reset();
    phase=Phase::Locked;
  }

  /// 未经定点低档、没有成功报告过本轮请求或定点条件消失，均不得使用历史命令。
  bool control(uint32_t ms,bool safe,bool high,bool filteredHigh,uint32_t timeoutMs) {
    canAuto=safe;
    if (!safe || !fixed(ms)) {
      cancel();
      return false;
    }
    if (!high) {
      if (phase!=Phase::Ready) cancel();
      if (!filteredHigh) phase=Phase::Ready;
      return false;
    }
    if (!filteredHigh) {
      if (phase!=Phase::Ready) cancel();
      return false;
    }
    if (phase==Phase::Ready) { phase=Phase::Requesting;rx.reset(); }
    if ((tracking() && ms-lastCommand>timeoutMs) ||
        (phase==Phase::Advertised && ms-advertisedAt>kPeerAgeMs)) {
      ++timeouts;
      cancel();
    }
    return tracking();
  }
  uint8_t flags(bool isFresh,bool armed,bool guided,bool lever) const {
    return uint8_t((isFresh?Fresh:0) | (armed?Armed:0) | (guided && tracking()?Active:0) |
                   (lever?Lever:0) | (requested()?Request:0));
  }
  void published(uint32_t now,bool isFresh) {
    ++txNav;
    pending=false;
    hasNav=true;
    lastNav=now;
    if (isFresh && phase==Phase::Requesting && fixed(now)) {
      phase=Phase::Advertised;
      advertisedAt=now;
      rx.reset();
    }
  }
  bool command(uint32_t now,bool safe,uint32_t timeoutMs) {
    if (!safe || !fixed(now) || !(phase==Phase::Advertised || tracking()) ||
        (phase==Phase::Advertised && now-advertisedAt>kPeerAgeMs) ||
        (tracking() && now-lastCommand>timeoutMs)) {
      ++denied;
      return false;
    }
    phase=Phase::Tracking;
    lastCommand=now;
    return true;
  }
};
} // namespace s05
