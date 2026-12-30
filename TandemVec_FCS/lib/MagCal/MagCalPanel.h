/**
 * @file MagCalPanel.h
 * @module 磁标定 / 地面 DBG
 * @brief LinkHub 校准事务。只在命令处理时组包，不往飞行遥测任务增加负载。
 * @details 小端 32 位字按字节转十六进制，命令和快照各自校验 CRC32。分片只更新暂存区。
 * @frame 芯片系，行优先 @units µT、ms、无量纲
 * @ref MagCalMath.h 正定平方根与 MagCalStore.h v1 记录
 * @test test_mag_panel.cpp
 */
#pragma once
#include "MagCalStore.h"

namespace magcal {
inline void packParams(uint32_t *dst, const MagCalParams &p)
{
    memcpy(dst,p.hardIron,12);
    memcpy(dst+3,p.softIron,36);
    memcpy(dst+12,&p.scale,4);
}

// 手工写入只接受保持当前芯片轴向的校正，避免把旋转、镜像或 FRD 轴表写成软铁矩阵。
inline bool manualParams(const uint32_t *src, const MagCalParams &base, MagCalParams &p)
{
    memcpy(p.hardIron,src,12);
    memcpy(p.softIron,src+3,36);
    memcpy(&p.scale,src+12,4);
    p.valid=true;
    if (!paramsSanity(p) || p.scale<15 || p.scale>100) return false;
    float before[3][3], after[3][3];
    if (!orientation(base,before) || !orientation(p,after,true)) return false;
    for (int i=0;i<3;i++) {
        if (fabsf(p.hardIron[i])>200) return false;
        for (int j=0;j<3;j++)
            if (!(fabsf(before[i][j]-after[i][j])<0.001f)) return false;
    }
    return true;
}

class Panel {
    enum Action { Read, Guide, Free, Stop, Fit, Save, Load, Part=10, Apply=17 };
    uint32_t parts[14]{}, owner=0, next=0, since=0, base=0, manualRev=0;
    bool manual=false;
    static int digit(char c) { return c>='0' && c<='9' ? c-'0' : c>='a' && c<='f' ? c-'a'+10 : -1; }
public:
    template<class Sensor, class Port>
    void command(Sensor &m, Port &port, const char *args, bool blocked, uint32_t now)
    {
        uint32_t q[6]{};
        if (strlen(args)!=sizeof(q)*2) return;
        for (unsigned i=0;i<sizeof(q);i++) {
            int a=digit(args[i*2]), b=digit(args[i*2+1]);
            if (a<0 || b<0) return;
            reinterpret_cast<uint8_t*>(q)[i]=uint8_t(a*16+b);
        }
        if (q[5]!=crc32(q,20)) return;
        const uint32_t op=q[1];
        uint32_t r[45]={q[0],op};
        auto snapshot=[&]() {
            MagCalParams flash{};
            const bool valid=storeLoad(flash);
            const auto field=m.sampleFRD();
            const float norm=sqrtf(field.x*field.x+field.y*field.y+field.z*field.z);
            const auto &st=m.guideFitStats();
            r[3]=uint32_t(m.chip());
            r[4]=field.seq ? uint32_t(now-field.timestamp_us)/1000u : 0xffffffffu;
            r[5]=uint32_t(m.guideStage()); r[6]=m.guideReason(); r[7]=m.guideMasks();
            r[8]=m.calValid() | (valid<<1) | (m.calCollecting()<<2) | (m.guideActive()<<3) |
                 (m.guideResultReady()<<4) | (m.saveReady()<<5) | (m.freeReady()<<6) |
                 ((manual && m.calRevision()==manualRev)<<7) | (blocked<<8);
            r[9]=m.calSampleCount(); r[10]=st.count;
            const float metrics[]={st.residualRms,st.eigRatio,st.coverageRatio,st.fieldMagUt,norm};
            memcpy(r+11,metrics,sizeof(metrics));
            r[16]=m.calRevision();
            memset(r+17,0,104);
            if (m.calValid()) packParams(r+17,m.calParams());
            if (valid) packParams(r+30,flash);
            // 绑定操作者确认的参数集、轮次、采集及解锁态，忽略样本数和龄期。
            r[43]=crc32(r+16,27*4)^r[8];
        };
        snapshot();
        const bool busy=(r[8]&12)!=0;
        if (op==Read) { /* 不改变标定状态 */ }
        else if (blocked) r[2]=1;
        else if (q[2]!=r[43]) r[2]=2;
        else if (op==Stop) { m.calStop(); m.guideStop(); }
        else if (!m.isPresent() || r[4]>500) r[2]=3;
        else if (busy && !(op==Fit && m.calCollecting())) r[2]=4;
        else if (op==Guide) { if (!m.guideStart(true)) r[2]=3; }
        else if (op==Free) { if (!m.calStart()) r[2]=3; }
        else if (op==Fit) {
            if (!m.freeReady() || m.calSampleCount()<MagCalCollector::kMinSamples) r[2]=5;
            else m.fitAndApply(); // 拒绝时仍返回完整的诊断结果
        } else if (op==Save) {
            if (!(r[8] & (32|128))) r[2]=6;
            else if (!(r[8]&2) || memcmp(r+17,r+30,52)!=0) {
                const auto &st=m.guideFitStats();
                if (!storeSave(m.calParams(),st.count,st.residualRms)) r[2]=7;
            }
        } else if (op==Load) {
            MagCalParams p{};
            if (!storeLoad(p) || !m.setCal(p)) r[2]=8;
            else m.guideStop();
        } else if (op>=Part && op<=Apply) {
            if (op==Part) { owner=q[0]; next=Part; since=now; base=q[2]; }
            if (op!=next || owner!=q[0] || base!=q[2] || uint32_t(now-since)>15000000u) r[2]=9;
            else if (op<Apply) {
                memcpy(parts+2*(op-Part),q+3,8);
                ++next;
            } else {
                next=0;
                MagCalParams p{};
                if (q[3]!=crc32(parts,52) || !manualParams(parts,m.calParams(),p) || !m.setCal(p)) r[2]=10;
                else { m.guideStop(); manual=true; manualRev=m.calRevision(); }
            }
        } else r[2]=11;
        if (op!=Read && op<Part) next=0;
        if (op!=Read) snapshot();
        if (op==Save && !r[2] && (!(r[8]&2) || memcmp(r+17,r+30,52)!=0)) r[2]=7;
        r[44]=crc32(r,44*4);
        static const char hex[]="0123456789abcdef";
        char reply[sizeof(r)*2+1];
        for (unsigned i=0;i<sizeof(r);i++) {
            const uint8_t c=reinterpret_cast<const uint8_t*>(r)[i];
            reply[2*i]=hex[c>>4]; reply[2*i+1]=hex[c&15];
        }
        reply[sizeof(r)*2]=0;
        port.print("[DBG] MC2 "); port.println(reply);
    }
};
} // namespace magcal
