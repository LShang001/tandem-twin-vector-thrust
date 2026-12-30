/** @file test_mag_panel.cpp
 * @module 宿主回归 / 磁标定
 * @brief 实际参数分片、暂存与读回逻辑，模拟传感器及 Flash 故障。
 * @details --pipe 额外提供 LinkHub 可调用的行协议对端。
 * @frame 磁传感器原始轴序（芯片系） @units µT、µs
 */
#include <cassert>
#include <cstdio>
#include <string>
#include "MagCalPanel.h"
#include "MagCalGuide.h"
namespace magcal {
static MagCalParams flash{};
static int writes=0;
static bool corrupt=false;
bool storeLoad(MagCalParams &p) { p=flash; return p.valid; }
bool storeSave(const MagCalParams &p,uint16_t,float) {
    ++writes; flash=p;
    if (corrupt) flash.hardIron[1]+=1;
    return true;
}
}
using namespace magcal;
struct Sensor {
    MagCalParams ram{};
    MagCalStats stats{};
    uint32_t rev=1;
    bool active=false, ready=false, passed=false;
    struct Field {float x=24,y=0,z=32;unsigned seq=1,timestamp_us=0;};
    Field sampleFRD() const { return {}; }
    bool isPresent() const { return true; }
    unsigned chip() const { return 1; }
    unsigned guideStage() const { return active ? 1:0; }
    unsigned guideReason() const { return 0; }
    unsigned guideMasks() const { return active ? 0x5b:0; }
    bool guideActive() const { return active; }
    bool calValid() const { return ram.valid; }
    bool calCollecting() const { return false; }
    bool guideResultReady() const { return ready; }
    bool saveReady() const { return passed; }
    bool freeReady() const { return false; }
    uint32_t calSampleCount() const { return 80; }
    MagCalStats guideFitStats() const { return stats; }
    MagCalParams calParams() const { return ram; }
    uint32_t calRevision() const { return rev; }
    void calStop() {}
    void guideStop() { active=false; }
    bool guideStart(bool) { ++rev; active=true; return true; }
    bool calStart() { return false; }
    bool setCal(const MagCalParams &p) { ram=p; ++rev; return true; }
    void fitAndApply() {}
};
struct Port {
    std::string reply;
    void print(const char *s) { reply=s; }
    void println(const char *s) { reply+=s; }
};
int main(int argc,char **argv) {
    // 只允许显式覆盖本模块记录。冷启动不认残缺 magic，更不能擦除同扇区的其它数据。
    static uint8_t sector[kSectorBytes];
    memset(sector,0xff,sizeof(sector));
    assert(mayReplaceRecord(sector,sizeof(sector)));
    FlashRecord old{};
    memcpy(old.magic,kMagic,4); old.version=1; old.sampleCount=400; old.scale=46.6293f;
    old.crc32=crc32(&old,offsetof(FlashRecord,crc32));
    memcpy(sector,&old,sizeof(old));
    assert(mayReplaceRecord(sector,sizeof(sector)));
    memset(sector,0xff,4);
    assert(mayReplaceRecord(sector,sizeof(sector)) && sector[0]==0xff);
    sector[10]^=1; assert(!mayReplaceRecord(sector,sizeof(sector))); sector[10]^=1;
    sector[sizeof(sector)-1]=0; assert(!mayReplaceRecord(sector,sizeof(sector)));
    assert(!mayReplaceRecord(sector,96));
    Sensor sensor;
    Panel panel;
    Port port;
    if(argc==2 && !strcmp(argv[1],"--pipe")) {
        char line[128];
        while(fgets(line,sizeof(line),stdin)) {
            line[strcspn(line,"\r\n")]=0;
            port.reply.clear();
            panel.command(sensor,port,line,false,100);
            puts(port.reply.c_str()); fflush(stdout);
        }
        return 0;
    }
    uint32_t r[45]{}, token=0, id=1, now=0;
    auto send=[&](unsigned op,unsigned a=0,unsigned b=0,bool blocked=false) {
        uint32_t q[]={id,op,token,a,b,0};
        q[5]=crc32(q,20);
        char line[49];
        for(int i=0;i<24;i++) sprintf(line+i*2,"%02x",reinterpret_cast<uint8_t*>(q)[i]);
        port.reply.clear(); panel.command(sensor,port,line,blocked,now);
        assert(port.reply.size()==370);
        for(int i=0;i<180;i++) {
            unsigned v;
            assert(sscanf(port.reply.c_str()+10+2*i,"%02x",&v)==1);
            reinterpret_cast<uint8_t*>(r)[i]=uint8_t(v);
        }
        assert(r[44]==crc32(r,176)); token=r[43]; return r[2];
    };
    MagCalParams p{};
    p.identity(); p.valid=true; p.scale=50; p.hardIron[0]=3.125f;
    for(int i=0;i<3;i++) p.softIron[i][i]=0.02f;
    uint32_t u[14]{}; packParams(u,p);
    assert(send(0)==0 && send(5)==6 && writes==0);
    assert(send(1,0,0,true)==1 && !sensor.active);
    assert(send(10)==2); // 解锁态变化，先重新读取快照
    assert(send(10)==0 && send(12)==9 && !sensor.ram.valid);
    assert(send(10)==0); ++id; assert(send(11)==9);
    assert(send(10)==0); now=16000000; assert(send(11)==3); now=0;
    auto apply=[&](unsigned checksum) {
        for(int i=0;i<7;i++) assert(send(10+i,u[i*2],u[i*2+1])==0);
        return send(17,checksum);
    };
    assert(apply(1)==10 && !sensor.ram.valid);
    assert(apply(crc32(u,52))==0 && sensor.ram.valid && writes==0);
    assert(send(5)==0 && writes==1 && !memcmp(r+17,r+30,52));
    assert(send(5)==0 && writes==1);
    ++sensor.rev; assert(send(5)==2 && send(5)==6);
    sensor.ready=true; sensor.passed=false; send(0); assert(send(5)==6);
    sensor.ready=false; send(0); p.hardIron[0]=1; packParams(u,p);
    assert(apply(crc32(u,52))==0); corrupt=true;
    assert(send(5)==7 && writes==2);
    assert(send(6)==0 && send(5)==6);
    p.softIron[1][1]=-0.02f; packParams(u,p); assert(apply(crc32(u,52))==10);
    u[4]=0x7fc00000; assert(apply(crc32(u,52))==10);
    puts("PASS mag panel: transactions / failed fit / readback / duplicate / invalid matrix");
}
