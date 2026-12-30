/** @file test_mag_sensor_panel.cpp
 * @module 固件/磁标定宿主回归
 * @brief 用 IST8310 寄存器驱动真实非阻塞采样和三圈拟合，验证旧帧、低覆盖与旧标定隔离。
 * @frame 传感器原始轴序，经共轴轴表映射到 FRD
 * @units µT、µs、m/s²、rad/s
 * @ref MagCalGuide.h、MagSensor.cpp
 */
#include <cassert>
#include <cstdio>
#include "MagSensor.h"
uint32_t g_sil_time_us=0;
SilDelayHook g_sil_delay_hook=nullptr;

int main() {
    MagSensor m;
    TwoWire wire;
    wire.silEnable();
    wire.silSetReg(IST8310_REG_WHO_AM_I,IST8310_CHIP_ID_VAL);
    assert(m.begin(&wire));
    auto frame=[&](int axis,float angle) {
        // FRD 重力方向上的分量 32 µT，水平分量 30 µT。加入硬铁、比例畸变和实际 LSB 量化。
        float a[3]={}, gyro[3]={}, field[3]={};
        a[axis]=9.79f; gyro[axis]=0.8f;
        field[axis]=32; field[(axis+1)%3]=30*cosf(angle); field[(axis+2)%3]=30*sinf(angle);
        uint8_t buf[7]={1};
        const float gain[]={1.04f,-0.95f,-1.02f};
        for(int i=0;i<3;i++) {
            int16_t raw=int16_t(lroundf((gain[i]*field[i]+i-2)/IST8310_SENSITIVITY_UT));
            buf[1+2*i]=uint8_t(raw);buf[2+2*i]=uint8_t(raw>>8);
        }
        wire.silSetBlock(IST8310_REG_STAT1,buf,7);
        for (int j=0;j<10;j++) {
            g_sil_time_us+=1000; m.update(); m.guideUpdate(a,gyro,micros());
        }
    };
    frame(2,0);frame(2,0);
    for (int n=0;n<3;n++) {
        assert(m.guideStart(true));
        const float a[]={0,0,9.79f},g[]={0,0,1};
        m.guideUpdate(a,g,micros());
        assert(m.guideMasks()==0 && m.calSampleCount()==0 && !m.saveReady());
        const int axes[]={2,0,1};
        for(int axis:axes) {
            const auto stage=m.guideStage();
            for(int j=0;j<1800 && m.guideStage()==stage;j++) frame(axis,j*(0.005f+n*0.004f));
            assert(m.guideStage()!=stage);
        }
        const auto st=m.guideFitStats();
        printf("IST8310 n=%u RMS=%.5f coverage=%.4f field=%.2f ready=%d\n",st.count,st.residualRms,st.coverageRatio,st.fieldMagUt,m.saveReady());
        assert(m.saveReady() && st.residualRms<0.01f && st.count>=100);
        assert(m.calStart() && !m.saveReady() && !m.guideResultReady());
        for(int j=0;j<600;j++) frame(2,j*0.01f);
        assert(!m.fitAndApply() && !m.saveReady() && m.calValid());
    }
}
