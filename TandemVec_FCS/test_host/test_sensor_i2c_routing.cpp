/** @file test_sensor_i2c_routing.cpp
 * @module 固件/宿主回归
 * @brief 校验磁力计和电流计选择实际总线对象，防止电流计改接后气压计错误提速。
 * @details 覆盖共轴默认装配、旧接线和非共轴默认；不声称硬件应答。
 * @frame N/A @units N/A
 * @ref 电路拓扑参考.md
 */
#include "SensorI2cRouting.h"
#include <cstdio>

int main() {
    int iic1=1, iic2=2;
    auto &mag=sensor_i2c::magnetometer(iic1,iic2);
    auto &meter=sensor_i2c::currentMeter(iic1,iic2);
#if defined(TEST_LEGACY_HARNESS)
    static_assert(BFS_IIC2_SHARED && BFS_FLYINGRC_INA226, "legacy: shared with magnetometer");
    const bool ok=&mag==&iic2 && &meter==&iic1;
#elif defined(BFS_COAXIAL_VTVL)
    static_assert(BFS_IIC2_SHARED && BFS_FLYINGRC_INA226, "shared with INA226");
    const bool ok=&mag==&iic1 && &meter==&iic2;
#else
    static_assert(!BFS_IIC2_SHARED && !BFS_FLYINGRC_INA226, "DPS310 only");
    const bool ok=&mag==&iic1;
#endif
    std::printf("%s mag=IIC%d meter=IIC%d enabled=%d shared=%d\n",ok?"PASS":"FAIL",mag,meter,
                BFS_FLYINGRC_INA226,int(BFS_IIC2_SHARED));
    return ok ? 0 : 1;
}
