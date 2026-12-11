/**
 * @file    ComplementaryFilter.h
 * @module  固件/传感器（一阶互补滤波）
 * @brief   对单路标量传感器做一阶互补（指数）低通，可在线改系数
 * @details 输入：新采样值；处理：y ← α·x + (1−α)·y（递归一阶低通）；
 *          输出：滤波值。`initialize()` 用首帧值避免从 0 爬升；
 *          `setAlpha()` 只改系数、保留状态（调参无扰）。
 * @theory  一阶低通/互补滤波：α 与时间常数满足 α = dt/(τ+dt)；
 *          高频噪声衰减、低频保持，用于加速度计/陀螺的采样前平滑
 *          @ref REF-121 §2.2.1 p.33（量测预处理的低通形式）
 * @frame   N/A（标量通道，无坐标系）
 * @units   无量纲（输入输出同单位；本工程加速度 g、角速度 dps）
 * @note    α 越接近 1 越信任新值（响应快、抑制弱）；本工程在
 *          `initImu()` 用静止均值初始化，避免上电阶跃。
 * @see     `sensor_imu.cpp` 的 `accelXFilter` 等、`initImu()`
 */

#ifndef ComplementaryFilter_h
#define ComplementaryFilter_h

/**
 * @brief 互补滤波器类，用于对传感器数据进行滤波处理。
 *
 * 互补滤波器结合了两种不同特性的传感器数据。例如，它可以将加速度计的短期
 * 响应与陀螺仪的长期稳定性结合起来，以获得更准确的姿态估计。
 */
class ComplementaryFilter
{
private:
    // 与 Arduino constrain 保持相同的比较顺序和边界语义。
    static float limitAlpha(float value)
    {
        return value < 0.0f ? 0.0f : value > 1.0f ? 1.0f : value;
    }

    float alpha;             /**< 滤波系数，取值范围为 [0, 1]。alpha 越接近 1，滤波器越信任当前输入值，响应越快，但滤波效果越弱；alpha 越接近 0，滤波器越信任上一次的滤波结果，响应越慢，但滤波效果越强。*/
    float lastFilteredValue; /**< 上一次的滤波结果，用于递归计算新的滤波值。*/

public:
    /**
     * @brief 构造函数
     *
     * @param filterCoefficient 滤波系数，取值范围为 [0, 1]，建议的典型值为 0.9 - 0.999。
     *                          如果传入的值不在 [0, 1] 范围内，将被限制在 [0, 1] 内。
     * @param initialValue      可选参数，用于初始化滤波器的初始值。如果未提供，则初始值为 0。
     */
    ComplementaryFilter(float filterCoefficient, float initialValue = 0.0f)
    {
        // 限制 alpha 的取值范围为 [0, 1]
        alpha = limitAlpha(filterCoefficient);
        lastFilteredValue = initialValue;
    }

    /**
     * @brief 对新的输入值进行滤波处理。
     *
     * @param currentValue 新的输入值。
     * @return 滤波后的值。
     */
    float filter(float currentValue)
    {
        // 使用互补滤波器的公式进行滤波
        lastFilteredValue = alpha * currentValue + (1 - alpha) * lastFilteredValue;
        return lastFilteredValue;
    }

    /**
     * @brief 使用第一个输入值初始化滤波器。
     *
     * 这可以避免初始滤波结果偏向 0 的问题。
     *
     * @param firstValue 第一个输入值，用于初始化 lastFilteredValue。
     */
    void initialize(float firstValue)
    {
        lastFilteredValue = firstValue;
    }

    /**
     * @brief 重置滤波器状态。
     *
     * 将上一次的滤波结果重置为 0。
     */
    void reset()
    {
        lastFilteredValue = 0;
    }

    /**
     * @brief 运行时更新滤波系数（供上位机在线调参）。
     *
     * 只更新 alpha，保留当前滤波状态 lastFilteredValue（无扰切换，
     * 调参瞬间输出不跳变）。
     */
    void setAlpha(float filterCoefficient)
    {
        alpha = limitAlpha(filterCoefficient);
    }
};

#endif
