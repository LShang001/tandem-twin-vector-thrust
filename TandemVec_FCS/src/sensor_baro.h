/**
 * @file    sensor_baro.h
 * @module  固件/气压计采集
 * @brief   声明气压计初始化、调度、相对高度清零与诊断接口
 * @details 板级初始化及测量状态由 sensor_baro.cpp 管理，通过既有固件状态发布测量。
 * @theory  N/A（任务接口）
 * @frame   相对高度竖直向上为正
 * @units   气压 Pa、温度 °C、高度 m、诊断时间 ms
 */
#pragma once

#include "BaroSampleStatus.h"

/**
 * @brief 初始化 DPS310 气压计
 *
 * 配置 IIC2（共享磁力计 400 kHz，独占 1 MHz）并初始化 DPS310：
 * - 地址选择引脚 (PE15) 拉高选择 0x77
 * - 温度测量速率: 1Hz, 过采样率: 4x
 * - 压力测量速率: 128Hz, 过采样率: 2x
 * - 启动连续测量模式并读取初始数据
 * - 计算初始海拔高度并设置零点偏移
 *
 * @return 0 成功, 负值为错误码 (-1002: 初始数据读取超时)
 */
int initDPS310();

/**
 * @brief 读取并处理 DPS310 气压数据
 *
 * 从 DPS310 获取最新的温度和压力数据，经滤波后计算海拔高度。
 * 用滤波后的压力和温度调用 calculateAltitude()，减去零点后再滤波高度。
 *
 * @return true 数据读取成功, false 读取失败
 */
bool readDPS310Data();

/** @brief 查询运行期气压读取状态，独立于 EKF 是否融合。 */
bfs::BaroSampleStatus baroSampleStatus();

/** @brief 查询气压驱动初始化是否成功（false 表示初始化失败正在等待非阻塞限频重试）。 */
bool baroDriverInitOk();

/** @brief 气压是否已完成初始化且相对高度参考零点已就绪、允许立即用于融合与发布。 */
bool baroMeasurementReady();

/** @brief 运行期非阻塞重初始化已发起的轮次计数（诊断用）。 */
uint32_t baroRetryAttemptCount();

/** @brief 运行期非阻塞重初始化成功次数（诊断用）。 */
uint32_t baroRetryRecoveredCount();

/**
 * @brief 将当前气压高度设为新的相对高度零点
 *
 * 解锁时调用，使气压高度、滤波状态和后续 EKF 气压观测都以起飞点为 0 m。
 * 仅改变气压高度参考，不修改压力、温度或导航绝对位置。
 *
 * @return true 当前压力/温度有效且零点重置成功，false 输入无效
 */
bool resetBaroAltitudeReference();

/**
 * @brief DPS310 任务调度入口
 *
 * 被任务调度器调用，执行 readDPS310Data()。
 * 读取失败时仅对 FIFO 溢出或通信异常清空 FIFO；暂无新数据不清空。
 */
void handleDPS310();
