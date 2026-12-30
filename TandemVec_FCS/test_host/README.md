# 宿主机平台无关算法回归测试

本目录用于在不依赖 STM32 硬件的前提下，用 `g++` 编译运行 `include/` 下平台无关算法的回归测试。

## 覆盖范围

| 测试文件 | 被测算法 | 依赖 | 断言数 |
|---|---|---|---|
| `test_gnss_dynamic_weight.cpp` | `ins_gnss_dynamic_weight.h` — GNSS 动态权重 R 矩阵 | 无 | 34 |
| `test_static_aid_profile.cpp` | `ins_static_aid_profile.h` — 静止辅助强度调度（含帧边界精确值；2026-10 加 ZUPT 外部参照门控测试） | 无 | 55 |
| `test_imu_raw_channel.cpp` | `ImuRawChannel.h` — IMU 原始值诊断通道（留档/按年龄取样本/满容量覆盖/清零，2026-11-07 配 DBG `imuraw`） | 无 | 14 |
| `test_single_edf_plant.cpp` | `fw_sil/single_edf_plant.h` — 单涵道 SIL plant 与分配器的往返一致性（α→δ→τ 互逆、轴向不串扰、悬停油门解析值；2026-11-07 锁死轴向/符号不变量） | 无 | 8 |
| `test_actuator_fault_monitor.cpp` | `ActuatorFaultMonitor.h` — 舵机卡死/单发推力损失检测（误差+饱和+持续时间；2026-10 F3/F4 故障矩阵配套） | 无 | 9 |
| `test_static_detector.cpp` | `ins_static_detector.h` — 静止检测器状态机 | Eigen/Dense | 22 |
| `test_altitude_reference.cpp` | `ins_altitude_reference.h` — 气压/GNSS/控制高度参考系转换与气压新鲜度/ALT_STA 门控 | 无 | 19 |
| `test_gnss_epoch_timing.cpp` | `ins_gnss_epoch_timing.h` — epoch 消费门控、iTOW 到 MCU 时间映射与回绕 | 无 | 20 |
| `test_vertical_kf.cpp` | `VerticalKF.h` — 三状态垂直卡尔曼滤波器 | Arduino.h 桩 | 16 |
| `test_tandemvec_allocation.cpp` | `TandemVec_ControlAllocation.h` — 控制分配（DIRECT/FULL_B/FF/BTRUE、极性、饱和、往返一致、差速平方和） | 无 | 39 |
| `test_flight_control_axis.cpp` | `flight_control.cpp` 姿态环闭环仿真（直连轴序，与 thrustWrench 自洽）：roll←q_err.x/ω.x、pitch←q_err.y/ω.y、yaw←q_err.z/ω.z；**参数读自 include/FlightCtrlParams.h（kFlightCtrlParams，实机唯一事实源，防漂移）**；刚体角动力学 + 推进力矩闭环收敛、执行器符号与 propulsion.mjs 交叉一致、推力垂直投影 R13（cos_tilt，**仅本测试自建的仿真模型系；固件实码用 |R33|，见文件头 @frame 与 GOV-004 §7.2**）、目标姿态合成、四轴式摇杆映射、六自由度悬停全动力学（配平平衡/航向保持/饱和/电机滞后/陀螺耦合/航向指令跟踪/保范） | 无 | 38 |
| `test_position_pid.cpp` | `PositionPID.h` — v3 回归（P1–P12：基础响应/积分钳位/抗饱和/无扰切换/NaN 防护等） | 无 | 45 |
| `test_online_id.cpp` | `TandemVec_OnlineID.h` — 在线辨识（RLS + 自适应增益调度） | 无 | 17 |
| `test_advanced_theory.cpp` | 级联控制理论（Lyapunov/ADRC/辨识），名义参数分析 | Arduino.h 桩 | 12 |
| `test_robustness.cpp` | 大机动 + 系统误差鲁棒性（名义参数扫描） | Arduino.h 桩 | 8 |
| `test_qual_analysis.cpp` | 增益定性分析（Kp_a/Kp_r 扫描，固件语义对照） | Arduino.h 桩 | 16 |
| `test_comprehensive_sim.cpp` | 增益扫描/扰动抑制/模型偏差（研究工具，非实机回归） | Arduino.h 桩 | 10 |
| `test_ekf_15state.cpp` | `ekf_15_state.h` — 15 状态 EKF 主机回归（`-DEKF_HOST_REGRESSION`；2026-10 加 P0-0 速度旋转 T7、P1-5 航向 consider T8、P0-1 3+3 子集/软重锚 T9–T11、T12 sub-frame 延迟量测、T13/T13b 长失联连续不可信 GNSS 硬重锚与跳点串防护、T14 GNSS 正常跟踪野值门、T15 机体系磁矢量更新、T16 真实磁初始化磁偏角偏移） | units/eigen | 71 |
| `test_ekf_aiding_velocity.cpp` | `ekf_15_state.h` — 测速源辅助接口（aiding 速度更新豁免零速守卫、失锁重锚 ResetVelocityToExternal、D 通道大噪声不压垂直协方差；2026-08-21 室内光流融合配套） | units/eigen | 16 |
| `test_fw_ctrl_api.cpp` | `fw_algo/fw_ctrl_api.cpp` — 控制/分配层 C ABI：默认机型参数、悬停状态、`allocateTandemVec` 11 319 例、`allocateLinearThrustThrottle` 231 例与直接调用逐位一致 | units/eigen | 11 |
| `test_fw_algo_api.cpp` | `fw_algo/fw_algo_api.cpp` — 固件 EKF 的 C ABI 直调接口：ABI 路径与直接 `Ekf15State` 逐位一致（初始化/单双子样/GNSS/磁/气压/重力/静止陀螺/航向/复位），供 Python ctypes 复用固件算法 | units/eigen | 468 |
| `test_mag_reference.cpp` | `mag_reference.h` + `tilt_compass.h` — 站点参考场、磁北到真北、运行时磁偏覆盖与非法输入 | Eigen + navigation | S1–S6 |
| `test_mag_gate.cpp` | `mag_measurement_gate.h` — 磁矢量门控、自适应噪声、覆盖参考场后的门控与航向一致性 | Eigen | G1–G12 |
| `test_ins_baro_health.cpp` | `ins_baro_health.h` + `BaroSampleStatus.h` — 气压健康检测、采集断流与同值样本区分、读取恢复、时钟回卷 | 无 | T1–T9 |
| `test_imu_health_monitor.cpp` | `ins_imu_health.h` — 非有限/无样本/低样本/冻结/饱和/高振动/零偏跳变状态机与复位（2026-10） | Eigen | 28 |
| `test_gnss_consistency.cpp` | `ins_gnss_consistency.h` — GNSS 加速度一致性/位置自洽/光流/气压交叉、Suspect 锁存与 reset（2026-10） | Eigen | 16 |
| `test_vehicle_profile.cpp` | `VehicleProfile.h` + `ActuatorOutputMap.h` — 机型输出表校验、纵列双发旧 mix 等价、共轴 VTVL 舵机/差速/大倾角保护、多旋翼/液体火箭输出表扩展 | 无 | 38 |
| `test_generic_allocation.cpp` | `GenericControlAllocation.h` — 3×N 加权最小范数分配、限幅/冗余/秩亏、与 legacy BTRUE 等价 | TandemVec headers | 28 |
| `test_tandemvec_allocator.cpp` | `TandemVecAllocator.h` — α_cmd/油门 → 摆角/差速/电机，零油门/饱和/τm 状态/前馈掩码 | TandemVec headers | 16 |
| `test_thrust_allocation.cpp` | `ThrustAllocation.h` — 期望天向比力 → 总推力/油门，倾角补偿/cos 下限/上下饱和/非有限输入/旧 mapFloat 口径 | TandemVec headers | 25 |
| `test_adaptive_gain_damper.cpp` | `AdaptiveGainDamper.h` — 选择性振荡检测：滤波/最小幅值/门控、真实振荡降增益、噪声抑制、恢复/上下限/复位（未接默认飞控） | 无 | 11 |
| `test_adrc_controller.cpp` | `AdrcController.h` — 一阶 ADRC/ESO：阶跃跟踪、常值扰动抑制、限幅、非有限输入、复位（现代控制候选，未接飞控） | 无 | 8 |
| `test_rate_lead_predictor.cpp` | `RateLeadPredictor.h` — ω+L·α 预测、零 L 直通、非有限/非法参数（延迟补偿候选，未接飞控） | 无 | 5 |
| `test_heading_aiding_gate.cpp` | `HeadingAidingGate.h` — 磁/YawGsf 航向新鲜度、失效立即降级、恢复 3 s 锁存、YawGsf 只诊断不解除、非有限输入 | 无 | 15 |
| `test_liquid_rocket_model.cpp` | `LiquidRocketModel.h` — 点火/解锁互锁、阀门/推力速率、Tmin、比冲质量流、耗尽关机、两轴 asin 喷管几何 | 无 | 33 |
| `test_coaxial_vtv_control.cpp` | `CoaxialVtvControl.h` — DirectTvcRate 极性/限幅/手动旁路/偏航差速/RATE_MODE + 简化 6DOF 刚体闭环 | QuaternionMath | 26 |
| `test_coaxial_reference_equivalence.cpp` | 统一固件 `CoaxialVtvControl` vs 实飞工程 `PositionPID`/`ComplementaryFilter` 原头文件，ATTITUDE/RATE/手动/失效序列逐拍输出等价 | Arduino 桩 | 7 |
| `test_liquid_rocket_sil.cpp` | `LiquidRocketModel.h` — 30 m 垂直回收闭环：点火/变质量/Tmin/喷管姿态/触地关机（L1，无气动/RCS） | QuaternionMath | 11 |
| `test_liquid_ccaegt_reference.cpp` | 外部 CCAEGT 实飞参考制导 + `LiquidRocketModel` 组合 30 m 回收（参考库，不接入固件飞行模式） | CCAEGT 参考库 | 8 |

> 液体回收参数扫描：`bash test_host/run_liquid_sil_sweep.sh`（20/30/40 m × 2.5/3/4 kg 共 9 组）；
> 推进参数扰动：`py -3.12 test_host/run_liquid_sweep.py --bin <lrsil>`（15 组）；
> CCAEGT 参考制导包线：`bash test_host/run_ccaegt_sweep.sh`（20/30/40 m）。
> 共轴 plant/故障扰动：`py -3.12 test_host/fw_sil/run_coaxial_sweep.py --bin <fw_coax>`（18 组）；
> 随机 MC：`py -3.12 test_host/fw_sil/run_coaxial_mc.py --bin <fw_coax> --cases 100`；
> 液体随机 MC：`py -3.12 test_host/run_liquid_mc.py --bin <lrsil> --cases 200`；
> 长航时起始点：`py -3.12 test_host/fw_sil/run_long_duration_sweep.py --bin <bin>`。
> CCAEGT 参考库仅位于 `test_host/reference/ccaegt/`，不随固件编译。

> 注：`test_flight_control_axis.cpp` 的轴序为**直连序**（与 thrustWrench/allocateMoments 轴系自洽）。实机 `flight_control.cpp` mix 层存在存档系→模型系置换（悬停构型语义），两者对应关系涉及 README/flight_control/state_data 三处轴系注释矛盾（悬停 vs 巡航推力轴定义），**专项核对前不在测试中引入置换**（2026-08-08 审查结论）。

测试覆盖：正常输入输出、边界条件（阈值边界、floor/cap、迟滞帧数）、异常路径（NaN/Inf 防御、状态可恢复性）、状态机切换、以及 KF 预测/更新数学与数值稳定性。

`test_vertical_kf.cpp` 通过 `test_host/stub/Arduino.h`（极简桩，仅转发到 `<math.h>`/`<string.h>`）使依赖 `Arduino.h` 的 `VerticalKF.h` 可在宿主机编译；该桩仅在宿主机测试路径生效，不影响 PlatformIO 固件编译。

## 未收录文件（研究/专项工具，`run_all.sh` 不编译）

★ **判据**：这些文件**没有 PASS/FAIL 断言**（或虽有 main 但只打印分析结果），
是研究/对比/分析工具，不是回归测试。2026-11-08 盘点时确认：
35 个未收录文件里 34 个属此类，唯 `test_liquid_rocket_sil.cpp` 有 14 项断言
却被漏掉，已补入 `run_all.sh`。

按用途分组（共 34 个）：

| 分组 | 文件 |
|---|---|
| 初对准/精对准对比 | `test_ins_alignment`、`test_ins_static_align`、`test_ins_multiposition_align`、`test_ins_multiposition_tilt`、`test_ins_param_align`、`test_ins_param_align_module`、`test_ins_gyrocompass`、`test_tilt_triad` |
| 惯导机械编排/漂移研究 | `test_ins_fog`、`test_ins_fog_align`、`test_ins_fog_e2e`、`test_ins_mech_drift`、`test_ins_trajectory` |
| 圆锥/划摇补偿对比 | `test_coning_three_sample` |
| 重力模型对比 | `test_gravity_models`（WGS84 vs J2） |
| GNSS 延迟估计（在线辨识） | `test_gnss_delay_batch_ekf`、`test_gnss_delay_batch_vel`、`test_gnss_delay_estimator`、`test_gnss_rate_sweep`、`test_ekf_delay_mmae` |
| EKF 专项研究 | `test_bias_jump_monitor`、`test_ekf_bias_static`、`test_ekf_covariance_float_parity` |
| 导航 ABI 检查 | `test_nav_abi_delay`、`test_nav_abi_sanity` |
| IMU 性能/采样环 | `test_imu_nav_perf`、`test_imu_sample_ring` |
| 积分器数值研究 | `test_integrator_compare`、`test_integrator_sweep` |
| 嵌入式 MPC 研究 | `test_mpc_emb`（+ `mpc_emb.h`）、`optimizer_runner` |
| 最优增益研究 | `test_optimal_gains` |
| 调度器小数 tick 研究 | `task_scheduler_interval_test` |
| DPS310 工具链测试 | `dps310_fifo_policy_test`（+ `tools/dps_profile_*.js` 两个 .js） |

> `static_aid_profile_test.cpp` 已于 2026-08-08 删除：其独有覆盖（帧边界精确值）
> 已并入 `test_static_aid_profile.cpp`。

## 运行方式

在仓库根目录执行（需本机已安装 `g++`，支持 C++17）：

```bash
bash test_host/run_all.sh
```

退出码 `0` 表示全部通过，非 `0` 表示存在失败项。

也可单独编译运行某一个测试：

```bash
# GNSS 动态权重（不依赖 Eigen）
g++ -std=c++17 -Iinclude test_host/test_gnss_dynamic_weight.cpp -o test_host/bin/gdw && ./test_host/bin/gdw

# 静止辅助调度（不依赖 Eigen）
g++ -std=c++17 -Iinclude test_host/test_static_aid_profile.cpp -o test_host/bin/sap && ./test_host/bin/sap

# 静止检测器（依赖 Eigen，头文件位于 lib/eigen/src）
g++ -std=c++17 -Iinclude -Ilib/eigen/src test_host/test_static_detector.cpp -o test_host/bin/sd && ./test_host/bin/sd

# 垂直卡尔曼滤波器（依赖 Arduino.h，用 test_host/stub 桩）
g++ -std=c++17 -Itest_host/stub -Iinclude test_host/test_vertical_kf.cpp -o test_host/bin/vkf && ./test_host/bin/vkf
```

## 与 PlatformIO 测试环境的关系

本目录与 `[env:test]`（`pio test -e test`）相互独立：

- `[env:test]` 是 STM32 交叉编译环境，编译 `test/ekf_host_regression.cpp`，需要硬件运行。
- `test_host/` 不在 PlatformIO 测试收集范围内，不会被 `pio test` 编译或上传，纯宿主机验证。

修改 `include/ins_*.h` 后，先用本目录的测试快速验证算法正确性，再视情况走 `pio run` 完整编译。
