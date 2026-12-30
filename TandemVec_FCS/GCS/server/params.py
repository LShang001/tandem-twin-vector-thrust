# -*- coding: utf-8 -*-
"""
params.py — 参数显示元数据（分组/单位/范围/说明）

@file    params.py
@module  GCS/参数元数据
@brief   为固件自描述参数（E2 帧）补充分组、单位、范围与显示说明
@details 输入：固件 0xE0 CMD 0x03 返回的 ID→名称/类型；处理：按名称查本地元数据表
         （PID_GROUPS/FILTER_GROUPS/FIELD_META），未命中落入"其他"组；
         输出：前端参数页的分组、单位与校验范围。
         不变量：命名必须与固件 src/ano_params.cpp 注册表逐字一致（含 {loop}.falpha
         与 spd_alpha/ang_alpha/out_alpha/spd2_alpha 线上名）；参数 ID 顺序由
         expected_names() 镜像，用于跨实现（PC↔固件）顺序校验。
@theory  N/A
@ref     PROTOCOL-001 §4（0xE2 PAR_NAME 定长 20B）、GCS-001 §2（注册表顺序即参数 ID）
@frame   N/A
@units   元数据单位：姿态外环 deg/s、角速率内环 deg/s²、垂直串级 m/s 与 m/s²、
         位置环 m/s、速度环 m/s²；rc_* 为归一化系数（无量纲）
@note    滤波 alpha 线上名受 PAR_NAME 20B 限制而缩短（filter_alpha → falpha）
@see     server/anocom.py、TandemVec_FCS/src/ano_params.cpp（只读对照）

★ 名称与固件 ano_params.cpp 注册表严格同名（att_roll.kp 等）——
  上位机先经 0xE0 CMD 0x03 拉取固件 E2 信息帧（ID→名称/类型），
  再用本表按名称补充分组/单位/范围；未命中名称自动落入"其他"组。
  固件参数 ID 顺序变更不影响本表（按名称匹配）。
"""
import re

# 环 → 分组/显示名/单位说明
PID_GROUPS = [
    ('att_roll', '姿态外环（deg 域）', 'Roll 外环：姿态角误差 → 目标角速率'),
    ('att_pitch', '姿态外环（deg 域）', 'Pitch 外环：姿态角误差 → 目标角速率'),
    ('att_yaw', '姿态外环（deg 域）', 'Yaw 外环：ratchet hold（打杆恒速，回中锁航向）'),
    ('rate_roll', '角速率内环（deg 域）', 'Roll 内环：速率误差 → 虚拟角加速度'),
    ('rate_pitch', '角速率内环（deg 域）', 'Pitch 内环：速率误差 → 虚拟角加速度'),
    ('rate_yaw', '角速率内环（deg 域）', 'Yaw 内环（差速）：速率误差 → 虚拟角加速度'),
    ('alt_pos', '垂直串级', '高度外环：高度误差 → 目标垂直速度'),
    ('alt_vel', '垂直串级', '垂直速度内环 → 目标垂直加速度'),
    ('pos_n', '水平位置环', '北向位置外环 → 目标北向速度'),
    ('pos_e', '水平位置环', '东向位置外环 → 目标东向速度'),
    ('vel_n', '水平速度环', '北向速度内环 → 目标北向加速度'),
    ('vel_e', '水平速度环', '东向速度内环 → 目标东向加速度'),
]

FILTER_GROUPS = [
    ('speed_filter_alpha', '角速率滤波', '内环输入角速率滤波 alpha'),
    ('angle_out_filter_alpha', '外环输出滤波', '姿态外环输出滤波 alpha'),
    ('output_filter_alpha', '内环输出滤波', '内环输出（执行器指令）滤波 alpha'),
    ('speed_filter_alpha2', '角速率滤波2', '二级滤波 alpha（级联二阶，抑 30-60Hz 桨振动；2026-08-09）'),
]

# 字段 → 元数据（单位/范围/步进/说明）
# ★ 参数名 ≤20B（协议 PAR_NAME 定长）：filter_alpha 的线上名 = "{loop}.falpha"
FIELD_META = {
    'kp': dict(unit='', min=0.0, max=100.0, step=0.01, desc='比例增益'),
    'ki': dict(unit='', min=0.0, max=2.0, step=0.01, desc='积分增益（连续域，dt 显式传入）'),
    'kd': dict(unit='', min=0.0, max=100.0, step=0.01, desc='微分增益（作用于每拍差分，未除以 dt）'),
    'out_min': dict(unit='', min=-1000.0, max=0.0, step=0.1, desc='输出下限'),
    'out_max': dict(unit='', min=0.0, max=1000.0, step=0.1, desc='输出上限'),
    'int_limit': dict(unit='', min=0.0, max=1000.0, step=1.0, desc='积分项输出上限（内部反推状态界）'),
    'threshold': dict(unit='', min=0.0, max=1000.0, step=0.1, desc='积分分离阈值'),
    'filter_alpha': dict(unit='', min=0.0, max=1.0, step=0.01, desc='微分滤波系数', wire_name='falpha'),
    'enabled': dict(unit='', min=0.0, max=1.0, step=1.0,
                    desc='积分使能参数（0/1；运行期由 manage_pid_integrals 按模式与解锁状态每拍接管，只读查看）',
                    readonly=True),
    # ---- FPV 摇杆曲线（★2026-08-11 RATE_MODE 接入，Betaflight 三参数模型）----
    'rc_rate': dict(unit='', min=0.0, max=2.5, step=0.01, desc='全局灵敏度（满杆基准 200°/s）'),
    'rc_expo': dict(unit='', min=0.0, max=1.0, step=0.01, desc='输入中心曲线（压中心斜率）'),
    'rc_super': dict(unit='', min=0.0, max=0.99, step=0.01, desc='输出边缘曲线（双曲增益，<1 防极点）'),
}

# 滤波数组 → 线上短名（固件 ALPHA_ENTRY，≤20B）
FILTER_WIRE = {
    'speed_filter_alpha': 'spd_alpha',
    'angle_out_filter_alpha': 'ang_alpha',
    'output_filter_alpha': 'out_alpha',
    'speed_filter_alpha2': 'spd2_alpha',
}

# ---- 共轴双桨 VTVL 机型参数（★2026-10-30 可标定化）----
# 名称/顺序 = 固件 include/FlightCtrlParams.h::BFS_COAX_PARAM_LIST（ID 133-147，15 项），
# 默认值 = 固件默认（原 flight_control.cpp 硬编码 + task-10 分配器默认）；min/max 为地面站输入校验的
# 保守包线，不改变固件默认值。安全关键项（PWM 范围/舵机半行程/修正角限幅）的
# max 已按红线收紧，实机标定仍需评审。
COAX_PARAMS = [
    # 只保留执行机构/硬件动力模型；PID 统一走 att_*/rate_*，不再有 coax.*kp/ki。
    ('coax.max_corr_deg', 'deg', 0.0, 10.0, 0.1,
     'TVC 修正角硬限幅（红线默认 10°；手动 TVC 摇杆映射同用）'),
    ('coax.max_yaw_us', 'µs', 0.0, 180.0, 1.0,
     '偏航差速硬限幅（红线默认 180µs）'),
    ('coax.mass_kg', 'kg', 0.1, 5.0, 0.01,
     '等效质量（推力分配用；默认 0.84kg 未标定）'),
    ('coax.max_thrust_n', 'N', 1.0, 40.0, 0.1,
     '最大总推力（推力分配用；默认 14N 未标定）'),
    ('coax.servo_half_deg', 'deg', 1.0, 30.0, 1.0,
     'TVC 舵机半行程角（输出标定；默认 15°）'),
    ('coax.motor_min_us', 'µs', 800.0, 1100.0, 1.0,
     '电机最小 PWM（默认 800µs，电调行程 800–2200µs，安全关键项）'),
    ('coax.motor_max_us', 'µs', 1900.0, 2200.0, 1.0,
     '电机最大 PWM（默认 2200µs，电调行程 800–2200µs，安全关键项）'),
    ('coax.att_limit_deg', 'deg', 10.0, 180.0, 1.0,
     '姿态安全限幅（AUTO/GUIDED超限锁输出；手动模式旁路；默认90°）'),
    ('coax.dt_s', 's', 0.001, 0.02, 0.001,
     '共轴控制周期（默认 5ms；改动必须与调度周期一致）'),
    ('coax.alloc_mode', '已废弃：固件忽略（α-native 唯一路径）', 0.0, 1.0, 1.0,
     '分配器路径选择（保留 ID 兼容，固件忽略）'),
    ('coax.lever_m', 'm', 0.01, 1.0, 0.01,
     'TVC 力臂（α→力矩换算；默认 0.15m）'),
    ('coax.yaw_nm_per_us', 'N·m/µs', 0.0, 0.0001, 1e-7,
     '差速 PWM→偏航力矩系数（MODEL-DEFAULT，1e-6N·m/µs）'),
    ('coax.inertia_roll', 'kg·m²', 0.001, 1.0, 0.001,
     '滚转轴转动惯量（默认 0.05kg·m²）'),
    ('coax.inertia_pitch', 'kg·m²', 0.001, 1.0, 0.001,
     '俯仰轴转动惯量（默认 0.05kg·m²）'),
    ('coax.inertia_yaw', 'kg·m²', 0.001, 1.0, 0.001,
     '偏航轴转动惯量（默认 0.08kg·m²）'),
]

# ---- 单涵道 + X 型四燃气舵机型参数（★2026-11-05 新增）----
# 名称/顺序 = 固件 include/FlightCtrlParams.h::BFS_SINGLE_EDF_PARAM_LIST（ID 148-168，21 项）。
# 21 项全部可在线读写；写入后下一个 200Hz 控制拍生效（混控器每拍读 kFlightCtrlParams.single_edf）。
# min/max 为地面站输入校验的保守包线，不改变固件默认值；安全关键项（满舵角/舵效/方向/
# PWM 中位与行程）的包线已按机械安全收紧，标定仍需按 CTL-008 §7 流程记录依据。
SINGLE_EDF_PARAMS = [
    ('sedf.mass_kg', 'kg', 0.1, 5.0, 0.01,
     '整机质量（推力分配用；默认 1.15kg，MODEL-DEFAULT 未称重）'),
    ('sedf.max_thrust_n', 'N', 1.0, 80.0, 0.5,
     '单涵道最大推力（推力分配用；默认 35N，MODEL-DEFAULT）'),
    ('sedf.vane_max_deg', 'deg', 5.0, 45.0, 1.0,
     '单舵机械满偏角（默认 20°，标定后按实测替换；硬限位）'),
    ('sedf.ctrl_vane_deg', 'deg', 1.0, 45.0, 1.0,
     '控制舵角上限（软件限幅；直接写舵面最多偏多少度，速率环 α 限幅由它折算）'),
    ('sedf.vane_moment', 'N·m/deg', 0.0, 0.5, 0.001,
     '额定推力点单舵舵效系数 k（默认 0.02，必须冷流实测）'),
    ('sedf.inertia_roll', 'kg·m²', 0.001, 1.0, 0.001,
     '滚转轴转动惯量（默认 0.02kg·m²，MODEL-DEFAULT）'),
    ('sedf.inertia_pitch', 'kg·m²', 0.001, 1.0, 0.001,
     '俯仰轴转动惯量（默认 0.02kg·m²，MODEL-DEFAULT）'),
    ('sedf.inertia_yaw', 'kg·m²', 0.001, 1.0, 0.001,
     '偏航轴转动惯量（默认 0.03kg·m²，MODEL-DEFAULT）'),
    ('sedf.yaw_trim_deg', 'deg', -20.0, 20.0, 0.1,
     '涵道反扭矩配平（绕推力轴；默认 0=不配平，未标定）'),
    ('sedf.vane_dir1', '±1', -1.0, 1.0, 2.0,
     '舵1（右前）物理方向符号：+1/-1，标定时翻转此项'),
    ('sedf.vane_dir2', '±1', -1.0, 1.0, 2.0,
     '舵2（右后）物理方向符号：+1/-1'),
    ('sedf.vane_dir3', '±1', -1.0, 1.0, 2.0,
     '舵3（左后）物理方向符号：+1/-1'),
    ('sedf.vane_dir4', '±1', -1.0, 1.0, 2.0,
     '舵4（左前）物理方向符号：+1/-1'),
    ('sedf.vane_center', '%', 40.0, 60.0, 0.5,
     '舵机中位占空比（默认 50% = 1500µs，安全关键项）'),
    ('sedf.vane_span', '%', 1.0, 40.0, 0.1,
     '满舵角对应占空比增量（默认 16.67%，安全关键项）'),
    ('sedf.vane_min_pct', '%', 20.0, 50.0, 0.1,
     '舵机占空比硬下限（默认 33.33%，防撞结构，安全关键项）'),
    ('sedf.vane_max_pct', '%', 50.0, 80.0, 0.1,
     '舵机占空比硬上限（默认 66.66%，防撞结构，安全关键项）'),
    ('sedf.thr_min_us', 'µs', 900.0, 1100.0, 1.0,
     '推进器最低油门脉宽（默认 1000µs，安全关键项）'),
    ('sedf.thr_max_us', 'µs', 1900.0, 2100.0, 1.0,
     '推进器满油门脉宽（默认 2000µs，安全关键项）'),
    ('sedf.att_limit_deg', 'deg', 10.0, 180.0, 1.0,
     '大倾角切推进阈值（默认 120°；2026-11-05 由 45° 放宽，可调至 180 等效关闭；超限只切油门，舵仍受控）'),
    ('sedf.dt_s', 's', 0.001, 0.02, 0.001,
     '控制周期（默认 5ms；改动必须与调度周期一致）'),
]

# 名称/顺序 = 固件 include/FlightCtrlParams.h::BFS_LIQUID_ROCKET_PARAM_LIST（ID 169-188，20 项）。
# 2026-11-29 液体火箭 VTVL 实飞构型；写入后下一个 200Hz 控制拍生效
# （混控器每拍读 kFlightCtrlParams.liquid_rocket）。范围给保守值：
# lever_m / inertia_* / ctrl_gimbal_deg / att_limit_deg 直接改变控制权限。
LIQUID_ROCKET_PARAMS = [
    ('lr.mass_kg', 'kg', 1.0, 500.0, 0.1,
     '起飞总质量（含推进剂；默认 16.5kg，MODEL-DEFAULT）'),
    ('lr.dry_mass_kg', 'kg', 0.5, 400.0, 0.1,
     '结构干重（默认 13.5kg；质量消耗下限）'),
    ('lr.max_thrust_n', 'N', 10.0, 5000.0, 1.0,
     '发动机最大推力（默认 200N，安全关键项）'),
    ('lr.min_thrust_n', 'N', 0.0, 4000.0, 1.0,
     '稳定工作最小推力 / 节流下限（默认 80N）'),
    ('lr.isp_s', 's', 50.0, 400.0, 1.0,
     '比冲（默认 200s；质量估计与消耗率用）'),
    ('lr.lever_m', 'm', 0.05, 3.0, 0.001,
     '摆心到推力作用点力臂（默认 0.5m；MODEL-DEFAULT，安全关键项）'),
    ('lr.max_gimbal_deg', 'deg', 1.0, 30.0, 0.5,
     '摆座机械满偏角（默认 15°；安全关键项）'),
    ('lr.ctrl_gimbal_deg', 'deg', 0.5, 30.0, 0.5,
     '软件控制摆角上限（默认 10°；与机械满偏取较小者）'),
    ('lr.yaw_moment', 'N·m', 0.1, 50.0, 0.1,
     '偏航差动舵满行程力矩（默认 2.0N·m；MODEL-DEFAULT）'),
    ('lr.inertia_roll', 'kg·m²', 0.01, 50.0, 0.01,
     '滚转惯量（默认 0.60；MODEL-DEFAULT）'),
    ('lr.inertia_pitch', 'kg·m²', 0.01, 50.0, 0.01,
     '俯仰惯量（默认 0.60；MODEL-DEFAULT）'),
    ('lr.inertia_yaw', 'kg·m²', 0.01, 50.0, 0.01,
     '偏航惯量（默认 0.25；MODEL-DEFAULT）'),
    ('lr.att_limit_deg', 'deg', 10.0, 180.0, 1.0,
     '大倾角联锁阈值（默认 45°；超限只压油门到 T_MIN，摆座仍受控）'),
    ('lr.nozzle_center', '%', 0.0, 100.0, 0.01,
     '摆座舵机中位占空比（默认 50%；标定后填实测）'),
    ('lr.nozzle_span', '%', 0.0, 40.0, 0.01,
     '满摆角对应占空比增量（默认 16.67%；标定后填实测）'),
    ('lr.nozzle_min', '%', 0.0, 100.0, 0.01,
     '摆座舵机占空比硬下限（默认 33.33%，安全关键项）'),
    ('lr.nozzle_max', '%', 0.0, 100.0, 0.01,
     '摆座舵机占空比硬上限（默认 66.66%，安全关键项）'),
    ('lr.trim1', '%', -20.0, 20.0, 0.01,
     '摆座 1 机械零位补偿（默认 0；源工程为 +12，需实测）'),
    ('lr.trim2', '%', -20.0, 20.0, 0.01,
     '摆座 2 机械零位补偿（默认 0；源工程为 −15，需实测）'),
    ('lr.valve_max', '%', 10.0, 100.0, 1.0,
     '主阀最大开度（默认 100%；按发动机标定）'),
    # ---- 自适应参数（ID 189-192，2026-11-29）：在线质量估计器 + 权限告警 ----
    ('lr.est_enable', '±1', 0.0, 1.0, 1.0,
     '在线质量估计使能（1=开/0=关；关掉即退回标称质量，A/B 对照用）'),
    ('lr.est_max_corr', '1', 0.001, 0.2, 0.001,
     '质量估计每拍最大修正比例（默认 0.02；调大收敛快但会拽动控制）'),
    ('lr.est_meas_noise', 'kg²', 1e-4, 1.0, 1e-4,
     '质量观测噪声方差（默认 0.02，约 0.14kg 标准差；按加表偏置给）'),
    ('lr.auth_warn', '1', 0.3, 1.0, 0.01,
     '姿态权限告警阈值（默认 0.85；|α指令|/α可用 超过即置遥测 bit7）'),
]

# 按环的输出单位修正
RATE_UNIT = 'deg/s'   # 姿态外环 out_min/out_max
ANG_ACC_UNIT = 'deg/s²'  # 角速率内环 out_min/out_max/int_limit
ACC_UNIT = 'm/s²'     # 速度内环
VEL_UNIT = 'm/s'      # 位置环 out
THR_UNIT = 'm/s'      # alt_pos out（垂直速度目标）


def _loop_out_unit(loop):
    if loop.startswith('att_'):
        return RATE_UNIT
    if loop.startswith('rate_'):
        return ANG_ACC_UNIT
    if loop.startswith('alt_pos'):
        return VEL_UNIT
    if loop.startswith('alt_vel'):
        return ACC_UNIT
    if loop.startswith('pos_'):
        return VEL_UNIT
    if loop.startswith('vel_'):
        return ACC_UNIT
    return ''


def build_meta():
    """生成 {name: meta} 元数据表（name = 线上名，覆盖固件注册表所需分组/单位）"""
    meta = {}
    for loop, group, desc in PID_GROUPS:
        for field, fm in FIELD_META.items():
            # ★ 与 expected_names() 同口径：FPV 摇杆曲线字段（rc_rate/rc_expo/rc_super）
            #   只在固件注册表尾部独立注册一次，不随 12 个 PID 环展开。
            #   原先这里漏了跳过，为每个环生成 `<loop>.rc_rate` 等 36 个永不命中的条目，
            #   与 expected_names() 口径不一致，误导核查（2026-11-07 修复）。
            if field.startswith('rc_'):
                continue
            wire = fm.get('wire_name', field)
            name = f'{loop}.{wire}'
            m = dict(fm)
            m['name'] = name
            m['group'] = group
            m['loop'] = loop
            m['field'] = field
            m['type'] = 'uint8' if field == 'enabled' else 'float'
            m['desc'] = desc + ' · ' + m['desc']
            if field in ('out_min', 'out_max'):
                m['unit'] = _loop_out_unit(loop)
            if loop.startswith('rate_'):
                if field == 'kp':
                    m['unit'] = 's⁻¹'
                elif field == 'ki':
                    m['unit'] = 's⁻²'
                    m['max'] = 100.0
                elif field == 'kd':
                    # PositionPID 的速率环 D 项仍按每拍差分计算，未除以 dt；
                    # 因此当前参数量纲与 kp 相同。kd 默认为 0，后续若改为
                    # 真正的时间导数实现，必须同时迁移数值与此元数据。
                    m['unit'] = 's⁻¹'
                elif field == 'int_limit':
                    m['unit'] = ANG_ACC_UNIT
                    m['max'] = 10000.0
                    m['desc'] = desc + ' · 积分输出贡献 |ki·∫e dt| 的限幅'
                elif field == 'threshold':
                    m['unit'] = RATE_UNIT
                elif field == 'out_min':
                    m['min'] = -10000.0
                elif field == 'out_max':
                    m['max'] = 10000.0
            meta[name] = m
    for arr, group, desc in FILTER_GROUPS:
        wire = FILTER_WIRE.get(arr, arr)
        for i in range(3):
            name = f'{wire}[{i}]'
            meta[name] = dict(name=name, group=group, loop=arr, field=str(i),
                              unit='', min=0.0, max=1.0, step=0.01,
                              desc=f'{desc}（通道 {i}）', type='float')
    # ★ 2026-08-11 FPV 摇杆曲线（RATE_MODE，Betaflight 三参数模型）
    rc_desc = {'rc_rate': '全局灵敏度（满杆基准 200°/s）',
               'rc_expo': '输入中心曲线（压中心斜率）',
               'rc_super': '输出边缘曲线（双曲增益）'}
    for arr, group in (('rc_expo', '摇杆曲线'), ('rc_super', '摇杆曲线')):
        for i in range(3):
            name = f'{arr}[{i}]'
            fm = FIELD_META[arr]
            meta[name] = dict(name=name, group=group, loop=arr, field=str(i),
                              unit='', min=fm['min'], max=fm['max'], step=fm['step'],
                              desc=f"{rc_desc[arr]}（{'roll/pitch/yaw'[i]} 通道）", type='float')
    fm = FIELD_META['rc_rate']
    meta['rc_rate'] = dict(name='rc_rate', group='摇杆曲线', loop='rc_rate', field='rate',
                           unit='', min=fm['min'], max=fm['max'], step=fm['step'],
                           desc=rc_desc['rc_rate'], type='float')
    # ★ 2026-08-10 惯量逆解交叉耦合前馈使能掩码（标量；A/B 在线开关）
    meta['inertia_comp_mask'] = dict(name='inertia_comp_mask', group='其他', loop='',
                                     field='', unit='', min=0, max=3, step=1,
                                     type='uint8',
                                     desc='惯量逆解前馈掩码（bit0 陀螺耦合 / bit1 转子陀螺；0=全关）')
    # 2026-10-25 航向源（无磁/磁仅初始对准）
    meta['hdg_mode'] = dict(name='hdg_mode', group='航向源', loop='', field='',
                            unit='', min=0, max=2, step=1, type='float',
                            desc='航向源：0=磁连续 1=磁仅初始对准（默认） 2=无磁手动')
    meta['hdg_align'] = dict(name='hdg_align', group='航向源', loop='', field='',
                             unit='deg', min=0, max=360, step=1, type='float',
                             desc='手动对准航向（真北顺时针；下一次导航初始化前生效）')
    # 2026-10-26 GNSS 天线杆臂（相对 IMU，机体系 [m]）
    for ax, desc, dflt in (('x', '机头向前', 0.01), ('y', '右向', 0.0), ('z', '向下', -0.33)):
        name = f'gnss_lever_{ax}'
        meta[name] = dict(name=name, group='导航', loop='', field='',
                          unit='m', min=-5.0, max=5.0, step=0.01, type='float',
                          desc=f'GNSS 天线相对 IMU 的机体系杆臂 {desc}（默认 {dflt:g} m，参考固件安装几何；0=不补偿）')
    # ★ 2026-10-30 共轴双桨 VTVL 机型参数（固件 ID 133-147，15 项；其中 task-10 分配器 6 项 142-147）
    for name, unit, lo, hi, step, desc in COAX_PARAMS:
        meta[name] = dict(name=name, group='共轴', loop='', field='',
                          unit=unit, min=lo, max=hi, step=step, type='float',
                          desc=desc)
    # ★ 2026-11-05 单涵道 + X 型四燃气舵机型参数（固件 ID 148-168）
    for name, unit, lo, hi, step, desc in SINGLE_EDF_PARAMS:
        meta[name] = dict(name=name, group='单涵道', loop='', field='',
                          unit=unit, min=lo, max=hi, step=step, type='float',
                          desc=desc)
    # ★ 2026-11-29 液体火箭 VTVL 机型参数（固件 ID 169-188）
    for name, unit, lo, hi, step, desc in LIQUID_ROCKET_PARAMS:
        meta[name] = dict(name=name, group='液体火箭', loop='', field='',
                          unit=unit, min=lo, max=hi, step=step, type='float',
                          desc=desc)
    return meta


META = build_meta()


def group_order():
    """分组显示顺序（前端按此渲染分组头）"""
    order = []
    for _, g, _ in PID_GROUPS:
        if g not in order:
            order.append(g)
    for _, g, _ in FILTER_GROUPS:
        if g not in order:
            order.append(g)
    order.append('共轴')  # ★2026-10-30 共轴双桨机型参数
    order.append('单涵道')  # ★2026-11-05 单涵道 + X 型四燃气舵机型参数
    order.append('液体火箭')  # ★2026-11-29 液体火箭 VTVL 机型参数
    order.append('其他')
    return order


def meta_for(name):
    """按名称取元数据；未命中返回 None（落入前端"其他"组）"""
    return META.get(name)


def is_float_name(name):
    """@brief 判断参数是否为 float 类型（未知名称按 float 处理，以固件 E2 为准）
    @param[in] name 线上参数名（如 att_roll.kp / spd_alpha[0]）
    @return True = float（4B），False = uint8（1B）
    """
    m = meta_for(name)
    if m:
        return m['type'] == 'float'
    # 未知参数按 float 猜测（固件 E2 会给出真实类型，前端以固件为准）
    return True


# 固件注册表同序参数名列表（校验用：线上名逐项与固件一致，当前 193 项）
def expected_names():
    """按固件 ano_params.cpp 注册表顺序返回线上参数名（当前 193 项，跨实现校验）"""
    names = []
    for loop, _, _ in PID_GROUPS:
        for field, _ in FIELD_META.items():
            if field.startswith('rc_'):
                continue  # ★ 2026-08-11 FPV 摇杆曲线字段不随 PID 环展开（尾部独立注册）
            wire = FIELD_META[field].get('wire_name', field)
            names.append(f'{loop}.{wire}')
    # ★ 固件注册表尾部顺序（ano_params.cpp:99-103）：前 3 组滤波(108-116) →
    #   inertia_comp_mask(117) → spd2_alpha[0..2](118-120)。2026-08-10 全面
    #   审查修复：原实现把 spd2_alpha 排 117-119、mask 排 120——名字→ID 映射
    #   错位，`param set inertia_comp_mask 1` 会静默写进 spd2_alpha[2]（高危）
    for arr, _, _ in FILTER_GROUPS:
        if arr == 'speed_filter_alpha2':
            continue  # spd2_alpha 在 mask 之后（固件注册表顺序）
        wire = FILTER_WIRE.get(arr, arr)
        for i in range(3):
            names.append(f'{wire}[{i}]')
    names.append('inertia_comp_mask')
    wire2 = FILTER_WIRE.get('speed_filter_alpha2', 'speed_filter_alpha2')
    for i in range(3):
        names.append(f'{wire2}[{i}]')
    # ★ 2026-08-11 FPV 摇杆曲线（固件 ano_params.cpp 尾部同序，id 121-127）
    names.append('rc_rate')
    for i in range(3):
        names.append(f'rc_expo[{i}]')
    for i in range(3):
        names.append(f'rc_super[{i}]')
    # 2026-10-25 航向源（固件尾部追加）
    names.append('hdg_mode')
    names.append('hdg_align')
    # 2026-10-26 GNSS 天线杆臂（固件尾部追加）
    names.append('gnss_lever_x')
    names.append('gnss_lever_y')
    names.append('gnss_lever_z')
    # ★ 2026-10-30 共轴双桨 VTVL（固件尾部追加，ID 133-157；名称/顺序单一事实源
    #   见 include/FlightCtrlParams.h::BFS_COAX_PARAM_LIST）
    for name, _unit, _lo, _hi, _step, _desc in COAX_PARAMS:
        names.append(name)
    # ★ 2026-11-05 单涵道 + X 型四燃气舵（固件尾部追加，ID 148-167；单一事实源
    #   见 include/FlightCtrlParams.h::BFS_SINGLE_EDF_PARAM_LIST）
    for name, _unit, _lo, _hi, _step, _desc in SINGLE_EDF_PARAMS:
        names.append(name)
    # ★ 2026-11-29 液体火箭 VTVL（固件尾部追加，ID 169-188；单一事实源
    #   见 include/FlightCtrlParams.h::BFS_LIQUID_ROCKET_PARAM_LIST）
    for name, _unit, _lo, _hi, _step, _desc in LIQUID_ROCKET_PARAMS:
        names.append(name)
    return names
