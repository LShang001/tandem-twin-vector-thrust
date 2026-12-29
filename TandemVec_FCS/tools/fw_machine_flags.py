"""
@file    fw_machine_flags.py
@brief   PlatformIO STM32 Arduino 构建的 FPU/优化标志修正（H743 唯一真源守卫）
@module  固件/构建配置
@details 框架 platformio-build.py 对 cortex-m7 无条件追加 -mfpu=fpv5-sp-d16 -Os，
         且位于工程 build_flags 之后（后者已声明 -mfpu=fpv5-d16 -O3）。
         这里在 pre 阶段包装 SCons.Environment.Append：凡追加到 H743 环境的
         编译/汇编/链接标志，把 -mfpu=fpv5-sp-d16 换成 -mfpu=fpv5-d16、-Os 换成
         -O3，使主工程、项目库与框架核心使用一致的 FPU 与优化级别。
@theory  N/A（构建配置）
@frame   N/A
@units   标志字符串，无单位
"""
import SCons.Environment

if not getattr(SCons.Environment.Environment, "_pio_fw_machine_flags_patched", False):
    _orig_append = SCons.Environment.Environment.Append
    _FLAG_KEYS = ("CCFLAGS", "CFLAGS", "CXXFLAGS", "ASFLAGS", "LINKFLAGS")
    _MAP = {"-mfpu=fpv5-sp-d16": "-mfpu=fpv5-d16", "-Os": "-O3"}

    def _is_h743(env):
        try:
            mcu = str(env.BoardConfig().get("build.mcu", "")).lower()
        except Exception:
            return False
        return "stm32h743" in mcu

    def _append(self, *args, **kwargs):
        if args or _is_h743(self):
            for key in _FLAG_KEYS:
                if key in kwargs:
                    val = kwargs[key]
                    if isinstance(val, (list, tuple)):
                        kwargs[key] = [_MAP.get(str(x), x) for x in val]
                    else:
                        kwargs[key] = _MAP.get(str(val), val)
        return _orig_append(self, *args, **kwargs)

    SCons.Environment.Environment.Append = _append
    SCons.Environment.Environment._pio_fw_machine_flags_patched = True
