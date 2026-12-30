"""作为内置服务的打包入口。

@file service_entry.py
@module LinkHub/桌面打包
@brief 启动发行包中的 LinkHub 服务。
@details 将进程参数和退出状态交给现有服务入口处理。
@theory N/A
@frame N/A
@units N/A
"""
import sys


if __name__ == '__main__':
    if sys.argv[1:2] == ['--pilot-worker']:
        # 训练进程不启动地面站服务，避免争用端口或加载分析依赖。
        from tools.hil.pilot_bench import main
        raise SystemExit(main(sys.argv[2:]))
    from linkhub.server import main
    raise SystemExit(main())
