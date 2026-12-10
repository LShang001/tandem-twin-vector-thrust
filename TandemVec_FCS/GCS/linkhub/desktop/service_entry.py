"""作为内置服务的打包入口。

@file service_entry.py
@module LinkHub/桌面打包
@brief 启动发行包中的 LinkHub 服务。
@details 将进程参数和退出状态交给现有服务入口处理。
@theory N/A
@frame N/A
@units N/A
"""
from linkhub.server import main


if __name__ == '__main__':
    raise SystemExit(main())
