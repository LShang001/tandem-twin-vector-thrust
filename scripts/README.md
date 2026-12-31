# 控制研究脚本

| 问题 | 入口 |
|---|---|
| 配平与姿态目标 | [配平求解](trim_solve.py) · [姿态核查](verify_att_target.py) |
| 参数辨识 | [物理参数](ident_phys.py) · [探测实验](ident_probe.py) |
| 自适应与预测控制 | [自适应](adaptive_full.py) · [MPC](adaptive_mpc.py) · [NMPC](adaptive_nmpc.py) · [原型](mpc_proto.py) · [扩展](mpc_adv.py) |
| 速率环裕度 | [MATLAB 复核](matlab/rate_loop_margins.m) |
| 论文配图 | [FGM](paper_fgm_fig.py) · [MPC](paper_mpc_figs.py) |

脚本输出不等同于固件实测。项目构建、验收与记录管理见 [工具导航](../tools/README.md)。
