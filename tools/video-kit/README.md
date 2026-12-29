# 技术短片制作工具包

**下次开工，先写出观众看完能复述的那句话。** 讲原理，选一个完整的变化过程。讲平台，选一个对象，跟着它走过多个环节。先确认这两件事里的哪一件是主角，再分镜、找素材、做效果。

| 想做的事 | 从这里开始 |
|---|---|
| 沿用《同一内核》的剪辑和运镜 | [48 秒工作流](CORE48.md) · [定剪镜头表](examples/core48.json) · [换拍速和帧率](retime.py) |
| 接实拍与三维、制作独立机械声 | [离线对位台](motion/match.html) · [帧序列生成](match.py) · [十条相机轨迹](motion/camera.mjs) · [拟音生成](motion/effects.py) |
| 策划一条新片 | [制作手册与复盘](PLAYBOOK.md) · [可复制的导演工作单](BRIEF.md) |
| 立即看一个可改的例子 | 双击 [动效样板](motion/index.html)，保持同目录的 [绘图脚本](motion/motion.js) 在原位。可横竖屏切换、改文字和颜色、逐帧拖动 |
| 复用数学动效 | [公式说明](FORMULA.md) · [可编辑的多行公式](formulas.json) · [生成器](formula.py) |
| 给音乐和镜头对时、检查成片 | [命令行工具](video.py) · [六秒无声模板](examples/starter.json) |
| 看两条片怎样取舍 | [算法片镜头表](examples/algorithm.json) · [系统片镜头表](examples/platform.json) |

## 先跑一个完整的小样

下面的命令在**解压后含有本页的目录**运行。只有预览 HTML 时不需要 Python。Windows 用 `py -3.12`，其他平台可用 Python 3.11 以上的 `python3`。运行环境需有 `ffmpeg`、`ffprobe`，MP4 编码需要 `libx264`，透明 MOV 需要 `prores_ks`。网页导出会调用已安装的 Microsoft Edge。使用已有环境，缺 Python 依赖时再在独立环境安装 `requirements.txt`。

```powershell
py -3.12 -B video.py plan --plan examples/starter.json --out tmp/01-plan
py -3.12 -B motion/render.py --out tmp/02-demo.mp4
py -3.12 -B video.py check tmp/02-demo.mp4 --plan examples/starter.json --out tmp/03-check
py -3.12 -B formula.py --config formulas.json --preview-only --out tmp/04-layout
py -3.12 -B formula.py --config formulas.json --out tmp/05-overlay
```

打开 `tmp/03-check/index.html`，先看需要复核的事件，再看每段首、中、尾和事件前后帧。将 `tmp/05-overlay` 中的 MOV 放进剪辑软件上方轨道，切换浅底与深底检查。每次输出要用新名字。已有目录或文件会被拒绝，失败时已生成的中间结果保留。

若从本项目根目录工作，给命令中的脚本和示例文件加 `tools/video-kit/` 前缀，生成文件仍放仓库根的 `tmp/`。测试输出和个人素材都不需要放进工具目录。

## 换自己的素材

```powershell
# 例子先看 0 到 12 秒，再看 4.4 到 5.6 秒。时间均以源文件开头为零。
py -3.12 -B video.py sheet 原片.mp4 --end 12 --every 1 --out tmp/06-overview
py -3.12 -B video.py sheet 原片.mp4 --start 4.4 --end 5.6 --every 0.1 --out tmp/07-detail

# 包络和画面共用同一版音乐。仅在已选音乐的拍速确为 120 时使用这个示例 BPM。
py -3.12 -B video.py analyze 配乐.wav --fps 30 --out tmp/08-audio
py -3.12 -B motion/render.py --title 流光 --bpm 120 --music 配乐.wav --envelope tmp/08-audio/envelope.json --out tmp/09-music.mp4
```

`sheet` 适合稀疏选材，最多取 240 个请求时间，拼图保留原始横竖比例。若只想找触地瞬间，先缩小时间范围。帧条的 `seek` 标签表示请求时间，精确剪切或跨机位同步应回读素材展示时间戳 PTS。`analyze` 解码第一条音轨，用 99 分位归一化逐帧 RMS 能量与正谱通量峰，生成 `energy`、`hit` 两个 0–1 值。它不会自动猜歌曲速度、找小节或剪出“最佳段落”。处理对象为本地可信短片，音频会完整载入内存，长节目先分段。

## 写镜头表

复制 [六秒模板](examples/starter.json) 后手工改内容。这套格式用于排片和复核，不能直接交给第三方自动剪辑器，也不包含业务数据或完整原片工程。

- `size` 给宽和高，`fps` 可用 `30` 或 `"30000/1001"`。`frames` 给确切总帧数，`audio` 是是否需要音轨。第一条音轨为检测对象。
- `shots` 覆盖整条片。区间从帧 0 开始，含 `start`，不含 `end`。每段写明 `name`、`source`、`focus`。分屏归入一个主段，多机位另填工作单。`check` 不会验证来源文字是否属实。
- `cues` 只标值得复看的事件。`cut` 是硬切，`accent` 是强调，`action` 是动作，`dissolve` 是渐变或展开。仅给需要核对音乐起音的事件设 `beat: true`。没有匀速节拍就省略 `bpm` 和 `phase_s`，仍可检查手工标注的事件。`phase_s` 是首个基准拍相对成片首帧的秒数。
- `plan` 校验连续性并输出 `check_frames`。`check` 对恒帧率成片逐帧解码，核对画幅、平均帧率、总帧数、时间戳以及音轨有无、首尾和响度。生成离线 HTML、JSON 和带帧号拼图。原始可变帧率素材用 `sheet` 选段，不能直接套恒帧率成片的时间戳检查。

## 怎样读报告

| 字段 | 含义与操作 |
|---|---|
| `grid_ms` | 计划帧相对最近理论节拍。非匀速音乐不要对整首套固定网格 |
| `audio_delta_ms` | 已编码音频局部起音减计划帧时间。单声道 12 kHz，8 ms Hann 窗，1 ms 步长，线性幅度正谱通量，默认搜索 ±100 ms。可用 `--search-ms 60` 收窄范围 |
| `visual_delta_frames` | 硬切附近相邻 RGB 平均绝对差的显著峰减计划帧，缩略为 192×108。闪光、摇镜和字幕入场会干扰 |
| `visual_minus_audio_ms` | 上述画面候选峰相对起音，正值表示更晚。只在两者均可识别时给出，不能据此宣称真实动作毫秒级同步 |
| `null` / `—` | 前者表示没找到足够显著的峰，后者表示该镜头未请求这项测量 |
| `review` | 低变化、近黑、偏离或需看动作的提示。按帧号复核，再记处理决定。全画面均值可能漏掉小范围运动 |
| `errors` | 规格或解码时序问题。输出摘要中的 `review` 计提示条数，HTML 橙色行还包含所有非硬切人工事件 |

`video.py` 退出码 0 表示已完成且无规格错误，1 表示发现规格错误，2 表示工具、输入、依赖或输出目录有问题。**人工看过、听过、确认授权**三项另记。时间戳按首帧归零，容许半个流时基刻度的舍入差，音频首尾容许一帧。按解码样本长度估算音频末端，不诊断音轨中间的 PTS 断裂、多音轨语言选择、HDR 或逐场广播规范。波形测量不能替代耳听。

## 回归

```powershell
py -3.12 -B test_video.py -v
py -3.12 -B test_core48.py -v
node --test test_camera.mjs
py -3.12 -B test_formula.py -v
py -3.12 -B motion/render.py --self-test
```

测试会在当前工程的 `tmp/` 单独生成样本。拒绝错误配置、已有输出目录、无声与有声计划冲突都属于预期反例。检查最终退出码和是否有用例被跳过。按需阅读 [动效导出说明](motion/README.md)。
