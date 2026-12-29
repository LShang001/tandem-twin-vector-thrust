# 流光 · 六秒动效起点

双击 `index.html`，保留同目录的 `motion.js`。可直接拖动时间条、逐帧查看，调整片名、画幅、帧率、前后两色和 BPM。浏览器只在本地读取选中的音乐。默认无音轨，不依赖网站、字体下载或原始项目。

## 导出 MP4

Windows 上需 Microsoft Edge、Python 3.12、Python 包 `playwright`，以及 PATH 中支持 libx264 和 AAC 的 FFmpeg。下面从包含 `tools` 的目录执行，`tmp` 必须已存在。单独复制本目录后也可以在本目录内将脚本路径改为 `render.py`。

```powershell
py -3.12 tools/video-kit/motion/render.py --self-test
py -3.12 tools/video-kit/motion/render.py --out tmp/流光.mp4
py -3.12 tools/video-kit/motion/render.py --orientation portrait --fps 25 --bpm 115 --title 极光 --primary '#61ffbb' --accent '#ff9057' --out tmp/极光.mp4
```

增加 `--music "本地音乐.wav"` 可取开头 6 秒，过短会报错。输出路径不能已存在。横屏 1920×1080，竖屏 1080×1920，帧率 1–240 的整数，默认 30。`--bpm` 接受 40 至 240 的整数。节拍以 0 秒为第一拍，在最接近第 3 秒的整拍换色并扩散光环。它演示 BPM 网格，没有自动识别音乐的起拍位置。网页上改的值不会写回文件，导出时请用相同参数。

如需强弱响应，先用上一级 `video.py analyze` 读取配乐，再在网页选择 `envelope.json` 或在导出命令中加 `--envelope tmp/音频/envelope.json`。选用与音乐同一版本、相同帧率的包络。转场时刻仍按 BPM 排列，包络仅驱动局部高亮、缩放和轨迹宽度，不能替代人工选定乐句。

## 修改动效

`motion.js` 顶部的 `defaults` 定义风格和种子。`sample(frame)` 用绝对帧号求非匀速曲线参数，以同一段内的插值位置决定光丝末端、圆标和弧长读数。替换路径时一起重算累计弧长和法向。`draw(frame)` 是页面和导出的共同入口，帧号从 0 开始。每次导出前会按“首帧 → 末帧 → 首帧”和中段跳转两种顺序逐像素比对原始画布。`--self-test` 只运行这些检查以及可选的音乐长度检查，不写视频。同一浏览器内可重复跳帧，不保证不同设备的字体栅格化或压缩结果逐位相同。
