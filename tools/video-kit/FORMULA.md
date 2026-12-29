# 透明数学公式动效

用一个 JSON 文件管理多组公式。每组可以有多行，按行错开，逐字浮入并扫光，完整停留后淡出。适合把公式叠在讲解、演示或实拍上。

## 快速试用

使用 Python 3.10 以上版本、Matplotlib 3.6 以上版本和 Pillow 9.1 以上版本。NumPy 随 Matplotlib 安装。导出视频还需要 PATH 中的 `ffmpeg` 和 `ffprobe`，FFmpeg 必须带 `prores_ks` 编码器。无需浏览器和 LaTeX。运行期间不发起网络请求。

以下命令在仓库根目录执行。独立使用时，只需将 `formula.py` 和 `formulas.json` 放在一起，把命令里的路径换成实际位置。Linux 和 macOS 可把 `py -3.12` 改成 `python3`。

```powershell
# 先看排版，纯预览不检查、也不调用 FFmpeg
py -3.12 tools/video-kit/formula.py --preview-only --out tmp/video-kit-formula-layout

# 确认排版后，在另一个新目录导出带透明通道的 MOV
py -3.12 tools/video-kit/formula.py --config tools/video-kit/formulas.json --out tmp/video-kit-formula-render

# 同一份公式适配另一条整数帧率的时间线
py -3.12 tools/video-kit/formula.py --fps 30 --out tmp/video-kit-formula-30fps
```

每次指定一个**尚不存在**的输出目录。无论目录是否为空，重复使用都会报错退出。失败时保留已写出的中间文件，只有全部成功才会写 `manifest.json`。

## 写自己的配置

```json
{
  "width": 1920,
  "height": 1080,
  "fps": "30000/1001",
  "margin": 96,
  "seconds": 3.5,
  "color": "#F1F7FF",
  "accent": "#54E4F4",
  "groups": [
    {
      "name": "圆的面积",
      "lines": ["A = \\pi r^2", {"tex": "r > 0", "color": "#FFC681"}]
    },
    {
      "name": "求和",
      "frames": 90,
      "lines": ["\\sum_{k=1}^{n} k = \\frac{n(n+1)}{2}"]
    }
  ]
}
```

只需提供非空的 `groups`，每组至少一行 `lines`。公式使用 [Matplotlib MathText](https://matplotlib.org/stable/users/explain/text/mathtext.html) 语法，脚本自动加 `$`。在 JSON 中每个反斜杠写两次。请把换行拆成多个数组元素。组名可用中文。公式正文使用 STIX 数学字体，避免在公式内部混排中文或使用依赖完整 LaTeX 的环境、宏包和自定义命令。

| 字段 | 说明 |
|---|---|
| `width`、`height` | 画幅像素，默认 1920 × 1080。竖版可以交换宽高 |
| `margin` | 四边最小留白，默认短边的 1/12 向下取整，至少 2 像素。各行使用同一缩放比例，并按实际可见轮廓居中 |
| `fps` | 默认 30，分数帧率请用字符串，例如 `"24000/1001"`。`--fps` 优先于配置，不把 `29.97` 自动替换成 `30000/1001` |
| `seconds` | 全局默认每组 3.5 秒。组内可单独指定秒数。乘帧率后四舍五入至整帧，恰好半帧时向上 |
| `frames` | 组内指定精确帧数，覆盖全局 `seconds`。同一组内不能同时给 `seconds` 和 `frames`。至少 3 帧，建议 2 秒以上 |
| `color`、`accent` | 默认正文色与扫光色，格式均为 `#RRGGBB`。单行可用 `{"tex":"...","color":"#FFC681"}` 覆盖正文色 |
| `name` | 组名会加自动编号。文件名中的路径分隔符等被替换，重复组名也会单独输出 |

以 `30000/1001` fps 为例，3.5 秒会按 105 帧输出，实际时长 3.5035 秒。另一组指定 90 帧则为 3.003 秒。剪辑时以清单里的 `frames` 和 `fps` 对齐。

## 使用输出

- `01-组名.mov` 为无声 ProRes 4444 动画，含 Alpha。把它放在背景视频上方的轨道。普通播放器常把透明区域显示成黑底，可在剪辑软件里切换透明棋盘检查。
- `01-组名.png` 是带透明通道的完整显示帧。`preview-01.png` 是另做的深色底拼图，每页最多 12 组。
- `manifest.json` 记录帧率、画幅、各组公式、实际帧数、精确秒数分数 `duration`、小数秒 `seconds`、预览帧号和字形包围盒。`preview_frame` 从零计数，`bbox` 为左、上、右、下，不含右和下边界。完整导出还会记录 `ffprobe` 读回的编码、画幅、帧率、解码帧数和像素格式。

本工具以 8 位 RGBA 字形图层渲染，再交给 ProRes 4444 编码器。部分 FFmpeg 版本会读回 `yuva444p12le`，其中 `a` 表示保留透明通道。检查可见性时请选中段，首尾帧按设计全透明。

## 复测与排错

```powershell
py -3.12 -B tools/video-kit/test_formula.py -v
```

测试使用新的 `tmp/video-kit-formula-tests-*` 目录，覆盖 Matplotlib 新旧字形、长公式、根号与分数、竖屏安全区、重复导出保护及整数和分数帧率的 Alpha 解码。缺少 FFmpeg 或 ffprobe 时，媒体解码用例会显示跳过。解析错误会指出出错组和行。过长公式应拆行或增大画幅；脚本不会裁掉多余内容。命令返回 0 表示生成完成，其他退出码表示参数、导出或检查失败。
