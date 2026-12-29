"""@file retime.py @module 技术视频 / 镜头节奏
@brief 按绝对拍位重排镜头表，并导出可复核的帧号与采样位置。
@details 只编辑计划，不移动媒体。不推断曲目的速度。所有输出写到新目录。
         使用初始计划作输入，避免反复量化。与 video.py 共用字段验证。
@frame 从零开始，[start,end) 成片帧。@units 帧、秒、BPM、Hz
@theory N/A。@ref PLAYBOOK.md §3、video.py::parse_plan
"""
import argparse
import csv
from copy import deepcopy
from pathlib import Path
import sys

import video


def remap(source, bpm, fps, phase=0):
    """保持首帧为零，首拍前留白并入第一镜；中间事件用同一个函数转换。"""
    old, _, _ = video.parse_plan(source)
    old_bpm = video.number(source["bpm"], "原 BPM")
    old_phase = video.number(source.get("phase_s", 0), "原首拍")
    fps, bpm, phase = (video.number(x, tag) for x, tag in
                       ((fps, "帧率"), (bpm, "BPM"), (phase, "首拍")))
    if not 0 < fps <= 240 or bpm <= 0 or not 0 <= phase < 60 / bpm:
        raise ValueError("帧率应在 (0,240]，BPM 应为正，首拍应在第一拍周期内")
    if not 0 <= old_phase < 60 / old_bpm:
        raise ValueError("源计划首拍应在第一拍周期内")

    def frame(i):
        # @formula t_new = φ_new + (i/F_old − φ_old) · BPM_old/BPM_new。
        # @ref PLAYBOOK.md §3。只在最终映射时取整，不能逐镜累加已取整的长度。
        if i == 0 and old_phase == phase:
            return 0
        return round((phase + (i / old - old_phase) * old_bpm / bpm) * fps)

    result = deepcopy(source)
    result.update(fps=str(fps), bpm=str(bpm), phase_s=str(phase), frames=frame(source["frames"]))
    for shot in result["shots"]:
        shot["start"] = frame(shot["start"]) if shot["start"] else 0
        shot["end"] = frame(shot["end"])
    for cue in result.get("cues", []):
        cue["frame"] = frame(cue["frame"])
    # 低帧率下相邻标记可能合并，交给同一校验器明确拒绝。
    video.parse_plan(result)
    return result


def safe_cell(text):
    """防止剪辑工作表中的任意标签被电子表格解析成公式。"""
    return "'" + text if text.lstrip().startswith(("=", "+", "-", "@")) else text


def export(doc, folder, sr=48000):
    """写出计划、镜头和事件表。采样位置按已量化的画面时间计算。"""
    fps, _, cues = video.parse_plan(doc)
    video.integer(sr, "采样率", 1)
    folder.mkdir(parents=True, exist_ok=False)
    video.save(folder / "plan.json", doc)
    with (folder / "shots.csv").open("x", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["起帧", "出帧（不含）", "长度（帧）", "入点（秒）", "出点（秒）", "镜头", "来源", "复核"])
        for s in doc["shots"]:
            a, b = s["start"], s["end"]
            writer.writerow([a, b, b-a, round(float(a/fps), 6), round(float(b/fps), 6),
                             *[safe_cell(s[k]) for k in ("name", "source", "focus")]])
    with (folder / "cues.csv").open("x", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["事件帧", "时间（秒）", f"音效入点（{sr} Hz 样本）", "种类", "事件", "理论拍差（毫秒）"])
        for c in cues:
            writer.writerow([c["frame"], c["seconds"], round(c["frame"] * sr / fps),
                             c["kind"], safe_cell(c["name"]), c.get("grid_ms", "")])


def main(argv=None):
    ap = argparse.ArgumentParser(description="将固定节拍镜头表按新拍速排版，保留分拍位置")
    ap.add_argument("--plan", type=Path, required=True)
    ap.add_argument("--bpm", required=True)
    ap.add_argument("--fps", required=True, help="可填 30000/1001")
    ap.add_argument("--phase", default="0", help="首个基准拍的秒数，默认 0")
    ap.add_argument("--sr", default=48000, type=int)
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args(argv)
    try:
        plan = remap(video.load(args.plan), args.bpm, args.fps, args.phase)
        export(plan, args.out, args.sr)
        print(f"{len(plan['shots'])} 段，共 {plan['frames']} 帧，{video.index(plan)['seconds']} 秒。")
        return 0
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
        print(f"重排失败，请检查固定节拍计划、参数与新输出路径。{exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

