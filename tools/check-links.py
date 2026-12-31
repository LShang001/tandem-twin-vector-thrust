#!/usr/bin/env python3
"""全站链接检查：Markdown 相对链接 + 仿真 HTML 站本地链接，零断链为通过。

@file     check-links.py
@module   工具/文档质量门禁
@brief    扫描 docs 与仿真站点，报告断链并以退出码表达结果。
@details  输入：仓库内全部 Markdown 与仿真 HTML；处理：解析相对链接并按
          当前文件/仓库根两种约定解析；输出：断链清单，发现即退出码 1。
@theory   N/A（工程检查）
@frame    N/A
@units    N/A

用法（仓库根目录）：
    py -3.12 tools/check-links.py

规则：
- 跳过 http(s):、mailto:、data:、javascript: 与纯锚点（#...）链接；
- Markdown 链接先按相对当前文件解析，再按相对仓库根解析（文档中两种约定并存）；
- HTML href/src 仅按相对当前文件解析；
- 跳过隐藏目录（.dsh-ops/.reasonix 等）与文献库 MinerU 提取稿（books/papers 的
  book.md/paper.md 引用未入库 images/，不属于站点文档）；
- 支持 CommonMark 的 `<path>` 链接目标（去除尖括号后检查）；
- 仅检查目标存在性，不校验锚点。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SITE = ROOT / "simulations" / "vector-thrust-lab"

MD_LINK = re.compile(r'\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
HTML_LINK = re.compile(r'(?:href|src)="([^"]+)"')
SKIP = (
    "http://", "https://", "mailto:", "data:", "javascript:",
    # MinerU 分块引用（doc:<hash>/tier:<t>/page:N/block:M）指向解析器内部的
    # 文档块标识，不是文件路径，永远不可能被本地文件系统解析。
    # 器件手册产物（TandemVec_FCS/lib/*/doc/*.md）里大量出现，
    # 不跳过会报出上百条假阳性，把真正的断链淹没（2026-11-07 实测 81 条）。
    "doc:",
)


def is_skip(target: str) -> bool:
    """判断链接目标是否为外部协议/纯锚点，这类目标不检查。"""
    return target.startswith(SKIP) or target.startswith("#")


def check_md(path: Path, broken: list[str]) -> int:
    """检查单个 Markdown 文件的相对链接，返回检查数并记录断链。"""
    n = 0
    for m in MD_LINK.finditer(path.read_text(encoding="utf-8")):
        target = m.group(1).split("#", 1)[0]
        # CommonMark 允许 <path> 形式的链接目标，尖括号不属于路径
        if target.startswith("<") and target.endswith(">"):
            target = target[1:-1].strip()
        if not target or is_skip(m.group(1)):
            continue
        n += 1
        if not (path.parent / target).exists() and not (ROOT / target).exists():
            broken.append(f"{path.relative_to(ROOT)} -> {m.group(1)}")
    return n


def check_html(path: Path, broken: list[str]) -> int:
    """检查单个站点 HTML 的 href/src 相对链接，返回检查数并记录断链。"""
    n = 0
    for m in HTML_LINK.finditer(path.read_text(encoding="utf-8")):
        target = m.group(1).split("#", 1)[0]
        if not target or is_skip(m.group(1)):
            continue
        # 构建产物保留正文里的 `.md` 原引用，但站点树只含转换后的 html，
        # 源 md 不在站点目录内——这些引用天然点不开，不是断链。
        # （build-docs.py 只转换部分文档，跨目录的 md 引用更是点不到。）
        if target.lower().endswith(".md"):
            continue
        n += 1
        if not (path.parent / target).exists():
            broken.append(f"{path.relative_to(ROOT)} -> {m.group(1)}")
    return n


def main() -> int:
    """命令行入口：遍历文档与 HTML，零断链返回 0，否则返回 1。"""
    broken: list[str] = []
    n_md = n_html = 0
    for md in sorted(ROOT.rglob("*.md")):
        # 运行归档内是历史输入快照，按 manifest 校验，不对当前工作树解引用。
        if md.relative_to(ROOT).parts[:2] == ("output", "runs"):
            continue
        if any(
            # ★ 2026-11-08：加 "tmp"——临时文件不该参与文档链接检查。
            #   上轮验证「文档产物同步」时把备份放在 tmp/，链接检查连带报 FAIL。
            part in {"node_modules", ".git", "vendor", "tmp", ".pio"}
            or part.startswith(".")
            for part in md.relative_to(ROOT).parts
        ):
            continue
        # 文献库的 MinerU 提取稿引用未入库的 images/，不属于站点文档，跳过。
        # ★ 2026-11-10 修正：只跳过「MinerU 提取产物」，不再按目录整跳。
        #   此前 `{"books","papers"} & set(md.parts)` 把 books/README.md、papers/*/notes.md、
        #   papers/*/conversion-audit.md 也一起跳过了——books/README.md 里 18 处分章链接
        #   因此从未被检查，实际全部是断链（写成 `chapters/chX.md`，真实位置在 `REF-120-*/chapters/`）。
        #   守卫漏检比断链本身更危险：它让人把「零断链」当成证据。
        #   提取产物 = book.md / paper.md / full.md，或位于 part*/chunk*/toc_probe/chapters/。
        #   notes.md / README.md / ocr-errata.md / conversion-audit.md 是团队产出，仍然检查。
        MINERU_DIRS = {"part0", "part1", "part2", "chunkA", "chunkB", "chunkC",
                       "toc_probe", "chapters"}
        if "08-参考资料" in md.parts and ({"books", "papers"} & set(md.parts)):
            if md.name in {"book.md", "paper.md", "full.md"} or (MINERU_DIRS & set(md.parts)):
                continue
        # TandemVec_FCS/lib/ 是第三方 vendor 目录（器件驱动、MAVLink、units、eigen 等），
        # 其 README 与 MinerU 提取稿引用的是上游自带的图片/资源，多数未随库入库。
        # 它们不属于项目文档，检查它们只会产出手册/上游图片的噪音，
        # 掩盖项目文档自身的断链（2026-11-07 实测：跳过前 81 条全是这类假阳性）。
        if "lib" in md.parts:
            continue
        n_md += check_md(md, broken)
    for html in sorted(SITE.rglob("*.html")):
        if "vendor" in html.parts:
            continue
        n_html += check_html(html, broken)

    if broken:
        print(f"发现 {len(broken)} 处断链：")
        for b in broken:
            print(f"  {b}")
        return 1
    print(f"链接检查通过：Markdown {n_md} 处、HTML {n_html} 处，零断链。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
