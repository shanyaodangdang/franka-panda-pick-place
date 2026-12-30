#!/usr/bin/env python3
"""生成可长期持续更新的 Word 版项目学习与技术讲解手册。

输出路径:
    docs/Franka_Panda_学习与技术手册.docx

用法:
    python scripts/build_handbook_docx.py

说明:
    每完成一个新模块，只需在本脚本中新增对应章节函数并重新运行，
    即可自动从 results/*.json 读取真实实验数据并生成最新 Word 手册。
"""

from __future__ import annotations

import json
from pathlib import Path

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_ALIGN_VERTICAL
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.shared import Cm, Inches, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
DOCS_DIR = ROOT / "docs"
FIG_DIR = DOCS_DIR / "figures"
RESULTS_DIR = ROOT / "results"
OUT_DOCX = DOCS_DIR / "Franka_Panda_学习与技术手册.docx"

# 统一配色（沉稳工程蓝 + 柔和辅助色）
HEX_PRIMARY = "1F4E79"      # 主标题 / 表头深蓝
HEX_ACCENT = "2E75B6"       # 二级标题 / 强调蓝
HEX_LIGHT_BLUE = "EBF3FA"   # 提示框浅蓝背景
HEX_LIGHT_GREEN = "EDF7F1"  # 重点/结论浅绿背景
HEX_GREEN_BORDER = "2F855A"
HEX_LIGHT_AMBER = "FFF8EB"  # 易错坑浅黄背景
HEX_AMBER_BORDER = "C05621"
HEX_CODE_BG = "F4F6F9"      # 代码块浅灰背景
HEX_BORDER = "CBD5E0"       # 表格浅灰边框
HEX_STRIPE = "F7FAFC"       # 表格斑马纹

CJK_FONT = "Noto Sans CJK SC"
MONO_FONT = "DejaVu Sans Mono"


def set_run_font(
    run,
    font_name: str = CJK_FONT,
    size_pt: float = 10.5,
    bold: bool = False,
    italic: bool = False,
    color_hex: str | None = None,
) -> None:
    run.font.name = font_name
    run._element.rPr.rFonts.set(qn("w:eastAsia"), font_name)
    run._element.rPr.rFonts.set(qn("w:ascii"), font_name)
    run._element.rPr.rFonts.set(qn("w:hAnsi"), font_name)
    run.font.size = Pt(size_pt)
    run.bold = bold
    run.italic = italic
    if color_hex:
        run.font.color.rgb = RGBColor.from_string(color_hex)


def set_cell_shading(cell, fill_hex: str) -> None:
    shading = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{fill_hex}"/>')
    cell._tc.get_or_add_tcPr().append(shading)


def set_cell_margins(cell, top=80, bottom=80, left=120, right=120) -> None:
    tcPr = cell._tc.get_or_add_tcPr()
    tcMar = OxmlElement("w:tcMar")
    for m, val in (("top", top), ("bottom", bottom), ("left", left), ("right", right)):
        node = OxmlElement(f"w:{m}")
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")
        tcMar.append(node)
    tcPr.append(tcMar)


def set_table_borders(table, color_hex: str = HEX_BORDER, sz: str = "4") -> None:
    tblPr = table._tbl.tblPr
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        f'  <w:top w:val="single" w:sz="{sz}" w:space="0" w:color="{color_hex}"/>'
        f'  <w:bottom w:val="single" w:sz="{sz}" w:space="0" w:color="{color_hex}"/>'
        f'  <w:insideH w:val="single" w:sz="{sz}" w:space="0" w:color="{color_hex}"/>'
        f'  <w:left w:val="none"/>'
        f'  <w:right w:val="none"/>'
        f'  <w:insideV w:val="single" w:sz="{sz}" w:space="0" w:color="{color_hex}"/>'
        f'</w:tblBorders>'
    )
    tblPr.append(borders)


def add_p(
    doc: Document,
    text: str = "",
    size_pt: float = 10.5,
    bold: bool = False,
    color_hex: str = "1A202C",
    space_before: float = 2,
    space_after: float = 5,
    line_spacing: float = 1.38,
    align=WD_ALIGN_PARAGRAPH.LEFT,
):
    p = doc.add_paragraph()
    p.alignment = align
    pf = p.paragraph_format
    pf.space_before = Pt(space_before)
    pf.space_after = Pt(space_after)
    pf.line_spacing = line_spacing
    if text:
        r = p.add_run(text)
        set_run_font(r, size_pt=size_pt, bold=bold, color_hex=color_hex)
    return p


def add_rich_bullet(doc: Document, lead: str, body: str) -> None:
    p = doc.add_paragraph(style="List Bullet")
    pf = p.paragraph_format
    pf.space_before = Pt(1.5)
    pf.space_after = Pt(3)
    pf.line_spacing = 1.35
    r1 = p.add_run(lead)
    set_run_font(r1, size_pt=10.2, bold=True, color_hex=HEX_PRIMARY)
    r2 = p.add_run(body)
    set_run_font(r2, size_pt=10.2, bold=False, color_hex="2D3748")


def add_h1(doc: Document, text: str) -> None:
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(14)
    pf.space_after = Pt(6)
    pf.keep_with_next = True
    # 底部细线装饰
    pBdr = parse_xml(
        f'<w:pBdr {nsdecls("w")}>'
        f'  <w:bottom w:val="single" w:sz="12" w:space="4" w:color="{HEX_PRIMARY}"/>'
        f'</w:pBdr>'
    )
    p._p.get_or_add_pPr().append(pBdr)
    r = p.add_run(text)
    set_run_font(r, size_pt=15.5, bold=True, color_hex=HEX_PRIMARY)


def add_h2(doc: Document, text: str) -> None:
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(11)
    pf.space_after = Pt(4)
    pf.keep_with_next = True
    r = p.add_run(text)
    set_run_font(r, size_pt=12.5, bold=True, color_hex=HEX_ACCENT)


def add_h3(doc: Document, text: str) -> None:
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(7)
    pf.space_after = Pt(2.5)
    pf.keep_with_next = True
    r = p.add_run(text)
    set_run_font(r, size_pt=10.8, bold=True, color_hex="1A365D")


def add_callout(
    doc: Document,
    title: str,
    lines: list[str],
    bg_hex: str = HEX_LIGHT_BLUE,
    border_hex: str = HEX_ACCENT,
) -> None:
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    cell = tbl.cell(0, 0)
    cell.width = Cm(16.4)
    set_cell_shading(cell, bg_hex)
    set_cell_margins(cell, top=110, bottom=110, left=180, right=160)
    tcPr = cell._tc.get_or_add_tcPr()
    borders = parse_xml(
        f'<w:tcBorders {nsdecls("w")}>'
        f'  <w:left w:val="single" w:sz="20" w:space="0" w:color="{border_hex}"/>'
        f'  <w:top w:val="none"/><w:right w:val="none"/><w:bottom w:val="none"/>'
        f'</w:tcBorders>'
    )
    tcPr.append(borders)

    p = cell.paragraphs[0]
    p.paragraph_format.space_before = Pt(0)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.line_spacing = 1.32
    rt = p.add_run(title)
    set_run_font(rt, size_pt=10.2, bold=True, color_hex=border_hex)

    for idx, line in enumerate(lines):
        lp = cell.add_paragraph()
        lp.paragraph_format.space_before = Pt(1)
        lp.paragraph_format.space_after = Pt(0 if idx == len(lines) - 1 else 2)
        lp.paragraph_format.line_spacing = 1.32
        rl = lp.add_run(line)
        set_run_font(rl, size_pt=9.7, color_hex="2D3748")

    # 段落间留白
    sp = doc.add_paragraph()
    sp.paragraph_format.space_before = Pt(0)
    sp.paragraph_format.space_after = Pt(4)


def add_code_block(doc: Document, title: str, code: str) -> None:
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    cell = tbl.cell(0, 0)
    cell.width = Cm(16.4)
    set_cell_shading(cell, HEX_CODE_BG)
    set_cell_margins(cell, top=90, bottom=90, left=140, right=140)
    tcPr = cell._tc.get_or_add_tcPr()
    borders = parse_xml(
        f'<w:tcBorders {nsdecls("w")}>'
        f'  <w:top w:val="single" w:sz="6" w:space="0" w:color="{HEX_BORDER}"/>'
        f'  <w:bottom w:val="single" w:sz="6" w:space="0" w:color="{HEX_BORDER}"/>'
        f'  <w:left w:val="single" w:sz="16" w:space="0" w:color="4A5568"/>'
        f'  <w:right w:val="single" w:sz="6" w:space="0" w:color="{HEX_BORDER}"/>'
        f'</w:tcBorders>'
    )
    tcPr.append(borders)

    p0 = cell.paragraphs[0]
    p0.paragraph_format.space_after = Pt(4)
    rt = p0.add_run(title)
    set_run_font(rt, font_name=CJK_FONT, size_pt=9.2, bold=True, color_hex="4A5568")

    pc = cell.add_paragraph()
    pc.paragraph_format.space_before = Pt(0)
    pc.paragraph_format.space_after = Pt(0)
    pc.paragraph_format.line_spacing = 1.18
    rc = pc.add_run(code.strip("\n"))
    set_run_font(rc, font_name=MONO_FONT, size_pt=8.4, color_hex="1A202C")

    sp = doc.add_paragraph()
    sp.paragraph_format.space_after = Pt(4)


def add_styled_table(
    doc: Document,
    headers: list[str],
    rows: list[list[str]],
    col_widths_cm: list[float] | None = None,
) -> None:
    tbl = doc.add_table(rows=1 + len(rows), cols=len(headers))
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_table_borders(tbl)

    # 表头
    hdr_row = tbl.rows[0]
    for j, h in enumerate(headers):
        cell = hdr_row.cells[j]
        if col_widths_cm:
            cell.width = Cm(col_widths_cm[j])
        set_cell_shading(cell, HEX_PRIMARY)
        set_cell_margins(cell, top=85, bottom=85, left=100, right=100)
        cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
        p = cell.paragraphs[0]
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(0)
        r = p.add_run(h)
        set_run_font(r, size_pt=9.5, bold=True, color_hex="FFFFFF")

    # 数据行
    for i, row_data in enumerate(rows):
        row = tbl.rows[i + 1]
        bg = HEX_STRIPE if i % 2 == 1 else "FFFFFF"
        for j, val in enumerate(row_data):
            cell = row.cells[j]
            if col_widths_cm:
                cell.width = Cm(col_widths_cm[j])
            set_cell_shading(cell, bg)
            set_cell_margins(cell, top=70, bottom=70, left=100, right=100)
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            p = cell.paragraphs[0]
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.25
            r = p.add_run(str(val))
            set_run_font(r, size_pt=9.2, bold=(j == 0), color_hex="1A202C")

    sp = doc.add_paragraph()
    sp.paragraph_format.space_after = Pt(4)


def add_figure(doc: Document, img_path: Path, width_cm: float, caption: str) -> None:
    if not img_path.exists():
        add_p(doc, f"[提示：缺少图片 {img_path}]", color_hex="C53030")
        return
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.keep_with_next = True
    r = p.add_run()
    r.add_picture(str(img_path), width=Cm(width_cm))

    cap = doc.add_paragraph()
    cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
    cap.paragraph_format.space_before = Pt(0)
    cap.paragraph_format.space_after = Pt(7)
    rc = cap.add_run(caption)
    set_run_font(rc, size_pt=8.8, italic=True, color_hex="4A5568")


def setup_page_and_header(doc: Document) -> None:
    section = doc.sections[0]
    section.page_width = Cm(21.0)
    section.page_height = Cm(29.7)
    section.top_margin = Cm(2.0)
    section.bottom_margin = Cm(1.9)
    section.left_margin = Cm(2.1)
    section.right_margin = Cm(2.1)

    header = section.header
    hp = header.paragraphs[0]
    hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    hr = hp.add_run("Franka Panda 机械臂抓取闭环项目 · 学习与技术讲解手册（持续更新）")
    set_run_font(hr, size_pt=8.2, color_hex="718096")

    footer = section.footer
    fp = footer.paragraphs[0]
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fr = fp.add_run("第 ")
    set_run_font(fr, size_pt=8.2, color_hex="718096")
    fld = OxmlElement("w:fldSimple")
    fld.set(qn("w:instr"), "PAGE")
    fp._p.append(fld)
    fr2 = fp.add_run(" 页")
    set_run_font(fr2, size_pt=8.2, color_hex="718096")


def build_cover(doc: Document) -> None:
    add_p(doc, "", space_before=60)
    p_tag = add_p(
        doc,
        "ROBOTICS LEARNING & ENGINEERING HANDBOOK",
        size_pt=10,
        bold=True,
        color_hex=HEX_ACCENT,
        align=WD_ALIGN_PARAGRAPH.CENTER,
        space_after=8,
    )
    _ = p_tag

    add_p(
        doc,
        "Franka Panda 机械臂\n桌面抓取与放置闭环控制系统",
        size_pt=24,
        bold=True,
        color_hex=HEX_PRIMARY,
        align=WD_ALIGN_PARAGRAPH.CENTER,
        line_spacing=1.28,
        space_after=14,
    )
    add_p(
        doc,
        "零基础友好 · 项目开发流程拆解 · 核心机器人知识精讲 · 面试备考笔记",
        size_pt=12.5,
        bold=False,
        color_hex="4A5568",
        align=WD_ALIGN_PARAGRAPH.CENTER,
        space_after=28,
    )

    add_styled_table(
        doc,
        ["文档信息", "内容"],
        [
            ["对应代码仓库", "franka_panda_pick_place"],
            ["目标岗位方向", "上海机器人运动控制 / 机械臂操作算法 / 机器人开发实习"],
            ["当前已覆盖进度", "模块 1～8（含抓空重试、卡棱角测角旋转对齐、触觉滑移检测自适应加力！）"],
            ["核心技术栈", "MuJoCo · Pinocchio · OSQP · RGB-D 视觉 · 阻抗力控 · C++17"],
            ["更新方式", "每完成一个新模块，往本手册追加一章（代码、公式、图示、真实数据、面试题）"],
        ],
        col_widths_cm=[4.5, 11.9],
    )

    add_p(doc, "", space_before=24)
    add_callout(
        doc,
        "📖 给基础比较薄弱的你：这本手册怎么读最轻松？",
        [
            "1. 先看【第 0 章】，把机械臂抓东西想象成“人伸手拿桌上的水杯”，先建立全局地图。",
            "2. 每一章都按「为什么做 → 用大白话讲原理 → 看代码在干嘛 → 看实测数据 → 面试怎么说」的顺序写，遇到不懂的英文缩写直接翻本章末尾的【术语小词典】。",
            "3. 不需要一次背完所有公式！第一遍只看懂“输入是什么、输出是什么、解决什么问题”，等后面做逆解和力控时你再回头看，就会豁然开朗。",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )
    doc.add_page_break()


def build_chapter_0(doc: Document) -> None:
    add_h1(doc, "第 0 章  先把全局看懂：机器人抓取项目到底怎么运转？")
    add_p(
        doc,
        "很多同学刚开始看机器人代码会发懵，觉得一堆文件、一堆矩阵不知道谁在调用谁。"
        "其实，把机械臂从桌子上抓起一个方块，和「人伸手去桌上拿一个水杯」的过程一模一样：",
    )

    add_styled_table(
        doc,
        ["人的身体器官 / 能力", "机器人系统模块", "在本项目里对应的文件夹", "大白话解释"],
        [
            ["眼睛（看水杯在哪）", "感知层（Perception）", "src/perception/", "用顶视 RGB-D 相机拍一张彩色图+深度图，算出方块在桌面上的坐标。"],
            ["大脑（决定先伸手还是先松开）", "任务状态机（Task）", "src/task/", "排流程：看见物体 → 飞到上方 → 降下去 → 夹紧 → 抬起 → 搬走 → 放下。"],
            ["空间直觉（手腕转几度指尖会动多少）", "运动学/动力学模型层", "src/model/（已完成）", "用 Pinocchio 独立算出机械臂的几何关系和重量分布，告诉控制器怎么发力。"],
            ["小脑（平滑发力、不撞翻杯子）", "规划与控制层", "src/planning/、src/control/", "规划平滑路线（五次多项式），并用 IK / QP / 阻抗控制算出关节指令。"],
            ["肌肉和物理世界（真的去碰杯子）", "底层驱动 / 仿真器", "src/sim/（已完成）", "目前用 MuJoCo 模拟真实物理世界；以后换真机就把这一层换成 libfranka。"],
        ],
        col_widths_cm=[3.3, 3.2, 3.8, 6.1],
    )

    add_h2(doc, "0.1  一张图看懂：为什么我们要按“工业界标准”分层？")
    add_p(
        doc,
        "同样是做一个抓取仿真，初学者往往把所有代码都塞进一个 Python 脚本，控制器直接调用 MuJoCo 内部函数。"
        "那样写确实跑得快，但面试官一问「上真机没有 MuJoCo 怎么办？」就答不上来了。"
        "下面这张图对比了两种写法：",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_arch_compare.png",
        16.2,
        "图 0-1  耦合式仿真脚本（左）与本项目采用的 Sim2Real 解耦架构（右）对比",
    )

    add_h2(doc, "0.2  当前仓库目录导览（你只需要先认识这几个）")
    add_styled_table(
        doc,
        ["路径", "作用", "当前状态"],
        [
            ["configs/scene.yaml", "总配置文件：写明场景 XML、机械臂 XML、TCP 偏移、夹爪范围等", "已配置"],
            ["assets/scene_pick_place.xml", "完整仿真场景（机械臂 + 桌子 + 方块 + 放置区）", "已完成"],
            ["assets/franka_emika_panda/panda.xml", "纯机械臂本体模型（没有桌子，专门给 Pinocchio 读）", "软链接复用"],
            ["src/sim/panda_interface.py", "MuJoCo 底层接口：读关节/物体/夹爪状态，发控制指令", "模块 1 完成"],
            ["src/model/panda_model.py", "Pinocchio 独立模型层：脱离 MuJoCo 算 FK / J / M / h / g", "模块 2 完成"],
            ["src/control/ik.py", "自适应 DLS 迭代逆解 + 7-DoF 零空间姿态保持", "模块 3 完成"],
            ["src/control/qp_controller.py", "基于 OSQP 的任务空间 QP 速度控制器（含限位/速度硬约束）", "模块 3 完成"],
            ["src/planning/trajectory.py", "五次多项式时间缩放 + 四元数 SLERP 笛卡尔平滑轨迹规划", "模块 4 完成"],
            ["src/task/pick_place_fsm.py", "Pick-and-Place 有限状态机（含非真值抓取判定与重试）", "模块 5 完成"],
            ["src/perception/wrist_rgbd_detector.py", "腕部 Eye-in-Hand RGB-D 视觉定位（RGB-D 融合 + Pinocchio 外参）", "模块 6 完成"],
            ["src/control/impedance.py", "笛卡尔阻抗力矩控制器（虚拟弹簧阻尼 + 零空间 + RNEA 前馈）", "模块 7 完成"],
            ["scripts/01_check_sim_interface.py", "模块 1 验证脚本（验证场景加载、FK、雅可比、伺服保持、夹爪）", "全部 PASS"],
            ["scripts/02_check_pinocchio_model.py", "模块 2 验证脚本（Pinocchio vs MuJoCo 对齐 + 实时测速）", "全部 PASS"],
            ["scripts/03_check_ik_and_qp.py", "模块 3 验证脚本（奇异对比 / 阻尼扫描 / 零空间 / QP 限位）", "全部 PASS"],
            ["scripts/04_check_trajectory.py", "模块 4 验证脚本（匀速 vs 五次+SLERP 冲击与误差对比）", "全部 PASS"],
            ["scripts/05_run_pick_place.py", "模块 5 端到端抓取放置演示（含 GIF 导出与实测评估）", "全部 PASS"],
            ["scripts/06_check_wrist_perception_and_pick.py", "模块 6 腕部视觉 20 组测精度 + 4 步主动视觉盲抓闭环", "全部 PASS"],
            ["scripts/07_check_impedance_and_centering.py", "模块 7 力矩阻抗抗扰与意外接触缓冲对比（峰值力降 93.8%）", "全部 PASS"],
            ["results/", "每次运行脚本自动输出的 JSON 指标和图片", "已有真实数据"],
            ["docs/", "本 Word 学习手册以及配图", "持续更新"],
        ],
        col_widths_cm=[5.6, 8.2, 2.6],
    )


def build_chapter_1(doc: Document, m1: dict) -> None:
    add_h1(doc, "第 1 章  模块 1 回顾：仿真场景与机器人底层接口")
    add_p(
        doc,
        "模块 1 是你之前已经跑通的地基。为了让你心里有底，我把这一步里最重要的 4 个基础概念用大白话梳理一遍。",
    )

    add_figure(
        doc,
        RESULTS_DIR / "module1_scene.png",
        11.8,
        "图 1-1  模块 1 搭好的 MuJoCo 抓取场景：Franka Panda（7 自由度臂 + 平行夹爪）、木桌、蓝色方块、绿色放置区",
    )

    add_h2(doc, "1.1  四个必须分清的仿真基础概念")
    add_rich_bullet(
        doc,
        "MjModel（图纸） vs MjData（实时状态）：",
        "MjModel 存放不会变的东西，比如连杆多长、多重、关节限位是多少（相当于汽车的设计图纸）；"
        "MjData 存放每毫秒都在变的东西，比如当前关节转到几度、速度多快、受了多大力（相当于仪表盘实时读数）。",
    )
    add_rich_bullet(
        doc,
        "hand（手腕） vs grasp_site / TCP（真正抓东西的点）：",
        "TCP 是 Tool Center Point（工具中心点）。机械臂官方模型最后一个刚体叫 hand，其实位置在手腕底盘上；"
        "真正夹方块的地方在两根手指的指尖中点，往前延伸了 0.1034 米（10.34 厘米）。"
        "我们在代码里用 MjSpec 给它挂了一个红点叫 grasp_site，以后所有运动学和控制都对齐这个点。",
    )
    add_rich_bullet(
        doc,
        "位置伺服执行器（actuator1 ~ actuator7）：",
        "目前这 7 个电机处于“位置模式”——你给它一个目标角度 q_d（单位：弧度 rad），内部的 PD 弹簧阻尼器就会自动出力把关节掰过去。"
        "后天做阻抗力控时，我们会切换到“力矩模式”，直接自己算每个关节要出多少牛·米（N·m）的力。",
    )
    add_rich_bullet(
        doc,
        "夹爪开度映射（actuator8）：",
        "MuJoCo 官方 Panda 模型里，夹爪控制指令范围是 0 ~ 255（255 是完全张开，总宽度 0.08 m = 8 cm；0 是完全闭合）。"
        "我们在 PandaSim 里封装了 set_gripper(width)，上层直接传“我想张开到 0.04 米”，不用记 0~255 的奇怪数字。",
    )

    add_h2(doc, "1.2  模块 1 真实运行指标（来自 results/module1_check.json）")
    add_styled_table(
        doc,
        ["检查项", "实测数值", "怎么理解这个数？"],
        [
            ["自由度规模 (nq / nv / nu)", f"{m1['nq']} / {m1['nv']} / {m1['nu']}", "16 个位置变量 = 7臂+2指+方块(7维位姿)；8 个电机 = 7臂+1夹爪。"],
            ["仿真步长 timestep", f"{m1['timestep']} s (500 Hz)", "每推进 1 步物理世界经过 2 毫秒。"],
            ["home 状态下指尖 TCP 坐标", f"[{m1['home_tcp_pos'][0]:.3f}, {m1['home_tcp_pos'][1]:.3f}, {m1['home_tcp_pos'][2]:.3f}] m", "在基座前方约 55.4 cm、高度约 52.1 cm 的位置。"],
            ["目标方块初始坐标", f"[{m1['home_cube_pos'][0]:.3f}, {m1['home_cube_pos'][1]:.3f}, {m1['home_cube_pos'][2]:.3f}] m", "边长 4 cm 的方块放在桌子正前方 50 cm 处，桌面高 40 cm。"],
            ["雅可比有限差分最大误差", f"{m1['jacobian_max_abs_err']:.3e}", "解析雅可比和数值求导几乎完全相等，说明接口没写错。"],
            ["home 保持 1 秒最大关节偏差", f"{m1['hold_max_q_err_rad']:.4f} rad", "约 0.38°，机械臂能稳稳悬停在初始姿态不乱晃。"],
            ["夹爪闭合 / 张开实际开度", f"{m1['gripper_width_closed_m']*1000:.2f} mm / {m1['gripper_width_open_m']*100:.2f} cm", "闭合时几乎贴合（0.2 mm），张开时接近 8 cm。"],
        ],
        col_widths_cm=[4.8, 4.4, 7.2],
    )


def build_chapter_2(doc: Document, m2: dict) -> None:
    add_h1(doc, "第 2 章  模块 2 精讲：Pinocchio 独立运动学/动力学模型层")
    add_p(
        doc,
        "这是我们【Day 1 第一步】刚完成的核心模块。如果你看之前的聊天回复觉得有点抽象，"
        "请安心看这一章——我们把每个概念都拆成“生活比喻 + 图示 + 代码翻译”。",
    )

    add_h2(doc, "2.1  先想明白一个问题：我们已经有了 MuJoCo，为啥还要装 Pinocchio？")
    add_p(
        doc,
        "打个比方：MuJoCo 就像是一个【赛车模拟游戏】，它负责模拟轮胎打滑、车身碰撞和重力；"
        "而 Pinocchio 就像是一个【车载行车电脑里自带的数学公式计算器】。",
    )
    add_rich_bullet(
        doc,
        "在仿真里玩的时候：",
        "MuJoCo 自己当然知道机械臂有多重、手腕在哪里。但如果你的控制器偷懒直接问 MuJoCo 要答案，等哪天把代码搬到真正的 Franka 机械臂上，真机里可没有 MuJoCo！",
    )
    add_rich_bullet(
        doc,
        "工业界怎么解决？",
        "把机器人本体的重量、尺寸写在描述文件（panda.xml 或 URDF）里，让 Pinocchio 这个专门的高速 C++ 数学库去读它。"
        "每次控制循环，仿真器/真机只负责报告“7 个关节现在分别转到了多少度（q）、转得有多快（dq）”，"
        "剩下的几何与物理公式全由 Pinocchio 算出来！",
    )
    add_callout(
        doc,
        "💡 为什么这能让你在上海机器人岗面试里加分？",
        [
            "智元、傅利叶、非夕、节卡这些公司每天都在做 Sim2Real（仿真迁移到真机）。",
            "如果你简历里写「基于 Pinocchio 与仿真器解耦建模，控制器不依赖 MuJoCo 内部 API」，面试官一眼就知道你懂真实工程架构，而不是只跑过课程 Demo。",
        ],
        bg_hex=HEX_LIGHT_GREEN,
        border_hex=HEX_GREEN_BORDER,
    )

    add_h2(doc, "2.2  零基础必懂的 5 个机器人核心概念（逐个拆解）")

    add_h3(doc, "概念 ①：正运动学（FK，Forward Kinematics）—— 算指尖在哪里")
    add_p(
        doc,
        "已知 7 个关节各自转了多少弧度（q = [q1, q2, q3, q4, q5, q6, q7]），"
        "顺着肩膀 → 大臂 → 手肘 → 手腕一节一节推算，最后得出指尖 TCP 在空间中的：",
    )
    add_rich_bullet(doc, "位置 pos（3 个数）：", "指尖的 (x, y, z) 坐标，单位是米（m）。")
    add_rich_bullet(doc, "姿态 rot（3×3 矩阵）：", "指尖朝向哪边（数学上叫旋转矩阵 SO(3)）。你暂时把它当成“手掌是朝下抓、还是斜着抓”的数学写法就行。")

    add_h3(doc, "概念 ②：几何雅可比矩阵 J(q) —— 速度的“翻译官”")
    add_p(
        doc,
        "做控制时，我们最想知道：「如果我让 7 个关节各按一定速度转动，指尖会往哪边飞、飞多快？」"
        "这个翻译公式就是全机器人学最出名的式子之一：",
    )
    add_callout(
        doc,
        "核心公式：  [ v_tcp ;  ω_tcp ]  =  J(q) · q̇",
        [
            "• v_tcp（3×1 向量）：指尖沿 X、Y、Z 方向的线速度，单位 m/s。",
            "• ω_tcp（3×1 向量）：指尖绕 X、Y、Z 轴旋转的角速度，单位 rad/s。",
            "• 两者上下拼起来是 6 个数（6 维空间速度）。",
            "• q̇（7×1 向量）：7 个关节的转速，单位 rad/s。",
            "• J(q)（6×7 矩阵）：就是几何雅可比矩阵！6 行对应末端的 6 种运动（3平移+3旋转），7 列对应 7 个关节。",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )
    add_p(
        doc,
        "小提示：因为机械臂有 7 个关节，而描述一个刚体在空间里的位置+姿态只需要 6 个数（X, Y, Z + 三个旋转），"
        "所以 J(q) 是「矮胖」的 6×7 矩阵——这就是为什么 Franka Panda 叫“7 自由度冗余机械臂”（多出来 1 个自由度，可以让指尖不动的情况下晃动肘部躲障碍物！明天做 IK 会亲自体验）。",
    )

    add_h3(doc, "概念 ③：超级大坑！Pinocchio 雅可比的 3 种参考系")
    add_p(
        doc,
        "刚上手 Pinocchio 的人，十个有九个会被它的参考系参数坑到。下面这张图能帮你一秒看懂三种模式的区别：",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_jacobian_frames.png",
        16.2,
        "图 2-1  Pinocchio 雅可比的三种参考系对比：只有 LOCAL_WORLD_ALIGNED 同时满足“原点在指尖”和“方向对齐世界系”",
    )
    add_callout(
        doc,
        "⚠️ 记牢这一个结论就够了",
        [
            "• LOCAL：坐标轴跟着手腕歪，除非你在做“顺着夹爪自身方向往前推”的力控，否则别用。",
            "• WORLD：虽然名字叫 WORLD，但它在旋量理论里把速度锚点放回了世界原点 (0,0,0)！并不是指尖点的实际移动速度，误用会让机械臂算错位置。",
            "• LOCAL_WORLD_ALIGNED（本项目选用）：原点在指尖 TCP，坐标轴和世界系平行。跟 Craig 经典教材和 MuJoCo 的 mj_jacSite 完全一致！",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h3(doc, "概念 ④：机械臂动力学方程 —— 算“出多大力”")
    add_p(
        doc,
        "前面 3 个概念只管“位置和速度”（运动学，不考虑重量）。"
        "但真机电机听的是“力矩 τ（单位 N·m，牛·米）”。描述力和加速度关系的方程，就是机器人学的牛顿第二定律（F = ma 的升级版）：",
    )
    add_callout(
        doc,
        "动力学方程：  M(q)·q̈  +  C(q, q̇)·q̇  +  g(q)  =  τ",
        [
            "• q̈（7×1）：关节角加速度，单位 rad/s²（想让机械臂加速多快）。",
            "• M(q)（7×7，广义惯性矩阵）：相当于 F=ma 里的质量 m。手臂伸直时挥动它很费劲，M 就大；手臂收拢在胸前时轻松，M 就小。",
            "• C(q, q̇)·q̇（7×1，科氏力与离心力）：高速甩动大臂时，小臂和手腕会被连带着甩出去的那股耦合力。",
            "• g(q)（7×1，重力矩）：机械臂自身几十斤铁疙瘩往下掉的力矩。不提前补上它，手臂就会往下垂。",
            "• 我们代码里常把 C(q, q̇)·q̇ + g(q) 合并写成 h(q, q̇)，叫「非线性偏置项」。",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )
    add_rich_bullet(
        doc,
        "CRBA 与 RNEA 是什么？",
        "不用自己手推几百行三角函数！Pinocchio 内置了两个经典高速算法："
        "CRBA（复合刚体算法）专门用来算 7×7 的惯性矩阵 M(q)；"
        "RNEA（递推牛顿-欧拉算法）专门用来算偏置力矩 h(q, q̇) = Cq̇ + g（把加速度 q̈ 设为 0 就能直接算出来，速度飞快）。",
    )
    add_rich_bullet(
        doc,
        "打印日志里的 armature = 0.1 是什么？",
        "它叫「转子反射惯量」。机械臂关节里面藏着电机和减速器（比如减速比 N = 100）。"
        "电机转子自己转一圈虽然轻，但经减速器放大到关节端时，等效惯量会被放大 N² 倍（10000 倍）！"
        "如果动力学模型漏掉这个数，真机做高频力控很容易震荡嗡嗡响。Pinocchio 4.1 已经自动把 panda.xml 里的 0.1 算进了 M(q)。",
    )

    add_h3(doc, "概念 ⑤：为什么实时控制要看 P99 耗时，而不是只看平均值？")
    add_p(
        doc,
        "真实 Franka 机械臂的底层控制周期通常是 1 kHz，意思是「每 1000 微秒（1 毫秒），你必须按时给它发一次力矩指令」。"
        "假如你 999 次只算了 50 微秒，但有 1 次卡顿了 3000 微秒，真机收不到指令就会以为程序死机了，直接触发保护急停！",
    )
    add_p(
        doc,
        "所以工程师测速时会看 P99 耗时（把 1000 次耗时从小到大排，第 990 次的耗时——代表 99% 的情况都在这个时间以内）。"
        "只要 P99 远小于 1000 微秒，这套代码就能稳稳跑在实时频率里。",
    )

    add_h2(doc, "2.3  核心代码逐段白话导读（src/model/panda_model.py）")
    add_p(doc, "你不需要通读全部 230 行代码，先看懂下面这 4 个最核心的片段，就能完全理解这个文件在干嘛：")

    add_code_block(
        doc,
        "片段 1：读取纯机械臂 XML，并在 hand 上挂载虚拟指尖点 TCP（grasp_site）",
        """self.model = pin.buildModelFromMJCF(str(robot_xml))
hand_fid = self.model.getFrameId("hand")
hand_frame = self.model.frames[hand_fid]

tcp_offset = np.asarray(self.cfg["tcp_offset"], dtype=float).reshape(3)  # [0, 0, 0.1034]
tcp_placement = hand_frame.placement * pin.SE3(np.eye(3), tcp_offset)
self.ee_frame_id = self.model.addFrame(
    pin.Frame("grasp_site", hand_frame.parentJoint, hand_fid, tcp_placement, pin.FrameType.OP_FRAME)
)
self.data = self.model.createData()  # 注意：必须改完 model 再创建 data！""",
    )
    add_p(
        doc,
        "白话解释：先让 Pinocchio 读入机械臂图纸；然后沿 hand 往前平移 10.34 cm 贴一个虚拟标签叫 grasp_site，确保和 MuJoCo 里的红点完全重合。"
        "易错坑：addFrame 改完模型结构后，才能调用 createData()，否则 data 内存大小不够会报错。",
        size_pt=9.6,
        color_hex="4A5568",
    )

    add_code_block(
        doc,
        "片段 2：把 7 个臂关节 + 2 个夹爪拼成 Pinocchio 要的 9 维向量",
        """def _pack_q(self, q_arm: np.ndarray, gripper_width: float = 0.08) -> np.ndarray:
    half_width = 0.5 * float(np.clip(gripper_width, 0.0, 0.08))
    self._q_buf[:] = 0.0
    self._q_buf[self.arm_q_ids] = q_arm      # 前 7 个是臂关节
    self._q_buf[self.finger_q_ids] = half_width  # 后 2 个是左右手指（各占总开度一半）
    return self._q_buf""",
    )
    add_p(
        doc,
        "白话解释：上层控制器只关心 7 个机械臂关节（q_arm），但机械臂模型文件里连着两根手指（一共 9 个关节）。"
        "这个方法帮上层把数据拼好，夹爪张开 8 cm 时每根手指各走 4 cm。",
        size_pt=9.6,
        color_hex="4A5568",
    )

    add_code_block(
        doc,
        "片段 3：一次算出 TCP 位姿和 6×7 几何雅可比",
        """pin.computeJointJacobians(self.model, self.data, q_full)
pin.updateFramePlacement(self.model, self.data, self.ee_frame_id)
oMf = self.data.oMf[self.ee_frame_id]   # 位姿：oMf.translation(位置), oMf.rotation(姿态)
J_full = pin.getFrameJacobian(
    self.model, self.data, self.ee_frame_id, pin.LOCAL_WORLD_ALIGNED
)
return oMf.translation.copy(), oMf.rotation.copy(), J_full[:, self.arm_v_ids].copy()""",
    )
    add_p(
        doc,
        "白话解释：oMf 是 Pinocchio 的经典命名，意思是「Frame f 在 World o 下的位姿」。"
        "J_full 原本是 6×9（包含 2 根手指），切片 [:, self.arm_v_ids] 只留下机械臂的 7 列，得到我们要的 6×7 雅可比。"
        "关键点：参考系必须写 pin.LOCAL_WORLD_ALIGNED。",
        size_pt=9.6,
        color_hex="4A5568",
    )

    add_code_block(
        doc,
        "片段 4：计算惯性矩阵 M(q) 并补全下三角 + 计算非线性项 h(q, dq)",
        """M_full = pin.crba(self.model, self.data, q_full)
M_sym = np.triu(M_full) + np.triu(M_full, 1).T   # 补全对称矩阵的下三角！
M_arm = M_sym[np.ix_(self.arm_v_ids, self.arm_v_ids)].copy()

h_full = pin.nonLinearEffects(self.model, self.data, q_full, dq_full)  # C*dq + g
h_arm = h_full[self.arm_v_ids].copy()""",
    )
    add_p(
        doc,
        "白话解释：物理上惯性矩阵一定是对称的（第 i 行第 j 列等于第 j 行第 i 列）。Pinocchio 为了省计算时间，默认只算右上半部分，左下角是 0！"
        "所以必须用 np.triu(M_full) + np.triu(M_full, 1).T 把右上角镜像复制到左下角。",
        size_pt=9.6,
        color_hex="4A5568",
    )

    add_h2(doc, "2.4  实测结果怎么看？（验证数据与耗时图）")
    add_p(
        doc,
        "运行 python scripts/02_check_pinocchio_model.py 后，脚本在 home 姿态 + 20 组随机关节角/速度/夹爪开度（共 21 组）下，"
        "把 Pinocchio 的计算结果和 MuJoCo 内部真值做了一一对比，全部数据保存在 results/module2_pinocchio_check.json：",
    )
    add_styled_table(
        doc,
        ["验证指标（21 组最大误差）", "实测结果", "白话翻译（到底有多准？）"],
        [
            ["TCP 位置误差", f"{m2['max_pos_err_m']:.3e} m", "0.000000000000003 米，相当于计算机小数点的极限舍入误差（完全相等）。"],
            ["TCP 姿态误差", f"{m2['max_rot_err_deg']:.3e} deg", "小数点后 13 位才有一点点差别，姿态完全重合。"],
            ["6×7 几何雅可比误差", f"{m2['max_jacobian_err']:.3e}", "参考系、正负号、关节顺序全部精准对齐。"],
            ["7×7 惯性矩阵 M(q) 误差", f"{m2['max_mass_matrix_err']:.3e} kg·m²", "连杆质量、质心、转动惯量、转子惯量 armature 全部对齐。"],
            ["非线性项 h(q, dq) 误差", f"{m2['max_nonlinear_effects_err_nm']:.3e} N·m", "重力 + 科氏力/离心力完全对齐。"],
            ["FK + J 单步耗时", f"均值 {m2['fk_jacobian_mean_us']:.2f} us / P99 {m2['fk_jacobian_p99_us']:.2f} us", "做高频 IK / QP 逆解循环绰绰有余。"],
            ["全动力学单步耗时", f"均值 {m2['full_kindyn_mean_us']:.2f} us / P99 {m2['full_kindyn_p99_us']:.2f} us", "理论上最快每秒能算 ~13,678 次，比 1 kHz 要求快将近 10 倍。"],
        ],
        col_widths_cm=[4.6, 4.9, 6.9],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module2_timing.png",
        14.8,
        "图 2-2  Pinocchio 单步耗时实测（1000 次采样）对比 1 kHz 实时周期预算（1000 us）",
    )

    add_h2(doc, "2.5  前置基础精讲：3D 姿态的 4 种表示法（旋转矩阵 / 欧拉角 / 轴角 / 四元数）")
    add_p(
        doc,
        "做机器人时，「位置」永远只需要 3 个数 (x, y, z)，大家都懂；"
        "但「姿态（朝向哪边）」却有 4 种常见写法，很多初学者一看到欧拉角、四元数就晕。"
        "其实它们描述的是同一件事——你可以把它们当成表示“头朝哪边歪”的 4 种不同语言：",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_rotation_4ways.png",
        16.2,
        "图 2-3  一图看懂 3D 姿态的 4 种表示法：欧拉角 / 旋转矩阵 / 等效轴角 / 四元数",
    )
    add_styled_table(
        doc,
        ["表示方法", "长什么样（几个数）", "生活类比（一秒看懂）", "优点 / 致命缺点", "本项目哪里用它？"],
        [
            [
                "欧拉角\n(Euler Angles)",
                "3 个角度：\n(Roll, Pitch, Yaw)\n滚转 / 俯仰 / 偏航",
                "像飞机飞行：\n先左右扭头(Yaw)，再抬头低头(Pitch)，再歪脑袋(Roll)。",
                "优点：人眼最容易看懂！\n缺点：有“万向节锁”（抬头 90° 时丢失一个自由度），插值会绕远路。",
                "只在人看日志/写简单配置时用；不拿来做插值或求误差。",
            ],
            [
                "旋转矩阵\n(Rotation Matrix,\nSO(3))",
                "3×3 正交矩阵 R\n（共 9 个数，满足 RᵀR=I 且 det=1）",
                "把物体自身的 x/y/z 三根坐标轴在世界系里的方向，竖着排成 3 列。",
                "优点：没有奇异点，乘向量就能旋转点，组合旋转只需矩阵相乘。\n缺点：9 个数冗余，不能直接相加减或线性插值。",
                "Pinocchio 与 MuJoCo 内部统一返回 R，用来算相对旋转 R_err = R_des·Rᵀ。",
            ],
            [
                "等效轴角\n(Axis-Angle)",
                "3 个数：e = θ · k\n(k 是单位转轴，θ 是转角)",
                "“绕着某根筷子 k，一次性转 θ 弧度”——最直观的拧螺丝动作。",
                "优点：正好 3 个数，和角速度 ω 同维度，非常适合当【姿态误差】。\n缺点：θ=0 或 π 附近数值要小心处理。",
                "模块 3 的姿态误差 e_R = log(R_des·Rᵀ) 就是轴角！",
            ],
            [
                "四元数\n(Quaternion)",
                "4 个数：\n[w, x, y, z]\n= [cos(θ/2), sin(θ/2)·k]",
                "轴角的“升级打包版”，藏在 4 维单位球面上的一个点（长度为 1）。",
                "优点：无万向节锁、计算快、最适合做平滑插值 SLERP。\n缺点：q 和 -q 代表同一个朝向（双重覆盖），肉眼不直观。",
                "模块 4 的姿态平滑插值（SLERP）以及 MuJoCo XML 物体朝向。",
            ],
        ],
        col_widths_cm=[2.6, 2.8, 3.6, 4.1, 3.3],
    )
    add_callout(
        doc,
        "💡 一句话秒懂“万向节锁（Gimbal Lock）”",
        [
            "用欧拉角描述转头时，如果你先【抬头 90° 看正上方】（Pitch = 90°），这时候再“左右摇头”（Yaw）和“歪脑袋”（Roll），",
            "你会发现脑袋都是在原地打转——两个旋转轴重合了，凭空少了一个转动方向！这就是万向节锁。",
            "四元数和旋转矩阵没有这个问题，所以工业级机器人底层都用它们，不用欧拉角。",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h2(doc, "2.6  本章术语小词典（忘了随时回来查）")
    add_styled_table(
        doc,
        ["英文 / 缩写", "中文名", "一句话记住它"],
        [
            ["FK (Forward Kinematics)", "正运动学", "已知关节角度，算指尖在哪。"],
            ["IK (Inverse Kinematics)", "逆运动学", "已知指尖想去哪，反推关节该转几度（下一步就做）。"],
            ["TCP (Tool Center Point)", "工具中心点", "真正干活/夹物体的那个点，这里是夹爪指尖中点。"],
            ["SO(3)", "三维旋转群", "所有合法的 3×3 旋转矩阵的集合，用来表示姿态。"],
            ["MJCF / URDF", "机器人描述文件", "写明机械臂每一节多长、多重、怎么连的 XML 图纸。"],
            ["CRBA", "复合刚体算法", "Pinocchio 用来快速计算惯性矩阵 M(q) 的算法。"],
            ["RNEA", "递推牛顿-欧拉算法", "Pinocchio 用来快速计算重力+科氏力 h(q, dq) 的算法。"],
            ["Armature", "转子反射惯量", "电机自身惯量经减速器放大 N² 倍后折算到关节端的等效惯量。"],
            ["Sim2Real", "仿真到真机迁移", "把仿真里写好的算法尽量少改动地搬到真实机器人上跑。"],
            ["P99 耗时", "99 分位延迟", "99% 的周期都在这个耗时以内，衡量实时控制系统稳不稳定。"],
        ],
        col_widths_cm=[4.2, 3.2, 9.0],
    )

    add_h2(doc, "2.7  面试官可能会问的 4 个问题（附口语化参考回答）")
    qas = [
        (
            "Q1：你为什么同时用 MuJoCo 和 Pinocchio？直接用 MuJoCo 算雅可比不行吗？",
            "答：可以跑通仿真，但不利于 Sim2Real。真实机械臂上没有 MuJoCo，驱动层只能读编码器状态 (q, dq) 和发指令。我把 Pinocchio 作为独立的运动学/动力学模型层，上层 IK、QP 和阻抗控制器完全不依赖 MuJoCo API，未来迁移到 libfranka 或 ROS 2 真机时只需替换底层驱动。同时我拿 21 组随机构型和 MuJoCo 做了交叉校验，位置误差在 1e-15 m 量级，确认建模完全一致。",
        ),
        (
            "Q2：Pinocchio 算雅可比的时候，LOCAL / WORLD / LOCAL_WORLD_ALIGNED 有什么区别？",
            "答：LOCAL 是末端自身坐标系；WORLD 是空间旋量表达，线速度锚点在世界原点，并不是末端 TCP 点的线速度；LOCAL_WORLD_ALIGNED 是原点在末端 TCP、坐标轴与世界系平行，这才是 Craig 教材和 MuJoCo mj_jacSite 常用的几何雅可比表达。我在项目里统一使用 LOCAL_WORLD_ALIGNED。",
        ),
        (
            "Q3：用 Pinocchio 的 crba() 算惯性矩阵有什么容易踩的坑？",
            "答：有两个坑。第一，crba() 默认只填充上三角矩阵，下三角是零，必须手动对称补全。第二，需要注意电机转子反射惯量 armature，如果不一致会导致真机力控惯性项偏差；我校验了 Pinocchio 4.1 自动计入了 XML 里的 armature=0.1，和 MuJoCo 的 M(q) 最大误差只有 1.2e-14。",
        ),
        (
            "Q4：你怎么验证这套模型层满足真机 1 kHz 实时控制？",
            "答：除了看平均耗时，我更关注 P99 耗时来防范偶发卡顿丢包。实测 1000 次采样里，FK+Jacobian 的 P99 是 32.9 us，包含 M/h/g 的全动力学 P99 是 108.2 us，远低于 1 kHz 的 1000 us 周期预算（而且后续还可以用 C++ 重写进一步压到微秒级）。",
        ),
    ]
    for q, a in qas:
        add_callout(doc, q, [a], bg_hex=HEX_STRIPE, border_hex=HEX_PRIMARY)


def build_chapter_3(doc: Document, m3: dict) -> None:
    add_h1(doc, "第 3 章  模块 3 精讲：DLS 迭代逆解与 OSQP 任务空间 QP 控制器")
    add_p(
        doc,
        "上一章我们学会了【正运动学 FK】（已知关节角，算指尖在哪）。"
        "这一章我们要反过来解决抓取任务最核心的问题：【逆运动学 IK】——已知方块在桌面上某个位置，怎么反推出 7 个关节分别要转多少度？"
        "而且还要保证过程中「不卡死在奇异点、不别着胳膊、不撞坏关节限位」。",
    )

    add_h2(doc, "3.1  为什么逆解不能“直接套公式求逆”？三个零基础概念")

    add_h3(doc, "概念 ①：姿态误差为什么不能直接写 R_des - R_cur？")
    add_p(
        doc,
        "位置误差很简单，直接相减 e_p = p_des - p_cur 就行（差几厘米就往那边移）。"
        "但姿态是 3×3 旋转矩阵 R，直接相减会破坏旋转矩阵的正交性，结果根本不是一个合法的旋转方向！",
    )
    add_callout(
        doc,
        "正确做法：  R_err = R_des · R_curᵀ   →   e_R = log(R_err) = θ · k",
        [
            "• 先算相对旋转矩阵 R_err：表示“从当前朝向转到目标朝向还差一个什么旋转”。",
            "• 再用对数映射 log(·) 把它变成一个 3 维向量 e_R = θ·k（等效轴角）：",
            "  - 方向 k：绕着哪根轴转最省事（最短路径）；",
            "  - 长度 θ：需要转多少弧度（rad）。",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )

    add_h3(doc, "概念 ②：奇异点与阻尼最小二乘（DLS）——防止机械臂“发疯甩鞭”")
    add_p(
        doc,
        "什么是【奇异点】？把你的胳膊完全伸直，这时你想让手掌再往前推 1 厘米，大臂小臂拼命甩都很难产生前向速度——"
        "在数学上就是雅可比矩阵 J 的最小奇异值 σ_min 接近 0，直接求逆会触发“除以一个极小的数”，算出来的关节速度瞬间爆炸到几百度/秒！",
    )
    add_callout(
        doc,
        "普通伪逆 vs 阻尼最小二乘（DLS）：",
        [
            "• 普通伪逆： J# = Jᵀ (J Jᵀ)⁻¹   ——  遇到奇异点 σ → 0，分母趋近 0，关节角度一步暴走！",
            "• 阻尼最小二乘（DLS）： J_dls = Jᵀ (J Jᵀ + λ² I)⁻¹   ——  给分母强行加上“安全垫” λ²。",
            "• 自适应阻尼（本项目写法）：远离奇异点时把 λ 调得很小（保证高精度）；只有靠近奇异点（σ_min < 0.05）时才把 λ 拉大保命。",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h3(doc, "概念 ③：7 自由度冗余与零空间——“指尖不动，肘部怎么摆？”")
    add_p(
        doc,
        "描述空间里的一个刚体只需要 6 个数（3 个位置 + 3 个姿态），但 Franka Panda 有 7 个关节——多出来的 1 个自由度叫【冗余】。"
        "你可以做一个生活动作体会：手掌死死按在桌子上不动，你的手肘依然可以上下抬动！这就是【零空间（Null-space）】。",
    )
    add_p(
        doc,
        "在公式里，零空间投影矩阵 N = I - J_dls · J 像一个“滤波器”：无论我们往里塞什么舒适姿态指令 q_ref - q，"
        "经过 N 过滤后都不会干扰指尖的位置和姿态，却能让胳膊肘保持在最舒展、不撞限位的角度。",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_nullspace_elbow.png",
        14.6,
        "图 3-0  7 自由度冗余与零空间示意图：指尖位置与姿态不变时，肘部仍可自由调整到舒适位置",
    )

    add_h2(doc, "3.2  数学深挖：为什么阻尼最小二乘（DLS）的公式长那样？")
    add_p(
        doc,
        "面试官常问：「DLS 公式里的 + λ²I 是你硬拍脑袋加上去的吗？」当然不是！它是把下面这个优化问题求导等于 0 推出来的：",
    )
    add_callout(
        doc,
        "推导：min_{dq}  || J·dq - e ||²  +  λ² · || dq ||²",
        [
            "这个目标函数的意思是【既要让指尖误差尽量小（第一项），又要让关节别甩太猛（第二项，λ 就是怕甩猛的惩罚权重）】。",
            "展开成矩阵二次型并对 dq 求导、令导数为 0：",
            "  ∂/∂(dq) [ (J·dq - e)ᵀ(J·dq - e) + λ²·dqᵀdq ] = 2 Jᵀ(J·dq - e) + 2 λ²·dq = 0",
            "  ⇒  (JᵀJ + λ² I) · dq = Jᵀ e",
            "当机械臂是“矮胖矩阵”6×7（m=6 < n=7）时，利用矩阵恒等式 (JᵀJ + λ²I)⁻¹ Jᵀ = Jᵀ (J Jᵀ + λ² I)⁻¹，就得到：",
            "  dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e",
            "为什么换成右边的写法？因为 J·Jᵀ 只是 6×6 的小矩阵，比 7×7 求逆更快！",
            "而且 λ² > 0 保证 (J Jᵀ + λ² I) 的每个特征值至少是 λ²，永远可逆、永远不会除零爆炸！",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )

    add_h2(doc, "3.3  为什么上海机器人公司面试总爱问 QP（二次规划）？")
    add_p(
        doc,
        "用 DLS 算完关节速度后，如果某个关节快撞到限位了，普通代码只能“算完之后强行 clip 裁剪”。"
        "问题是：强行砍掉某一个关节的速度，其他 6 个关节不知道这件事，末端轨迹就会直接跑偏！",
    )
    add_callout(
        doc,
        "OSQP 任务空间 QP 控制器（把安全红线写进优化问题里）",
        [
            "优化目标（想做到最好的事）：",
            "  min  || J·q̇ - v_cmd ||²  +  阻尼项 ||q̇||²  +  舒适姿态回归项 ||q̇ - k(q_ref - q)||²",
            "硬约束（绝对不能违反的红线）：",
            "  1) 关节最大速度限制：   -1.2 <= q̇ <= +1.2 rad/s",
            "  2) 关节位置软限位前瞻：  k_lim·(q_min + margin - q) <= q̇ <= k_lim·(q_max - margin - q)",
            "直白理解：当关节 4 快摸到天花板时，求解器会提前把它的速度上界压到接近 0（比如 +0.04 rad/s），",
            "同时自动把任务分摊给其他 6 个还有余量的关节，既不撞限位，又尽量保证指尖走直线！",
        ],
        bg_hex=HEX_LIGHT_GREEN,
        border_hex=HEX_GREEN_BORDER,
    )

    add_h2(doc, "3.4  核心代码白话导读")
    add_code_block(
        doc,
        "片段 1：src/control/ik.py —— 自适应阻尼 + 零空间更新一步",
        """J_dls = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), np.eye(6))
dq = step_scale * (J_dls @ e_6d)          # 主任务：消除 6D 位姿误差

if use_nullspace:
    N = np.eye(7) - J_dls @ J             # 零空间投影矩阵
    dq = dq + N @ (nullspace_gain * (q_ref - q))  # 副任务：让肘部贴近舒适构型 q_home""",
    )
    add_code_block(
        doc,
        "片段 2：src/control/qp_controller.py —— 计算当前步的关节安全速度上下界",
        """q_lo = self.robot.q_min + self.joint_margin
q_hi = self.robot.q_max - self.joint_margin
lb = np.maximum(-self.dq_max, self.pos_limit_gain * (q_lo - q))
ub = np.minimum( self.dq_max, self.pos_limit_gain * (q_hi - q))
# 传给 OSQP：约束 lb <= q̇ <= ub，求解器会自动在其他关节间重新分配任务""",
    )

    add_h2(doc, "3.5  模块 3 真实对比实验结果（results/module3_ik_qp_check.json）")
    ea = m3["exp_a_singularity"]
    ec = m3["exp_c_nullspace"]
    ed = m3["exp_d_qp"]
    nl = ed["near_limit_test"]

    add_styled_table(
        doc,
        ["实验项目", "对比组结果", "结论（面试可以直接这么讲）"],
        [
            [
                f"实验 A：奇异点附近\n(σ_min={ea['sigma_min_start']:.4f})",
                f"普通伪逆：未收敛 (150步)，最大单步 {ea['pinv']['max_step_norm_rad']:.2f} rad\n"
                f"自适应 DLS：{ea['dls']['iters']} 步收敛，误差 {ea['dls']['pos_err_m']*1000:.3f} mm，最大单步 {ea['dls']['max_step_norm_rad']:.3f} rad",
                "普通伪逆在奇异点直接甩出 411° 疯狂跳变并失败；DLS 平稳收敛且精度达 0.08 mm。",
            ],
            [
                "实验 B：阻尼 λ 扫描",
                "λ=0.005~0.050 均 7 步收敛；λ=0.150 需 10 步；λ=0.300 需 28 步",
                "阻尼越大越安全，但收敛变慢——所以工程上要用自适应阻尼兼顾速度与安全。",
            ],
            [
                "实验 C：7-DoF 零空间优化",
                f"无零空间：||q - q_home|| = {ec['without_nullspace']['dist_to_home_rad']:.3f} rad\n"
                f"有零空间：||q - q_home|| = {ec['with_nullspace']['dist_to_home_rad']:.3f} rad",
                "同样达到 < 0.08 mm 位姿精度，零空间优化把关节距舒适姿态的距离缩减了 39.6%。",
            ],
            [
                "实验 D：OSQP 直线跟踪",
                f"201 步 0 失败，位置 RMSE={ed['pos_rmse_mm']:.3f} mm，峰值速度 {ed['peak_abs_dq_rad_s']:.3f} rad/s；\n"
                f"OSQP 求解均值 {ed['solve_mean_us']:.1f} us / P99 {ed['solve_p99_us']:.1f} us",
                "跟踪精度在亚毫米级，P99 < 1 ms（后续若启用热启动或 C++ 可再快一个数量级）。",
            ],
            [
                "贴限位压力测试 (joint4)",
                f"普通伪逆 dq[3] = {nl['pinv_dq4']:+.2f} rad/s（直接撞穿限位！）\n"
                f"OSQP 控制器 dq[3] = {nl['qp_dq4']:+.2f} rad/s（严格贴合上界 {nl['qp_ub4']:+.2f}）",
                "硬约束 100% 生效，在关节即将超限时自动刹车保护硬件。",
            ],
        ],
        col_widths_cm=[3.8, 6.9, 5.7],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module3_dls_vs_pinv.png",
        16.2,
        "图 3-1  实验 A（奇异点附近 DLS vs 普通伪逆收敛曲线）与实验 B（不同固定阻尼 λ 收敛步数）",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_module3_qp_limit.png",
        16.2,
        "图 3-2  实验 D：OSQP 任务空间直线跟踪误差（左）与贴近关节限位时的安全保护对比（右）",
    )

    add_h2(doc, "3.6  本章术语小词典（查表速记）")
    add_styled_table(
        doc,
        ["英文 / 术语", "大白话解释", "在这章里干嘛用？"],
        [
            ["DoF（自由度）", "能独立调整的运动参数个数。空间刚体有 6 个（XYZ 平移 + 3 个旋转）。", "Panda 有 7 个关节 > 6，所以叫冗余机械臂。"],
            ["最小奇异值 σ_min", "通过 SVD 分解算出的“最难推动的那个方向的能力”。σ_min → 0 就是快卡死了。", "σ_min < 0.05 时触发自适应阻尼保命。"],
            ["零空间（Null-space）", "所有“能让指尖纹丝不动”的关节运动组合。", "用来把胳膊肘拉回舒适的 home 姿态。"],
            ["凸优化 / QP", "二次规划：目标函数像一个光滑的大碗（只有一个最低点），配线性不等式约束。", "保证求解器一定能找到全局最优解，不会卡在假坑里。"],
            ["软限位 vs 硬限位", "硬限位是机械挡块（绝对物理撞死角）；软限位是代码里往里缩一点的安全余量。", "在撞到硬限位之前就提前把速度降到 0。"],
        ],
        col_widths_cm=[3.8, 7.6, 5.0],
    )

    add_h2(doc, "3.7  面试高频追问（附口语化回答）")
    qas = [
        (
            "Q1：为什么求逆运动学要用阻尼最小二乘（DLS）而不是直接用雅可比伪逆？",
            "答：因为普通伪逆在机械臂接近奇异构型时，最小奇异值趋近 0，矩阵求逆会放大误差导致关节速度爆炸。我在实验里复现了 σ_min=0.017 的伸直奇异点，普通伪逆单步跳变 7.17 rad 且不收敛；加上自适应阻尼后，12 步就平稳收敛到 0.077 mm 误差。",
        ),
        (
            "Q2：你的 QP 控制器和普通伪逆相比，本质优势是什么？",
            "答：伪逆只能先算无约束解，超限后再硬裁剪，会导致末端方向跑偏；而 QP 把任务跟踪、阻尼、舒适姿态和关节速度/位置软限位写进同一个凸优化问题，在硬约束下求全局最优。实测 joint4 贴近软限位时，伪逆仍输出 +2.50 rad/s 顶撞限位，OSQP 则精准压在 +0.04 rad/s 的安全上界。",
        ),
    ]
    for q, a in qas:
        add_callout(doc, q, [a], bg_hex=HEX_STRIPE, border_hex=HEX_PRIMARY)


def build_chapter_4(doc: Document, m4: dict) -> None:
    add_h1(doc, "第 4 章  模块 4 精讲：笛卡尔平滑轨迹规划（五次多项式 + 四元数 SLERP）")
    add_p(
        doc,
        "有了 Pinocchio 模型（第 2 章）和 OSQP 控制器（第 3 章），我们现在能指哪打哪了。"
        "但如果你直接告诉机械臂「从 A 点匀速直线飞到 B 点」，它起步和刹车那一瞬间会像急踩油门、急刹车一样猛顿一下——"
        "这就是本章要解决的问题：怎么给机械臂规划一条既丝滑、又精准的 6D 运动轨迹。",
    )

    add_h2(doc, "4.1  两个核心知识点（用生活直觉秒懂）")

    add_h3(doc, "知识点 ①：五次多项式时间缩放——“慢慢起步、中间提速、温柔停下”")
    add_p(
        doc,
        "假设我们要在 T = 2 秒内从起点走到终点，用进度条 s(τ) 表示走到百分之几（τ = t / T 从 0 变到 1）：",
    )
    add_callout(
        doc,
        "五次多项式公式：  s(τ) = 10τ³ - 15τ⁴ + 6τ⁵",
        [
            "• 位置进度 s(0)=0,  s(1)=1        → 准时从起点出发、准时到达终点",
            "• 速度进度 s'(0)=0, s'(1)=0       → 刚起步和停下来瞬间速度都是 0（不顿挫！）",
            "• 加速度进度 s''(0)=0, s''(1)=0   → 起步和刹车瞬间加速度也是 0（不猛冲！）",
            "对比匀速直线：刚起步瞬间速度从 0 直接跳到 V，理论上加速度无穷大，真机齿轮会被砸得咣当响。",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )

    add_h3(doc, "知识点 ②：姿态插值为什么必须用四元数 SLERP，而不能用欧拉角？")
    add_p(
        doc,
        "机械臂搬方块时，除了位置要从 A 移到 B，手腕往往还要旋转（比如绕竖直轴转 60°）。怎么在两个朝向之间平滑过渡？",
    )
    add_rich_bullet(doc, "直接线性插值旋转矩阵 (1-s)R0 + sR1：", "绝对不行！插值到一半的矩阵不再正交，夹爪会“被压扁扭曲”。")
    add_rich_bullet(doc, "直接插值欧拉角 (Roll, Pitch, Yaw)：", "有两大坑：存在“万向节锁”（俯仰角 ±90° 时丢失一个旋转自由度），而且插值出来的路径往往绕远路、角速度忽快忽慢。")
    add_rich_bullet(
        doc,
        "四元数 SLERP（球面线性插值，本项目选用）：",
        "把旋转看成四维单位球面上的点，沿球面最短圆弧匀速滑过去，再配合五次多项式进度 s(t) 就能得到丝滑且严格合法的 3D 姿态轨迹。",
    )
    add_callout(
        doc,
        "⚠️ 面试高频暗坑：四元数的双重覆盖（q 和 -q）",
        [
            "在三维空间里，四元数 q 和它的相反数 -q 表示的是【一模一样的朝向】！",
            "如果直接拿 dot(q0, q1) < 0 的两个四元数去插值，机械臂会傻乎乎绕着地球转 300° 的远路。",
            "所以代码里必须加上判断：if dot < 0: q1 = -q1，强迫它走 <180° 的最短路径。",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h2(doc, "4.2  核心代码白话导读（src/planning/trajectory.py）")
    add_code_block(
        doc,
        "片段 1：五次多项式时间缩放 + 链式法则求速度与加速度",
        """tau = t / T
s         = 10*tau**3 - 15*tau**4 + 6*tau**5
ds_dtau   = 30*tau**2 - 60*tau**3 + 30*tau**4
dds_dtau2 = 60*tau    - 180*tau**2 + 120*tau**3
return s, ds_dtau / T, dds_dtau2 / (T * T)   # 别忘了除以 T 和 T²！""",
    )
    add_code_block(
        doc,
        "片段 2：SLERP 最短路径保护（解决 q vs -q 绕远路）",
        """dot = float(np.dot(q0, q1))
if dot < 0.0:
    q1 = -q1          # 取反保证走最短弧长（<= 180°）
    dot = -dot
if dot > 0.999995:    # 两个姿态几乎重合时退化为线性插值，防止 sin(theta) 除以 0
    q_out = (1.0 - s) * q0 + s * q1
    return q_out / np.linalg.norm(q_out)
theta = np.arccos(dot)
return (np.sin((1.0 - s) * theta) * q0 + np.sin(s * theta) * q1) / np.sin(theta)""",
    )

    add_h2(doc, "4.3  模块 4 真实对比实验（results/module4_trajectory_check.json）")
    lin = m4["linear"]
    qui = m4["quintic"]
    mc = m4["math_checks"]
    add_styled_table(
        doc,
        ["对比指标（平移 + 60° 旋转，OSQP 闭环）", "匀速直线 (Linear)", "五次多项式 + SLERP", "直观结论"],
        [
            ["位置跟踪 RMSE", f"{lin['pos_rmse_mm']:.3f} mm", f"{qui['pos_rmse_mm']:.3f} mm", "五次轨迹跟踪反而更准"],
            ["姿态跟踪 RMSE", f"{lin['rot_rmse_deg']:.4f} deg", f"{qui['rot_rmse_deg']:.4f} deg", "姿态误差极小"],
            ["峰值关节速度 max|dq|", f"{lin['peak_joint_vel_rad_s']:.3f} rad/s", f"{qui['peak_joint_vel_rad_s']:.3f} rad/s", "五次中段速度稍高以弥补启停慢"],
            ["峰值关节加速度 max|ddq|（冲击）", f"{lin['peak_joint_acc_rad_s2']:.2f} rad/s²", f"{qui['peak_joint_acc_rad_s2']:.2f} rad/s²", f"冲击暴降 {m4['peak_acc_reduction_pct']:.1f}%！"],
            ["四元数双重覆盖差 (q vs -q)", "—", f"{mc['double_cover_err_deg']:.3e} deg", "彻底消除绕远路风险"],
            ["插值矩阵正交误差 ||RᵀR - I||", "—", f"{mc['ortho_err']:.3e}", "保持严格合法的旋转矩阵"],
        ],
        col_widths_cm=[5.2, 3.3, 3.5, 4.4],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module4_traj_compare.png",
        16.2,
        "图 4-1  匀速直线 vs 五次多项式 + SLERP 四项实测曲线对比（左下角可见峰值加速度冲击降低 97.3%）",
    )

    add_h2(doc, "4.4  面试深挖数学证明：为什么必须是五次，不能是四次或三次？")
    add_p(
        doc,
        "面试官特别喜欢追问：「你为什么用五次多项式？四次行不行？三次行不行？」"
        "先看下面这张图（一眼就能看到 4 次多项式在终点加速度掉到 -12 的红点！），再看完整数学证明：",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_poly_3_4_5.png",
        16.2,
        "图 4-0  1 次 / 3 次 / 4 次 / 5 次多项式位置、速度、加速度对比（4 次终点 s''(1)=-12≠0，5 次起止全为 0）",
    )
    add_callout(
        doc,
        "第一步：写出一般多项式并代入起点 3 个条件（τ = t / T ∈ [0, 1]）",
        [
            "设 5 次多项式：   s(τ)   = a0 + a1·τ + a2·τ² + a3·τ³ + a4·τ⁴ + a5·τ⁵",
            "一阶导（速度）：  s'(τ)  = a1 + 2·a2·τ + 3·a3·τ² + 4·a4·τ³ + 5·a5·τ⁴",
            "二阶导（加速度）：s''(τ) = 2·a2 + 6·a3·τ + 12·a4·τ² + 20·a5·τ³",
            "代入起点 τ = 0 的 3 个边界条件：",
            "  • s(0) = 0   ⇒  a0 = 0",
            "  • s'(0) = 0  ⇒  a1 = 0",
            "  • s''(0) = 0 ⇒  2·a2 = 0  ⇒  a2 = 0",
            "所以满足起点静止且无冲击的多项式一定只剩：  s(τ) = a3·τ³ + a4·τ⁴ + a5·τ⁵",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )
    add_callout(
        doc,
        "第二步：反证法证明 —— 4 次多项式（即强令 a5 = 0）绝对无解！",
        [
            "如果只用 4 次多项式，就等价于设 a5 = 0，剩下 s(τ) = a3·τ³ + a4·τ⁴。",
            "代入终点 τ = 1 的 3 个边界条件，得到 3 个方程却只有 2 个未知数：",
            "  (1) 位置：   s(1)   = a3 + a4 = 1",
            "  (2) 速度：   s'(1)  = 3·a3 + 4·a4 = 0",
            "  (3) 加速度： s''(1) = 6·a3 + 12·a4 = 0",
            "先由 (1)(2) 解出唯一可能的解：  (2) - 3×(1) 得 a4 = -3，代回 (1) 得 a3 = 4。",
            "把 a3 = 4, a4 = -3 代入 (3) 检验：",
            "  s''(1) = 6×4 + 12×(-3) = 24 - 36 = -12 ≠ 0   （产生矛盾！）",
            "物理含义：用 4 次多项式时，哪怕起步很柔顺，停下来那一瞬间加速度仍会从 -12/T² 突然跳到 0，产生力矩阶跃冲击。",
            "（同理，3 次多项式连 a4 = 0 也砍掉了，只剩 a3 一个未知数，连“终点速度=0”和“位置=1”都凑不出，除非放弃加速度=0。）",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )
    add_callout(
        doc,
        "第三步：存在唯一性证明 —— 5 次多项式刚好有唯一解（且不会超调倒退！）",
        [
            "保留 a3, a4, a5 三个未知数，代入终点 τ = 1 的 3 个方程：",
            "  (1)  a3 +    a4 +    a5 = 1",
            "  (2) 3a3 +   4a4 +   5a5 = 0",
            "  (3) 6a3 +  12a4 +  20a5 = 0",
            "系数矩阵行列式：  det = 1(80-60) - 1(60-30) + 1(36-24) = 20 - 30 + 12 = 2 ≠ 0",
            "行列式不为 0 ⇒ 方程组存在唯一解！手动消元：",
            "  • (2) - 3×(1)  ⇒  a4 + 2·a5 = -3",
            "  • (3) - 6×(1)  ⇒  6·a4 + 14·a5 = -6  ⇒  3·a4 + 7·a5 = -3",
            "  • 消去 a4      ⇒  a5 = 6，代回得 a4 = -15，再代回 (1) 得 a3 = 10。",
            "因此最小阶次的唯一解就是：   s(τ) = 10τ³ - 15τ⁴ + 6τ⁵",
            "附赠一个加分性质（单调性）：",
            "  s'(τ) = 30τ² - 60τ³ + 30τ⁴ = 30τ²(1 - τ)² ≥ 0   （对所有 τ ∈ [0,1] 恒成立！）",
            "说明这条进度曲线全程单调递增，机械臂绝对不会往回倒退或冲过头！",
        ],
        bg_hex=HEX_LIGHT_GREEN,
        border_hex=HEX_GREEN_BORDER,
    )

    add_h2(doc, "4.5  本章术语小词典 & 真实工程里其他平滑曲线对比")
    add_styled_table(
        doc,
        ["名词 / 缩写", "大白话解释"],
        [
            ["欧拉角 (Euler Angles)", "用滚转/俯仰/偏航三个角度表示朝向，好读但有万向节锁（详见第 2.5 节）。"],
            ["四元数 (Quaternion)", "[w, x, y, z] 四个数表示 3D 旋转，无万向节锁，最适合插值（详见第 2.5 节）。"],
            ["SLERP", "球面线性插值：在四维单位球面上沿最短圆弧平滑过渡两个姿态。"],
            ["双重覆盖 (Double Cover)", "四元数 q 和 -q 代表同一个三维姿态，点积 < 0 时必须取反否则会绕远路。"],
            ["加加速度 (Jerk)", "加速度的变化率（位置的 3 阶导）。Jerk 越小，电梯/机械臂就越没有“顿挫感”。"],
            ["前馈 vs 反馈", "前馈 = 提前按计划告诉电机该跑多快（sample.vel）；反馈 = 发现走歪了再拽回来（Kp * e_p）。"],
            ["RMSE（均方根误差）", "衡量整条轨迹“平均偏了多远”的指标，单位和误差一样（mm 或 deg）。"],
        ],
        col_widths_cm=[4.2, 12.2],
    )
    add_styled_table(
        doc,
        ["常见轨迹曲线", "保证连续到几阶？", "工程上什么时候用？"],
        [
            ["一次直线（匀速）", "仅位置连续（速度阶跃）", "几乎只在教学对比里用，真机会猛顿。"],
            ["三次多项式", "位置 + 速度（加速度阶跃）", "要求不高、允许轻微启停顿挫的场合。"],
            ["五次多项式（本项目）", "位置 + 速度 + 加速度（Jerk 阶跃）", "学术与机械臂点到点运动最经典、性价比最高。"],
            ["七次多项式 / S 型曲线", "连 Jerk 都连续或受限", "高速精密工业臂、怕晃动的水杯/半导体搬运。"],
        ],
        col_widths_cm=[4.2, 5.2, 7.0],
    )

    add_h2(doc, "4.6  面试高频追问（附口语化回答）")
    add_callout(
        doc,
        "Q：为什么做轨迹规划时，位置用五次多项式、姿态用四元数 SLERP？",
        [
            "答：五次多项式能同时约束起止点的位置、速度和加速度为零，实测把闭环跟踪的峰值关节加速度冲击从 33.08 rad/s² 降到 0.88 rad/s²（降低 97.3%），大幅保护真机电机减速器。"
            "姿态用四元数 SLERP 可以避免旋转矩阵直接线性插值失真以及欧拉角万向节锁，同时处理 q 与 -q 的双重覆盖符号翻转，保证沿 SO(3) 最短路径平滑旋转。",
        ],
        bg_hex=HEX_STRIPE,
        border_hex=HEX_PRIMARY,
    )


def build_chapter_5(doc: Document, m5: dict) -> None:
    add_h1(doc, "第 5 章  模块 5 精讲：端到端 Pick-and-Place 抓取放置闭环")
    add_p(
        doc,
        "恭喜！做到这里，前面 4 章搭好的所有积木（MuJoCo 物理世界 + Pinocchio 独立模型 + OSQP 约束控制 + 五次/SLERP 平滑轨迹）"
        "终于真正串成了一个完整的机器人抓取系统，在 MuJoCo 里把方块抓起、搬运并稳稳放在了目标区域。"
        "你现在已经拥有了一个**有演示 GIF、有真实物理指标、架构清晰**的可投简历项目！",
    )

    add_h2(doc, "5.1  什么是有限状态机（FSM）？")
    add_p(
        doc,
        "你可以把 FSM（Finite State Machine）想象成一份「严格按步骤打勾的流程图」："
        "机械臂在任意时刻只能处于一个明确的状态（比如正在下降、正在夹紧、正在搬运），"
        "满足切换条件（比如轨迹走完了、夹爪闭合时间到了）才跳到下一个状态。",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_fsm_diagram.png",
        16.2,
        "图 5-0  Pick-and-Place 有限状态机（FSM）流程与抓空重试逻辑",
    )

    add_h2(doc, "5.2  两个特别加分的工程设计（面试很好讲！）")
    add_rich_bullet(
        doc,
        "设计 ①：先悬停预抓取（PRE_GRASP），再垂直下降（DESCEND）——",
        "如果从远处斜着直奔方块，夹爪手指很容易把方块撞飞！真机操作标准做法都是先飞到物体正上方 14 cm，再竖直往下套住物体。",
    )
    add_rich_bullet(
        doc,
        "设计 ②：非真值抓取判定（VERIFY 阶段绝不偷看仿真真值）——",
        "初学者喜欢写 `if cube_z > 0.45: 抓住了`，但真机上可没有一个函数告诉你方块坐标！我们只看【夹爪实际开度】：方块边长 4 cm，抓稳时开度一定卡在 [3.0, 4.8] cm 之间；如果几乎完全合拢（接近 0），就说明抓空了，自动回退重试！",
    )

    add_h2(doc, "5.3  模块 5 真实物理仿真结果（results/module5_pick_place_check.json）")
    add_styled_table(
        doc,
        ["实测指标", "真实运行结果", "意义"],
        [
            ["最终任务状态", f"{m5['final_phase']}（重试 {m5['retries_used']} 次）", "一次抓稳，10 个状态顺畅流转完成。"],
            ["总耗时", f"{m5['total_time_s']:.2f} s", "完整抓取→搬运→放置→撤回周期。"],
            ["方块最大抬起高度", f"{m5['max_lift_height_cm']:.1f} cm", "证明是真实摩擦力抓起，而非穿模黏住。"],
            ["最终放置 XY 误差", f"{m5['place_xy_err_mm']:.2f} mm（目标 < 35 mm）", "落点误差不到 4 毫米，精准命中绿色放置区！"],
            ["最终方块 Z 高度", f"{m5['final_cube_pos'][2]:.4f} m", "桌面 0.40 + 半高 0.02 = 0.42 m，平稳静止在桌面上。"],
            ["闭环位置 RMSE", f"{m5['pos_rmse_mm']:.2f} mm", "含真实接触力与位置伺服滞后的全程平均跟踪误差。"],
            ["峰值关节速度", f"{m5['peak_joint_vel_rad_s']:.3f} rad/s（限幅 1.5）", "OSQP 硬约束全程守住速度红线。"],
            ["OSQP 求解失败数", f"{m5['qp_failures']} 次", "全程 100% 求得可行最优解。"],
            ["演示动画 GIF", "results/pick_place_demo.gif", "可直接放进 GitHub README 展示效果！"],
        ],
        col_widths_cm=[4.2, 5.2, 7.0],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module5_pick_place.png",
        16.2,
        "图 5-1  模块 5 真实物理仿真遥测曲线（高度 / 夹爪开度 / 位置误差与关节速度）",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_gif_pick_place.png",
        16.2,
        "图 5-2  演示 GIF 分镜关键帧（动态完整版请打开 results/pick_place_demo.gif）",
    )

    add_h2(doc, "5.4  面试高频追问（附口语化回答）")
    add_callout(
        doc,
        "Q：在仿真里怎么避免“抓取作弊”？真机上怎么判断抓没抓稳？",
        [
            "答：我在状态机里专门设计了 VERIFY 状态，绝不读取 MuJoCo 物体的真值坐标，只读取夹爪编码器开度。目标方块边长 4 cm，抓稳时开度稳定在 [3.0, 4.8] cm 区间；如果几乎合拢到 0 说明抓空，状态机会自动抬起并回退到 PRE_GRASP 重试。真机上还可以进一步融合指尖力矩或腕部视觉做二次确认。",
        ],
        bg_hex=HEX_STRIPE,
        border_hex=HEX_PRIMARY,
    )


def build_chapter_6(doc: Document, m6: dict) -> None:
    add_h1(doc, "第 6 章  模块 6 精讲：腕部 Eye-in-Hand RGB-D 视觉定位与盲抓闭环")
    add_p(
        doc,
        "前 5 章跑通抓取时，我们还留着一个小缺口：抓之前调用了 sim.get_object_pose() 直接拿了方块的坐标（俗称“上帝视角”）。"
        "这一章我们给机械臂手腕装上一颗 RGB-D 深度相机（Eye-in-Hand，眼在手上），"
        "让机器人真正靠“自己看照片”算出方块坐标，再把带着噪声的估计值喂给状态机完成盲抓！",
    )

    add_h2(doc, "6.1  零基础视觉速成：RGB-D 相机、内参、外参到底是什么？")
    add_p(
        doc,
        "如果你以前完全没接触过计算机视觉，只需要记住下面这 4 个词，就能彻底看懂本章：",
    )
    add_styled_table(
        doc,
        ["名词", "大白话解释（一秒记住）", "在代码里的长相"],
        [
            ["RGB 图", "普通彩色照片，每个像素有红(R)、绿(G)、蓝(B) 三个 0~255 的数字。", "rgb 数组，形状 (240, 320, 3)"],
            ["Depth 图", "深度图，每个像素存的是【这个点离镜头有多远（米）】。", "depth 数组，形状 (240, 320)"],
            ["相机内参 K", "相机镜头自己的出厂属性：焦距 (fx, fy) 和照片正中心像素 (cx, cy)。", "由视场角 fovy 和分辨率算出"],
            ["相机外参 T_hand^cam", "相机【装在手腕的哪个位置、歪了多少度】，把相机系转到手腕系。", "3×1 平移 + 3×3 旋转矩阵"],
        ],
        col_widths_cm=[3.4, 8.2, 4.8],
    )
    add_figure(
        doc,
        FIG_DIR / "fig_pinhole_camera.png",
        16.2,
        "图 6-0a  针孔相机反投影原理：初中相似三角形就把像素 (u, v) + 深度 d 变回 3D 坐标 (X, Y, Z)",
    )

    add_h2(doc, "6.2  Eye-in-Hand（眼在手上）完整坐标变换链")
    add_figure(
        doc,
        FIG_DIR / "fig_eye_in_hand_chain.png",
        16.2,
        "图 6-0b  腕部 Eye-in-Hand RGB-D 相机到机械臂基座系的完整坐标变换链",
    )
    add_callout(
        doc,
        "⚠️ 面试诚实表达：我们“用”了手眼外参，但没做 AX=XB 标定求解",
        [
            "• 真机上把相机拧在手腕上，需要先举着 AprilTag 标定板拍十几组照片，用 AX=XB 算法把外参 T_hand^cam 算出来（这叫手眼标定）。",
            "• 仿真里相机安装位置已知，所以我们相当于模拟“标定已完成”，并故意在 T_hand^cam 里叠加 [1.5, -1.0, 0.5] mm 的标定残差 + 2 mm 深度噪声来压测闭环鲁棒性。",
            "• 面试/简历写法要实事求是：写「基于 Eye-in-Hand 外参完成像素到基座系 3D 反投影」，不要夸大说「自研了手眼标定算法」。",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h2(doc, "6.2  本章踩到的真实工程坑（面试超好讲！）")
    add_p(
        doc,
        "第一版代码只用 RGB 蓝色阈值分割方块，结果腕部相机余光扫到了【桌子边缘下面蓝色格纹地板】，"
        "把 0.78 m 外的地板误当成方块，定位误差高达 68 cm！",
    )
    add_p(
        doc,
        "修复方式就是真实机器人感知的标准做法——【RGB-D 融合过滤】：先取视野中值深度作为桌面高度（0.383 m），"
        "只保留【高于桌面平面至少 1 cm】的前景像素再做颜色分割。改完这一行，20 组随机位置检出率直接达到 20/20（100%），XY 误差降到 3.12 mm！",
    )

    add_h2(doc, "6.3  模块 6 真实实验结果（results/module6_perception_check.json）")
    bp = m6["blind_pick"]
    add_styled_table(
        doc,
        ["实测指标", "真实运行结果", "意义"],
        [
            ["20 组随机位置检出率", f"{m6['found_count']}/{m6['n_trials']} (100%)", "补偿腕部相机偏置 + RGB-D 前景过滤后全检出。"],
            ["视觉 XY 定位 RMSE", f"{m6['xy_rmse_mm']:.2f} mm（最大 {m6['max_xy_err_mm']:.2f} mm）", "已含 2 mm 深度噪声与 [1.5, -1.0, 0.5] mm 标定残差。"],
            ["视觉 3D 定位 RMSE", f"{m6['pos_3d_rmse_mm']:.2f} mm", "满足平行夹爪抓取容差（±10 mm 以上）。"],
            ["盲抓初始视觉误差（方块）", f"{bp['vision_err_3d_mm']:.2f} mm", "从 home 飞到粗扫点后 5 帧中值滤波算得。"],
            ["盲抓初始视觉误差（放置区）", f"{bp['place_coarse_err_mm']:.2f} mm → {bp['place_vision_err_3d_mm']:.2f} mm", "自动检测贴边截断 → 主动居中重拍 + 5 帧中值，误差缩小约 9 倍！"],
            ["盲抓最终状态", f"{bp['final_phase']}（重试 {bp['retries_used']} 次）", "零上帝视角（方块+放置区全靠视觉）一次完成！"],
            ["盲抓抬起高度 / 放置 XY 误差", f"{bp['lift_height_cm']:.1f} cm / {bp['place_xy_err_mm']:.2f} mm", "稳稳抓起并精准落入绿色放置区（较之前 29.33 mm 提升 5 倍）！"],
            ["盲抓演示动画 GIF", "results/pick_place_blind_demo.gif", "可直接展示在 GitHub README 中（含粗扫→重拍→抓取全流程）。"],
        ],
        col_widths_cm=[4.8, 5.2, 6.4],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module6_perception.png",
        16.2,
        "图 6-1  腕部 RGB 双目标检测框（左）、真实深度图（中）、20 组随机定位真值 vs 估计误差图（右）",
    )

    add_h2(doc, "6.4  未知环境 4 步主动视觉拍照策略（超详细拆解）")
    add_p(
        doc,
        "在实际应用里，我们既不知道方块在哪，也不知道放置区在哪。如果只在一个固定位置拍一张照，很容易出现上面看到的"
        "【绿色放置区被画面顶边切掉一半 → 误差高达 23.98 mm】的情况。下面这 4 步就是工业与具身智能通用的完整解决方案：",
    )
    add_styled_table(
        doc,
        ["步骤", "做什么（白话解释）", "怎么判断 / 核心参数", "解决什么问题？"],
        [
            [
                "Step 1\n网格粗扫\n(Grid Search)",
                "机械臂从 home 出发，按预设的高空观察点依次移动（如 [0.46, -0.06, 0.72] → [0.46, 0.14, 0.72]），相邻视野保留 20%~30% 重叠；每到一点先停稳 0.2 s 再拍照识别。一旦【方块+放置区】都找到了就立刻提前结束。",
                "• 高度：离桌面 ~32 cm（兼顾视野与精度）\n• 停稳时间：0.2 s（防运动模糊）\n• 早停条件：两个目标均 found=True",
                "防止物体刚好掉在两张照片缝里漏检；避免盲目扫完整张桌浪费时间。",
            ],
            [
                "Step 2\n贴边检查 +\n主动居中重拍\n(Active Vision)",
                "检查检测框 bbox 的四条边有没有碰到图像边缘（is_clipped）。没碰边就放心用；一旦碰边（说明目标被切掉了一块！），就把粗糙坐标 (x, y) 当成目标，让机械臂主动飞到它正上方、补偿相机偏置后居中重拍！",
                "• 贴边阈值：edge_margin_px = 8 px\n• 补偿公式：p_recenter = [x_est, y_est - 0.065, 0.72]\n• 本次实测：放置区 y1=0 触发贴边 → 自动重拍",
                "彻底治好 FOV 视野边缘截断！本次放置区误差从 23.98 mm 直接降到 2.61 mm。",
            ],
            [
                "Step 3\n原地多帧\n中值融合\n(Median Filter)",
                "当目标已经完整居于画面中央时，机械臂保持不动，原地连续拍摄 5 帧 RGB-D，分别算出 5 次 3D 坐标后，取每一维的中位数（Median）作为最终估计值。",
                "• 采样帧数：n_frames = 5\n• 融合方法：np.median(samples, axis=0)\n• 相比均值更抗偶尔跳出的野点/飞点",
                "压低深度相机的随机噪声（±2 mm 抖动），让结果更稳。",
            ],
            [
                "Step 4\n异常兜底\n(Fallback Guard)",
                "如果所有粗扫点都跑完，仍然没找全两个目标（比如被高障碍挡住了），不能盲目乱伸手撞桌子！先上报 TARGET_NOT_FOUND 安全中止（真机上还可抬高视野或换 ±20° 斜视角再找一轮）。",
                "• 判据：cube is None or place is None\n• 动作：安全停止并上报错误码",
                "保证未知环境下的安全性，绝不带着错误坐标去抓。",
            ],
        ],
        col_widths_cm=[2.6, 5.8, 4.4, 3.6],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_active_vision_4steps.png",
        16.2,
        "图 6-2  未知环境 4 步主动视觉前后实测对比：放置区视觉误差从 23.98 mm 降到 2.61 mm，最终物理放置误差降到 5.75 mm",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_gif_blind.png",
        16.2,
        "图 6-3  主动视觉盲抓 GIF 分镜关键帧（动态完整版请打开 results/pick_place_blind_demo.gif）",
    )

    add_h2(doc, "6.5  本章面试高频追问（附口语化回答）")
    add_callout(
        doc,
        "Q：视觉定位有误差时，“原地多拍几张”都能解决吗？",
        [
            "答：不能一概而论，要分清三种误差：第一，【随机深度噪声】可以通过原地连拍 5 帧取中值压低（按 1/√N 下降）；"
            "第二，【视野边缘截断误差】原地拍 100 张也没用，必须做主动视觉（检测 bbox 贴边后飞到目标正上方居中重拍，我实测把绿色放置区误差从 23.98 mm 压到了 2.61 mm）；"
            "第三，【手眼标定系统偏差】只能靠更准的标定（AX=XB）或第 7 章的阻抗力控柔顺容忍。",
        ],
        bg_hex=HEX_STRIPE,
        border_hex=HEX_PRIMARY,
    )


def build_chapter_7(doc: Document, m7: dict) -> None:
    add_h1(doc, "第 7 章  模块 7 精讲：力矩模式与笛卡尔阻抗控制（核心竞争力）")
    add_p(
        doc,
        "前 6 章我们一直让机械臂工作在【位置伺服模式】（发角度命令）。这一章我们把执行器切换成与真实 Franka libfranka "
        "完全一致的【纯力矩模式】（直接发牛·米 N·m 指令，硬件限幅 ±[87,87,87,87,12,12,12] N·m），"
        "并用独立的 Pinocchio 动力学库实现非夕/傅利叶/智元面试必考的【笛卡尔阻抗控制】！",
    )

    add_h2(doc, "7.1  一图秒懂：笛卡尔阻抗控制 = “软硬可调的虚拟弹簧+阻尼器”")
    add_figure(
        doc,
        FIG_DIR / "fig_impedance_spring.png",
        16.2,
        "图 7-0  笛卡尔阻抗控制物理直觉：用 K_p 调软硬、用 K_d 吸震、用 h(q, dq) 自动抵消机械臂自重",
    )

    add_h2(doc, "7.2  模块 7 真实对比实验（results/module7_impedance_check.json）")
    ea = m7["exp_a_push"]
    eb = m7["exp_b_contact"]
    red_pct = (eb["position"]["peak_fz_n"] - eb["torque"]["peak_fz_n"]) / eb["position"]["peak_fz_n"] * 100.0
    add_styled_table(
        doc,
        ["对比实验项目", "刚性位置伺服", "笛卡尔阻抗（力矩模式）", "面试一句话亮点"],
        [
            [
                "实验 A：+12 N 侧向推力\n（持续 0.6 s 后松手）",
                f"仅让位 {ea['position']['max_yield_cm']:.2f} cm（硬扛）\n峰值力矩 {ea['position']['peak_torque_nm']:.1f} N·m",
                f"柔顺让位 {ea['torque']['max_yield_cm']:.2f} cm\n松手回弹残差 {ea['torque']['final_err_mm']:.2f} mm",
                "遇到人手/障碍物顺势让开，松手后自动回到目标点！",
            ],
            [
                "实验 B：高度偏低 25 mm\n（意外压向桌面）",
                f"接触力峰值 {eb['position']['peak_fz_n']:.1f} N\n稳态压力 {eb['position']['steady_fz_n']:.1f} N",
                f"接触力峰值 {eb['torque']['peak_fz_n']:.1f} N\n稳态压力 {eb['torque']['steady_fz_n']:.1f} N",
                f"峰值接触力直接暴降 {red_pct:.1f}%，彻底避免撞坏桌面与工件！",
            ],
            [
                "实时计算耗时（Python）",
                "—",
                f"均值 {ea['torque']['imp_mean_us']:.1f} us / P99 {ea['torque']['imp_p99_us']:.1f} us",
                "纯 Python 已满足 1 kHz (1000 us) 控制周期！",
            ],
        ],
        col_widths_cm=[4.0, 3.8, 4.1, 4.5],
    )

    add_figure(
        doc,
        FIG_DIR / "fig_module7_impedance.png",
        16.2,
        "图 7-1  实验 A（侧向推力柔顺让位与回弹）与实验 B（意外压桌面峰值力降低 93.8%）实测曲线",
    )

    add_h2(doc, "7.3  抓偏了 / 高度不准怎么办？—— 用力矩感知并调整抓取的完整方案")
    add_p(
        doc,
        "当视觉定位有几毫米误差，甚至抓偏了时，单靠眼睛已经帮不上忙了。"
        "下面把工程上「怎么用力矩反推外力与物体偏差 → 怎么稳稳把物体抓起来」的完整 3 步流程讲清楚：",
    )
    add_callout(
        doc,
        "第一步：怎么从 7 个关节力矩里“感觉”出手指碰到了哪一边？",
        [
            "如果机械臂没有碰到任何东西，电机只需要克服自身重力/科氏力 h(q, dq)。一旦手指蹭到方块或桌面，关节力矩传感器就会多出一股“意外力矩”：",
            "  τ_ext  =  τ_meas - h(q, dq)      ⇒      F_ext  =  (J^T)# · τ_ext",
            "算出来的 F_ext = [F_x, F_y, F_z] 就是指尖当前受到的外力方向与大小：",
            "  • F_z 突然变大（如 > 2.5 N） → 指尖顶到了桌面或方块顶面（Z 高度低了/偏了）",
            "  • F_x / F_y 明显非零        → 手指侧面蹭到了方块边（左右抓偏了，反推方向即方块真实所在侧）",
        ],
        bg_hex=HEX_LIGHT_BLUE,
        border_hex=HEX_ACCENT,
    )
    add_styled_table(
        doc,
        ["遇到的抓取偏差", "力控怎么处理？", "动作效果（为什么能抓稳？）"],
        [
            [
                "① Z 方向高度不准\n（视觉偏低/偏高）",
                "Touch-to-Stop（力触发接触停靠）：\n低刚度缓慢下探，一旦 |F_z| > 2.5 N 立刻锁存当前 Z 并停止下压。",
                "彻底避免硬戳桌面或压碎物体（本次实验 B 已实测把 25 mm 过冲峰值力从 225.6 N 降到 14.0 N）。",
            ],
            [
                "② XY 方向抓偏几毫米\n（闭合时一指先碰）",
                "Passive Self-Centering（被动自对中）：\n闭合夹爪瞬间将 XY 刚度调软（接近零刚度浮动），先碰指尖的反作用力推着机械臂自动滑向方块正中，再恢复高刚度抬起。",
                "不硬拖、不撞飞方块，两个手指自然对称夹紧在物体中心。",
            ],
            [
                "③ 偏得更多，下探直接顶到方块顶面边缘",
                "螺旋/方向微移搜索（Spiral Search）：\n发现提前触发 F_z 且位置高于预期桌面时，抬起 1 cm，按外力矩偏心方向或螺旋轨迹挪几毫米重新下探。",
                "不用重新拍视觉也能靠“盲摸”找准方块边缘并顺利套进去。",
            ],
        ],
        col_widths_cm=[3.8, 6.8, 5.8],
    )
    add_callout(
        doc,
        "⚠️ 诚实记录本次 MuJoCo 仿真的边界（面试实话实说反而加分！）",
        [
            "• 本次代码已通过实验 A（+12 N 推力柔顺让位 9.73 cm、回弹误差 0.24 mm）与实验 B（25 mm 意外压桌面峰值力 225.6 N → 14.0 N，降 93.8%）严格验证了力矩阻抗控制。",
            "• 对于“抓偏被动自对中”，我们在实验里发现 MuJoCo 官方 Panda 夹爪使用 split 肌腱连接两指（两指开度之和受控但各自可独立微移），加上 50 g 方块静摩擦力仅 0.49 N，因此仿真里硬夹与柔顺的侧向拖动差距很小；在真实齿轮同步平行夹爪及重/高摩擦工件上，低 XY 刚度自对中效果会非常显著。",
        ],
        bg_hex=HEX_LIGHT_AMBER,
        border_hex=HEX_AMBER_BORDER,
    )

    add_h2(doc, "7.4  终极全链路：视觉定位(位置+角度) → 旋转导纳精调整抓取 → 放置")
    add_p(
        doc,
        "在 scripts/08_run_full_pipeline.py 中，我们打通了最贴近真实单臂工业部署的完整流程："
        "先由腕部 Eye-in-Hand 相机双观察点扫描定位方块与放置区（方块误差 1.66 mm、放置区误差 0.78 mm），"
        "下降时若方块转偏 +25°（模拟视觉角度误差），无需重拍，闭合阶段直接启用绕 Z 轴旋转导纳外环 "
        "I_d·θ̈_c + B_d·θ̇_c = τ_z_ext，靠指尖接触力矩把手腕平滑拧至 +25.7°（误差仅 0.7°），开度稳稳落到 4.03 cm 后抬起放入目标区！",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_gif_full_admittance.png",
        16.2,
        "图 7-2  终极全链路 GIF 分镜关键帧（动态完整版请打开 results/full_pipeline_admittance_demo.gif）",
    )


def build_chapter_8(doc: Document, m8: dict, m10: dict, m13: dict) -> None:
    add_h1(doc, "第 8 章  异常处理与扰动测试集（tests/）")
    add_p(
        doc,
        "工程上会把“抓空重试”“易滑物体防滑”等特殊干扰场景放进独立的 tests/ 目录，而不是混在主流程模块里。"
        "本章汇总了两个核心异常测试以及主线全链路旋转导纳演示：",
    )

    add_h2(doc, "8.1  干扰测试与全链路导纳实测汇总")
    add_styled_table(
        doc,
        ["场景 / 文件", "怎么不用真值发现异常？", "怎么自动恢复 / 处理？", "实测结果"],
        [
            [
                "干扰测试 ①：抓空了\n(tests/test_grasp_retry.py)",
                f"下降途中方块被碰偏 8 cm；闭合后夹爪开度 = {m8['attempt1_width_cm']:.2f} cm < 3.0 cm。",
                "自动抬起 → 腕部相机重新扫描定位 → 第 2 次抓取。",
                f"重定位误差 {m8['rescan_err_mm']:.2f} mm → 第 2 次开度 {m8['attempt2_width_cm']:.2f} cm → 放置误差 {m8['place_xy_err_mm']:.2f} mm！",
            ],
            [
                "干扰测试 ②：太滑快掉了\n(tests/test_slip_detection.py)",
                "实时算指尖库仑摩擦锥比值 η = Ft / Fn；超过预警线 η_warn = 0.35 判定预滑移。",
                "立刻逐步加大夹持力（降低 ctrl），防止继续滑落。",
                f"固定轻捏掉落 {m10['fixed']['max_slip_mm']:.1f} mm；自适应仅滑 {m10['adaptive']['max_slip_mm']:.1f} mm 并成功抬起 {m10['adaptive']['lifted_cm']:.1f} cm！",
            ],
            [
                "主线终极演示：角度偏差导纳拧正\n(scripts/08_run_full_pipeline.py)",
                "视觉定位后下降时方块突然转偏 +25°（模拟相机误差）；两指接触产生绕 Z 轴外力矩 τ_z。",
                "不重拍！直接由旋转导纳外环驱动手腕顺着 τ_z 平滑对齐方块侧面后抬起放置。",
                f"视觉误差 {m13['cube_vision_err_mm']:.2f} / {m13['place_vision_err_mm']:.2f} mm → 导纳拧至 {m13['wrist_admittance_yaw_deg']:+.1f}°（开度 {m13['width_after_grasp_cm']:.2f} cm）→ 放置误差 {m13['final_place_xy_err_mm']:.2f} mm！",
            ],
        ],
        col_widths_cm=[3.8, 4.2, 4.0, 4.4],
    )

    add_h2(doc, "8.2  触觉摩擦锥滑移检测实测曲线（tests/test_slip_detection.py）")
    add_figure(
        doc,
        FIG_DIR / "fig_module10_slip.png",
        16.2,
        "图 8-1  固定温柔夹持（红线掉落 163.5 mm）vs 触觉摩擦锥自适应加力（绿线仅滑 3.7 mm，稳稳抬起 15.6 cm）",
    )
    add_figure(
        doc,
        FIG_DIR / "fig_gif_retry.png",
        16.2,
        "图 8-2  抓空重试 GIF 分镜关键帧（动态完整版请打开 results/pick_place_retry_demo.gif）",
    )

    add_callout(
        doc,
        "📌 当前仓库保留的 4 段核心演示 GIF",
        [
            "• results/full_pipeline_admittance_demo.gif —— 主线全流程：双点视觉定位 → +25°误差导纳拧正 → 放置",
            "• results/pick_place_blind_demo.gif           —— 4 步主动视觉（自动居中重拍 23.98 → 2.61 mm）",
            "• results/pick_place_retry_demo.gif           —— 干扰测试：抓空 (0.00 cm) → 重扫 → 第 2 次抓稳 (2.84 mm)",
            "• results/pick_place_demo.gif                 —— 标准基础抓取放置闭环",
        ],
        bg_hex=HEX_LIGHT_GREEN,
        border_hex=HEX_GREEN_BORDER,
    )


def build_chapter_roadmap(doc: Document) -> None:
    add_h1(doc, "后续可选加分项与总结")
    add_p(doc, "主线模块 1～8 已经全部完成并验证通过！投完第一版简历后，可根据面试反馈继续选做：")
    add_styled_table(
        doc,
        ["章节", "内容", "状态"],
        [
            ["第 1～4 章", "仿真接口 + Pinocchio 解耦 + DLS/OSQP + 五次/SLERP（含数学证明与配图）", "已完成 ✓"],
            ["第 5～6 章", "Pick-and-Place 状态机 + 腕部 Eye-in-Hand 4 步主动视觉盲抓", "已完成 ✓"],
            ["第 7 章", "力矩模式 + 笛卡尔阻抗控制（抗扰 + 接触力降 93.8%）", "已完成 ✓"],
            ["第 8 章", "抓空重试 + 卡棱角旋转对齐 + 触觉摩擦锥滑移检测防滑", "已完成 ✓"],
            ["可选加分", "C++17 实时阻抗控制核 / ROS 2 节点封装 / 六维力螺旋搜索插孔", "按需扩展"],
        ],
        col_widths_cm=[3.2, 10.6, 2.6],
    )


def main() -> None:
    with (RESULTS_DIR / "module1_check.json").open("r", encoding="utf-8") as f:
        m1 = json.load(f)
    with (RESULTS_DIR / "module2_pinocchio_check.json").open("r", encoding="utf-8") as f:
        m2 = json.load(f)
    with (RESULTS_DIR / "module3_ik_qp_check.json").open("r", encoding="utf-8") as f:
        m3 = json.load(f)
    with (RESULTS_DIR / "module4_trajectory_check.json").open("r", encoding="utf-8") as f:
        m4 = json.load(f)
    with (RESULTS_DIR / "module5_pick_place_check.json").open("r", encoding="utf-8") as f:
        m5 = json.load(f)
    with (RESULTS_DIR / "module6_perception_check.json").open("r", encoding="utf-8") as f:
        m6 = json.load(f)
    with (RESULTS_DIR / "module7_impedance_check.json").open("r", encoding="utf-8") as f:
        m7 = json.load(f)
    with (RESULTS_DIR / "module8_retry_demo.json").open("r", encoding="utf-8") as f:
        m8 = json.load(f)
    with (RESULTS_DIR / "module10_slip_check.json").open("r", encoding="utf-8") as f:
        m10 = json.load(f)
    with (RESULTS_DIR / "module13_full_admittance_demo.json").open("r", encoding="utf-8") as f:
        m13 = json.load(f)

    doc = Document()
    # 默认正文样式
    normal = doc.styles["Normal"]
    normal.font.name = CJK_FONT
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), CJK_FONT)
    normal.font.size = Pt(10.5)

    setup_page_and_header(doc)
    build_cover(doc)
    build_chapter_0(doc)
    doc.add_page_break()
    build_chapter_1(doc, m1)
    doc.add_page_break()
    build_chapter_2(doc, m2)
    doc.add_page_break()
    build_chapter_3(doc, m3)
    doc.add_page_break()
    build_chapter_4(doc, m4)
    doc.add_page_break()
    build_chapter_5(doc, m5)
    doc.add_page_break()
    build_chapter_6(doc, m6)
    doc.add_page_break()
    build_chapter_7(doc, m7)
    doc.add_page_break()
    build_chapter_8(doc, m8, m10, m13)
    doc.add_page_break()
    build_chapter_roadmap(doc)

    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    doc.save(str(OUT_DOCX))
    print(f"Handbook saved to: {OUT_DOCX} ({OUT_DOCX.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
