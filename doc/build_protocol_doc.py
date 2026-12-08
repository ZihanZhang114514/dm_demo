# -*- coding: utf-8 -*-
"""生成《底盘小电脑通信协议_v1.0.docx》"""
import os
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.section import WD_SECTION
from docx.oxml.ns import qn
from docx.oxml import OxmlElement

OUT = r"C:\Users\CBC\Desktop\27RC\2027rc_project\dm_demo\doc\底盘小电脑通信协议_v1.0.docx"

BODY_FONT_CN = "宋体"
BODY_FONT_EN = "Times New Roman"
HEAD_FONT_CN = "微软雅黑"
CODE_FONT = "Consolas"
ACCENT = RGBColor(0x1F, 0x3B, 0x63)


def set_run_font(run, cn=BODY_FONT_CN, en=BODY_FONT_EN, size=10.5, bold=False, color=None):
    run.font.name = en
    run.font.size = Pt(size)
    run.bold = bold
    if color is not None:
        run.font.color.rgb = color
    rPr = run._element.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts")
        rPr.append(rFonts)
    rFonts.set(qn("w:ascii"), en)
    rFonts.set(qn("w:hAnsi"), en)
    rFonts.set(qn("w:eastAsia"), cn)


def shade(element_pr, fill="F2F2F2"):
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    element_pr.append(shd)


def add_para(doc, text="", size=10.5, bold=False, color=None, align=None,
             space_before=2, space_after=4, indent=0, line=1.25):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(space_before)
    pf.space_after = Pt(space_after)
    pf.line_spacing = line
    if indent:
        pf.first_line_indent = Pt(indent)
    if align is not None:
        p.alignment = align
    if text:
        # 支持 **粗体** 片段
        parts = text.split("**")
        for i, part in enumerate(parts):
            if not part:
                continue
            r = p.add_run(part)
            set_run_font(r, size=size, bold=(bold or i % 2 == 1), color=color)
    return p


def add_heading(doc, text, level=1):
    h = doc.add_heading(level=level)
    h.paragraph_format.space_before = Pt(14 if level == 1 else 10)
    h.paragraph_format.space_after = Pt(6)
    h.paragraph_format.keep_with_next = True
    r = h.add_run(text)
    set_run_font(r, cn=HEAD_FONT_CN, en=HEAD_FONT_CN,
                 size=15 if level == 1 else 12, bold=True, color=ACCENT)
    return h


def add_code(doc, text, size=9):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(3)
    pf.space_after = Pt(6)
    pf.line_spacing = 1.05
    pf.left_indent = Cm(0.3)
    shade(p._p.get_or_add_pPr(), "F5F5F5")
    lines = text.split("\n")
    for i, line in enumerate(lines):
        r = p.add_run(line)
        set_run_font(r, cn=CODE_FONT, en=CODE_FONT, size=size)
        if i != len(lines) - 1:
            r.add_break()
    return p


def add_table(doc, header, rows, widths=None, font_size=9.5):
    t = doc.add_table(rows=1, cols=len(header))
    t.style = "Table Grid"
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    hdr = t.rows[0].cells
    for i, h in enumerate(header):
        hdr[i].text = ""
        p = hdr[i].paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = p.add_run(h)
        set_run_font(r, cn=HEAD_FONT_CN, en=HEAD_FONT_CN, size=font_size, bold=True)
        shade(hdr[i]._tc.get_or_add_tcPr(), "DCE6F1")
    for row in rows:
        cells = t.add_row().cells
        for i, val in enumerate(row):
            cells[i].text = ""
            p = cells[i].paragraphs[0]
            p.paragraph_format.space_before = Pt(1)
            p.paragraph_format.space_after = Pt(1)
            if i == 0 and len(header) > 2 and header[0] in ("偏移", "项目", "版本"):
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            r = p.add_run(str(val))
            set_run_font(r, size=font_size)
    if widths:
        # 必须同时设置 tblGrid（LibreOffice/WPS 按 gridCol 排版）和每个单元格的 tcW
        total = sum(widths)
        tblPr = t._tbl.tblPr
        tblW = tblPr.find(qn("w:tblW"))
        if tblW is None:
            tblW = OxmlElement("w:tblW")
            tblPr.append(tblW)
        tblW.set(qn("w:type"), "dxa")
        tblW.set(qn("w:w"), str(int(round(total * 567))))
        for i, w in enumerate(widths):
            t.columns[i].width = Cm(w)
        for row in t.rows:
            for i, w in enumerate(widths):
                row.cells[i].width = Cm(w)

    # 表头跨页重复 + 行内不拆页
    for idx, row in enumerate(t.rows):
        trPr = row._tr.get_or_add_trPr()
        cant = OxmlElement("w:cantSplit")
        trPr.append(cant)
        if idx == 0:
            hdr = OxmlElement("w:tblHeader")
            hdr.set(qn("w:val"), "true")
            trPr.append(hdr)
    return t


def add_footer(doc):
    section = doc.sections[0]
    footer = section.footer
    p = footer.paragraphs[0]
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r1 = p.add_run("底盘 ↔ 小电脑 串口通信协议 v1.0   ·   第 ")
    set_run_font(r1, size=9)
    # PAGE 域
    fld_begin = OxmlElement("w:fldChar"); fld_begin.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText"); instr.set(qn("xml:space"), "preserve"); instr.text = " PAGE "
    fld_end = OxmlElement("w:fldChar"); fld_end.set(qn("w:fldCharType"), "end")
    r2 = p.add_run()
    set_run_font(r2, size=9)
    r2._r.append(fld_begin); r2._r.append(instr); r2._r.append(fld_end)
    r3 = p.add_run(" 页")
    set_run_font(r3, size=9)


def build():
    doc = Document()

    # 页面设置 A4
    sec = doc.sections[0]
    sec.page_width = Cm(21.0)
    sec.page_height = Cm(29.7)
    sec.top_margin = Cm(2.2)
    sec.bottom_margin = Cm(2.0)
    sec.left_margin = Cm(2.2)
    sec.right_margin = Cm(2.2)

    # 正文样式
    normal = doc.styles["Normal"]
    normal.font.name = BODY_FONT_EN
    normal.font.size = Pt(10.5)
    normal.element.rPr.rFonts.set(qn("w:eastAsia"), BODY_FONT_CN)
    normal.paragraph_format.line_spacing = 1.25

    add_footer(doc)

    # ---- 标题 ----
    t = doc.add_paragraph()
    t.alignment = WD_ALIGN_PARAGRAPH.CENTER
    t.paragraph_format.space_before = Pt(6)
    t.paragraph_format.space_after = Pt(2)
    r = t.add_run("底盘 ↔ 小电脑 串口通信协议")
    set_run_font(r, cn=HEAD_FONT_CN, en=HEAD_FONT_CN, size=20, bold=True, color=ACCENT)

    st = doc.add_paragraph()
    st.alignment = WD_ALIGN_PARAGRAPH.CENTER
    st.paragraph_format.space_after = Pt(10)
    r = st.add_run("版本 v1.0    适用固件 dm_demo（达妙 DM-MC-Board02 / STM32H723VGTx）")
    set_run_font(r, cn=HEAD_FONT_CN, en=HEAD_FONT_CN, size=9.5, color=RGBColor(0x59, 0x59, 0x59))

    # ---- 0 速查 ----
    add_heading(doc, "0  一页速查")
    add_table(doc,
              ["项目", "内容"],
              [
                  ["接口", "底盘「小电脑口」USART10（3-pin：GND / TX / RX），3.3 V TTL 电平"],
                  ["串口参数", "115200，8 数据位，无校验，1 停止位，无流控"],
                  ["上位机 → 底盘", "30 字节/帧：0xFF 开头、0xFE 结尾；x/y/z 三个 float 就是世界系 Vx/Vy/Wz"],
                  ["底盘 → 上位机", "每收到一帧 30 字节包，立刻回 5 字节 AA <值低> <值高> <校验> BB（值 = 已收包数）"],
                  ["发送周期", "建议 50 ms（20 Hz）；超过 200 ms 无新帧，底盘自动回落遥控器摇杆"],
                  ["数值量纲", "x/y/z 与遥控器摇杆同量纲，满量程 ±150；NaN 归零、超限自动限幅"],
                  ["校验", "上行帧：[1]~[27] 共 27 字节求和取低 8 位；回包帧：[1]+[2] 取低 8 位"],
              ],
              widths=[3.4, 12.9], font_size=9.5)

    # ---- 1 物理连接 ----
    add_heading(doc, "1  物理连接")
    add_para(doc, "底盘「小电脑口」为 3-pin 接口（USART10，PE2 = RX，PE3 = TX），3.3 V TTL 电平，**必须共地**。")
    add_table(doc,
              ["底盘引脚", "方向", "小电脑端（USB-TTL / 串口）"],
              [
                  ["GND", "—", "GND（必须接）"],
                  ["USART10_TX（PE3）", "底盘发出", "小电脑 RXD"],
                  ["USART10_RX（PE2）", "底盘接收", "小电脑 TXD"],
              ],
              widths=[5.2, 3.0, 8.1])
    add_para(doc, "串口参数：**115200 / 8-N-1**，无硬件流控。", space_before=6)

    # ---- 2 上行帧 ----
    add_heading(doc, "2  上位机 → 底盘：运动指令帧（30 字节）")
    add_para(doc, "多字节数值均为**小端（little-endian）**；float 为 IEEE-754 单精度（4 字节）。")
    add_table(doc,
              ["偏移", "长度", "类型", "字段", "说明"],
              [
                  ["0", "1", "uint8", "HEAD", "固定 0xFF"],
                  ["1", "4", "float", "x（Vx）", "世界系 X 方向速度指令，满量程 ±150"],
                  ["5", "4", "float", "y（Vy）", "世界系 Y 方向速度指令，满量程 ±150"],
                  ["9", "4", "float", "z（Wz）", "转向角速度指令，满量程 ±150（见 5.3）"],
                  ["13", "4", "float", "translation_distance", "预留：对接平移距离（mm），填 0"],
                  ["17", "4", "float", "high_err", "预留：对接高度误差（mm），填 0"],
                  ["21", "4", "float", "front_err", "预留：对接前后误差（mm），填 0"],
                  ["25", "1", "uint8", "route_flag", "预留：路径/通道标志，填 0"],
                  ["26", "1", "uint8", "transmit_block_flag", "预留：递块标志，填 0"],
                  ["27", "1", "uint8", "error_flag", "预留：1 = 请求错误/停车；当前固件只解析，未接动作"],
                  ["28", "1", "uint8", "CHECKSUM", "[1]~[27] 共 27 字节逐字节相加，取低 8 位"],
                  ["29", "1", "uint8", "TAIL", "固定 0xFE"],
              ],
              widths=[1.5, 1.4, 1.6, 4.2, 7.6], font_size=9)

    add_heading(doc, "2.1  数值含义", level=2)
    add_para(doc, "• **x / y**：目标**世界系**速度，量纲与遥控器摇杆一致，**±150 为满量程**。世界系 = 场地固定方向：上电瞬间车头指向为 +x，+y 为其左侧（右手系），之后与车头朝向无关。实车速度还取决于底盘当前慢/快档（当前约 1.2 / 2.4 m/s 量级）。")
    add_para(doc, "• **z**：转向角速度指令，±150 满量程。注意见 5.3 ——当前固件开启航向锁定时 z 会被底盘接管。")
    add_para(doc, "• **13~27 字节**：历史协议为场地对接/流程图功能预留，当前底盘**解析但不使用**，填 0 即可，不影响运动。")

    add_heading(doc, "2.2  底盘对异常值的处理", level=2)
    add_para(doc, "• 任一 float 为 NaN → 当 0 处理；超过 ±150 → 自动限幅；")
    add_para(doc, "• 校验和错、包头/包尾错 → **整帧丢弃**（不更新指令，也不回包）。")

    # ---- 3 下行帧 ----
    add_heading(doc, "3  底盘 → 上位机")
    add_heading(doc, "3.1  上电初始化帧（一次性，4 字节）", level=2)
    add_para(doc, "底盘上电、串口初始化完成后主动发一帧，通知小电脑「界面/显示初始化」（历史保留命令），收到可忽略：")
    add_code(doc, "AA 01 01 BB")

    add_heading(doc, "3.2  回包帧（每收到一帧 30 字节包回一帧，5 字节）", level=2)
    add_table(doc,
              ["偏移", "长度", "类型", "字段", "说明"],
              [
                  ["0", "1", "uint8", "HEAD", "固定 0xAA"],
                  ["1", "1", "uint8", "VALUE_L", "值低字节"],
                  ["2", "1", "uint8", "VALUE_H", "值高字节（value 为 int16 小端）"],
                  ["3", "1", "uint8", "CHECKSUM", "(VALUE_L + VALUE_H) & 0xFF"],
                  ["4", "1", "uint8", "TAIL", "固定 0xBB"],
              ],
              widths=[1.5, 1.4, 1.6, 3.2, 8.6], font_size=9)
    add_para(doc, "**当前 value = 底盘已收到过多少包**（1、2、3…，到 32767 回绕）。用途是链路自检：小电脑每发一帧看到值 +1，说明「发送 → 底盘解析 → 回传」整条链路正常；值不连续说明有丢帧。", space_before=6)
    add_code(doc, "第1包：   AA 01 00 01 BB\n第2包：   AA 02 00 02 BB\n第258包： AA 02 01 03 BB      (0x0102 = 258，校验 0x02+0x01 = 0x03)")
    add_para(doc, "value 语义后续可能扩展为状态字（如底盘状态/错误码），但**帧格式固定 5 字节**，上位机按「长度 + 校验」解析即可，不用改代码。")

    add_heading(doc, "3.3  如何区分 4 字节初始化帧与 5 字节回包", level=2)
    add_para(doc, "两者都以 0xAA 开头、0xBB 结尾。建议：收到 0xAA 开始缓存，遇到 0xBB 结束，**按缓存长度判断**——长度 4 是初始化命令，长度 5 是回包（再做一次校验和校验）。")

    # ---- 4 示例报文 ----
    add_heading(doc, "4  示例报文（HEX，可直接用串口助手发送）")
    add_para(doc, "以下均为**完整 30 字节**。串口助手务必勾选 **HEX 发送**（否则按 ASCII 发出）；定时发送周期 50 ms。")
    add_code(doc,
             "停车（x=y=z=0）\n"
             "FF 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 FE\n\n"
             "世界系 +X 满速（x=150）\n"
             "FF 00 00 16 43 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 59 FE\n\n"
             "世界系 -X 满速（x=-150）\n"
             "FF 00 00 16 C3 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 D9 FE\n\n"
             "世界系 +Y 满速（y=150）\n"
             "FF 00 00 00 00 00 00 16 43 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 59 FE\n\n"
             "世界系 -Y 满速（y=-150）\n"
             "FF 00 00 00 00 00 00 16 C3 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 D9 FE\n\n"
             "原地左转（z=100）\n"
             "FF 00 00 00 00 00 00 00 00 00 00 C8 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 0A FE\n\n"
             "原地右转（z=-100）\n"
             "FF 00 00 00 00 00 00 00 00 00 00 C8 C2 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 8A FE\n\n"
             "慢速 +X（x=50，第一次试车建议先发这条）\n"
             "FF 00 00 48 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 8A FE")
    add_para(doc, "常用数值的 float 小端编码：0 → 00 00 00 00；50 → 00 00 48 42；100 → 00 00 C8 42；150 → 00 00 16 43；负数把最高字节 +0x80（-150 → 00 00 16 C3）。**改了数值必须重算校验和**，否则底盘整帧丢弃。")

    # ---- 5 注意事项 ----
    add_heading(doc, "5  注意事项")
    add_para(doc, "1. **必须持续发**：建议 50 ms 一帧。底盘 200 ms 收不到新帧会自动回落遥控器摇杆（不会失控，但上位机指令失效）。")
    add_para(doc, "2. **世界系不是车体系**：x/y 是场地固定方向（以上电时车头为 +x），平移时底盘自动保持车头朝向；要转向用 z。")
    p = add_para(doc, "3. **z（Wz）当前会被航向锁接管**：陀螺仪在线时底盘启用航向锁定，转向由底盘内部环控制，")
    r = p.add_run("z 不生效")
    set_run_font(r, size=10.5, bold=True, color=RGBColor(0xC0, 0x00, 0x00))
    r = p.add_run("（底盘只做平移并保持上电朝向）。若需由小电脑直接控转向，由电控改一行配置关闭航向锁，协议本身不变。")
    set_run_font(r, size=10.5)
    add_para(doc, "4. **只发不收也能跑**：回包仅用于自检/状态回传，不依赖回包即可控制底盘。")
    add_para(doc, "5. **急停**：直接发「停车帧」（x=y=z=0）最可靠；error_flag=1 目前只被解析、未接入停车逻辑（如需请告知电控补上）。")
    add_para(doc, "6. 串口助手调试：勾选 HEX 发送、50 ms 定时发送；接收区勾选 HEX 显示才看得到 AA … BB。")
    add_para(doc, "7. 电平为 3.3 V TTL：接 RS232/RS485 设备需外加电平转换。")

    # ---- 6 参考代码 ----
    add_heading(doc, "6  参考代码（Python / pyserial）")
    add_code(doc,
             "import struct, time\n"
             "import serial                      # pip install pyserial\n\n"
             "FRAME_LEN, HEAD, TAIL = 30, 0xFF, 0xFE\n\n\n"
             "def build_cmd(vx=0.0, vy=0.0, wz=0.0, td=0.0, high_err=0.0, front_err=0.0,\n"
             "              route=0, block=0, error=0):\n"
             "    \"\"\"组 30 字节运动指令帧；vx/vy/wz 满量程 ±150。\"\"\"\n"
             "    payload = struct.pack('<6f', vx, vy, wz, td, high_err, front_err)\n"
             "    body = payload + bytes((route & 0xFF, block & 0xFF, error & 0xFF))\n"
             "    return bytes((HEAD,)) + body + bytes((sum(body) & 0xFF, TAIL))\n\n\n"
             "def parse_reply(buf):\n"
             "    \"\"\"4 字节：AA 01 01 BB（初始化）；5 字节：AA lo hi sum BB（回包）。\"\"\"\n"
             "    if len(buf) < 4 or buf[0] != 0xAA or buf[-1] != 0xBB:\n"
             "        return None\n"
             "    if len(buf) == 5:\n"
             "        if ((buf[1] + buf[2]) & 0xFF) != buf[3]:\n"
             "            return None\n"
             "        return ('reply', struct.unpack('<h', bytes((buf[1], buf[2])))[0])\n"
             "    return ('init', None) if len(buf) == 4 else None\n\n\n"
             "def run(port='COM7'):\n"
             "    ser = serial.Serial(port, 115200, timeout=0.02)\n"
             "    buf, t0 = bytearray(), time.time()\n"
             "    while time.time() - t0 < 3.0:          # 慢速前进 3 秒\n"
             "        ser.write(build_cmd(vx=50.0))\n"
             "        time.sleep(0.05)\n"
             "        buf += ser.read(64)\n"
             "        while 0xAA in buf:                  # 按 AA … BB 拆帧\n"
             "            buf = buf[buf.index(0xAA):]\n"
             "            j = buf.find(0xBB)\n"
             "            if j < 0:\n"
             "                break\n"
             "            frame, buf = bytes(buf[:j + 1]), buf[j + 1:]\n"
             "            print(parse_reply(frame))\n"
             "    ser.write(build_cmd(0, 0, 0))           # 停车\n"
             "    ser.close()")

    # ---- 7 修订记录 ----
    add_heading(doc, "7  修订记录")
    add_table(doc,
              ["版本", "日期", "内容"],
              [["v1.0", "2026-11", "首次整理发布：上行 30 字节运动指令帧、底盘上电 4 字节初始化帧、新增下行 5 字节回包（AA … BB，值为已收包数）"]],
              widths=[2.0, 2.4, 11.9], font_size=9.5)

    out_dir = os.path.dirname(OUT)
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    doc.save(OUT)
    return OUT


if __name__ == "__main__":
    path = build()
    print("SAVED", path, os.path.getsize(path))
