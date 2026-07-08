from pathlib import Path

from openpyxl import Workbook
from openpyxl.formatting.rule import FormulaRule
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.worksheet.datavalidation import DataValidation
from openpyxl.worksheet.table import Table, TableStyleInfo


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "热释电传感器实验数据记录.xlsx"

BLUE = "1F4E78"
LIGHT_BLUE = "D9EAF7"
LIGHT_GREEN = "E2F0D9"
LIGHT_RED = "FCE4D6"
LIGHT_YELLOW = "FFF2CC"
WHITE = "FFFFFF"
GRAY = "E7E6E6"
thin = Side(style="thin", color="B7B7B7")


groups = [
    ("实验0", "静止对照", 1, "STILL", 30, 30, 0, 10000),
    ("实验1", "手掌靠近", 1, "APPROACH", 50, 10, 40, 4000),
    ("实验1", "手掌远离", 1, "DEPART", 10, 50, 40, 4000),
    ("实验2", "慢速靠近", 1, "APPROACH", 50, 10, 40, 6000),
    ("实验2", "中速靠近", 1, "APPROACH", 50, 10, 40, 4000),
    ("实验2", "快速靠近", 1, "APPROACH", 50, 10, 40, 2000),
    ("实验3", "距离变化量10cm", 1, "APPROACH", 35, 25, 10, 1000),
    ("实验3", "距离变化量20cm", 1, "APPROACH", 40, 20, 20, 2000),
    ("实验3", "距离变化量40cm", 1, "APPROACH", 50, 10, 40, 4000),
]


def style_title(ws, end_column, title):
    ws.merge_cells(start_row=1, start_column=1, end_row=1, end_column=end_column)
    cell = ws.cell(1, 1, title)
    cell.font = Font(name="微软雅黑", size=16, bold=True, color=WHITE)
    cell.fill = PatternFill("solid", fgColor=BLUE)
    cell.alignment = Alignment(horizontal="center", vertical="center")
    ws.row_dimensions[1].height = 30


def style_header(ws, row, columns):
    for column, label in enumerate(columns, 1):
        cell = ws.cell(row, column, label)
        cell.font = Font(name="微软雅黑", bold=True, color=WHITE)
        cell.fill = PatternFill("solid", fgColor=BLUE)
        cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        cell.border = Border(left=thin, right=thin, top=thin, bottom=thin)
    ws.row_dimensions[row].height = 34


def add_data_sheet(wb):
    ws = wb.active
    ws.title = "逐轮记录"
    headers = [
        "记录ID", "实验类别", "实验名称", "轮次", "记录段", "方向",
        "起始距离/cm", "结束距离/cm", "变化量/cm", "目标时间/ms",
        "实际时间/ms", "时间偏差", "是否触发", "首次触发延迟/ms",
        "触发次数", "累计触发时间/ms", "恢复IDLE时间/ms", "A2最小值",
        "A2最大值", "A2平均值", "采样数", "程序判定有效",
        "人工保留", "无效原因/备注", "原始数据编号", "开始前稳定确认方式",
    ]
    style_title(ws, len(headers), "热释电传感器对距离变化的响应实验——逐轮记录")
    ws.merge_cells(start_row=2, start_column=1, end_row=2, end_column=len(headers))
    ws.cell(2, 1, "黄色单元格由实验结果填写；每轮先输入 s，再保存终端原始数据，最后才输入 r。")
    ws.cell(2, 1).fill = PatternFill("solid", fgColor=LIGHT_YELLOW)
    ws.cell(2, 1).alignment = Alignment(horizontal="left", vertical="center")
    style_header(ws, 3, headers)

    row = 4
    for group_index, group in enumerate(groups, 1):
        category, name, segment, direction, start, end, delta, target = group
        for trial in range(1, 4):
            record_id = f"G{group_index:02d}-R{trial}-S{segment}"
            fixed_values = [
                record_id, category, name, trial, segment, direction,
                start, end, delta, target,
            ]
            for column, value in enumerate(fixed_values, 1):
                ws.cell(row, column, value)
            ws.cell(row, 12, f'=IF(K{row}="","",ABS(K{row}-J{row})/J{row})')
            ws.cell(row, 26, "示波器人工确认")
            for column in range(11, 26):
                ws.cell(row, column).fill = PatternFill("solid", fgColor=LIGHT_YELLOW)
            ws.cell(row, 12).fill = PatternFill("solid", fgColor=GRAY)
            for column in range(1, 27):
                cell = ws.cell(row, column)
                cell.font = Font(name="微软雅黑", size=10)
                cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
                cell.border = Border(left=thin, right=thin, top=thin, bottom=thin)
            ws.cell(row, 24).alignment = Alignment(horizontal="left", vertical="center", wrap_text=True)
            row += 1

    last_row = row - 1
    table = Table(displayName="TrialData", ref=f"A3:Z{last_row}")
    table.tableStyleInfo = TableStyleInfo(
        name="TableStyleMedium2", showFirstColumn=False,
        showLastColumn=False, showRowStripes=True, showColumnStripes=False,
    )
    ws.add_table(table)
    ws.freeze_panes = "A4"
    ws.auto_filter.ref = f"A3:Z{last_row}"

    yes_no = DataValidation(type="list", formula1='"是,否"', allow_blank=True)
    keep_drop = DataValidation(type="list", formula1='"是,否"', allow_blank=True)
    ws.add_data_validation(yes_no)
    ws.add_data_validation(keep_drop)
    yes_no.add(f"M4:M{last_row}")
    yes_no.add(f"V4:V{last_row}")
    keep_drop.add(f"W4:W{last_row}")

    ws.conditional_formatting.add(
        f"L4:L{last_row}",
        FormulaRule(
            formula=['AND($L4<>"",$C4<>"距离变化量10cm",$L4>IF($C4="距离变化量20cm",0.5,0.3))'],
            fill=PatternFill("solid", fgColor=LIGHT_RED),
        ),
    )
    for column in ("M", "V", "W"):
        ws.conditional_formatting.add(
            f"{column}4:{column}{last_row}",
            FormulaRule(formula=[f'{column}4="否"'], fill=PatternFill("solid", fgColor=LIGHT_RED)),
        )
        ws.conditional_formatting.add(
            f"{column}4:{column}{last_row}",
            FormulaRule(formula=[f'{column}4="是"'], fill=PatternFill("solid", fgColor=LIGHT_GREEN)),
        )

    widths = {
        "A": 14, "B": 10, "C": 20, "D": 7, "E": 8, "F": 12,
        "G": 13, "H": 13, "I": 11, "J": 14, "K": 14, "L": 11,
        "M": 11, "N": 17, "O": 10, "P": 18, "Q": 18, "R": 11,
        "S": 11, "T": 11, "U": 9, "V": 14, "W": 11, "X": 30, "Y": 16, "Z": 22,
    }
    for column, width in widths.items():
        ws.column_dimensions[column].width = width
    for cell in ws["L"][3:]:
        cell.number_format = "0.0%"
    for column in ("K", "N", "P", "Q"):
        for cell in ws[column][3:]:
            cell.number_format = "0"
    for column in ("R", "S", "T"):
        for cell in ws[column][3:]:
            cell.number_format = "0.0"
    return last_row


def add_summary_sheet(wb, data_last_row):
    ws = wb.create_sheet("自动汇总")
    headers = [
        "实验类别", "实验名称", "记录段", "计划轮数", "已录入轮数",
        "有效轮数", "有效触发轮数", "有效触发率", "平均实际时间/ms",
        "平均首次延迟/ms", "平均触发次数", "平均累计触发/ms",
        "平均恢复IDLE/ms", "平均A2最小值", "平均A2最大值", "平均A2平均值",
    ]
    style_title(ws, len(headers), "实验结果自动汇总（仅统计程序有效且未被人工剔除的记录）")
    style_header(ws, 3, headers)

    for index, group in enumerate(groups, 4):
        category, name, segment, *_ = group
        ws.cell(index, 1, category)
        ws.cell(index, 2, name)
        ws.cell(index, 3, segment)
        ws.cell(index, 4, 3)
        criteria = (
            f"'逐轮记录'!$C$4:$C${data_last_row},$B{index},"
            f"'逐轮记录'!$E$4:$E${data_last_row},$C{index}"
        )
        valid_criteria = criteria + f",'逐轮记录'!$V$4:$V${data_last_row},\"是\",'逐轮记录'!$W$4:$W${data_last_row},\"<>否\""
        ws.cell(index, 5, f'=COUNTIFS({criteria},\'逐轮记录\'!$K$4:$K${data_last_row},\"<>\")')
        ws.cell(index, 6, f'=COUNTIFS({valid_criteria})')
        ws.cell(index, 7, f'=COUNTIFS({valid_criteria},\'逐轮记录\'!$M$4:$M${data_last_row},\"是\")')
        ws.cell(index, 8, f'=IF(F{index}=0,\"\",G{index}/F{index})')

        averages = [
            (9, "K", False), (10, "N", True), (11, "O", False),
            (12, "P", False), (13, "Q", False), (14, "R", False),
            (15, "S", False), (16, "T", False),
        ]
        for target_col, source_col, triggered_only in averages:
            extra = f",'逐轮记录'!$M$4:$M${data_last_row},\"是\"" if triggered_only else ""
            formula = (
                f'=IFERROR(AVERAGEIFS(\'逐轮记录\'!${source_col}$4:${source_col}${data_last_row},'
                f"{valid_criteria}{extra}),\"\")"
            )
            ws.cell(index, target_col, formula)

        for column in range(1, len(headers) + 1):
            cell = ws.cell(index, column)
            cell.font = Font(name="微软雅黑", size=10)
            cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
            cell.border = Border(left=thin, right=thin, top=thin, bottom=thin)

    last_row = 3 + len(groups)
    table = Table(displayName="SummaryData", ref=f"A3:P{last_row}")
    table.tableStyleInfo = TableStyleInfo(name="TableStyleMedium2", showRowStripes=True)
    ws.add_table(table)
    ws.freeze_panes = "A4"
    ws.column_dimensions["A"].width = 11
    ws.column_dimensions["B"].width = 22
    for column in range(3, 17):
        ws.column_dimensions[chr(64 + column)].width = 16
    for cell in ws["H"][3:]:
        cell.number_format = "0.0%"
    for column in ("I", "J", "K", "L", "M", "N", "O", "P"):
        for cell in ws[column][3:]:
            cell.number_format = "0.0"


def add_raw_sheet(wb):
    ws = wb.create_sheet("原始数据")
    headers = ["原始数据编号", "接收/记录时间", "实验名称", "轮次", "对应记录ID", "终端原始输出"]
    style_title(ws, len(headers), "终端原始数据存档")
    ws.merge_cells("A2:F2")
    ws["A2"] = "每次将 s 输出原样保存一份，并填写对应记录ID。"
    ws["A2"].fill = PatternFill("solid", fgColor=LIGHT_YELLOW)
    style_header(ws, 3, headers)
    for row in range(4, 104):
        for column in range(1, 7):
            cell = ws.cell(row, column)
            cell.border = Border(left=thin, right=thin, top=thin, bottom=thin)
            cell.alignment = Alignment(vertical="top", wrap_text=True)
        ws.row_dimensions[row].height = 45
    ws.freeze_panes = "A4"
    ws.auto_filter.ref = "A3:F103"
    widths = [16, 20, 24, 8, 24, 80]
    for index, width in enumerate(widths, 1):
        ws.column_dimensions[chr(64 + index)].width = width


def add_instructions_sheet(wb):
    ws = wb.create_sheet("填写说明")
    style_title(ws, 4, "工作簿填写说明")
    instructions = [
        ("1", "每轮采集", "按串口流程完成 g→e 和停止观察，然后输入 s。"),
        ("2", "保存原文", "把 s 输出完整复制到“原始数据”表；不要只截取其中一部分。"),
        ("3", "填写逐轮记录", "将实际时间、触发结果、延迟、次数、累计时间、恢复时间、A2统计和有效性写入对应记录ID。"),
        ("4", "输入 r 前", "确认原始输出已经保存；r 会清除 Arduino 当前轮记录。"),
        ("5", "人工判定", "若人员动作偏离轨迹、身体靠近或环境受干扰，将“人工保留”填为“否”，并写明原因。"),
        ("6", "自动汇总", "汇总表只统计“程序判定有效=是”且“人工保留≠否”的记录。首次延迟平均值仅统计成功触发的记录。"),
        ("7", "解释边界", "A2 ADC值只描述红外响应，不能换算成实际距离，也不能用其大小判断手掌远近。"),
        ("8", "稳定确认", "旧数据标记为“程序IDLE 3秒”；新流程输入g前由示波器人工确认波形稳定。"),
        ("9", "时间误差", "实验3的10cm项目不限制；实验3的20cm项目允许±50%；其他项目允许±30%。"),
        ("10", "交给Codex", "发送实验名称、轮次及终端原始输出；Codex可据此写入工作簿。"),
    ]
    style_header(ws, 3, ["序号", "主题", "说明", "备注"])
    for row, item in enumerate(instructions, 4):
        ws.cell(row, 1, item[0])
        ws.cell(row, 2, item[1])
        ws.cell(row, 3, item[2])
        for column in range(1, 5):
            cell = ws.cell(row, column)
            cell.font = Font(name="微软雅黑", size=11)
            cell.alignment = Alignment(vertical="center", wrap_text=True)
            cell.border = Border(left=thin, right=thin, top=thin, bottom=thin)
        ws.row_dimensions[row].height = 42
    ws.column_dimensions["A"].width = 8
    ws.column_dimensions["B"].width = 18
    ws.column_dimensions["C"].width = 90
    ws.column_dimensions["D"].width = 20
    ws.freeze_panes = "A4"


def main():
    wb = Workbook()
    wb.calculation.fullCalcOnLoad = True
    wb.calculation.forceFullCalc = True
    data_last_row = add_data_sheet(wb)
    add_summary_sheet(wb, data_last_row)
    add_raw_sheet(wb)
    add_instructions_sheet(wb)
    wb.properties.title = "热释电传感器实验数据记录"
    wb.properties.subject = "Arduino UNO A2 热释电传感器距离变化响应实验"
    wb.properties.creator = "Codex"
    wb.save(OUTPUT)
    print(OUTPUT)


if __name__ == "__main__":
    main()
