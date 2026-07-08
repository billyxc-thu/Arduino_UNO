import argparse
import os
import re
from collections import defaultdict
from datetime import datetime, timedelta
from pathlib import Path

from openpyxl import load_workbook

from record_experiment_result import match_number, match_text, split_records


ROOT = Path(__file__).resolve().parents[1]
WORKBOOK = ROOT / "热释电传感器实验数据记录.xlsx"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path, help="包含全部实验结果的UTF-8文本")
    args = parser.parse_args()
    raw_text = args.input.read_text(encoding="utf-8").strip()
    blocks = split_records(raw_text)

    wb = load_workbook(WORKBOOK)
    data = wb["逐轮记录"]
    raw = wb["原始数据"]

    # 覆盖模式：只清除结果列，保留预设实验信息、公式、样式和汇总结构。
    for row in range(4, data.max_row + 1):
        data.cell(row, 11, None)
        data.cell(row, 12, f'=IF(K{row}="","",ABS(K{row}-J{row})/J{row})')
        for column in range(13, 26):
            data.cell(row, column, None)
        data.cell(row, 26, "示波器人工确认")

    for row in range(4, raw.max_row + 1):
        for column in range(1, 7):
            raw.cell(row, column, None)
        raw.row_dimensions[row].height = 45

    occurrences = defaultdict(int)
    imported = []
    base_time = datetime.now()
    for index, (segment, block) in enumerate(blocks, 1):
        name = match_text(block, "实验名称")
        if not name:
            raise ValueError(f"第{index}条记录缺少实验名称。")
        key = (name, segment)
        occurrences[key] += 1
        trial = occurrences[key]
        if trial > 3:
            raise ValueError(f"{name} 记录段{segment}超过3轮。")

        target_row = None
        for row in range(4, data.max_row + 1):
            if (data.cell(row, 3).value == name and
                    data.cell(row, 4).value == trial and
                    data.cell(row, 5).value == segment):
                target_row = row
                break
        if target_row is None:
            raise ValueError(f"数据表中找不到：{name}，第{trial}轮，记录段{segment}。")

        raw_id = f"RAW-{index:03d}"
        confirmation = match_text(block, "开始前稳定确认") or "程序IDLE 3秒"
        data.cell(target_row, 11, match_number(block, "实际移动时间"))
        data.cell(target_row, 13, match_text(block, "是否成功触发"))
        data.cell(target_row, 14, match_number(block, "首次触发延迟"))
        data.cell(target_row, 15, match_number(block, "触发次数"))
        data.cell(target_row, 16, match_number(block, "累计触发时间(g至e)"))
        data.cell(target_row, 17, match_number(block, "停止后恢复IDLE时间"))
        data.cell(target_row, 18, match_number(block, "A2最小值"))
        data.cell(target_row, 19, match_number(block, "A2最大值"))
        data.cell(target_row, 20, match_number(block, "A2平均值"))
        data.cell(target_row, 21, match_number(block, "采样数"))
        data.cell(target_row, 22, match_text(block, "本段数据是否有效"))
        reasons = re.findall(r"^无效原因[：:]\s*(.+?)\s*$", block, re.MULTILINE)
        data.cell(target_row, 24, "；".join(reasons) if reasons else None)
        data.cell(target_row, 25, raw_id)
        data.cell(target_row, 26, confirmation)

        raw_row = 3 + index
        raw.cell(raw_row, 1, raw_id)
        raw.cell(raw_row, 2, base_time + timedelta(seconds=index - 1))
        raw.cell(raw_row, 2).number_format = "yyyy-mm-dd hh:mm:ss"
        raw.cell(raw_row, 3, name)
        raw.cell(raw_row, 4, trial)
        raw.cell(raw_row, 5, data.cell(target_row, 1).value)
        raw.cell(raw_row, 6, block.strip())
        raw.row_dimensions[raw_row].height = 180
        imported.append((raw_id, data.cell(target_row, 1).value, name, trial, confirmation))

    wb.calculation.fullCalcOnLoad = True
    wb.calculation.forceFullCalc = True
    temp = WORKBOOK.with_name(WORKBOOK.stem + ".tmp.xlsx")
    wb.save(temp)
    os.replace(temp, WORKBOOK)

    check = load_workbook(WORKBOOK, data_only=False)
    check_data = check["逐轮记录"]
    check_raw = check["原始数据"]
    filled = [row for row in range(4, check_data.max_row + 1) if check_data.cell(row, 11).value not in (None, "")]
    raw_ids = [check_raw.cell(row, 1).value for row in range(4, check_raw.max_row + 1) if check_raw.cell(row, 1).value]
    assert len(filled) == len(blocks)
    assert raw_ids == [f"RAW-{index:03d}" for index in range(1, len(blocks) + 1)]
    print(f"IMPORTED={len(imported)}")
    for item in imported:
        print(" | ".join(str(value) for value in item))
    print("OVERWRITE_IMPORT=OK")


if __name__ == "__main__":
    main()
