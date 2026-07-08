import argparse
import os
import re
from datetime import datetime
from pathlib import Path

from openpyxl import load_workbook


ROOT = Path(__file__).resolve().parents[1]
WORKBOOK = ROOT / "热释电传感器实验数据记录.xlsx"


def match_text(text, label):
    match = re.search(rf"^{re.escape(label)}[：:]\s*(.+?)\s*$", text, re.MULTILINE)
    return match.group(1).strip() if match else None


def match_number(text, label):
    value = match_text(text, label)
    if value is None:
        return None
    match = re.search(r"-?\d+(?:\.\d+)?", value)
    return float(match.group()) if match else None


def split_records(raw_text):
    pattern = re.compile(r"^-+\s*记录段\s+(\d+)\s*-+\s*$", re.MULTILINE)
    matches = list(pattern.finditer(raw_text))
    records = []
    for index, match in enumerate(matches):
        end = matches[index + 1].start() if index + 1 < len(matches) else len(raw_text)
        records.append((int(match.group(1)), raw_text[match.start():end].strip()))
    if not records:
        raise ValueError("没有找到“记录段 N”标题。")
    return records


def next_raw_id(ws):
    largest = 0
    for row in range(4, ws.max_row + 1):
        value = ws.cell(row, 1).value
        if isinstance(value, str):
            match = re.fullmatch(r"RAW-(\d+)", value)
            if match:
                largest = max(largest, int(match.group(1)))
    return f"RAW-{largest + 1:03d}"


def first_empty_raw_row(ws):
    row = 4
    while ws.cell(row, 1).value:
        row += 1
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path, help="UTF-8终端原始数据文件")
    args = parser.parse_args()
    raw_text = args.input.read_text(encoding="utf-8").strip()
    blocks = split_records(raw_text)

    wb = load_workbook(WORKBOOK)
    data_ws = wb["逐轮记录"]
    raw_ws = wb["原始数据"]

    first_name = match_text(blocks[0][1], "实验名称")
    if not first_name:
        raise ValueError("没有找到实验名称。")

    # 选择该实验所有记录段均尚未填写的最早轮次。
    segment_numbers = [segment for segment, _ in blocks]
    candidate_trials = []
    for trial in range(1, 4):
        rows = []
        for segment in segment_numbers:
            row_found = None
            for row in range(4, data_ws.max_row + 1):
                if (data_ws.cell(row, 3).value == first_name and
                        data_ws.cell(row, 4).value == trial and
                        data_ws.cell(row, 5).value == segment and
                        data_ws.cell(row, 11).value in (None, "")):
                    row_found = row
                    break
            if row_found is not None:
                rows.append(row_found)
        if len(rows) == len(segment_numbers):
            candidate_trials.append((trial, rows))
    if not candidate_trials:
        raise ValueError(f"{first_name} 没有可填写的空白轮次。")

    trial, target_rows = candidate_trials[0]
    raw_id = next_raw_id(raw_ws)
    record_ids = []

    for (segment, block), row in zip(blocks, target_rows):
        experiment_name = match_text(block, "实验名称")
        if experiment_name != first_name:
            raise ValueError("同一份原始数据中出现了不同实验名称。")

        data_ws.cell(row, 11, match_number(block, "实际移动时间"))
        triggered = match_text(block, "是否成功触发")
        data_ws.cell(row, 13, triggered)
        data_ws.cell(row, 14, match_number(block, "首次触发延迟"))
        data_ws.cell(row, 15, match_number(block, "触发次数"))
        data_ws.cell(row, 16, match_number(block, "累计触发时间(g至e)"))
        data_ws.cell(row, 17, match_number(block, "停止后恢复IDLE时间"))
        data_ws.cell(row, 18, match_number(block, "A2最小值"))
        data_ws.cell(row, 19, match_number(block, "A2最大值"))
        data_ws.cell(row, 20, match_number(block, "A2平均值"))
        data_ws.cell(row, 21, match_number(block, "采样数"))
        data_ws.cell(row, 22, match_text(block, "本段数据是否有效"))
        invalid_reasons = re.findall(r"^无效原因[：:]\s*(.+?)\s*$", block, re.MULTILINE)
        if invalid_reasons:
            data_ws.cell(row, 24, "；".join(invalid_reasons))
        data_ws.cell(row, 25, raw_id)
        data_ws.cell(row, 26, "示波器人工确认")
        record_ids.append(str(data_ws.cell(row, 1).value))

    raw_row = first_empty_raw_row(raw_ws)
    raw_ws.cell(raw_row, 1, raw_id)
    raw_ws.cell(raw_row, 2, datetime.now())
    raw_ws.cell(raw_row, 2).number_format = "yyyy-mm-dd hh:mm:ss"
    raw_ws.cell(raw_row, 3, first_name)
    raw_ws.cell(raw_row, 4, trial)
    raw_ws.cell(raw_row, 5, ", ".join(record_ids))
    raw_ws.cell(raw_row, 6, raw_text)
    raw_ws.row_dimensions[raw_row].height = 180

    wb.calculation.fullCalcOnLoad = True
    wb.calculation.forceFullCalc = True
    temp_path = WORKBOOK.with_name(WORKBOOK.stem + ".tmp.xlsx")
    wb.save(temp_path)
    os.replace(temp_path, WORKBOOK)
    print(f"RAW_ID={raw_id}")
    print(f"EXPERIMENT={first_name}")
    print(f"TRIAL={trial}")
    print(f"RECORD_IDS={','.join(record_ids)}")


if __name__ == "__main__":
    main()
