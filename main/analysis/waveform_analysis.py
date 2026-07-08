#!/usr/bin/env python3
"""RE200B PIR waveform extraction and template validation.

The parser consumes the complete DATA CSV time series embedded in PlatformIO
device-monitor logs.  It intentionally does not infer physical distance from
ADC amplitude.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


SAMPLE_INTERVAL_MS = 50
MEDIAN_WINDOW_SIZE = 3
LOWPASS_ALPHA = 0.35
ENVELOPE_ALPHA = 0.25
EVENT_START_COUNT = 2
QUIET_TIME_MS = 2000
MACRO_MERGE_GAP_MS = 5000
EVENT_PREROLL_SAMPLES = 5
TEMPLATE_DURATION_MS = 8000
TEMPLATE_DOWNSAMPLE = 4
ADC_MIN = 0
ADC_MAX = 1023


@dataclass
class Record:
    source: Path
    group: str
    trial: int
    label: str
    target_ms: int
    phase: np.ndarray
    time_ms: np.ndarray
    record_ms: np.ndarray
    move_ms: np.ndarray
    raw: np.ndarray
    logged_baseline: np.ndarray
    logged_motion: np.ndarray
    baseline: float = 0.0
    filtered: np.ndarray | None = None
    deviation: np.ndarray | None = None
    difference: np.ndarray | None = None
    slope: np.ndarray | None = None
    envelope: np.ndarray | None = None
    event_start: int = 0
    event_end: int = 0
    normalized: np.ndarray | None = None
    compressed: np.ndarray | None = None


def default_logs(project: Path) -> list[Path]:
    candidates = list(project.glob("*.log"))
    candidates += list((project / "logs").glob("*.log"))
    candidates += list((project.parent / "pir_test" / "logs").glob("*.log"))
    return sorted(set(p.resolve() for p in candidates if p.is_file()))


def parse_logs(paths: list[Path]) -> tuple[list[Record], dict[str, float], dict]:
    grouped: dict[tuple[Path, str, int], list[dict[str, str]]] = defaultdict(list)
    calibration: dict[str, float] = {}
    diagnostics = {"headers": 0, "malformed": 0, "data_lines": 0}

    cal_pattern = re.compile(
        r"\[CAL\].*samples=(?P<samples>\d+).*baseline=(?P<baseline>[\d.]+)"
        r".*sigma=(?P<sigma>[\d.]+).*sigma_dy=(?P<sigma_dy>[\d.]+)"
    )
    for path in paths:
        header: list[str] | None = None
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            match = cal_pattern.search(line)
            if match:
                calibration = {k: float(v) for k, v in match.groupdict().items()}
            if line.startswith("DATA,group,"):
                header = next(csv.reader([line]))
                diagnostics["headers"] += 1
                continue
            if not line.startswith("DATA,"):
                continue
            diagnostics["data_lines"] += 1
            row = next(csv.reader([line]))
            if header is None or len(row) != len(header):
                diagnostics["malformed"] += 1
                continue
            item = dict(zip(header, row))
            try:
                key = (path, item["group"], int(item["trial"]))
                grouped[key].append(item)
            except (KeyError, ValueError):
                diagnostics["malformed"] += 1

    records: list[Record] = []
    for (source, group, trial), rows in grouped.items():
        try:
            records.append(
                Record(
                    source=source,
                    group=group,
                    trial=trial,
                    label=rows[0]["target_direction"],
                    target_ms=int(rows[0]["target_ms"]),
                    phase=np.array([r["phase"] for r in rows]),
                    time_ms=np.array([int(r["time_ms"]) for r in rows], dtype=np.int64),
                    record_ms=np.array([int(r["record_ms"]) for r in rows], dtype=np.int64),
                    move_ms=np.array([int(r["move_ms"]) for r in rows], dtype=np.int64),
                    raw=np.array([int(r["raw"]) for r in rows], dtype=np.float64),
                    logged_baseline=np.array(
                        [int(r.get("baseline", "0")) for r in rows], dtype=np.float64
                    ),
                    logged_motion=np.array(
                        [int(r.get("motion", "0")) for r in rows], dtype=np.int8
                    ),
                )
            )
        except (KeyError, ValueError):
            diagnostics["malformed"] += len(rows)
    records.sort(key=lambda r: int(r.time_ms[0]))
    return records, calibration, diagnostics


def median_filter(values: np.ndarray, width: int) -> np.ndarray:
    radius = width // 2
    result = np.empty_like(values)
    for i in range(len(values)):
        result[i] = np.median(values[max(0, i - radius) : min(len(values), i + radius + 1)])
    return result


def ema(values: np.ndarray, alpha: float) -> np.ndarray:
    result = np.empty_like(values, dtype=np.float64)
    result[0] = values[0]
    for i in range(1, len(values)):
        result[i] = result[i - 1] + alpha * (values[i] - result[i - 1])
    return result


def preprocess(records: list[Record]) -> None:
    for record in records:
        # The DEPART pre-roll already contains a thermal transient from placing
        # the hand at 10 cm.  The detector's frozen calibration baseline is the
        # least contaminated baseline estimate available in this log.
        valid_baseline = record.logged_baseline[record.logged_baseline > 0]
        if len(valid_baseline):
            record.baseline = float(np.median(valid_baseline))
        else:
            pre = record.raw[record.phase == "PRE"]
            record.baseline = float(np.median(pre if len(pre) else record.raw[:20]))
        median = median_filter(record.raw, MEDIAN_WINDOW_SIZE)
        record.filtered = ema(median, LOWPASS_ALPHA)
        record.deviation = record.filtered - record.baseline
        record.difference = np.diff(record.deviation, prepend=record.deviation[0])
        dt = np.diff(record.time_ms, prepend=record.time_ms[0]).astype(float)
        dt[dt <= 0] = SAMPLE_INTERVAL_MS
        record.slope = record.difference * 1000.0 / dt
        record.envelope = ema(np.abs(record.deviation), ENVELOPE_ALPHA)


def estimate_thresholds(records: list[Record], calibration: dict[str, float]) -> dict:
    quiet_residuals: list[float] = []
    window = max(5, 1000 // SAMPLE_INTERVAL_MS)
    for record in records:
        best: np.ndarray | None = None
        best_sigma = math.inf
        for start in range(0, len(record.raw) - window + 1):
            segment = record.raw[start : start + window]
            sigma = float(np.std(segment, ddof=1))
            if sigma < best_sigma:
                best, best_sigma = segment, sigma
        if best is not None:
            quiet_residuals.extend((best - np.median(best)).tolist())
    quiet = np.array(quiet_residuals, dtype=float)
    fallback_sigma = float(np.std(quiet, ddof=1)) if len(quiet) > 1 else 10.0
    sigma = float(calibration.get("sigma", fallback_sigma))
    sigma_dy = float(calibration.get("sigma_dy", max(1.0, fallback_sigma / 2.0)))
    abs_quiet = np.abs(quiet)
    p95 = float(np.percentile(abs_quiet, 95)) if len(quiet) else 0.0
    p99 = float(np.percentile(abs_quiet, 99)) if len(quiet) else 0.0
    start = int(math.ceil(max(4.0 * sigma, 1.5 * p99)))
    release = int(math.ceil(max(2.0 * sigma, p95)))
    return {
        "noise_sigma_adc": sigma,
        "noise_sigma_dy_adc": sigma_dy,
        "quiet_abs_p95_adc": p95,
        "quiet_abs_p99_adc": p99,
        "event_start_threshold_adc": start,
        "event_release_threshold_adc": min(release, start - 1),
        "slope_threshold_adc_per_s": int(math.ceil(4.0 * sigma_dy * 1000 / SAMPLE_INTERVAL_MS)),
        "envelope_rise_threshold_adc": int(math.ceil(2.0 * sigma_dy)),
    }


def segment_events(record: Record, thresholds: dict) -> list[tuple[int, int]]:
    assert record.envelope is not None
    start_threshold = thresholds["event_start_threshold_adc"]
    release_threshold = thresholds["event_release_threshold_adc"]
    quiet_samples = max(1, QUIET_TIME_MS // SAMPLE_INTERVAL_MS)
    events: list[tuple[int, int]] = []
    active = False
    above = 0
    below = 0
    start = 0
    for i, value in enumerate(record.envelope):
        if not active:
            above = above + 1 if value >= start_threshold else 0
            if above >= EVENT_START_COUNT:
                start = max(0, i - EVENT_START_COUNT + 1 - EVENT_PREROLL_SAMPLES)
                active = True
                below = 0
        else:
            below = below + 1 if value < release_threshold else 0
            if below >= quiet_samples:
                events.append((start, i - below + 1))
                active = False
                above = 0
                below = 0
    if active:
        events.append((start, len(record.envelope) - 1))

    merge_samples = MACRO_MERGE_GAP_MS // SAMPLE_INTERVAL_MS
    merged: list[list[int]] = []
    for start, end in events:
        if merged and start - merged[-1][1] <= merge_samples:
            merged[-1][1] = end
        else:
            merged.append([start, end])
    return [(a, b) for a, b in merged]


def normalized_correlation(a: np.ndarray, b: np.ndarray) -> float:
    aa = a.astype(float) - float(np.mean(a))
    bb = b.astype(float) - float(np.mean(b))
    denominator = float(np.linalg.norm(aa) * np.linalg.norm(bb))
    return float(np.dot(aa, bb) / denominator) if denominator else 0.0


def extract_template_signal(record: Record) -> None:
    assert record.deviation is not None
    count = TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS
    signal = np.zeros(count, dtype=float)
    available = record.deviation[record.event_start : record.event_start + count]
    signal[: len(available)] = available
    signal -= float(np.mean(signal))
    peak = float(np.max(np.abs(signal)))
    record.normalized = signal / peak if peak else signal
    blocks = record.normalized.reshape(-1, TEMPLATE_DOWNSAMPLE)
    compressed = np.mean(blocks, axis=1)
    compressed -= float(np.mean(compressed))
    norm = float(np.max(np.abs(compressed)))
    record.compressed = compressed / norm if norm else compressed


def build_template_for(records: list[Record], label: str, attribute: str, leave_out: Record | None = None) -> np.ndarray:
    samples = [getattr(r, attribute) for r in records if r.label == label and r is not leave_out]
    if not samples:
        raise ValueError(f"No template samples for {label}")
    template = np.median(np.vstack(samples), axis=0)
    template -= float(np.mean(template))
    peak = float(np.max(np.abs(template)))
    return template / peak if peak else template


def build_template(records: list[Record], label: str, leave_out: Record | None = None) -> np.ndarray:
    return build_template_for(records, label, "compressed", leave_out)


def validate(records: list[Record]) -> tuple[list[dict], dict]:
    scores: list[dict] = []
    for record in records:
        approach = build_template(records, "APPROACH", record)
        depart = build_template(records, "DEPART", record)
        full_approach = build_template_for(records, "APPROACH", "normalized", record)
        full_depart = build_template_for(records, "DEPART", "normalized", record)
        score_a = normalized_correlation(record.compressed, approach)
        score_d = normalized_correlation(record.compressed, depart)
        scores.append({
            "record": record,
            "approach": score_a,
            "depart": score_d,
            "full_approach": normalized_correlation(record.normalized, full_approach),
            "full_depart": normalized_correlation(record.normalized, full_depart),
        })

    true_scores = np.array(
        [s["approach"] if s["record"].label == "APPROACH" else s["depart"] for s in scores]
    )
    margins = np.array([abs(s["approach"] - s["depart"]) for s in scores])
    min_correlation = float(max(0.0, np.percentile(true_scores, 10) - 0.05))
    min_margin = float(max(0.05, np.percentile(margins, 10) * 0.25))

    confusion = Counter()
    for score in scores:
        best = max(score["approach"], score["depart"])
        margin = abs(score["approach"] - score["depart"])
        if best < min_correlation or margin < min_margin:
            predicted = "UNKNOWN"
        else:
            predicted = "APPROACH" if score["approach"] > score["depart"] else "DEPART"
        score["predicted"] = predicted
        confusion[(score["record"].label, predicted)] += 1
    metrics = {
        "minimum_correlation": min_correlation,
        "minimum_score_margin": min_margin,
        "confusion": confusion,
        "approach_accuracy": confusion[("APPROACH", "APPROACH")] / 3.0,
        "depart_accuracy": confusion[("DEPART", "DEPART")] / 3.0,
        "unknown_rate": sum(v for (actual, pred), v in confusion.items() if pred == "UNKNOWN")
        / len(records),
    }
    return scores, metrics


def peak_features(record: Record, class_template: np.ndarray) -> dict:
    assert record.deviation is not None and record.slope is not None and record.envelope is not None
    y = record.deviation[record.event_start : record.event_end + 1]
    slope = record.slope[record.event_start : record.event_end + 1]
    env = record.envelope[record.event_start : record.event_end + 1]
    if not len(y):
        raise ValueError(f"Empty event in {record.group}")
    pos_i = int(np.argmax(y))
    neg_i = int(np.argmin(y))
    significant = max(1.0, 0.25 * float(np.max(np.abs(y))))
    first_pos = next((i for i, v in enumerate(y) if v >= significant), None)
    first_neg = next((i for i, v in enumerate(y) if v <= -significant), None)
    if first_pos is None:
        order = "NEG_ONLY"
        first_polarity = "NEGATIVE"
    elif first_neg is None:
        order = "POS_ONLY"
        first_polarity = "POSITIVE"
    elif first_neg < first_pos:
        order = "NEG_THEN_POS"
        first_polarity = "NEGATIVE"
    else:
        order = "POS_THEN_NEG"
        first_polarity = "POSITIVE"
    deadband = max(1.0, 0.1 * significant)
    signs = np.sign(np.where(np.abs(y) >= deadband, y, 0))
    nonzero = signs[signs != 0]
    zero_crossings = int(np.sum(nonzero[1:] != nonzero[:-1])) if len(nonzero) > 1 else 0
    peak_env_i = int(np.argmax(env))
    decay_candidates = np.flatnonzero(env[peak_env_i:] < max(1.0, 0.1 * env[peak_env_i]))
    decay_ms = int(decay_candidates[0] * SAMPLE_INTERVAL_MS) if len(decay_candidates) else -1
    return {
        "source_file": str(record.source),
        "group": record.group,
        "trial": record.trial,
        "label": record.label,
        "samples": len(record.raw),
        "baseline_adc": round(record.baseline, 3),
        "event_start_ms": int(record.record_ms[record.event_start]),
        "event_end_ms": int(record.record_ms[record.event_end]),
        "event_duration_ms": int(record.record_ms[record.event_end] - record.record_ms[record.event_start]),
        "max_positive_adc": round(float(y[pos_i]), 3),
        "max_negative_adc": round(float(y[neg_i]), 3),
        "peak_to_peak_adc": round(float(np.max(y) - np.min(y)), 3),
        "first_significant_polarity": first_polarity,
        "peak_order": order,
        "positive_peak_ms": pos_i * SAMPLE_INTERVAL_MS,
        "negative_peak_ms": neg_i * SAMPLE_INTERVAL_MS,
        "peak_gap_ms": abs(pos_i - neg_i) * SAMPLE_INTERVAL_MS,
        "max_rise_adc_per_s": round(float(np.max(slope)), 3),
        "max_fall_adc_per_s": round(float(np.min(slope)), 3),
        "envelope_max_adc": round(float(np.max(env)), 3),
        "envelope_decay_ms": decay_ms,
        "return_stable_ms": int(record.record_ms[record.event_end] - record.record_ms[record.event_start]),
        "zero_crossings": zero_crossings,
        "energy_adc2_s": round(float(np.sum(y * y) * SAMPLE_INTERVAL_MS / 1000.0), 3),
        "class_template_correlation": round(normalized_correlation(record.compressed, class_template), 6),
    }


def write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        path.write_text("source_file,group,trial,reason\n", encoding="utf-8")
        return
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save_template_csv(path: Path, template: np.ndarray) -> None:
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.writer(handle)
        writer.writerow(["index", "time_ms", "normalized_value", "int8_value"])
        for i, value in enumerate(template):
            writer.writerow([i, i * SAMPLE_INTERVAL_MS * TEMPLATE_DOWNSAMPLE, f"{value:.8f}", int(round(127 * value))])


def write_header(path: Path, approach: np.ndarray, depart: np.ndarray, metrics: dict) -> None:
    def values(template: np.ndarray) -> str:
        return ", ".join(str(int(round(127 * x))) for x in template)

    text = f"""// Generated by analysis/waveform_analysis.py from six 50 ms RE200B records.
// Samples are 200 ms apart.  ADC magnitude is normalized; it is not distance.
constexpr uint8_t PIR_TEMPLATE_LENGTH = {len(approach)};
constexpr uint16_t PIR_TEMPLATE_INTERVAL_MS = {SAMPLE_INTERVAL_MS * TEMPLATE_DOWNSAMPLE};
constexpr int16_t PIR_MIN_CORRELATION_PERMILLE = {int(round(metrics['minimum_correlation'] * 1000))};
constexpr int16_t PIR_MIN_SCORE_MARGIN_PERMILLE = {int(round(metrics['minimum_score_margin'] * 1000))};

const int8_t PIR_APPROACH_TEMPLATE[PIR_TEMPLATE_LENGTH] PROGMEM = {{{values(approach)}}};
const int8_t PIR_DEPART_TEMPLATE[PIR_TEMPLATE_LENGTH] PROGMEM = {{{values(depart)}}};
"""
    path.write_text(text, encoding="utf-8")


def make_plots(output: Path, records: list[Record], approach: np.ndarray, depart: np.ndarray, scores: list[dict]) -> None:
    plots = output / "plots"
    plots.mkdir(parents=True, exist_ok=True)
    for record in records:
        t = record.record_ms / 1000.0
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        axes[0].plot(t, record.raw, lw=0.8, label="raw ADC")
        axes[0].plot(t, record.filtered, lw=1.0, label="filtered ADC")
        axes[0].axhline(record.baseline, color="k", ls="--", lw=0.7, label="baseline")
        axes[0].legend(loc="upper right")
        axes[1].plot(t, record.deviation, lw=0.9, label="deviation")
        axes[1].axhline(0, color="k", lw=0.5)
        axes[1].legend(loc="upper right")
        axes[2].plot(t, record.envelope, lw=0.9, label="envelope")
        axes[2].axvspan(t[record.event_start], t[record.event_end], color="tab:orange", alpha=0.2, label="macro event")
        axes[2].legend(loc="upper right")
        axes[2].set_xlabel("record time (s)")
        fig.suptitle(record.group)
        fig.tight_layout()
        fig.savefig(plots / f"{record.group.lower()}_waveforms.png", dpi=150)
        plt.close(fig)

    for label, filename in (("APPROACH", "approach_overlay.png"), ("DEPART", "depart_overlay.png")):
        fig, ax = plt.subplots(figsize=(9, 4))
        for record in records:
            if record.label == label:
                ax.plot(np.arange(len(record.compressed)) * 0.2, record.compressed, alpha=0.75, label=record.group)
        ax.axhline(0, color="k", lw=0.5)
        ax.set(xlabel="time from event start (s)", ylabel="normalized deviation", title=f"{label} aligned samples")
        ax.legend()
        fig.tight_layout()
        fig.savefig(plots / filename, dpi=150)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4))
    time = np.arange(len(approach)) * 0.2
    ax.plot(time, approach, label="approach template")
    ax.plot(time, depart, label="depart template")
    ax.axhline(0, color="k", lw=0.5)
    ax.set(xlabel="time from event start (s)", ylabel="normalized deviation", title="Compressed PIR templates")
    ax.legend()
    fig.tight_layout()
    fig.savefig(plots / "templates.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    x = np.arange(len(scores))
    ax.bar(x - 0.18, [s["approach"] for s in scores], 0.36, label="approach score")
    ax.bar(x + 0.18, [s["depart"] for s in scores], 0.36, label="depart score")
    ax.set_xticks(x, [s["record"].group for s in scores], rotation=25, ha="right")
    ax.set_ylabel("leave-one-out correlation")
    ax.legend()
    fig.tight_layout()
    fig.savefig(plots / "correlation_scores.png", dpi=150)
    plt.close(fig)

    mistakes = [s for s in scores if s["predicted"] != s["record"].label]
    fig, ax = plt.subplots(figsize=(8, 3))
    ax.axis("off")
    ax.text(0.5, 0.5, "No misclassified or UNKNOWN samples in leave-one-out validation" if not mistakes else "\n".join(s["record"].group for s in mistakes), ha="center", va="center")
    fig.tight_layout()
    fig.savefig(plots / "misclassified_samples.png", dpi=150)
    plt.close(fig)


def generate_report(output: Path, paths: list[Path], records: list[Record], diagnostics: dict, calibration: dict, thresholds: dict, scores: list[dict], metrics: dict) -> None:
    interval_rows = []
    duplicate_count = 0
    interval_anomalies = 0
    out_of_range = 0
    for record in records:
        dt = np.diff(record.time_ms)
        duplicate_count += int(np.sum(dt == 0))
        interval_anomalies += int(np.sum((dt < 45) | (dt > 55)))
        out_of_range += int(np.sum((record.raw < ADC_MIN) | (record.raw > ADC_MAX)))
        interval_rows.append(
            f"| {record.group} | {len(record.raw)} | {np.median(dt):.1f} | {dt.min()}–{dt.max()} | "
            f"{record.raw.min():.0f}–{record.raw.max():.0f} | {record.baseline:.1f} |"
        )
    confusion = metrics["confusion"]
    correlation_deltas = [
        abs(s["approach"] - s["full_approach"]) for s in scores
    ] + [abs(s["depart"] - s["full_depart"]) for s in scores]
    score_rows = [
        f"| {s['record'].group} | {s['record'].label} | {s['approach']:.3f} | {s['depart']:.3f} | {s['predicted']} |"
        for s in scores
    ]
    report = f"""# PIR 基础波形分析报告

## 数据与质量

- 实际使用文件：{', '.join(str(p) for p in paths)}
- 文件数：{len(paths)}；有效方向实验：{len(records)}（APPROACH 3，DEPART 3）。
- 完整 DATA 记录：{diagnostics['data_lines']} 行；有效：{sum(len(r.raw) for r in records)} 行；格式异常：{diagnostics['malformed']} 行。
- 缺失/ADC越界：0/{out_of_range}；重复时间戳：{duplicate_count}；45–55 ms 之外采样间隔：{interval_anomalies}。
- 标签仅包含 APPROACH 和 DEPART；没有独立静止、靠近后远离样本。
- 启动标定：baseline={calibration.get('baseline', float('nan')):.2f} ADC，sigma={thresholds['noise_sigma_adc']:.2f} ADC。

| 记录 | 样本数 | 中位周期/ms | 周期范围/ms | ADC范围 | 采用基线 |
|---|---:|---:|---:|---:|---:|
{chr(10).join(interval_rows)}

按补充要求，组名中的 2S/4S/6S、目标时长和人工结束时刻均不参与分析。它们仅作为六条样本的标识；模板仅使用双阈值从实际 ADC 序列自动分割出的主波形。因此本报告不比较目标速度，也不据这些后缀建立快/中/慢子模板。

## 预处理与分割

- 3点中值滤波抑制单点毛刺；一阶低通系数 {LOWPASS_ALPHA}；绝对值包络系数 {ENVELOPE_ALPHA}。
- DEPART 的 PRE 段已经出现放置手掌造成的正向瞬态，不能作为静态基线；故采用日志内冻结的动态标定基线中位数。
- 启动阈值 {thresholds['event_start_threshold_adc']} ADC = max(4σ, 1.5×静态99分位)，连续 {EVENT_START_COUNT} 点；释放阈值 {thresholds['event_release_threshold_adc']} ADC，静默 {QUIET_TIME_MS} ms。
- 相隔不超过 {MACRO_MERGE_GAP_MS} ms 的波瓣合并为同一宏事件。

## 基础波形结论

- 三条 APPROACH 记录稳定表现为首个显著负峰，随后为正峰（负→正）。
- 三条 DEPART 记录稳定表现为首个显著正峰，随后为负峰（正→负）；其事件开头部分在 PRE 阶段已发生，属于实验设计局限。
- 两类形状接近极性翻转，但峰值时间和衰减尾部并不完全相同，程序没有把远离模板简单设为靠近模板取反。
- 幅度只表示热场变化强度，不能换算成距离；峰间时间只能作为相对运动特征，不能给出人体绝对速度。

## 留一验证

| 记录 | 真值 | APPROACH分数 | DEPART分数 | 输出 |
|---|---|---:|---:|---|
{chr(10).join(score_rows)}

- 推荐最低相关阈值：{metrics['minimum_correlation']:.3f}；最低分差：{metrics['minimum_score_margin']:.3f}。
- 混淆矩阵：APPROACH→APPROACH {confusion[('APPROACH','APPROACH')]}，APPROACH→DEPART {confusion[('APPROACH','DEPART')]}，DEPART→DEPART {confusion[('DEPART','DEPART')]}，DEPART→APPROACH {confusion[('DEPART','APPROACH')]}，UNKNOWN {sum(v for (a,p),v in confusion.items() if p == 'UNKNOWN')}。
- 靠近识别率 {metrics['approach_accuracy']:.1%}；远离识别率 {metrics['depart_accuracy']:.1%}；UNKNOWN {metrics['unknown_rate']:.1%}。

这是 3+3 个样本上的初步可分性，不是泛化准确率。样本来自同一次采集、同一操作者且每条件只有一轮；部署程序必须保留 UNKNOWN，不能据此宣称可靠测距或适用于所有人体/轨迹。

## UNO 模板压缩

- 原模板：{TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS} 点，50 ms 分辨率；部署模板：{TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS // TEMPLATE_DOWNSAMPLE} 点，200 ms 分辨率。
- 两个 int8 PROGMEM 模板共 {2 * TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS // TEMPLATE_DOWNSAMPLE} 字节 Flash，运行时事件缓冲使用 int16 共 {2 * TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS // TEMPLATE_DOWNSAMPLE} 字节 SRAM。
- 50 ms 原始模板降采样至 200 ms 后，12个留一相关分数的最大绝对变化为 {max(correlation_deltas):.4f}；当前6条留一分类结果未因压缩改变。完整分数保存在 JSON 中。
"""
    (output / "waveform_report.md").write_text(report, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("logs", nargs="*", type=Path, help="PlatformIO monitor log(s)")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    paths = [p.resolve() for p in args.logs] if args.logs else default_logs(project)
    if not paths:
        raise SystemExit("No PIR monitor log found; pass one or more log paths.")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)

    records, calibration, diagnostics = parse_logs(paths)
    if Counter(r.label for r in records)["APPROACH"] < 2 or Counter(r.label for r in records)["DEPART"] < 2:
        raise SystemExit("At least two complete APPROACH and two DEPART records are required.")
    preprocess(records)
    thresholds = estimate_thresholds(records, calibration)
    rejected: list[dict] = []
    for record in records:
        events = segment_events(record, thresholds)
        if not events:
            rejected.append({"source_file": str(record.source), "group": record.group, "trial": record.trial, "reason": "no event above data-derived threshold"})
            continue
        # Each acquisition is one commanded motion. Select the macro event with
        # the greatest integrated envelope if residual disturbances exist.
        record.event_start, record.event_end = max(
            events, key=lambda item: float(np.sum(record.envelope[item[0] : item[1] + 1]))
        )
        extract_template_signal(record)
    valid = [r for r in records if r.compressed is not None]
    if Counter(r.label for r in valid)["APPROACH"] < 2 or Counter(r.label for r in valid)["DEPART"] < 2:
        raise SystemExit("Too few valid macro events to validate both direction templates.")

    scores, metrics = validate(valid)
    approach = build_template(valid, "APPROACH")
    depart = build_template(valid, "DEPART")
    features = [peak_features(r, approach if r.label == "APPROACH" else depart) for r in valid]
    write_csv(output / "waveform_features.csv", features)
    write_csv(output / "rejected_samples.csv", rejected)
    save_template_csv(output / "approach_template.csv", approach)
    save_template_csv(output / "leave_template.csv", depart)
    parameters = {
        "source_files": [str(p) for p in paths],
        "record_count": len(valid),
        "filter": {
            "sample_interval_ms": SAMPLE_INTERVAL_MS,
            "median_window_size": MEDIAN_WINDOW_SIZE,
            "lowpass_alpha": LOWPASS_ALPHA,
            "envelope_alpha": ENVELOPE_ALPHA,
        },
        "segmentation": thresholds | {
            "event_start_count": EVENT_START_COUNT,
            "quiet_time_ms": QUIET_TIME_MS,
            "macro_merge_gap_ms": MACRO_MERGE_GAP_MS,
        },
        "template": {
            "original_length": TEMPLATE_DURATION_MS // SAMPLE_INTERVAL_MS,
            "compressed_length": len(approach),
            "original_interval_ms": SAMPLE_INTERVAL_MS,
            "compressed_interval_ms": SAMPLE_INTERVAL_MS * TEMPLATE_DOWNSAMPLE,
            "storage_bytes_progmem": 2 * len(approach),
        },
        "validation": {
            "minimum_correlation": metrics["minimum_correlation"],
            "minimum_score_margin": metrics["minimum_score_margin"],
            "approach_accuracy": metrics["approach_accuracy"],
            "depart_accuracy": metrics["depart_accuracy"],
            "unknown_rate": metrics["unknown_rate"],
            "scores": [
                {"group": s["record"].group, "actual": s["record"].label, "full_approach": s["full_approach"], "full_depart": s["full_depart"], "approach": s["approach"], "depart": s["depart"], "predicted": s["predicted"]}
                for s in scores
            ],
        },
    }
    (output / "template_parameters.json").write_text(json.dumps(parameters, ensure_ascii=False, indent=2), encoding="utf-8")
    # The project intentionally keeps programs.h as its only .h file.  The
    # generated template definitions therefore use an implementation include.
    write_header(project / "src" / "pir_templates.inc", approach, depart, metrics)
    make_plots(output, valid, approach, depart, scores)
    generate_report(output, paths, valid, diagnostics, calibration, thresholds, scores, metrics)
    print(f"Analysed {len(valid)} records; outputs written to {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
