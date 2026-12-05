#!/usr/bin/env python3
"""회차 CSV에서 발제문 공정 지표를 계산한다.

사용:
    python3 scripts/calc_metrics.py docs/tests/rounds_example.csv

입력 컬럼(필수):
    round_id, type(full|unit), result(success|failure|unconfirmed|aborted|correct|wrong),
    autonomous_success(0/1), manual_intervention(0/1), cycle_time_s, placement_error_mm,
    vlm_type(normal|ambiguous|absent)

원칙:
    - 전체 공정은 시작한 회차 전부를 분모에 넣는다.
    - 자율 성공 = result success + autonomous_success + no manual intervention.
    - 단위 시험은 전체 공정 성공률에서 제외한다.
    - VLM 판단 정확도는 유형별로 따로 계산한다.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, Iterable

TRUTHY = {"1", "true", "yes", "y", "t"}
FALSY = {"0", "false", "no", "n", "f", ""}
FULL_PROCESS = "full"
UNIT = "unit"
VLM_TYPES = ("normal", "ambiguous", "absent")


def parse_bool(value: Any) -> bool | None:
    """CSV 값을 삼상 bool로 해석한다. 알 수 없으면 None."""
    if value is None:
        return None
    text = str(value).strip().lower()
    if text in TRUTHY:
        return True
    if text in FALSY:
        return False
    return None


def parse_float(value: Any) -> float | None:
    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return None
    try:
        number = float(text)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def is_autonomous_success(row: dict[str, str]) -> bool:
    """성공 + 자율 성공 플래그 + 수동 개입 없음."""
    result = (row.get("result") or "").strip().lower()
    autonomous = parse_bool(row.get("autonomous_success"))
    manual = parse_bool(row.get("manual_intervention"))
    return result == "success" and autonomous is True and manual is False


def percentile(values: list[float], ratio: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * ratio
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return ordered[lower]
    weight = index - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def summarize_numbers(values: Iterable[float]) -> dict[str, float | None]:
    numbers = [value for value in values if value is not None]
    if not numbers:
        return {"count": 0, "mean": None, "min": None, "max": None, "p50": None}
    return {
        "count": len(numbers),
        "mean": sum(numbers) / len(numbers),
        "min": min(numbers),
        "max": max(numbers),
        "p50": percentile(numbers, 0.5),
    }


def normalize_rows(rows: Iterable[dict[str, str]]) -> list[dict[str, str]]:
    normalized = []
    for row in rows:
        normalized.append({(key or "").strip(): (value or "").strip() for key, value in row.items()})
    return normalized


def calculate_metrics(rows: Iterable[dict[str, str]]) -> dict[str, Any]:
    rows = normalize_rows(rows)

    full_rows = [row for row in rows if row.get("type") == FULL_PROCESS]
    unit_rows = [row for row in rows if row.get("type") == UNIT]
    unknown_rows = [
        row for row in rows if row.get("type") not in (FULL_PROCESS, UNIT)
    ]

    full_successes = [row for row in full_rows if is_autonomous_success(row)]
    manual_rows = [row for row in full_rows if parse_bool(row.get("manual_intervention")) is True]
    failure_rows = [row for row in full_rows if row.get("result") == "failure"]
    unconfirmed_rows = [row for row in full_rows if row.get("result") == "unconfirmed"]

    cycle_times = [parse_float(row.get("cycle_time_s")) for row in full_rows]
    cycle_times = [value for value in cycle_times if value is not None]
    success_cycle_times = [
        parse_float(row.get("cycle_time_s")) for row in full_successes
    ]
    success_cycle_times = [value for value in success_cycle_times if value is not None]

    placement_errors = [
        parse_float(row.get("placement_error_mm")) for row in full_successes
    ]
    placement_errors = [value for value in placement_errors if value is not None]

    total_cycle_hours = sum(cycle_times) / 3600.0 if cycle_times else 0.0
    throughput = (
        len(full_successes) / total_cycle_hours if total_cycle_hours > 0 else None
    )

    vlm_by_type: dict[str, Any] = {}
    for vlm_type in VLM_TYPES:
        type_rows = [row for row in unit_rows if row.get("vlm_type") == vlm_type]
        correct = sum(
            1 for row in type_rows if (row.get("result") or "").strip().lower() == "correct"
        )
        attempts = len(type_rows)
        denominator = max(3, attempts)
        vlm_by_type[vlm_type] = {
            "attempts": attempts,
            "correct": correct,
            "accuracy": (correct / attempts) if attempts else None,
            "scored_denominator": denominator,
            "score_ratio": (correct / denominator) if denominator else None,
        }

    warnings: list[str] = []
    if unknown_rows:
        warnings.append(f"알 수 없는 type {len(unknown_rows)}건 (full/unit만 집계)")
    if not full_rows:
        warnings.append("전체 공정(type=full) 회차가 없음")
    for row in full_rows:
        if row.get("result") not in ("success", "failure", "unconfirmed", "aborted"):
            warnings.append(f"{row.get('round_id', '?')}: result 값 확인 필요")
        if parse_float(row.get("cycle_time_s")) is None:
            warnings.append(f"{row.get('round_id', '?')}: cycle_time_s 없음/숫자 아님")

    return {
        "full_process": {
            "attempts": len(full_rows),
            "autonomous_successes": len(full_successes),
            "autonomous_success_rate": (
                len(full_successes) / len(full_rows) if full_rows else None
            ),
            "manual_interventions": len(manual_rows),
            "failures": len(failure_rows),
            "unconfirmed": len(unconfirmed_rows),
            "cycle_time_s": summarize_numbers(cycle_times),
            "success_cycle_time_s": summarize_numbers(success_cycle_times),
            "throughput_per_hour": throughput,
            "placement_error_mm": summarize_numbers(placement_errors),
        },
        "vlm_unit": vlm_by_type,
        "warnings": warnings,
    }


def format_summary(metrics: dict[str, Any]) -> str:
    full = metrics["full_process"]
    lines = []
    lines.append("== 전체 공정 ==")
    lines.append(f"시도: {full['attempts']}")
    lines.append(f"자율 성공: {full['autonomous_successes']}")
    rate = full["autonomous_success_rate"]
    lines.append(f"자율 성공률: {rate * 100:.1f}%" if rate is not None else "자율 성공률: N/A")
    lines.append(f"수동 개입: {full['manual_interventions']} / 실패: {full['failures']} / 미확인: {full['unconfirmed']}")
    cycle = full["cycle_time_s"]
    if cycle["count"]:
        lines.append(
            f"사이클 타임(s): mean={cycle['mean']:.2f}, p50={cycle['p50']:.2f}, "
            f"min={cycle['min']:.2f}, max={cycle['max']:.2f}"
        )
    if full["throughput_per_hour"] is not None:
        lines.append(f"처리량: {full['throughput_per_hour']:.2f} 회/h")
    placement = full["placement_error_mm"]
    if placement["count"]:
        lines.append(
            f"배치 오차(mm, 성공 회차): mean={placement['mean']:.2f}, "
            f"p50={placement['p50']:.2f}, min={placement['min']:.2f}, max={placement['max']:.2f}"
        )
    lines.append("")
    lines.append("== VLM 단위 시험 ==")
    for vlm_type, data in metrics["vlm_unit"].items():
        accuracy = data["accuracy"]
        accuracy_text = f"{accuracy * 100:.1f}%" if accuracy is not None else "N/A"
        lines.append(
            f"{vlm_type}: {data['correct']}/{data['attempts']} (정확도 {accuracy_text}, "
            f"점수 분모 max(3,{data['attempts']})={data['scored_denominator']})"
        )
    if metrics["warnings"]:
        lines.append("")
        lines.append("== 경고 ==")
        for warning in metrics["warnings"]:
            lines.append(f"- {warning}")
    return "\n".join(lines)


def load_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="회차 CSV 공정 지표 계산")
    parser.add_argument("csv", type=Path, help="회차 CSV 경로")
    parser.add_argument("--json", action="store_true", help="JSON만 출력")
    args = parser.parse_args(argv)

    if not args.csv.exists():
        parser.error(f"파일이 없습니다: {args.csv}")

    metrics = calculate_metrics(load_rows(args.csv))
    if args.json:
        print(json.dumps(metrics, ensure_ascii=False, indent=2))
    else:
        print(format_summary(metrics))
        print()
        print(json.dumps(metrics, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
