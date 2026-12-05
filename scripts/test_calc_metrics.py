#!/usr/bin/env python3
"""calc_metrics.py 단위 시험."""

from __future__ import annotations

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import calc_metrics  # noqa: E402


def row(**overrides: str) -> dict[str, str]:
    base = {
        "round_id": "R20261208-01",
        "type": "full",
        "result": "success",
        "autonomous_success": "1",
        "manual_intervention": "0",
        "cycle_time_s": "40",
        "placement_error_mm": "10",
        "vlm_type": "",
    }
    base.update(overrides)
    return base


def test_counts_all_full_process_rows_in_denominator() -> None:
    rows = [
        row(round_id="A", result="success", autonomous_success="1"),
        row(round_id="B", result="failure", autonomous_success="0"),
        row(round_id="C", result="unconfirmed", autonomous_success="0"),
        row(round_id="D", result="success", autonomous_success="1", manual_intervention="1"),
    ]
    metrics = calc_metrics.calculate_metrics(rows)["full_process"]
    assert metrics["attempts"] == 4
    assert metrics["autonomous_successes"] == 1
    assert metrics["autonomous_success_rate"] == 0.25
    assert metrics["manual_interventions"] == 1
    assert metrics["failures"] == 1
    assert metrics["unconfirmed"] == 1


def test_unit_rows_are_excluded_from_full_process() -> None:
    rows = [
        row(round_id="FULL", type="full"),
        row(round_id="UNIT", type="unit", result="correct", cycle_time_s=""),
    ]
    metrics = calc_metrics.calculate_metrics(rows)
    assert metrics["full_process"]["attempts"] == 1
    assert metrics["full_process"]["autonomous_successes"] == 1


def test_manual_intervention_never_counts_as_autonomous_success() -> None:
    rows = [row(autonomous_success="1", manual_intervention="1")]
    metrics = calc_metrics.calculate_metrics(rows)["full_process"]
    assert metrics["autonomous_successes"] == 0


def test_missing_autonomous_flag_is_not_success() -> None:
    rows = [row(autonomous_success="")]
    metrics = calc_metrics.calculate_metrics(rows)["full_process"]
    assert metrics["autonomous_successes"] == 0


def test_vlm_scores_use_per_type_denominator_and_minimum_three() -> None:
    rows = [
        row(round_id="N1", type="unit", result="correct", vlm_type="normal"),
        row(round_id="N2", type="unit", result="wrong", vlm_type="normal"),
        row(round_id="A1", type="unit", result="correct", vlm_type="ambiguous"),
        row(round_id="M1", type="unit", result="correct", vlm_type="absent"),
        row(round_id="M2", type="unit", result="correct", vlm_type="absent"),
        row(round_id="M3", type="unit", result="correct", vlm_type="absent"),
        row(round_id="M4", type="unit", result="wrong", vlm_type="absent"),
    ]
    vlm = calc_metrics.calculate_metrics(rows)["vlm_unit"]
    assert vlm["normal"] == {
        "attempts": 2,
        "correct": 1,
        "accuracy": 0.5,
        "scored_denominator": 3,
        "score_ratio": 1 / 3,
    }
    assert vlm["ambiguous"]["scored_denominator"] == 3
    assert vlm["absent"]["scored_denominator"] == 4
    assert vlm["absent"]["correct"] == 3
    assert vlm["absent"]["score_ratio"] == 0.75


def test_throughput_uses_total_cycle_time_of_full_process() -> None:
    rows = [
        row(round_id="A", cycle_time_s="60"),
        row(round_id="B", cycle_time_s="120", result="failure", autonomous_success="0"),
    ]
    full = calc_metrics.calculate_metrics(rows)["full_process"]
    assert full["throughput_per_hour"] == pytest.approx(1 / (180 / 3600))
    assert full["cycle_time_s"]["mean"] == 90


def test_placement_errors_only_from_autonomous_successes() -> None:
    rows = [
        row(round_id="OK", placement_error_mm="10"),
        row(round_id="FAIL", result="failure", autonomous_success="0", placement_error_mm="999"),
    ]
    full = calc_metrics.calculate_metrics(rows)["full_process"]
    assert full["placement_error_mm"]["count"] == 1
    assert full["placement_error_mm"]["mean"] == 10


def test_warns_when_full_process_is_missing() -> None:
    rows = [row(type="unit", result="correct", vlm_type="normal")]
    metrics = calc_metrics.calculate_metrics(rows)
    assert metrics["full_process"]["attempts"] == 0
    assert any("전체 공정" in warning for warning in metrics["warnings"])
