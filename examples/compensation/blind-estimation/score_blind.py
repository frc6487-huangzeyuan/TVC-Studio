"""运行盲估核心，并在估算全部结束后单独读取标签评分。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import statistics
import sys

STUDIO_ROOT = Path(__file__).resolve().parents[3]
DATA_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(STUDIO_ROOT))

from app.cg_estimator import (  # noqa: E402
    CgOffsetEstimator,
    NOMINAL_ROCKET_BODY_MASS_FRACTION,
    estimate_sequence,
    nominal_geometry,
)


def run_case(path: Path):
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    results = estimate_sequence(rows, CgOffsetEstimator())
    return rows, results


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data-dir", type=Path, default=DATA_ROOT)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    observations = sorted(args.data_dir.glob("case_*_observations.jsonl"))
    if len(observations) != 4:
        raise SystemExit(f"应有 4 份盲估观测，实际 {len(observations)}")

    # 关键约束：先完成全部估算；这里不打开 ground_truth.json。
    estimated = {}
    for path in observations:
        key = path.name.split("_observations.")[0]
        estimated[key] = run_case(path)

    # 估算完成后才读取标签，且标签只进入评分器。
    truth_doc = json.loads((args.data_dir / "ground_truth.json").read_text(encoding="utf-8"))
    event_s = float(truth_doc["event_time_s"])
    scores = {}
    all_passed = True
    for key, (rows, results) in estimated.items():
        configured = truth_doc["cases"][key]["offset_mm_zero_pose_body"]
        # 观测数据移动的是 rocket_body 的局部质心；物理总装等效偏移按活动质量比换算。
        expected = [configured[0] * NOMINAL_ROCKET_BODY_MASS_FRACTION,
                    configured[1] * NOMINAL_ROCKET_BODY_MASS_FRACTION]
        baseline_index = next(
            (i for i, item in enumerate(results) if item.get("baseline_ready")), None
        )
        baseline_s = rows[baseline_index]["time_s"] if baseline_index is not None else None
        pre = [
            item for row, item in zip(rows, results)
            if baseline_index is not None
            and row["time_s"] >= baseline_s + 0.2
            and row["time_s"] <= event_s - 0.5
            and item["valid"]
        ]
        post = [
            item for row, item in zip(rows, results)
            if row["time_s"] >= event_s + 20.0
            and row["time_s"] <= event_s + 24.0
            and item["valid"]
        ]
        states = {}
        for item in results:
            states[item["state"]] = states.get(item["state"], 0) + 1
        post_valid_after_event = [
            row["time_s"] for row, item in zip(rows, results)
            if row["time_s"] > event_s + 0.5 and item["valid"]
        ]
        reacquire_delay_s = (
            post_valid_after_event[0] - event_s if post_valid_after_event else None
        )
        pre_max = max(
            [max(abs(item["x_mm"]), abs(item["y_mm"])) for item in pre],
            default=None,
        )
        if post:
            x_mm = statistics.mean(item["x_mm"] for item in post)
            y_mm = statistics.mean(item["y_mm"] for item in post)
        else:
            x_mm = y_mm = None
        error = (
            [x_mm - expected[0], y_mm - expected[1]] if x_mm is not None else [None, None]
        )
        sign_ok = all(
            (truth_component == 0.0)
            or (estimate * truth_component > 0)
            for estimate, truth_component in zip((x_mm, y_mm), expected)
            if estimate is not None
        )
        checks = {
            "baseline_before_10s": baseline_s is not None and baseline_s < 10.0,
            "pre_max_le_0_05mm": pre_max is not None and pre_max <= 0.05,
            "post_window_valid": len(post) >= 150,
            "post_sign_correct": bool(sign_ok),
            "post_error_le_0_35mm": error[0] is not None and max(abs(error[0]), abs(error[1])) <= 0.35,
            "dynamic_state_observed": states.get("frozen_dynamic", 0) > 0 and states.get("stabilizing", 0) > 0,
            "reacquire_not_immediate": reacquire_delay_s is None or reacquire_delay_s >= 1.0,
        }
        passed = all(checks.values())
        all_passed &= passed
        scores[key] = {
            "configured_rocket_body_offset_mm": configured,
            "expected_effective_moving_assembly_offset_mm": expected,
            "pre_max_abs_mm": pre_max,
            "post_mean_estimate_mm": [x_mm, y_mm],
            "post_error_mm": error,
            "post_max_abs_error_mm": max(abs(error[0]), abs(error[1])) if x_mm is not None else None,
            "baseline_ready_time_s": baseline_s,
            "reacquire_delay_s": reacquire_delay_s,
            "state_counts": states,
            "checks": checks,
            "passed": passed,
        }

    geometry_check = nominal_geometry(0.0, 0.0)
    report = {
        "scope": "盲估脚本只向估算器传观测文件；ground_truth.json 在全部估算结束后才打开。",
        "nominal_geometry_at_zero": {
            "torque_per_newton_ref": geometry_check[0],
            "moving_assembly_com_ref": geometry_check[1],
        },
        "actual_mass_fraction_rocket_body_over_moving_assembly": NOMINAL_ROCKET_BODY_MASS_FRACTION,
        "all_passed": all_passed,
        "cases": scores,
        "limitations": [
            "输出是完整活动总装的等效水平重心变化，不是单个 rocket_body 的局部覆盖值。",
            "准静态近似依赖名义舵机几何与自身推力曲线；动态、饱和或低推力时冻结并保留状态原因。",
            "仅验证 SIL 观测数据，不代表实物标定或外部真实重心测量。",
        ],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
