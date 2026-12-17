"""完整飞控 SIL 的原模式 / 补偿回正模式配对对比。

每一条实验在独立 Python 进程里加载固件 DLL，避免固件静态状态串扰。
脚本只写指定的输出目录，不修改工作台当前配置，也不操作串口或真实硬件。
"""
from __future__ import annotations

import argparse
import concurrent.futures
import copy
from collections import deque
import json
import math
import os
import queue
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

DEFAULT_COMPARE_DIR = ROOT / "work" / "compensation-comparison"

# 历史对比实验的主基线。脚本显式固定，避免界面设置漂移。
BASELINE_GAINS = {
    "control_law": "pid",
    "kp_x": 0.15,
    "ki_x": 0.25,
    "kd_x": 0.10,
    "kp_y": 0.15,
    "ki_y": 0.25,
    "kd_y": 0.10,
    "correction_limit_deg": 9.0,
    "trim_x_deg": -6.0,
    "trim_y_deg": 4.0,
}

EVIDENCE_TOKENS = (
    "comp",
    "feed",
    "observer",
    "disturb",
    "trim",
    "residual",
    "recent",
    "estimat",
)


def build_case_schedule(event_s: float, duration_s: float, offset_mm: float):
    """返回共享物理扰动；(x, y) 为未受扰零位机体系的重心偏移。"""
    zero = (0.0, 0.0)
    positive = (offset_mm, 0.0)
    negative = (-offset_mm, 0.0)
    return {
        "nominal": {
            "title": "无偏移初态回正",
            "segments": [(event_s, duration_s, zero)],
        },
        "static_positive": {
            "title": "正向静态外来重心偏移",
            "segments": [(event_s, duration_s, positive)],
        },
        "static_negative": {
            "title": "负向静态外来重心偏移",
            "segments": [(event_s, duration_s, negative)],
        },
        "static_diagonal_positive": {
            "title": "正向对角静态外来重心偏移",
            "segments": [(event_s, duration_s, (offset_mm, offset_mm))],
        },
        "static_diagonal_negative": {
            "title": "负向对角静态外来重心偏移",
            "segments": [(event_s, duration_s, (-offset_mm, -offset_mm))],
        },
        "dynamic": {
            "title": "分段换向动态外来重心偏移（±X 每 8 s）",
            "segments": [
                (event_s, event_s + 8.0, (offset_mm, 0.0)),
                (event_s + 8.0, event_s + 16.0, (-offset_mm, 0.0)),
                (event_s + 16.0, duration_s, (offset_mm, 0.0)),
            ],
        },
    }


def offset_at(segments, time_s: float):
    for start, stop, vector in segments:
        if start <= time_s < stop:
            return vector
    return (0.0, 0.0)


def install_com_motion(model, data, trim, segments):
    """在模型关节循环前移动火箭刚体质心，使两种控制器接受同一真实扰动。

    body_ipos 保存的是刚体各轴局部坐标。先记录未受扰零位的参考姿态，
    再把输入的重心偏移从零位机体系转换到该刚体局部系。
    """
    import mujoco

    rocket = model.body("rocket_body").id
    reference = model.site("body_reference").id
    base_ipos = model.body_ipos[rocket].copy()

    scratch = mujoco.MjData(model)
    scratch.qpos[:] = 0.0
    scratch.qpos[2] = trim
    scratch.qpos[3] = 0.0
    mujoco.mj_forward(model, scratch)
    rocket_rotation = scratch.xmat[rocket].reshape(3, 3)
    reference_rotation = scratch.xmat[reference].reshape(3, 3)
    original_step = mujoco.mj_step
    const_data = mujoco.MjData(model)

    state = {"offset_mm": (0.0, 0.0), "changes": []}

    def shift_local(offset_mm):
        three = np.array([offset_mm[0], offset_mm[1], 0.0], dtype=float) / 1000.0
        return rocket_rotation.T @ reference_rotation @ three

    def step(model_, data_):
        wanted = offset_at(segments, float(data_.time))
        if wanted != state["offset_mm"]:
            model_.body_ipos[rocket] = base_ipos + shift_local(wanted)
            # mj_setConst(model, data) 会重写传入的 MjData（实测会把 qpos 清零）。
            # 必须用独立临时对象更新模型常量，保留活体仿真状态。
            const_data.qpos[:] = 0.0
            const_data.qvel[:] = 0.0
            const_data.time = 0.0
            mujoco.mj_setConst(model_, const_data)
            state["offset_mm"] = wanted
            state["changes"].append({"time_s": float(data_.time), "offset_mm": list(wanted)})
        original_step(model_, data_)

    return state, step


def configure_modes():
    """在 Studio 的 Experiment 上只切换补偿开关，其余条件保持完全相同。"""
    compensation = {
        "cg_compensation_enabled": True,
        "cg_comp_gain": 0.2,
        "cg_comp_limit_deg": 4.0,
        "cg_comp_deadband_deg": 0.8,
        "cg_comp_leak_per_s": 0.05,
        "cg_comp_rate_limit_dps": 0.5,
    }
    original = {"cg_compensation_enabled": False}

    def apply(overrides):
        def update(cfg):
            result = dict(cfg)
            result.update(overrides)
            return result

        return update

    return {"original": apply(original), "compensation": apply(compensation)}


def baseline_config(seconds: float, correction_limit_deg: float = 9.0):
    from app.simulation import Experiment

    values = json.loads((ROOT / "work/studio_settings.json").read_text(encoding="utf-8"))
    values.update(BASELINE_GAINS)
    values["correction_limit_deg"] = correction_limit_deg
    values.update(
        {
            "duration_s": seconds,
            "initial_x_deg": 5.0,
            "initial_y_deg": 0.0,
            "realtime": False,
            "use_truth": False,
            "seed": 42,
        }
    )
    # 通过模型校验后再以字典传入，以便模式字段也走真实 Experiment 校验。
    Experiment(**values)
    return values


def flatten_evidence(value, path="", rows=None):
    if rows is None:
        rows = []
    if isinstance(value, dict):
        for key in sorted(value):
            child_path = f"{path}.{key}" if path else key
            flatten_evidence(value[key], child_path, rows)
    elif isinstance(value, list):
        if value and all(isinstance(item, (int, float, bool)) for item in value):
            if any(token in path.lower() for token in EVIDENCE_TOKENS):
                rows.append((path, value))
        else:
            for index, item in enumerate(value):
                flatten_evidence(item, f"{path}[{index}]", rows)
    elif any(token in path.lower() for token in EVIDENCE_TOKENS):
        rows.append((path, value))
    return rows


def collapse_evidence(samples):
    """把每帧全部相关遥测压成少量可审计摘要，保留实际值范围与末态。"""
    summary = {}
    for tick, telemetry in samples:
        for path, value in flatten_evidence(telemetry):
            item = summary.setdefault(path, {"samples": 0, "last_tick": tick})
            item["samples"] += 1
            item["last_tick"] = tick
            item["last"] = value
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                finite = float(value) if math.isfinite(float(value)) else None
                if finite is not None:
                    if "min" not in item or finite < item["min"]:
                        item["min"] = finite
                    if "max" not in item or finite > item["max"]:
                        item["max"] = finite
                    item["nonzero"] = bool(item.get("nonzero")) or abs(finite) > 1e-12
            elif isinstance(value, list):
                numeric = [v for v in value if isinstance(v, (int, float)) and not isinstance(v, bool)]
                if numeric:
                    item["minimum"] = min(float(v) for v in numeric)
                    item["maximum"] = max(float(v) for v in numeric)
                    item["nonzero"] = bool(item.get("nonzero")) or any(abs(float(v)) > 1e-12 for v in numeric)
    return summary


def compensation_trace(history):
    """摘要实际进入闭环的补偿对象，不以界面开关代替执行证据。"""
    rows = [row.get("compensation") for row in history if isinstance(row.get("compensation"), dict)]
    if not rows:
        return {"frames": 0}
    estimates = [
        row.get("estimate_deg") for row in rows
        if isinstance(row.get("estimate_deg"), list) and len(row["estimate_deg"]) == 2
    ]
    xs = [float(value[0]) for value in estimates]
    ys = [float(value[1]) for value in estimates]
    return {
        "frames": len(rows),
        "enabled_values": sorted({bool(row.get("enabled")) for row in rows}),
        "active_values": sorted({bool(row.get("active")) for row in rows}),
        "estimate_frames": len(estimates),
        "estimate_first_deg": estimates[0] if estimates else None,
        "estimate_last_deg": estimates[-1] if estimates else None,
        "estimate_x_range_deg": [min(xs), max(xs)] if xs else None,
        "estimate_y_range_deg": [min(ys), max(ys)] if ys else None,
        "nonzero_estimate_frames": sum(abs(a) > 1e-9 or abs(b) > 1e-9 for a, b in zip(xs, ys)),
        "config_last": rows[-1],
    }


def worker_run(payload: dict):
    import app.simulation as simulation
    from app.firmware_sil import FirmwareSIL

    model_ref = simulation.make_model
    segments = [tuple(item) for item in payload["schedule"]["segments"]]
    collector = {"samples": deque(maxlen=120), "commands": [], "com": None, "latest": None}

    def make_model(cfg):
        model, data, trim = model_ref(cfg)
        state, step = install_com_motion(model, data, trim, segments)
        collector["com"] = state
        simulation.mujoco.mj_step = step
        return model, data, trim

    original_command = FirmwareSIL.command
    original_advance = FirmwareSIL.advance
    tick_counter = {"value": 0}

    def command(self, cmd, **fields):
        result = original_command(self, cmd, **fields)
        collector["commands"].append(
            {"now_us": int(self.now), "cmd": cmd, "fields": fields, "reply": result}
        )
        return result

    def advance(self, microseconds=1000):
        state = original_advance(self, microseconds)
        tick_counter["value"] += 1
        # 每 0.5 s 保留一个遥测概览，足够确认模式状态进入执行路径且控制内存占用。
        if self.telemetry:
            collector["latest"] = self.telemetry
            if tick_counter["value"] % 500 == 0:
                collector["samples"].append((tick_counter["value"], copy.deepcopy(self.telemetry)))
        return state

    simulation.make_model = make_model
    FirmwareSIL.command = command
    FirmwareSIL.advance = advance

    cfg = baseline_config(payload["seconds"], payload.get("correction_limit_deg", 9.0))
    apply_mode = configure_modes()[payload["mode"]]
    cfg = apply_mode(cfg)

    build = json.loads(Path(payload["manifest"]).read_text(encoding="utf-8"))
    run_id = f"compensation-{payload['case']}-{payload['mode']}"
    started = time.time()
    summary, history = simulation.run_experiment(
        cfg, build, run_id, queue.Queue(), queue.Queue(), record=False
    )
    if collector["latest"] is not None and (
        not collector["samples"] or collector["samples"][-1][1] is not collector["latest"]
    ):
        collector["samples"].append((tick_counter["value"], copy.deepcopy(collector["latest"])))
    result = {
        "case": payload["case"],
        "mode": payload["mode"],
        "config": cfg,
        "summary": summary,
        "history": history,
        "duration_wall_s": time.time() - started,
        "com": collector["com"],
        "commands": collector["commands"],
        "telemetry_evidence": collapse_evidence(collector["samples"]),
        "final_telemetry": collector["samples"][-1][1] if collector["samples"] else None,
    }
    Path(payload["result_file"]).write_text(
        json.dumps(result, ensure_ascii=False, separators=(",", ":")), encoding="utf-8"
    )


def curve_metrics(history, start, stop, tail_start):
    rows = [row for row in history if start <= row["time"] <= stop]
    if not rows:
        return {}
    times = np.array([row["time"] for row in rows])
    x = np.array([row["x"] for row in rows], dtype=float)
    y = np.array([row["y"] for row in rows], dtype=float)
    tilt = np.array([row.get("tilt", math.hypot(a, b)) for row, a, b in zip(rows, x, y)])

    def stats(mask):
        if not np.any(mask):
            return {}
        tx, ty, tt = x[mask], y[mask], tilt[mask]
        dt = np.diff(times[mask])
        deriv = np.diff(tt) / dt if len(tt) > 1 else np.array([])
        return {
            "rms_tilt_deg": float(np.sqrt(np.mean(tt**2))),
            "max_tilt_deg": float(np.max(tt)),
            "mean_tilt_deg": float(np.mean(tt)),
            "final_tilt_deg": float(tt[-1]),
            "std_tilt_deg": float(np.std(tt)),
            "peak_to_peak_tilt_deg": float(np.max(tt) - np.min(tt)),
            "rms_x_deg": float(np.sqrt(np.mean(tx**2))),
            "rms_y_deg": float(np.sqrt(np.mean(ty**2))),
            "final_x_deg": float(tx[-1]),
            "final_y_deg": float(ty[-1]),
            "angle_rate_rms_dps": float(np.sqrt(np.mean(deriv**2))) if len(deriv) else 0.0,
        }

    return {"all_window": stats(np.ones_like(times, dtype=bool)),
            "tail_window": stats(times >= tail_start)}


def settling_from(rows, start, stop, threshold=2.0, include_stop=True):
    selected = [
        row
        for row in rows
        if start <= row["time"] and (row["time"] <= stop if include_stop else row["time"] < stop)
    ]
    if not selected:
        return None
    tilt = np.array([row.get("tilt", math.hypot(row["x"], row["y"])) for row in selected])
    for index in range(len(selected)):
        if np.max(tilt[index:]) <= threshold:
            return float(selected[index]["time"] - start)
    return None


def metrics_for(history, event_s, duration_s, tail_s, segments, threshold=2.0):
    pre_start = max(0.0, event_s - 2.0)
    pre = curve_metrics(history, pre_start, event_s, pre_start)
    post = curve_metrics(history, event_s, duration_s, duration_s - tail_s)
    post_rows = [row for row in history if event_s <= row["time"] <= duration_s]
    post_limited_pct = (
        100.0 * sum(bool(row.get("limited")) for row in post_rows) / len(post_rows)
        if post_rows else None
    )
    segment_metrics = []
    for index, (start, stop, vector) in enumerate(segments):
        final_segment = index == len(segments) - 1
        segment_rows = [
            row for row in history
            if start <= row["time"] and (row["time"] <= stop if final_segment else row["time"] < stop)
        ]
        piece = curve_metrics(history, start, stop, max(start, stop - min(tail_s, stop - start)))
        tilt_in_segment = [
            row.get("tilt", math.hypot(row["x"], row["y"])) for row in segment_rows
        ]
        settling = None
        for index_in_segment in range(len(tilt_in_segment)):
            if max(tilt_in_segment[index_in_segment:]) <= threshold:
                settling = float(segment_rows[index_in_segment]["time"] - start)
                break
        segment_metrics.append(
            {
                "index": index,
                "start_s": start,
                "stop_s": stop,
                "offset_mm": list(vector),
                "settling_to_2deg_s": settling,
                "tail": piece.get("tail_window", {}),
                "segment_all": piece.get("all_window", {}),
                "final_tilt_deg": tilt_in_segment[-1] if tilt_in_segment else None,
                "limited_pct": (
                    100.0 * sum(bool(row.get("limited")) for row in segment_rows) / len(segment_rows)
                    if segment_rows else None
                ),
            }
        )
    return {
        "initial_recovery_to_2deg_s": settling_from(history, 0.0, max(0.0, event_s - 1e-9), threshold),
        "pre_convergence": pre.get("all_window", {}),
        "post_response": post.get("all_window", {}),
        "post_limited_pct": post_limited_pct,
        "tail": post.get("tail_window", {}),
        "settling_to_2deg_s": settling_from(history, event_s, duration_s, threshold),
        "settled_at_end": bool(
            post.get("tail_window", {}).get("max_tilt_deg", float("inf")) <= threshold
        ),
        "segments": segment_metrics,
    }


def run_parent(args):
    manifest = args.manifest.resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    build = json.loads(manifest.read_text(encoding="utf-8"))
    from app.firmware_sil import sil_build_is_current

    build_current = sil_build_is_current(build)
    schedule_map = build_case_schedule(args.event_s, args.seconds, args.offset_mm)
    case_names = args.cases or list(schedule_map)
    unknown = [name for name in case_names if name not in schedule_map]
    if unknown:
        raise ValueError("未知工况: " + ", ".join(unknown))

    runs_dir = output / "runs"
    runs_dir.mkdir(exist_ok=True)
    jobs = []
    for case in case_names:
        for mode in ("original", "compensation"):
            result_file = runs_dir / f"{case}__{mode}.json"
            jobs.append(
                {
                    "case": case,
                    "mode": mode,
                    "schedule": schedule_map[case],
                    "manifest": str(manifest),
                    "seconds": args.seconds,
                    "correction_limit_deg": args.correction_limit,
                    "result_file": str(result_file),
                }
            )

    def execute(job):
        payload_file = runs_dir / f"{job['case']}__{job['mode']}.payload.json"
        payload_file.write_text(json.dumps(job, ensure_ascii=False), encoding="utf-8")
        started = time.time()
        proc = subprocess.run(
            [sys.executable, "-X", "utf8", str(Path(__file__).resolve()), "--worker", str(payload_file)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=args.timeout,
            cwd=str(ROOT),
        )
        if proc.returncode:
            return {
                "case": job["case"],
                "mode": job["mode"],
                "error": (proc.stdout + "\n" + proc.stderr)[-6000:],
                "wall_s": time.time() - started,
            }
        return json.loads(Path(job["result_file"]).read_text(encoding="utf-8"))

    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        for result in pool.map(execute, jobs):
            results.append(result)
            label = f"{result['case']} / {result['mode']}"
            print(
                "完成 " + label if "error" not in result else "失败 " + label + ": " + result["error"][-400:],
                flush=True,
            )

    failures = [item for item in results if "error" in item]
    if failures:
        (output / "failures.json").write_text(
            json.dumps(failures, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        raise SystemExit(f"{len(failures)} 个工况失败，详见 {output / 'failures.json'}")

    lookup = {(item["case"], item["mode"]): item for item in results}
    paired_rows = []
    comparison = {}
    for case in case_names:
        original = lookup[(case, "original")]
        candidate = lookup[(case, "compensation")]
        segments = [tuple(item) for item in schedule_map[case]["segments"]]
        a = metrics_for(original["history"], args.event_s, args.seconds, args.tail_s, segments)
        b = metrics_for(candidate["history"], args.event_s, args.seconds, args.tail_s, segments)
        paired_rows.append(
            {
                "case": case,
                "title": schedule_map[case]["title"],
                "segments": [list(item) for item in segments],
                "original": a,
                "compensation": b,
                "delta_comp_minus_original": {
                    key: (
                        b["tail"].get(key, 0.0) - a["tail"].get(key, 0.0)
                        if isinstance(b["tail"].get(key), (int, float)) and isinstance(a["tail"].get(key), (int, float))
                        else None
                    )
                    for key in (
                        "rms_tilt_deg",
                        "max_tilt_deg",
                        "std_tilt_deg",
                        "peak_to_peak_tilt_deg",
                        "angle_rate_rms_dps",
                    )
                },
                "wall_s": {
                    "original": original["duration_wall_s"],
                    "compensation": candidate["duration_wall_s"],
                },
                "firmware_events_seen": {
                    "original": [
                        {"cmd": row["cmd"], "fields": row["fields"], "reply": row["reply"]}
                        for row in original["commands"]
                    ],
                    "compensation": [
                        {"cmd": row["cmd"], "fields": row["fields"], "reply": row["reply"]}
                        for row in candidate["commands"]
                    ],
                },
                "mode_evidence": {
                    "original": original["telemetry_evidence"],
                    "compensation": candidate["telemetry_evidence"],
                },
                "compensation_trace": {
                    "original": compensation_trace(original["history"]),
                    "compensation": compensation_trace(candidate["history"]),
                },
                "com_motion": {
                    "original": original["com"],
                    "compensation": candidate["com"],
                },
                "status": {
                    "original": original["summary"]["status"],
                    "compensation": candidate["summary"]["status"],
                },
                "firmware_config": {
                    "original": original["summary"]["firmware_final_state"].get("firmware_config"),
                    "compensation": candidate["summary"]["firmware_final_state"].get("firmware_config"),
                },
            }
        )
        comparison[case] = paired_rows[-1]

    source_path = Path(build.get("project_path", ""))
    report = {
        "scope": "仅完整固件软件在环仿真；Windows 宿主运行 Arduino 预处理源码，不代表 ESP32 时序、硬件标定或实物稳定性。",
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "protocol": {
            "seconds": args.seconds,
            "event_s": args.event_s,
            "tail_s": args.tail_s,
            "offset_mm": args.offset_mm,
            "pre_window_s": [args.event_s - 2.0, args.event_s],
            "settling_threshold_deg": 2.0,
            "same_initial_state": [5.0, 0.0],
            "same_disturbance": "两条模式使用完全相同的 MuJoCo 刚体质心分段位移；控制器不读取该真值。",
            "fluctuation_definitions": "末段倾角标准差、极差与角度时间导数 RMS；动态工况另按 8 s 每段列示。",
            "baseline": BASELINE_GAINS,
            "correction_limit_deg": args.correction_limit,
        },
        "build": {
            "id": build.get("id"),
            "compiled_at": build.get("compiled_at"),
            "dll": build.get("dll"),
            "project_path": build.get("project_path"),
            "firmware": build.get("firmware_version") or build.get("version"),
            "fingerprint": build.get("fingerprint"),
            "firmware_build_id": build.get("firmware_build_id"),
            "source_files": len(build.get("files", [])),
            "source_dir_exists": source_path.is_dir(),
            "build_matches_current_sources": build_current,
            "current_sources_root": str(source_path),
        },
        "rerun_command": (
            f'"{ROOT / "runtime/python/python.exe"}" -X utf8 '
            f'"{Path(__file__).resolve()}" --manifest "{manifest}" --output "{args.publish_dir}" '
            f'--seconds {args.seconds} --event-s {args.event_s} --offset-mm {args.offset_mm} '
            f'--correction-limit {args.correction_limit}'
        ),
        "paired_integrity": {},
        "comparison": comparison,
        "paired_rows": paired_rows,
    }
    for row in paired_rows:
        case = row["case"]
        original = lookup[(case, "original")]
        candidate = lookup[(case, "compensation")]
        first_a, first_b = original["history"][0], candidate["history"][0]
        report["paired_integrity"][case] = {
            "same_initial_x_deg": abs(first_a["x"] - first_b["x"]) <= 1e-9,
            "same_initial_y_deg": abs(first_a["y"] - first_b["y"]) <= 1e-9,
            "same_com_changes": original["com"]["changes"] == candidate["com"]["changes"],
            "same_pid_gains": all(
                abs(original["config"][key] - candidate["config"][key]) <= 1e-12
                for key in BASELINE_GAINS if key != "control_law"
            ),
            "initial_truth_original": [first_a["x"], first_a["y"]],
            "initial_truth_compensation": [first_b["x"], first_b["y"]],
            "com_changes_original": original["com"]["changes"],
            "com_changes_compensation": candidate["com"]["changes"],
        }
    (output / "comparison.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    lines = [
        "# 补偿回正完整固件 SIL 对比",
        "",
        f"- 固件构建：`{build.get('id')}`，源目录：`{build.get('project_path')}`。",
        f"- 重跑命令：`{report['rerun_command']}`。",
        f"- 每工况 {args.seconds} s，{args.event_s} s 前无外部重心偏移，之后施加 ±{args.offset_mm} mm 外来重心偏移；末段窗口 {args.tail_s} s。",
        f"- 两模式使用相同初始姿态、增益、噪声种子与扰动，修正限幅统一为 {args.correction_limit:g}°。基准增益：`{json.dumps(BASELINE_GAINS | {'correction_limit_deg': args.correction_limit}, ensure_ascii=False)}`。",
        "",
        "| 工况 | 模式 | 受扰后全段 RMS / ° | 末段 RMS / ° | 末段最大 / ° | 末段波动标准差 / ° | 末段角速度 RMS / °/s | 回正到 ±2° / s | 受扰后受限帧 / % |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for case in case_names:
        for mode in ("original", "compensation"):
            item = lookup[(case, mode)]
            mm = metrics_for(item["history"], args.event_s, args.seconds, args.tail_s,
                             [tuple(x) for x in schedule_map[case]["segments"]])
            tail = mm["tail"]
            label = "原模式" if mode == "original" else "补偿模式"
            settle = mm["settling_to_2deg_s"]
            settle_text = "未达到" if settle is None else f"{settle:.3f}"
            def number(key):
                value = tail.get(key)
                return f"{value:.4f}" if isinstance(value, (int, float)) else "未到达"
            lines.append(
                f"| {schedule_map[case]['title']} | {label} | "
                f"{mm['post_response'].get('rms_tilt_deg', float('nan')):.4f} | "
                f"{number('rms_tilt_deg')} | "
                f"{number('max_tilt_deg')} | "
                f"{number('std_tilt_deg')} | "
                f"{number('angle_rate_rms_dps')} | "
                f"{settle_text} | {mm.get('post_limited_pct') or 0.0:.1f} |"
            )
    lines += ["", "## 动态工况分段", ""]
    lines += [
        "| 起始 / s | 停止 / s | 外来重心 / mm | 模式 | 全段 RMS / ° | 段末倾角 / ° | 段内回正 / s | 段内受限帧 / % |",
        "| ---: | ---: | --- | --- | ---: | ---: | ---: | ---: |",
    ]
    for mode in ("original", "compensation"):
        item = lookup[("dynamic", mode)]
        mm = metrics_for(item["history"], args.event_s, args.seconds, args.tail_s,
                         [tuple(x) for x in schedule_map["dynamic"]["segments"]])
        for segment in mm["segments"]:
            settle = segment["settling_to_2deg_s"]
            lines.append(
                f"| {segment['start_s']:.1f} | {segment['stop_s']:.1f} | "
                f"{segment['offset_mm'][0]:g}, {segment['offset_mm'][1]:g} | "
                f"{'原模式' if mode == 'original' else '补偿模式'} | "
                f"{segment['segment_all'].get('rms_tilt_deg', float('nan')):.4f} | "
                f"{segment['final_tilt_deg'] if segment['final_tilt_deg'] is not None else float('nan'):.4f} | "
                f"{'未达到' if settle is None else f'{settle:.3f}'} | "
                f"{segment.get('limited_pct') or 0.0:.1f} |"
            )
    lines += ["", "## 配对完整性与退化检查", ""]
    for case in case_names:
        integrity = report["paired_integrity"][case]
        row = comparison[case]
        a_tail = row["original"]["tail"]
        b_tail = row["compensation"]["tail"]
        a_settle = row["original"]["settling_to_2deg_s"]
        b_settle = row["compensation"]["settling_to_2deg_s"]
        regressions = []
        if row["status"]["compensation"] != "completed" and row["status"]["original"] == "completed":
            regressions.append("补偿模式未正常结束")
        if b_tail.get("rms_tilt_deg", 0.0) > a_tail.get("rms_tilt_deg", 0.0) + 1e-4:
            regressions.append(
                f"末段 RMS 增加 {b_tail['rms_tilt_deg'] - a_tail['rms_tilt_deg']:.4f}°"
            )
        if b_tail.get("std_tilt_deg", 0.0) > a_tail.get("std_tilt_deg", 0.0) + 1e-4:
            regressions.append(
                f"末段波动标准差增加 {b_tail['std_tilt_deg'] - a_tail['std_tilt_deg']:.4f}°"
            )
        if b_tail.get("angle_rate_rms_dps", 0.0) > a_tail.get("angle_rate_rms_dps", 0.0) + 1e-3:
            regressions.append(
                f"末段角速度 RMS 增加 {b_tail['angle_rate_rms_dps'] - a_tail['angle_rate_rms_dps']:.4f}°/s"
            )
        if a_settle is not None and (b_settle is None or b_settle > a_settle + 0.05):
            regressions.append(
                f"回正时间由 {a_settle:.3f} s 变为 "
                + ("未达到" if b_settle is None else f"{b_settle:.3f} s")
            )
        lines.append(
            f"- {schedule_map[case]['title']}：初始真值一致={integrity['same_initial_x_deg'] and integrity['same_initial_y_deg']}，"
            f"质心扰动时间线一致={integrity['same_com_changes']}，"
            f"PID 增益一致={integrity['same_pid_gains']}。"
            f"实际结束状态 原模式={row['status']['original']}、补偿模式={row['status']['compensation']}。"
            + ("未发现相对原模式的退化项。" if not regressions else "退化项：" + "；".join(regressions) + "。")
        )
    lines += ["", "## 模式执行证据", ""]
    for case in case_names:
        for mode in ("original", "compensation"):
            item = lookup[(case, mode)]
            command_names = [row["cmd"] for row in item["commands"]]
            trace = compensation_trace(item["history"])
            lines.append(
                f"- {schedule_map[case]['title']} / "
                f"{'原模式' if mode == 'original' else '补偿模式'}："
                f"SIL 收到命令 {command_names}，末态 `firmware_config`="
                f"`{json.dumps(item['summary']['firmware_final_state'].get('firmware_config'), ensure_ascii=False)}`；"
                f"补偿遥测摘要 `{json.dumps(trace, ensure_ascii=False)}`。"
            )
    lines += [
        "",
        "## 判读边界",
        "",
        "以上均为软件在环结果。动态工况将外来重心偏移定义为分段恒定向量，未模拟配重舵机行程、结构弹性、真实 IMU 安装误差或 ESP32 实时调度；不得写成实物补偿已验证。",
        "",
        "原始数据位于 `runs/*.json`，完整数值见 `comparison.json`。",
    ]
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    obsolete_failures = output / "failures.json"
    if obsolete_failures.is_file():
        obsolete_failures.unlink()
    print(f"报告: {output / 'report.md'}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--output", type=Path, default=DEFAULT_COMPARE_DIR)
    parser.add_argument("--publish-dir", type=Path, default=DEFAULT_COMPARE_DIR)
    parser.add_argument("--seconds", type=float, default=36.0)
    parser.add_argument("--event-s", type=float, default=12.0)
    parser.add_argument("--offset-mm", type=float, default=2.0)
    parser.add_argument("--correction-limit", type=float, default=9.0)
    parser.add_argument("--tail-s", type=float, default=4.0)
    parser.add_argument("--cases", nargs="*")
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--worker", type=Path)
    args = parser.parse_args()
    if args.worker:
        worker_run(json.loads(args.worker.read_text(encoding="utf-8")))
    else:
        if args.manifest is None:
            parser.error("--manifest is required")
        run_parent(args)


if __name__ == "__main__":
    main()
