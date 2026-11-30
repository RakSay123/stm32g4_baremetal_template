"""Validate four raw motor sweeps and emit direction-specific C lookup tables.

Only continuous descending measurements define steady-state LUT entries.
Ascending trials start from rest and establish breakaway bounds separately.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import hashlib
import html
import json
import math
from pathlib import Path
import statistics

try:
    from .runner import Config, FIELDS, MOTORS, DIRECTIONS
except ImportError:
    from runner import Config, FIELDS, MOTORS, DIRECTIONS


class CalibrationError(ValueError):
    pass


def analyze(rows, cfg, *, max_cv=.20, max_drift=.15, min_counts=50):
    groups = defaultdict(list)
    for row in rows:
        if row["leg"] not in ("ascend", "descend"):
            raise CalibrationError("Unknown sweep leg")
        groups[row["leg"], int(row["pwm"])].append(row)
    expected = [("ascend" if leg == 0 else "descend", pwm) for leg, pwm in cfg.points()]
    if set(groups) != set(expected):
        raise CalibrationError("Missing or extra PWM measurement windows")
    points = []
    for leg, pwm in expected:
        samples = groups[leg, pwm]
        rpms = [float(r["rpm"]) for r in samples]
        counts = [abs(int(r["delta_count"])) for r in samples]
        flags = []
        n = len(samples)
        if n != cfg.sample_ms // cfg.period_ms or n < 20:
            flags.append("sample_count")
        if any(not cfg.period_ms <= int(r["interval_ms"]) <= cfg.period_ms + 5 for r in samples):
            flags.append("sample_timing")
        finite = all(math.isfinite(x) for x in rpms)
        if not finite:
            flags.append("nonfinite")
        mean = statistics.mean(rpms) if finite else 0
        std = statistics.stdev(rpms) if finite and n >= 2 else 0
        # A no-motion observation is valid data, not a fabricated zero LUT knot.
        # Fifty counts/window is a conservative default, configurable in CLI.
        motion = finite and abs(mean) >= 5 and sum(counts) >= min_counts
        direction = samples[0]["direction"]
        sign = -1 if direction == "reverse" else 1
        if finite and any(sign * rpm < -5 for rpm in rpms):
            flags.append("wrong_direction")
        if finite and any(abs(rpm) > cfg.max_rpm for rpm in rpms):
            flags.append("rpm_limit")
        if finite and not motion and sum(counts) > 0:
            flags.append("insufficient_motion_counts")
        cv = std / abs(mean) if mean else 0
        half = n // 2
        drift = (abs(statistics.mean(rpms[:half]) - statistics.mean(rpms[half:])) /
                 abs(mean)) if finite and mean and half else 0
        if motion and cv > max_cv:
            flags.append("unstable_std")
        if motion and drift > max_drift:
            flags.append("unsettled_drift")
        points.append({"leg": leg, "pwm": pwm, "samples": n, "mean_rpm": mean,
                       "timestamp_start_ms": int(samples[0]["timestamp_ms"]),
                       "timestamp_end_ms": int(samples[-1]["timestamp_ms"]),
                       "actual_window_ms": sum(int(r["interval_ms"]) for r in samples),
                       "std_rpm": std, "coefficient_of_variation": cv, "drift_fraction": drift,
                       "encoder_counts": sum(counts), "motion": motion, "flags": flags})
    for leg in ("ascend", "descend"):
        ordered = sorted((p for p in points if p["leg"] == leg), key=lambda p: p["pwm"])
        previous = None
        seen_motion = False
        for point in ordered:
            if point["motion"]:
                seen_motion = True
                if previous is not None and round(abs(point["mean_rpm"]), 6) <= round(abs(previous["mean_rpm"]), 6):
                    point["flags"].append("nonmonotonic_or_plateau")
                previous = point
            elif seen_motion:
                point["flags"].append("motion_gap")
    ascending = [p for p in points if p["leg"] == "ascend"]
    descending = [p for p in points if p["leg"] == "descend"]

    def threshold(ordered, name):
        moving = [p for p in ordered if p["motion"] and not p["flags"]]
        if not moving:
            return {"name": name, "observed_pwm": None, "bracket": None,
                    "status": "not_observed_in_tested_range"}
        first = min(moving, key=lambda p: p["pwm"])
        lower = [p["pwm"] for p in ordered if p["pwm"] < first["pwm"] and not p["motion"] and not p["flags"]]
        return {"name": name, "observed_pwm": first["pwm"],
                "bracket": [max(lower), first["pwm"]] if lower else None,
                "status": "bounded_by_sweep_step" if lower else "below_or_at_tested_minimum"}

    errors = [f"{p['leg']} PWM {p['pwm']}: {','.join(p['flags'])}" for p in points if p["flags"]]
    if not descending[0]["motion"]:
        errors.append("maximum_pwm_did_not_sustain_motion")
    lut = sorted((p for p in descending if p["motion"]), key=lambda p: p["pwm"])
    if len(lut) < 2:
        errors.append("fewer_than_two_reliable_lut_points")
    return {"points": points, "errors": errors, "valid": not errors,
            "breakaway": threshold(ascending, "start_from_rest"),
            "sustaining": threshold(descending, "continuous_descending"),
            "lut": [{"rpm": abs(p["mean_rpm"]), "pwm": p["pwm"]} for p in lut]}


def plot_svg(path, name, report, simulated):
    """Dependency-free static plot with SD error bars, series and quality markers."""
    width, height = 900, 560
    left, top, w, h = 85, 85, 735, 380
    points = report["points"]
    max_pwm = max(1, max(p["pwm"] for p in points))
    max_rpm = max(1, max(abs(p["mean_rpm"]) + p["std_rpm"] for p in points)) * 1.1
    x = lambda pwm: left + pwm / max_pwm * w
    y = lambda rpm: top + h - rpm / max_rpm * h
    title = f"{'SIMULATED — ' if simulated else ''}{name}: RPM magnitude vs PWM"
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           f'<text x="{left}" y="32" font-family="sans-serif" font-size="22">{html.escape(title)}</text>',
           f'<text x="{left}" y="59" font-family="sans-serif" font-size="13">Blue: start from rest. Orange: continuous descending. Red: rejected. Bars: ±1 sample SD.</text>']
    for tick in range(6):
        rpm = max_rpm * tick / 5
        yy = y(rpm)
        out += [f'<path d="M{left},{yy:.2f}H{left+w}" stroke="#ddd"/>',
                f'<text x="{left-12}" y="{yy+5:.2f}" text-anchor="end" font-family="sans-serif" font-size="13">{rpm:.0f}</text>']
        pwm = max_pwm * tick / 5
        xx = x(pwm)
        out.append(f'<text x="{xx:.2f}" y="{top+h+25}" text-anchor="middle" font-family="sans-serif" font-size="13">{pwm:.0f}</text>')
    out += [f'<path d="M{left},{top}V{top+h}H{left+w}" fill="none" stroke="black"/>',
            f'<text x="{left+w/2}" y="{height-25}" text-anchor="middle" font-family="sans-serif">PWM compare counts (existing scale)</text>',
            f'<text x="20" y="{top+h/2}" transform="rotate(-90 20 {top+h/2})" text-anchor="middle" font-family="sans-serif">RPM magnitude</text>']
    for leg, color in (("ascend", "#1864ab"), ("descend", "#d97706")):
        series = sorted((p for p in points if p["leg"] == leg), key=lambda p: p["pwm"])
        coords = " ".join(f'{x(p["pwm"]):.2f},{y(abs(p["mean_rpm"])):.2f}' for p in series)
        out.append(f'<polyline points="{coords}" fill="none" stroke="{color}"/>')
        for p in series:
            xx, yy = x(p["pwm"]), y(abs(p["mean_rpm"]))
            lo, hi = y(max(0, abs(p["mean_rpm"])-p["std_rpm"])), y(abs(p["mean_rpm"])+p["std_rpm"])
            cc = "#c92a2a" if p["flags"] else color
            out += [f'<path d="M{xx:.2f},{lo:.2f}V{hi:.2f}" stroke="{cc}"/>',
                    f'<circle cx="{xx:.2f}" cy="{yy:.2f}" r="4" fill="{cc}"><title>PWM {p["pwm"]}; mean {p["mean_rpm"]:.3f}; flags {html.escape(str(p["flags"]))}</title></circle>']
    out.append('</svg>')
    path.write_text("\n".join(out), encoding="utf-8")


def c_header(reports, runtime_direction, simulated):
    lines = ["/* Generated from SIMULATED measurements; NOT hardware calibration. */" if simulated else "/* Generated from measured sweeps. See summary.json for provenance. */",
             "#pragma once", '#include "motor_feedforward/motor_feedforward.h"', "",
             "/* No extrapolation; zero is handled by the runtime lookup API.",
             " * Knots use continuous descending data: breakaway may require more PWM.",
             " * Install only after reviewing direction, load, voltage, and quality. */"]
    for name, report in reports.items():
        lines.append(f"static const MOTOR_FEEDFORWARD_Point_t {name}_points[] = {{")
        for point in report["lut"]:
            lines.append(f"    {{ {point['rpm']:.6f}f, {point['pwm']}U }},")
        lines += ["};", f"static const MOTOR_FEEDFORWARD_LUT_t {name}_lut = {{",
                  f"    .points = {name}_points,", f"    .count = {len(report['lut'])}U,",
                  "    .first_reliable_index = 0U", "};", ""]
    lines += [f"/* Explicit magnitude-table policy: {runtime_direction} measurements only. */",
              f"#define runtime_left_lut left_{runtime_direction}_lut",
              f"#define runtime_right_lut right_{runtime_direction}_lut", ""]
    return "\n".join(lines)


def plot_standard(path, name, report, simulated):
    """Use Matplotlib when available; keep the stdlib SVG path for dry runs."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        plot_svg(path.with_suffix(".svg"), name, report, simulated)
        return "stdlib_svg"
    figure, axis = plt.subplots(figsize=(9, 5.6), constrained_layout=True)
    for leg, label in (("ascend", "Start from rest"), ("descend", "Continuous descending")):
        series = sorted((p for p in report["points"] if p["leg"] == leg), key=lambda p: p["pwm"])
        axis.errorbar([p["pwm"] for p in series], [abs(p["mean_rpm"]) for p in series],
                      yerr=[p["std_rpm"] for p in series], marker="o", capsize=3, label=label)
    rejected = [p for p in report["points"] if p["flags"]]
    if rejected:
        axis.scatter([p["pwm"] for p in rejected], [abs(p["mean_rpm"]) for p in rejected],
                     color="red", marker="x", s=70, label="Rejected")
    axis.set(title=f"{'SIMULATED — ' if simulated else ''}{name}: RPM versus PWM",
             xlabel="PWM compare counts (existing scale)", ylabel="RPM magnitude")
    axis.grid(alpha=.3)
    axis.legend()
    figure.savefig(path.with_suffix(".svg"))
    figure.savefig(path.with_suffix(".png"), dpi=160)
    plt.close(figure)
    return "matplotlib"


def process_run(run_dir, output_dir, runtime_direction, *, max_cv=.20, max_drift=.15, min_counts=50):
    run_dir, output_dir = Path(run_dir), Path(output_dir)
    if runtime_direction not in DIRECTIONS:
        raise CalibrationError("Select forward or reverse runtime magnitude-table policy")
    if not (0 < max_cv <= 1 and 0 < max_drift <= 1 and min_counts >= 1):
        raise CalibrationError("Invalid quality thresholds")
    metadata = json.loads((run_dir / "metadata.json").read_text(encoding="utf-8"))
    if not metadata.get("complete"):
        raise CalibrationError("Incomplete acquisition; preserve raw data and rerun")
    cfg = Config(**metadata["config"])
    hardware = metadata["hardware"]
    if not (hardware["protocol"] == 1 and 0 < hardware["pwm_max"] <= hardware["arr"] <= 65535
            and 0 <= hardware["psc"] <= 65535 and 0 < hardware["clock_hz"] <= 170000000
            and all(0 < hardware["cpr_"+motor] <= 0xffffffff for motor in MOTORS)
            and all(hardware[k+motor] in (0, 1) for motor in MOTORS
                    for k in ("motor_inverted_", "encoder_inverted_"))):
        raise CalibrationError("Invalid hardware metadata")
    cfg.validate(hardware["pwm_max"])
    reports = {}
    for motor in MOTORS:
        for direction in DIRECTIONS:
            name = f"{motor}_{direction}"
            path = run_dir / f"{name}.csv"
            expected_hash = metadata.get("raw_sha256", {}).get(path.name)
            if not expected_hash or hashlib.sha256(path.read_bytes()).hexdigest() != expected_hash:
                raise CalibrationError(f"Raw measurement hash mismatch: {path.name}")
            with path.open(newline="", encoding="utf-8") as file:
                reader = csv.DictReader(file)
                if reader.fieldnames != FIELDS:
                    raise CalibrationError(f"Wrong CSV schema: {name}")
                rows = list(reader)
            if not rows or any(r["motor"] != motor or r["direction"] != direction for r in rows):
                raise CalibrationError(f"Invalid motor/direction identity: {name}")
            # Transport checks are repeated for offline input, not trusted merely
            # because a CSV has plausible averages.
            seq = [int(r["sequence"]) for r in rows]
            if (seq != list(range(1, len(rows)+1)) or len({r["run_id"] for r in rows}) != 1
                    or not 0 < int(rows[0]["run_id"]) <= 0x7fffffff):
                raise CalibrationError(f"Lost/duplicate samples or mixed runs: {name}")
            expected_order = [("ascend" if leg == 0 else "descend", pwm)
                              for leg, pwm in cfg.points() for _ in range(cfg.sample_ms // cfg.period_ms)]
            if [(r["leg"], int(r["pwm"])) for r in rows] != expected_order:
                raise CalibrationError(f"Incomplete or reordered windows: {name}")
            cpr = metadata["hardware"]["cpr_" + motor]
            inv = metadata["hardware"]["encoder_inverted_" + motor]
            previous = None
            for row in rows:
                ms, dt = int(row["timestamp_ms"]), int(row["interval_ms"])
                if not 0 <= ms <= 0xffffffff or not cfg.period_ms <= dt <= cfg.period_ms + 5:
                    raise CalibrationError(f"Invalid sample timing: {name}")
                if previous is not None:
                    gap = (ms - int(previous["timestamp_ms"])) & 0xffffffff
                    same_window = (row["leg"], row["pwm"]) == (previous["leg"], previous["pwm"])
                    if not 0 < gap < 1800000 or (same_window and gap != dt):
                        raise CalibrationError(f"Timestamp discontinuity/reset: {name}")
                expected_rpm = int(row["delta_count"]) * 60000 / (cpr * dt) * (-1 if inv else 1)
                if math.isfinite(float(row["rpm"])) and abs(float(row["rpm"]) - expected_rpm) > .002:
                    raise CalibrationError(f"Encoder count/RPM mismatch: {name}")
                previous = row
            reports[name] = analyze(rows, cfg, max_cv=max_cv, max_drift=max_drift, min_counts=min_counts)
    output_dir.mkdir(parents=True, exist_ok=False)
    summary = {"metadata": metadata, "runtime_direction": runtime_direction,
               "quality_policy": {"max_cv": max_cv, "max_drift": max_drift, "min_counts": min_counts},
               "valid": all(r["valid"] for r in reports.values()), "datasets": reports,
               "policy": "No extrapolation; descending steady-state LUT; ascending breakaway kept separate; no automatic install."}
    point_fields = ["motor", "direction", "leg", "pwm", "timestamp_start_ms", "timestamp_end_ms",
                    "actual_window_ms", "samples", "mean_rpm", "std_rpm", "encoder_counts", "motion", "flags"]
    with (output_dir / "points.csv").open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=point_fields)
        writer.writeheader()
        for name, report in reports.items():
            motor, direction = name.split("_")
            for point in report["points"]:
                writer.writerow({"motor": motor, "direction": direction,
                                 **{k: point[k] for k in point_fields if k in point}})
    backends = set()
    for name, report in reports.items():
        backends.add(plot_standard(output_dir / name, name, report, metadata["simulated"]))
    summary["plot_backends"] = sorted(backends)
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    if not summary["valid"]:
        raise CalibrationError(f"Quality checks failed; diagnostics and plots saved in {output_dir}; no C LUT generated")
    (output_dir / "motor_calibration.h").write_text(c_header(reports, runtime_direction, metadata["simulated"]), encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--runtime-direction", choices=DIRECTIONS, required=True)
    parser.add_argument("--max-cv", type=float, default=.20)
    parser.add_argument("--max-drift", type=float, default=.15)
    parser.add_argument("--min-counts", type=int, default=50)
    args = parser.parse_args()
    try:
        summary = process_run(args.run, args.out, args.runtime_direction,
                              max_cv=args.max_cv, max_drift=args.max_drift, min_counts=args.min_counts)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"Calibration rejected: {exc}\n")
    print(f"Validated four datasets; saved LUT and plots in {args.out}")
    for name, report in summary["datasets"].items():
        print(f"{name}: breakaway {report['breakaway']['observed_pwm']}, sustaining {report['sustaining']['observed_pwm']}")


if __name__ == "__main__":
    main()
