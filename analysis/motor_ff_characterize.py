#!/usr/bin/env python3
"""Supervised, resumable dual-motor open-loop feedforward characterization.

Works with the command-driven STM32G474 App/app.c interface:
    PWM LEFT|RIGHT FWD|REV <pwm_compare> <duration_ms>
       => OK PWM, BEGIN, time_ms,target_rpm,measured_rpm,error,pwm,
          measurements, END DONE
    STOP => OK STOP IDLE (when already idle), or END STOP (when running)

Experiments are independent, timed firmware runs; ascending/descending means
PWM TEST ORDER, not continuously varying PWM within a run. Signed raw encoder
measurements are always retained. LUT values are positive speed magnitudes,
from ascending-order tests only, grouped by motor and physical direction.

Examples (start with --dry-run and a verified conservative PWM range):
    python analysis/motor_ff_characterize.py --dry-run --step 25
    python analysis/motor_ff_characterize.py --port COM11 --motors left --directions forward --min-pwm 150 --max-pwm 250 --step 25
    python analysis/motor_ff_characterize.py --resume analysis/ff_characterization/20261201_200000 --port COM11
    python analysis/motor_ff_characterize.py --report-only analysis/ff_characterization/20261201_200000

Motor direction/encoder signs MUST be checked on hardware before large sweeps.
This script cannot guarantee physical shutdown on serial failure; STM32 must
enforce its own run deadline. Have an independent motor-power cutoff.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import time
from datetime import datetime
from pathlib import Path

HEADER = "time_ms,target_rpm,measured_rpm,error,pwm"
MOTORS = ("left", "right")
DIRECTIONS = ("forward", "reverse")
SWEEPS = ("up", "down")
RUN_FIELDS = (
    "motor", "direction", "sweep", "pwm", "repeat", "file",
    "mean_rpm", "mean_signed_rpm", "median_rpm", "std_rpm",
    "min_rpm", "max_rpm", "rise90_ms", "tail_samples",
)
CHARACTER_DELAY_S = 0.005  # Existing polling UART RX needed paced commands.
MAX_LINE = 512
MIN_RELIABLE_RPM = 10.0  # Reject near-zero encoder noise from provisional LUTs.


def serial_module():
    """Allow dry-run and report-only without pyserial installed."""
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("Install pyserial: python -m pip install pyserial") from exc
    return serial


def send(port, command: str) -> None:
    for byte in (command + "\r").encode("ascii"):
        count = port.write(bytes((byte,)))
        if count != 1:
            raise RuntimeError("Incomplete UART command write")
        time.sleep(CHARACTER_DELAY_S)
    port.flush()


def stop(port) -> None:
    """Best-effort request only. The MCU's independent timeout is essential."""
    try:
        if port.is_open:
            send(port, "STOP")
    except Exception:
        pass


def receive_line(port, deadline: float) -> str:
    """Assemble complete newline-delimited frames despite UART read timeouts."""
    buffer = bytearray()
    while time.monotonic() < deadline:
        chunk = port.readline()
        if not chunk:
            continue
        buffer.extend(chunk)
        if len(buffer) > MAX_LINE:
            raise RuntimeError("UART line exceeded maximum frame size")
        if buffer.endswith(b"\n"):
            try:
                return buffer.decode("ascii").strip()
            except UnicodeDecodeError as exc:
                raise RuntimeError("Non-ASCII UART telemetry") from exc
    raise TimeoutError("UART stalled or frame incomplete")


def sign_for(motor: str, direction: str, left_forward_sign: int, right_forward_sign: int) -> int:
    forward_sign = left_forward_sign if motor == "left" else right_forward_sign
    return forward_sign if direction == "forward" else -forward_sign


def run_pwm(port, motor: str, direction: str, pwm: int, duration_ms: int,
            expected_sign: int, max_observed_rpm: float, timeout_extra: float = 5.0):
    """Run a single MCU-timed fixed-PWM test, returning ORIGINAL signed samples."""
    if motor not in MOTORS or direction not in DIRECTIONS or expected_sign not in (-1, 1):
        raise ValueError("Invalid motor, direction, or encoder polarity")
    cmd = f"PWM {motor.upper()} {'FWD' if direction == 'forward' else 'REV'} {pwm} {duration_ms}"
    send(port, cmd)
    deadline = time.monotonic() + duration_ms / 1000.0 + timeout_extra
    rows = []
    seen_ok = seen_begin = seen_header = False
    last_time = -1.0
    while True:
        line = receive_line(port, min(deadline, time.monotonic() + 3.0))
        if line.startswith("ERR"):
            raise RuntimeError(f"STM32 rejected experiment: {line}")
        if line == "OK PWM":
            if seen_ok:
                raise RuntimeError("Duplicate OK PWM")
            seen_ok = True
            continue
        if line == "BEGIN":
            if not seen_ok or seen_begin:
                raise RuntimeError("Unexpected BEGIN")
            seen_begin = True
            continue
        if line == HEADER:
            if not seen_begin or seen_header:
                raise RuntimeError("Unexpected CSV header")
            seen_header = True
            continue
        if line.startswith("END "):
            if line != "END DONE":
                raise RuntimeError(f"STM32 experiment aborted: {line}")
            break
        if not seen_header:
            # Ignore startup messages, echoed commands and prior STOP ACKs.
            continue
        values = line.split(",")
        if len(values) != 5:
            raise RuntimeError(f"Malformed telemetry: {line!r}")
        try:
            t, target, rpm, error, received_pwm = [float(x) for x in values]
        except ValueError as exc:
            raise RuntimeError(f"Non-numeric telemetry: {line!r}") from exc
        if not all(math.isfinite(v) for v in (t, target, rpm, error, received_pwm)):
            raise RuntimeError("Non-finite telemetry")
        if t <= last_time or t > duration_ms + 250:
            raise RuntimeError(f"Invalid timestamp: {t}")
        if abs(target) > 0.1 or abs(error + rpm) > 0.15:
            raise RuntimeError("Unexpected open-loop target/error telemetry")
        if abs(received_pwm - pwm) > 1.1:
            raise RuntimeError(f"PWM mismatch: {received_pwm} vs {pwm}")
        if abs(rpm) > max_observed_rpm:
            raise RuntimeError(f"Observed RPM exceeds configured ceiling: {rpm}")
        # Counts can flicker around zero; meaningful motion in the wrong
        # direction is an ERROR, not data to convert using abs().
        if expected_sign * rpm < -15.0:
            raise RuntimeError(
                f"Unexpected encoder sign ({rpm:.2f} RPM) for {motor} {direction}; "
                "verify wiring and --left/--right-forward-sign")
        rows.append([t, target, rpm, error, received_pwm])
        last_time = t
    if not (seen_ok and seen_begin and seen_header):
        raise RuntimeError("Incomplete STM32 experiment handshake")
    if len(rows) < max(10, int(duration_ms / 20 * 0.70)):
        raise RuntimeError(f"Insufficient samples: {len(rows)}")
    return rows


def summarize(rows, settle_ms: int, duration_ms: int, expected_sign: int) -> dict:
    tail = [r for r in rows if settle_ms <= r[0] <= duration_ms]
    if len(tail) < 10:
        raise RuntimeError("Not enough steady-state samples")
    aligned = [expected_sign * r[2] for r in tail]
    signed = [r[2] for r in tail]
    initial = expected_sign * rows[0][2]
    final = statistics.mean(aligned)
    threshold = initial + 0.9 * (final - initial)
    rise = (next((r[0] - rows[0][0] for r in rows
                  if expected_sign * r[2] >= threshold), None)
            if final > initial + 5.0 else None)
    return {
        "mean_rpm": round(final, 4),  # Positive along requested motor direction.
        "mean_signed_rpm": round(statistics.mean(signed), 4),
        "median_rpm": round(statistics.median(aligned), 4),
        "std_rpm": round(statistics.stdev(aligned), 4) if len(aligned) > 1 else 0.0,
        "min_rpm": round(min(aligned), 4),
        "max_rpm": round(max(aligned), 4),
        "rise90_ms": rise,
        "tail_samples": len(tail),
    }


def monotonic_lut(points):
    """Invert ascending-sweep PWM -> steady speed; no extrapolation."""
    kept, rejected = [], 0
    for p in sorted(points, key=lambda x: x["pwm"]):
        speed = float(p["mean_rpm"])
        if not math.isfinite(speed) or speed < MIN_RELIABLE_RPM or int(p["pwm"]) == 0:
            rejected += 1
            continue
        if kept and speed <= kept[-1]["rpm"]:
            rejected += 1
            continue
        kept.append({"rpm": round(speed, 2), "pwm": int(p["pwm"])})
    return kept, rejected


def write_header(path: Path, motor: str, direction: str, points) -> None:
    """Use unique symbols/type so four generated headers can be included together."""
    symbol = f"motor_ff_{motor}_{direction}"
    with path.open("w", encoding="utf-8") as f:
        f.write("/* PROVISIONAL characterization data. Verify before enabling feedforward. */\n")
        f.write("#pragma once\n#include <stdint.h>\n\n")
        f.write("#ifndef MOTOR_FF_CAL_POINT_DEFINED\n#define MOTOR_FF_CAL_POINT_DEFINED\n")
        f.write("typedef struct { float rpm; uint16_t pwm; } MotorFFCalPoint;\n#endif\n\n")
        f.write(f"static const MotorFFCalPoint {symbol}_lut[] = {{\n")
        for point in points:
            f.write(f"    {{ {point['rpm']:.2f}f, {point['pwm']}U }},\n")
        f.write("};\n")
        f.write(f"static const uint32_t {symbol}_lut_count = "
                f"sizeof({symbol}_lut) / sizeof({symbol}_lut[0]);\n")


def write_summary(out: Path, records) -> None:
    with (out / "summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=RUN_FIELDS)
        writer.writeheader()
        writer.writerows(records)


def read_summary(out: Path):
    path = out / "summary.csv"
    if not path.exists():
        return []
    records = []
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not set(RUN_FIELDS).issubset(set(reader.fieldnames or ())):
            raise ValueError("Cannot resume: summary is not in dual-motor format")
        for row in reader:
            if row["motor"] not in MOTORS or row["direction"] not in DIRECTIONS or row["sweep"] not in SWEEPS:
                raise ValueError("Invalid motor/direction/sweep in summary")
            row["pwm"] = int(row["pwm"])
            row["repeat"] = int(row["repeat"])
            for field in ("mean_rpm", "mean_signed_rpm", "median_rpm", "std_rpm", "min_rpm", "max_rpm"):
                row[field] = float(row[field])
            row["rise90_ms"] = float(row["rise90_ms"]) if row["rise90_ms"] else None
            row["tail_samples"] = int(row["tail_samples"])
            if not (out / row["file"]).is_file():
                raise ValueError(f"Raw CSV missing; refuse to silently resume: {row['file']}")
            records.append(row)
    return records


def plot(out: Path, records, motor: str, direction: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib unavailable; skipping plots")
        return
    fig, ax = plt.subplots(figsize=(8, 5))
    for sweep, marker in (("up", "o"), ("down", "s")):
        samples = [r for r in records if r["motor"] == motor and r["direction"] == direction and r["sweep"] == sweep]
        if not samples:
            continue
        groups = {}
        for rec in samples:
            groups.setdefault(rec["pwm"], []).append(rec["mean_rpm"])
        levels = sorted(groups)
        means = [statistics.mean(groups[pwm]) for pwm in levels]
        scatter = [statistics.stdev(groups[pwm]) if len(groups[pwm]) > 1 else 0.0 for pwm in levels]
        ax.errorbar(levels, means, yerr=scatter, fmt=marker + "-", capsize=2, label=f"{sweep} (between runs)")
    ax.set(xlabel="PWM compare counts (not percent)", ylabel="Speed along requested direction (RPM)",
           title=f"{motor.title()} motor, {direction} rotation")
    ax.grid(alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out / f"{motor}_{direction}.png", dpi=160)
    plt.close(fig)


def build_reports(out: Path, records) -> None:
    if not records:
        print("No completed measurements to report.")
        return
    write_summary(out, records)
    for motor in MOTORS:
        for direction in DIRECTIONS:
            group = [r for r in records if r["motor"] == motor and r["direction"] == direction]
            if not group:
                continue
            plot(out, records, motor, direction)
            by_pwm = {}
            for rec in group:
                if rec["sweep"] == "up":
                    by_pwm.setdefault(rec["pwm"], []).append(rec["mean_rpm"])
            points = [{"pwm": p, "mean_rpm": statistics.mean(vals)} for p, vals in sorted(by_pwm.items())]
            lut, rejected = monotonic_lut(points)
            stem = f"motor_ff_{motor}_{direction}"
            result = {
                "motor": motor, "physical_direction": direction,
                "source": "completed ascending-order fixed-PWM runs only",
                "provisional": True, "speed_unit": "RPM magnitude (positive in requested direction)",
                "pwm_unit": "timer compare counts", "min_reliable_rpm": MIN_RELIABLE_RPM,
                "rejected_non_monotonic_or_stalled": rejected,
                "note": "No extrapolation; verify voltage, load, encoder sign and each point before integration.",
                "points": lut,
            }
            (out / f"{stem}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
            if len(lut) >= 2:
                write_header(out / f"{stem}.h", motor, direction, lut)
                print(f"  {motor}/{direction}: {len(lut)} LUT points; skipped {rejected} points")
            else:
                print(f"  {motor}/{direction}: insufficient valid ascending points for C header")
                (out / f"{stem}.h").unlink(missing_ok=True)
    print(f"Reports saved in: {out}")


def pwm_levels(min_pwm: int, max_pwm: int, step: int):
    levels = list(range(min_pwm, max_pwm + 1, step))
    if levels[-1] != max_pwm:
        levels.append(max_pwm)
    return levels


def make_schedule(settings):
    levels = pwm_levels(settings["min_pwm"], settings["max_pwm"], settings["step"])
    return [
        (motor, direction, sweep, pwm, repeat)
        for motor in settings["motors"]
        for direction in settings["directions"]
        for repeat in range(1, settings["repeats"] + 1)
        for sweep, sequence in (("up", levels), ("down", list(reversed(levels))))
        for pwm in sequence
    ]


def settings_from_args(args):
    return {key: getattr(args, key) for key in (
        "min_pwm", "max_pwm", "step", "duration_ms", "settle_ms", "repeats",
        "motors", "directions", "left_forward_sign", "right_forward_sign", "max_observed_rpm",
    )}


def check_settings(s):
    if not (0 <= s["min_pwm"] <= s["max_pwm"] <= 999 and s["step"] > 0
            and 1 <= s["repeats"] <= 20
            and 1000 <= s["duration_ms"] <= 15000
            and 0 <= s["settle_ms"] <= s["duration_ms"] - 500
            and s["max_observed_rpm"] > 0 and math.isfinite(s["max_observed_rpm"])
            and s["left_forward_sign"] in (-1, 1) and s["right_forward_sign"] in (-1, 1)
            and bool(s["motors"]) and bool(s["directions"])
            and all(v in MOTORS for v in s["motors"])
            and all(v in DIRECTIONS for v in s["directions"])):
        raise ValueError("Invalid PWM bounds, sample settings, motor selection or encoder signs")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--motors", nargs="+", choices=MOTORS, default=list(MOTORS))
    parser.add_argument("--directions", nargs="+", choices=DIRECTIONS, default=list(DIRECTIONS))
    parser.add_argument("--left-forward-sign", type=int, choices=(-1, 1), default=1,
                        help="Raw encoder sign when LEFT receives FWD; verify physically")
    parser.add_argument("--right-forward-sign", type=int, choices=(-1, 1), default=1,
                        help="Raw encoder sign when RIGHT receives FWD; verify physically")
    parser.add_argument("--min-pwm", type=int, default=150)
    parser.add_argument("--max-pwm", type=int, default=300)
    parser.add_argument("--step", type=int, default=25)
    parser.add_argument("--duration-ms", type=int, default=4000)
    parser.add_argument("--settle-ms", type=int, default=2500)
    parser.add_argument("--cooldown-s", type=float, default=7.5)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--check-every", type=int, default=10)
    parser.add_argument("--max-observed-rpm", type=float, default=750.0)
    parser.add_argument("--output", type=Path, default=Path("analysis/ff_characterization"))
    parser.add_argument("--resume", type=Path, help="Continue an existing dual-motor session")
    parser.add_argument("--report-only", type=Path, help="Recreate reports from an existing session")
    parser.add_argument("--dry-run", action="store_true", help="Print schedule; never open serial port")
    args = parser.parse_args(argv)
    if args.resume and args.report_only:
        parser.error("Use --resume or --report-only, not both")
    if args.cooldown_s < 0 or not math.isfinite(args.cooldown_s) or args.check_every < 1:
        parser.error("Invalid cooldown or inspection interval")
    try:
        if args.report_only:
            if not args.report_only.is_dir():
                raise ValueError("Report directory does not exist")
            build_reports(args.report_only, read_summary(args.report_only))
            return 0
        if args.resume:
            out = args.resume
            settings_path = out / "session_config.json"
            if not settings_path.is_file():
                raise ValueError("Resume requires session_config.json from this dual-motor script")
            settings = json.loads(settings_path.read_text(encoding="utf-8"))
            check_settings(settings)
            records = read_summary(out)
            print("Resuming saved experiment configuration; sweep options on CLI are ignored.")
        else:
            settings = settings_from_args(args)
            check_settings(settings)
            out = args.output / datetime.now().strftime("%Y%m%d_%H%M%S")
            records = []
        schedule = make_schedule(settings)
        done = [(r["motor"], r["direction"], r["sweep"], r["pwm"], r["repeat"]) for r in records]
        if len(set(done)) != len(done) or any(item not in schedule for item in done):
            raise ValueError("Resume summary has duplicate or out-of-schedule records")
        remaining = [item for item in schedule if item not in set(done)]
        print(f"Plan: {len(schedule)} runs; {len(done)} completed; {len(remaining)} remaining")
        print("Each run starts from rest; up/down are test orders, NOT continuous ramping.")
        print("Verify BOTH physical wheel directions and expected encoder signs with short supervised tests.")
        print("STM32 deadline and independent motor-power cutoff required; UART STOP is best effort.")
        if args.dry_run:
            for i, (motor, direction, sweep, pwm, repeat) in enumerate(remaining, 1):
                print(f"{i:3d}  {motor:5s} {direction:7s} {sweep:4s} PWM={pwm:3d} repeat={repeat}")
            return 0
        if not remaining:
            build_reports(out, records)
            return 0
        if input("Wheels secured, voltage/current verified, cutoff available, operator present? Type YES: ").strip() != "YES":
            print("Cancelled; no motor commands sent.")
            return 1
        out.mkdir(parents=True, exist_ok=bool(args.resume))
        (out / "raw").mkdir(exist_ok=True)
        if not args.resume:
            (out / "session_config.json").write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
        print(f"Session directory: {out}")
        serial = serial_module()
        try:
            with serial.Serial(args.port, args.baud, timeout=.15, write_timeout=2) as port:
                port.reset_input_buffer()
                # Request a known idle state. Firmware must enforce shutdown itself.
                stop(port)
                time.sleep(0.25)
                for index, (motor, direction, sweep, pwm, repeat) in enumerate(remaining, 1):
                    if index > 1 and (index - 1) % args.check_every == 0:
                        stop(port)
                        if input("Confirm both motors stopped and inspect driver temperature. Type YES: ").strip() != "YES":
                            print("Operator ended experiment.")
                            break
                    print(f"[{index}/{len(remaining)}] {motor}/{direction}/{sweep} PWM={pwm} repeat={repeat}", flush=True)
                    # Clear stale ACKs only while motors should be idle.
                    port.reset_input_buffer()
                    expected = sign_for(motor, direction, settings["left_forward_sign"], settings["right_forward_sign"])
                    try:
                        rows = run_pwm(port, motor, direction, pwm, settings["duration_ms"],
                                       expected, settings["max_observed_rpm"])
                    finally:
                        stop(port)
                    subdir = out / "raw" / f"{motor}_{direction}"
                    subdir.mkdir(parents=True, exist_ok=True)
                    filename = f"{sweep}_pwm{pwm}_r{repeat}.csv"
                    filepath = subdir / filename
                    with filepath.open("x", newline="", encoding="utf-8") as f:
                        writer = csv.writer(f)
                        writer.writerow(HEADER.split(","))
                        writer.writerows(rows)
                    rec = dict(motor=motor, direction=direction, sweep=sweep, pwm=pwm,
                               repeat=repeat, file=filepath.relative_to(out).as_posix(),
                               **summarize(rows, settings["settle_ms"], settings["duration_ms"], expected))
                    records.append(rec)
                    write_summary(out, records)
                    print(f"  speed {rec['mean_rpm']:.2f} RPM | signed {rec['mean_signed_rpm']:+.2f} RPM | std {rec['std_rpm']:.2f}")
                    time.sleep(args.cooldown_s)
        except (KeyboardInterrupt, TimeoutError, RuntimeError, OSError, serial.SerialException) as exc:
            print(f"\nSweep interrupted: {exc}")
            print("Physically confirm both motors stopped; UART STOP alone cannot guarantee this.")
            print("Do not automatically reconnect or restart without inspecting the hardware.")
        finally:
            build_reports(out, records)
            finished = len({(r["motor"], r["direction"], r["sweep"], r["pwm"], r["repeat"]) for r in records})
            print(f"Saved {finished}/{len(schedule)} completed measurements")
            if finished < len(schedule):
                print(f'After inspection, resume with: python analysis/motor_ff_characterize.py --port {args.port} --resume "{out}"')
        return 0 if finished == len(schedule) else 1
    except (ValueError, OSError, RuntimeError, KeyError, json.JSONDecodeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
