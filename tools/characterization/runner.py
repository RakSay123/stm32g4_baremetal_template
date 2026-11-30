"""Bounded serial experiment client. Simulation never opens a serial port."""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import random
import subprocess
import time


FIELDS = ["timestamp_ms", "run_id", "sequence", "motor", "direction", "leg",
          "pwm", "interval_ms", "rpm", "delta_count"]
MOTORS = ("left", "right")
DIRECTIONS = ("forward", "reverse")


class ProtocolError(RuntimeError):
    pass


@dataclass(frozen=True)
class Config:
    pwm_min: int = 0
    pwm_max: int = 300
    pwm_step: int = 25
    settle_ms: int = 1000
    sample_ms: int = 3000
    period_ms: int = 100
    stop_ms: int = 700
    max_rpm: int = 1500

    def validate(self, pwm_limit=999):
        if not (0 <= self.pwm_min <= 100 and self.pwm_min <= self.pwm_max <= pwm_limit):
            raise ValueError("PWM must begin at 0..100 and remain within firmware limit")
        if not 1 <= self.pwm_step <= pwm_limit or (self.pwm_max - self.pwm_min) % self.pwm_step:
            raise ValueError("PWM step must be positive and divide the sweep range")
        if not 500 <= self.settle_ms <= 10000 or not 500 <= self.stop_ms <= 5000:
            raise ValueError("Settling/stop duration out of bounds")
        if not (20 <= self.period_ms <= 200 and 2000 <= self.sample_ms <= 10000
                and self.sample_ms % self.period_ms == 0
                and self.sample_ms // self.period_ms >= 20):
            raise ValueError("Sampling needs >=20 periods in a 2..10 second window")
        if not 50 <= self.max_rpm <= 3000:
            raise ValueError("RPM limit must be 50..3000")
        points = len(self.pwms())
        # Firmware applies a five-second stopped-wheel deadline on every restart.
        if points * (2 * (self.settle_ms + self.sample_ms) + 5000) + 5000 > 1800000:
            raise ValueError("Sweep exceeds conservative 30-minute bound")

    def pwms(self):
        return list(range(self.pwm_min, self.pwm_max + 1, self.pwm_step))

    def points(self):
        return [(0, p) for p in self.pwms()] + [(1, p) for p in reversed(self.pwms())]


class SerialTransport:
    def __init__(self, port, baud):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("Install pyserial before using hardware") from exc
        self.serial = serial.Serial(port, baudrate=baud, timeout=0, write_timeout=0.25)
        self.buffer = bytearray()

    def write(self, line):
        data = (line + "\n").encode("ascii")
        if self.serial.write(data) != len(data):
            raise ProtocolError("Short serial write")

    def read_line(self):
        self.buffer.extend(self.serial.read(min(self.serial.in_waiting, 4096)))
        if len(self.buffer) > 4096:
            raise ProtocolError("Receive buffer overflow")
        if b"\n" not in self.buffer:
            return None
        raw, _, rest = self.buffer.partition(b"\n")
        self.buffer = bytearray(rest)
        if len(raw) > 255:
            raise ProtocolError("Oversized telemetry frame")
        try:
            return raw.rstrip(b"\r").decode("ascii")
        except UnicodeDecodeError as exc:
            raise ProtocolError("Non-ASCII telemetry") from exc

    def close(self):
        self.serial.close()


class Simulator:
    """Deterministic count-quantized roller model behind the real wire protocol.

    Virtual MCU timestamps advance without wall-clock waits. No physical model
    fidelity is claimed: this fixture validates acquisition and processing only.
    """
    def __init__(self, seed=474):
        self.queue = []
        self.config = None
        self.stream = None
        self.ms = 0
        self.rng = random.Random(seed)
        self.closed = False

    def write(self, line):
        parts = line.split()
        cmd, ident = parts[0], int(parts[1])
        if cmd == "HELLO":
            self.queue += [f"ACK,{ident},HELLO", "INFO,1,999,840,840,0,999,16000000,0,0,0,0"]
        elif cmd == "CONFIG":
            self.motor, self.direction = map(int, parts[2:4])
            self.config = Config(*map(int, parts[4:]))
            self.config.validate()
            self.queue.append(f"ACK,{ident},CONFIG")
        elif cmd == "START":
            if self.config is None or self.stream is not None:
                self.queue.append(f"ERR,{ident},STATE")
            else:
                self.queue.append(f"ACK,{ident},START")
                self.stream = self._experiment(ident)
        elif cmd == "STOP":
            self.stream = None
            self.queue.append(f"ACK,{ident},STOP")
        elif cmd == "PING":
            self.queue.append(f"ACK,{ident},PING")
        else:
            self.queue.append(f"ERR,{ident},COMMAND")

    def _experiment(self, run):
        cfg, seq = self.config, 0
        motor, direction = self.motor, self.direction
        sign = -1 if direction else 1
        moving = False
        for leg, pwm in cfg.points():
            self.ms += cfg.settle_ms + (cfg.stop_ms if leg == 0 else 0)
            if leg == 0:
                moving = pwm >= (100 + motor * 8 + direction * 6)
            else:
                moving = moving and pwm >= (65 + motor * 5 + direction * 4)
            speed = max(0, (pwm - 45) * (0.48 - motor * .025 - direction * .012)) if moving else 0
            rpms = []
            for _ in range(cfg.sample_ms // cfg.period_ms):
                self.ms += cfg.period_ms
                rpm = sign * max(0, speed + self.rng.gauss(0, .7)) if moving else 0
                count = round(rpm * 840 * cfg.period_ms / 60000)
                mrpm = round(count * 60000000 / (840 * cfg.period_ms))
                rpms.append(mrpm)
                seq += 1
                yield f"DATA,{run},{seq},{motor},{direction},{leg},{pwm},{self.ms & 0xffffffff},{cfg.period_ms},{mrpm},{count}"
            import statistics
            mean = round(statistics.mean(rpms))
            std = round(statistics.stdev(rpms))
            yield f"POINT,{run},{motor},{direction},{leg},{pwm},{len(rpms)},{mean},{std}"
        yield f"DONE,{run}"

    def read_line(self):
        if self.queue:
            return self.queue.pop(0)
        if self.stream is not None:
            try:
                return next(self.stream)
            except StopIteration:
                self.stream = None
        return None

    def close(self):
        self.closed = True


def integers(parts, expected):
    if len(parts) != expected:
        raise ProtocolError(f"Wrong field count: {','.join(parts)}")
    try:
        return [int(x) for x in parts[1:]]
    except ValueError as exc:
        raise ProtocolError("Non-integer protocol field") from exc


class Client:
    def __init__(self, transport, clock=time.monotonic):
        self.transport, self.clock = transport, clock
        self.ident = 0
        self.pending = {}
        self.last_ping = clock()
        self.last_received = clock()
        self.hardware = None

    def send(self, command, *args):
        self.ident += 1
        ident = self.ident
        self.transport.write(" ".join(map(str, [command, ident, *args])))
        self.pending[ident] = (command, self.clock())
        return ident

    def poll(self):
        now = self.clock()
        if now - self.last_ping >= .25:
            self.last_ping = now
            self.send("PING")
        if any(now - sent > .8 for _, sent in self.pending.values()):
            raise ProtocolError("Acknowledgment timeout")
        if now - self.last_received > 1.0:
            raise ProtocolError("Firmware telemetry/heartbeat lost")
        line = self.transport.read_line()
        if line is None:
            time.sleep(.001)
            return None
        self.last_received = now
        parts = line.split(",")
        if parts[0] == "ERR":
            raise ProtocolError(f"Firmware error: {line}")
        if parts[0] == "ACK":
            if len(parts) != 3:
                raise ProtocolError("Malformed ACK")
            try:
                ident = int(parts[1])
            except ValueError as exc:
                raise ProtocolError("Malformed ACK id") from exc
            expected = self.pending.pop(ident, None)
            if expected is None or expected[0] != parts[2]:
                raise ProtocolError("Unexpected or duplicate ACK")
        return parts

    def command(self, name, *args):
        ident = self.send(name, *args)
        while ident in self.pending:
            parts = self.poll()
            if parts is not None and parts[0] != "ACK":
                raise ProtocolError(f"Unexpected message while waiting for {name}: {parts}")
        return ident

    def hello(self):
        self.command("HELLO")
        while True:
            parts = self.poll()
            if parts is None or parts[0] == "ACK":
                continue
            if parts[0] != "INFO":
                raise ProtocolError("Expected INFO handshake (wrong firmware or reset)")
            values = integers(parts, 12)
            keys = ["protocol", "pwm_max", "cpr_left", "cpr_right", "psc", "arr", "clock_hz",
                    "motor_inverted_left", "motor_inverted_right", "encoder_inverted_left", "encoder_inverted_right"]
            # INFO has 11 numeric fields after its tag.
            self.hardware = dict(zip(keys, values))
            if self.hardware["protocol"] != 1:
                raise ProtocolError("Unsupported protocol version")
            if not (0 < self.hardware["pwm_max"] <= self.hardware["arr"] <= 65535
                    and 0 <= self.hardware["psc"] <= 65535
                    and 0 < self.hardware["cpr_left"] <= 0xffffffff
                    and 0 < self.hardware["cpr_right"] <= 0xffffffff
                    and 0 < self.hardware["clock_hz"] <= 170000000
                    and all(self.hardware[k] in (0, 1) for k in keys[7:])):
                raise ProtocolError("Invalid firmware hardware configuration")
            return self.hardware

    def experiment(self, cfg, motor, direction, writer, on_point=None):
        self.command("CONFIG", motor, direction, *asdict(cfg).values())
        run = self.command("START")
        points = cfg.points()
        point_index = 0
        sequence = 0
        samples = []
        previous_ms = None
        expected_n = cfg.sample_ms // cfg.period_ms
        deadline = self.clock() + len(points) * ((cfg.settle_ms + cfg.sample_ms + 5000) / 1000) + 10
        while self.clock() < deadline:
            parts = self.poll()
            if parts is None or parts[0] == "ACK":
                continue
            tag = parts[0]
            if tag == "DATA":
                vals = integers(parts, 11)
                rid, seq, mid, dr, leg, pwm, ms, dt, mrpm, delta = vals
                if point_index >= len(points) or (rid, mid, dr, leg, pwm) != (run, motor, direction, *points[point_index]):
                    raise ProtocolError("DATA experiment/point identity mismatch")
                if seq != sequence + 1 or len(samples) >= expected_n:
                    raise ProtocolError("Missing, duplicate, or extra sample")
                if not 0 <= ms <= 0xffffffff or not cfg.period_ms <= dt <= cfg.period_ms + 5:
                    raise ProtocolError("Invalid sample timing")
                if previous_ms is not None and not 0 < ((ms - previous_ms) & 0xffffffff) < 1800000:
                    raise ProtocolError("Non-monotonic MCU time or reset")
                if samples and ((ms - previous_ms) & 0xffffffff) != dt:
                    raise ProtocolError("Sample timestamp/interval mismatch")
                if abs(mrpm) > cfg.max_rpm * 1000:
                    raise ProtocolError("RPM bound exceeded")
                cpr = self.hardware["cpr_left" if motor == 0 else "cpr_right"]
                inv = self.hardware["encoder_inverted_left" if motor == 0 else "encoder_inverted_right"]
                expected_rpm = delta * 60000000 / (cpr * dt) * (-1 if inv else 1)
                if abs(mrpm - expected_rpm) > 2:
                    raise ProtocolError("Encoder count/RPM inconsistency")
                sequence, previous_ms = seq, ms
                samples.append(mrpm / 1000)
                writer.writerow(dict(zip(FIELDS, [ms, run, seq, MOTORS[motor], DIRECTIONS[direction],
                    "ascend" if leg == 0 else "descend", pwm, dt, mrpm / 1000, delta])))
            elif tag == "POINT":
                import statistics
                rid, mid, dr, leg, pwm, n, mean, std = integers(parts, 9)
                if point_index >= len(points) or (rid, mid, dr, leg, pwm) != (run, motor, direction, *points[point_index]):
                    raise ProtocolError("POINT identity mismatch")
                if n != expected_n or len(samples) != n:
                    raise ProtocolError("Incomplete measurement window")
                if abs(mean / 1000 - statistics.mean(samples)) > .01 or abs(std / 1000 - statistics.stdev(samples)) > .02:
                    raise ProtocolError("Firmware/host statistics disagree")
                point_index += 1
                samples = []
                if on_point:
                    on_point()
            elif tag == "DONE":
                if integers(parts, 2) != [run] or point_index != len(points) or samples:
                    raise ProtocolError("Premature or mismatched DONE")
                return
            else:
                raise ProtocolError(f"Unexpected telemetry (possible MCU reset): {parts}")
        raise ProtocolError("Experiment duration timeout")


def _acquire_impl(output, cfg, *, simulated, transport, metadata=None):
    cfg.validate()
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    client = Client(transport)
    doc = {"schema_version": 1, "simulated": simulated, "complete": False,
           "created_utc": datetime.now(timezone.utc).isoformat(), "config": asdict(cfg),
           "experiment": metadata or {}, "hardware": None, "error": None}
    try:
        doc["git_revision"] = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True,
                                                       stderr=subprocess.DEVNULL).strip()
        doc["git_dirty"] = bool(subprocess.check_output(["git", "status", "--porcelain"],
                                text=True, stderr=subprocess.DEVNULL).strip())
    except (OSError, subprocess.CalledProcessError):
        doc["git_revision"] = None
        doc["git_dirty"] = None
    doc["revision_scope"] = "Host working tree only; not an attestation of the flashed firmware image"
    meta_path = output / "metadata.json"
    meta_path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    try:
        client.command("STOP")
        doc["hardware"] = client.hello()
        cfg.validate(doc["hardware"]["pwm_max"])
        for motor in range(2):
            for direction in range(2):
                client.command("STOP")
                path = output / f"{MOTORS[motor]}_{DIRECTIONS[direction]}.csv"
                with path.open("x", newline="", encoding="utf-8") as file:
                    writer = csv.DictWriter(file, fieldnames=FIELDS)
                    writer.writeheader()
                    client.experiment(cfg, motor, direction, writer, file.flush)
        client.command("STOP")
        doc["complete"] = True
    except BaseException as exc:
        doc["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        doc["raw_sha256"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in sorted(output.glob("*.csv"))}
        meta_path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return doc


def acquire(output, cfg, *, simulated, transport, metadata=None):
    """Own transport lifetime even if config validation or file creation fails."""
    try:
        return _acquire_impl(output, cfg, simulated=simulated, transport=transport, metadata=metadata)
    finally:
        try:
            # This final untracked ID is valid for firmware and cannot collide
            # with normal experiment IDs. ACK need not be received before close.
            # Heartbeat shutdown remains independent if the final write fails.
            transport.write("STOP 2147483647")
        except Exception:
            pass
        try:
            transport.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true")
    mode.add_argument("--port")
    parser.add_argument("--allow-motion", action="store_true", help="Explicitly approve physical movement for this run")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", type=Path, required=True, help="New run directory (must not exist)")
    parser.add_argument("--loading", required=True, help="Roller setup, wheel attachment, preload and fixture identification")
    parser.add_argument("--supply-voltage", type=float, required=True)
    parser.add_argument("--notes", default="")
    for key, value in asdict(Config()).items():
        parser.add_argument("--" + key.replace("_", "-"), type=int, default=value)
    args = parser.parse_args()
    if args.port and not args.allow_motion:
        parser.error("Hardware runs require --allow-motion; obtain operator approval first")
    if not math.isfinite(args.supply_voltage) or args.supply_voltage <= 0:
        parser.error("Supply voltage must be finite and positive")
    cfg = Config(**{k: getattr(args, k) for k in asdict(Config())})
    try:
        cfg.validate()
        if args.out.exists():
            raise FileExistsError(args.out)
        transport = Simulator() if args.simulate else SerialTransport(args.port, args.baud)
        acquire(args.out, cfg, simulated=args.simulate, transport=transport,
                metadata={"loading": args.loading, "supply_voltage": args.supply_voltage,
                          "notes": args.notes, "port": args.port, "baud": args.baud})
    except (ValueError, OSError, RuntimeError) as exc:
        parser.exit(1, f"Characterization failed: {exc}\n")
    print(f"Saved {'SIMULATED' if args.simulate else 'hardware'} measurements to {args.out}")


if __name__ == "__main__":
    main()
