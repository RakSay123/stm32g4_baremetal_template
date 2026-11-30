"""Hardware-free acquisition, protocol, quality and preservation checks."""
import csv
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from runner import Client, Config, Simulator, acquire, ProtocolError
from processor import analyze, process_run, CalibrationError


class MutatingSimulator(Simulator):
    def __init__(self, mutation):
        super().__init__()
        self.mutation, self.mutated, self.stopped = mutation, False, 0

    def write(self, line):
        if line.startswith("STOP "):
            self.stopped += 1
        super().write(line)

    def read_line(self):
        line = super().read_line()
        if line and line.startswith("DATA,") and not self.mutated:
            self.mutated = True
            return self.mutation(line)
        return line


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.cfg = Config(pwm_max=200, pwm_step=25, sample_ms=2000)

    def tearDown(self):
        self.temp.cleanup()

    def run_sim(self, name="raw", transport=None):
        path = self.root / name
        acquire(path, self.cfg, simulated=True, transport=transport or Simulator(),
                metadata={"loading": "synthetic fixture", "supply_voltage": 6})
        return path

    def test_full_four_direction_workflow(self):
        raw = self.run_sim()
        saved = {p.name: p.read_bytes() for p in raw.iterdir()}
        result = process_run(raw, self.root / "processed", "forward")
        self.assertTrue(result["valid"])
        self.assertEqual(len(result["datasets"]), 4)
        for name, report in result["datasets"].items():
            self.assertGreater(report["breakaway"]["observed_pwm"], report["sustaining"]["observed_pwm"])
            self.assertTrue((self.root / "processed" / f"{name}.svg").exists())
        header = (self.root / "processed" / "motor_calibration.h").read_text()
        self.assertIn("MOTOR_FEEDFORWARD_LUT_t left_forward_lut", header)
        self.assertIn("SIMULATED", header)
        self.assertEqual(saved, {p.name: p.read_bytes() for p in raw.iterdir()})

    def test_no_overwrite(self):
        raw = self.run_sim()
        with self.assertRaises(FileExistsError):
            self.run_sim()
        process_run(raw, self.root / "processed", "reverse")
        with self.assertRaises(FileExistsError):
            process_run(raw, self.root / "processed", "reverse")

    def test_malformed_telemetry_stops_and_preserves_partial(self):
        simulator = MutatingSimulator(lambda _: "DATA,invalid")
        with self.assertRaises(ProtocolError):
            self.run_sim(transport=simulator)
        metadata = json.loads((self.root / "raw" / "metadata.json").read_text())
        self.assertFalse(metadata["complete"])
        self.assertTrue(simulator.closed)
        self.assertGreaterEqual(simulator.stopped, 3)
        with self.assertRaises(CalibrationError):
            process_run(self.root / "raw", self.root / "bad", "forward")

    def test_lost_sample_rejected(self):
        def mutate(line):
            parts = line.split(",")
            parts[2] = "2"
            return ",".join(parts)
        with self.assertRaises(ProtocolError):
            self.run_sim(transport=MutatingSimulator(mutate))

    def test_count_rpm_inconsistency_rejected(self):
        def mutate(line):
            parts = line.split(",")
            parts[-1] = "100"
            return ",".join(parts)
        with self.assertRaises(ProtocolError):
            self.run_sim(transport=MutatingSimulator(mutate))

    def test_no_motion_does_not_invent_lut(self):
        raw = self.run_sim()
        with (raw / "left_forward.csv").open(newline="") as file:
            rows = list(csv.DictReader(file))
        for row in rows:
            row["rpm"], row["delta_count"] = "0", "0"
        report = analyze(rows, self.cfg)
        self.assertFalse(report["valid"])
        self.assertIsNone(report["breakaway"]["observed_pwm"])
        self.assertEqual(report["lut"], [])

    def test_nonfinite_wrong_direction_and_nonmonotonic_rejected(self):
        raw = self.run_sim()
        with (raw / "left_forward.csv").open(newline="") as file:
            rows = list(csv.DictReader(file))
        for row in rows:
            if row["pwm"] == "200":
                row["rpm"] = "10"
        self.assertTrue(any("nonmonotonic" in err for err in analyze(rows, self.cfg)["errors"]))
        rows[-1]["rpm"] = "nan"
        self.assertTrue(any("nonfinite" in err for err in analyze(rows, self.cfg)["errors"]))
        rows[-1]["rpm"] = "-30"
        self.assertTrue(any("wrong_direction" in err for err in analyze(rows, self.cfg)["errors"]))

    def test_invalid_config_rejected_before_transport(self):
        for cfg in [Config(pwm_min=150), Config(period_ms=201), Config(sample_ms=1000),
                    Config(pwm_step=0), Config(pwm_max=0, pwm_step=1000),
                    Config(pwm_max=301), Config(max_rpm=4000)]:
            with self.assertRaises(ValueError):
                cfg.validate()

    def test_modified_raw_hash_rejected(self):
        raw = self.run_sim()
        with (raw / "left_forward.csv").open("a") as file:
            file.write("broken\n")
        with self.assertRaises(CalibrationError):
            process_run(raw, self.root / "processed", "forward")

    def test_heartbeat_and_ack_timeout(self):
        now = [0.0]
        sim = Simulator()
        client = Client(sim, clock=lambda: now[0])
        now[0] = .26
        self.assertEqual(client.poll()[2], "PING")
        self.assertFalse(client.pending)
        client.send("HELLO")
        now[0] = 1.1
        with self.assertRaisesRegex(ProtocolError, "Acknowledgment timeout"):
            client.poll()

    def test_firmware_reset_frame_rejected(self):
        simulator = MutatingSimulator(lambda _: "INFO,1,999,840,840,0,999,16000000,0,0,0,0")
        with self.assertRaisesRegex(ProtocolError, "possible MCU reset"):
            self.run_sim(transport=simulator)

    def test_quality_failure_saves_diagnostics_without_header(self):
        raw = self.run_sim()
        path = raw / "left_forward.csv"
        with path.open(newline="") as file:
            reader = csv.DictReader(file)
            fields, rows = reader.fieldnames, list(reader)
        for row in rows:
            row["rpm"] = str(-float(row["rpm"]))
            row["delta_count"] = str(-int(row["delta_count"]))
        with path.open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        metadata = json.loads((raw / "metadata.json").read_text())
        metadata["raw_sha256"][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        (raw / "metadata.json").write_text(json.dumps(metadata))
        with self.assertRaisesRegex(CalibrationError, "Quality checks failed"):
            process_run(raw, self.root / "rejected", "forward")
        self.assertTrue((self.root / "rejected" / "points.csv").exists())
        self.assertTrue((self.root / "rejected" / "summary.json").exists())
        self.assertFalse((self.root / "rejected" / "motor_calibration.h").exists())

    def test_missing_hash_rejected(self):
        raw = self.run_sim()
        path = raw / "metadata.json"
        metadata = json.loads(path.read_text())
        metadata.pop("raw_sha256")
        path.write_text(json.dumps(metadata))
        with self.assertRaisesRegex(CalibrationError, "hash mismatch"):
            process_run(raw, self.root / "bad", "forward")

    def test_transport_closed_on_pre_capture_failure(self):
        transport = MutatingSimulator(lambda line: line)
        with self.assertRaises(ValueError):
            acquire(self.root / "invalid", Config(pwm_min=500), simulated=True, transport=transport)
        self.assertTrue(transport.closed)
        self.assertEqual(transport.stopped, 1)
        self.run_sim()
        transport = MutatingSimulator(lambda line: line)
        with self.assertRaises(FileExistsError):
            acquire(self.root / "raw", self.cfg, simulated=True, transport=transport)
        self.assertTrue(transport.closed)
        self.assertEqual(transport.stopped, 1)


if __name__ == "__main__":
    unittest.main()
