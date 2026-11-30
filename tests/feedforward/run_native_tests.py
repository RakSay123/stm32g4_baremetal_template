"""Compile and exercise real C LUT/controller/motor code without MCU hardware.

Run from any directory:
    python tests/feedforward/run_native_tests.py
    python tests/feedforward/run_native_tests.py --generated-header PATH/motor_calibration.h
Use CC to select a native GCC-compatible compiler executable (default: gcc).
"""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GENERATED_HEADER = None


def compile_native(sources, output, extra=()):
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if compiler is None:
        raise RuntimeError("Native GCC unavailable; install GCC or set CC to its executable")
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-I", str(HERE / "stubs"), "-I", str(ROOT / "Controllers"),
               "-I", str(ROOT / "Devices"), "-I", str(ROOT / "Algorithms")]
    command += [str(source) for source in sources]
    command += list(extra) + ["-lm", "-o", str(output)]
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError("Native compilation failed:\n" + result.stdout + result.stderr)


class FeedforwardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="micromouse-feedforward-")
        cls.addClassCleanup(cls.temp.cleanup)
        cls.executable = Path(cls.temp.name) / ("checks.exe" if os.name == "nt" else "checks")
        compile_native([
            HERE / "feedforward_harness.c",
            ROOT / "Controllers/motor_feedforward/motor_feedforward.c",
            ROOT / "Controllers/motor_controller/motor_controller.c",
            ROOT / "Algorithms/pid/pid.c",
            ROOT / "Devices/dc_motor/dc_motor.c",
            ROOT / "Devices/motor_driver/motor_driver.c",
        ], cls.executable)

    def run_case(self, case):
        result = subprocess.run([str(self.executable), case], check=True,
                                capture_output=True, text=True)
        self.assertIn("PASS", result.stdout)

    def test_legacy_calibration_unchanged(self):
        self.run_case("legacy")

    def test_interpolation_and_measured_boundaries(self):
        self.run_case("interpolation")

    def test_all_reliable_points_validated_before_lookup(self):
        self.run_case("malformed")

    def test_independent_controller_lookup_and_encoder_polarity(self):
        self.run_case("controllers")

    def test_logical_motor_polarity(self):
        self.run_case("polarity")

    def test_generated_header_compiles_and_looks_up(self):
        if GENERATED_HEADER is None:
            self.skipTest("Pass --generated-header to test generated artifacts")
        header = Path(GENERATED_HEADER).resolve(strict=True)
        source = Path(self.temp.name) / "generated.c"
        source.write_text('''#include <assert.h>
#include <math.h>
#include "motor_feedforward/motor_feedforward.h"
int main(void) {
    const MOTOR_FEEDFORWARD_LUT_t *tables[] = {
        &left_forward_lut, &left_reverse_lut, &right_forward_lut, &right_reverse_lut,
        &runtime_left_lut, &runtime_right_lut
    };
    for (unsigned i = 0; i < sizeof(tables)/sizeof(tables[0]); ++i) {
        const MOTOR_FEEDFORWARD_LUT_t *lut = tables[i];
        assert(lut->count >= 2U);
        assert(lut->first_reliable_index < lut->count);
        float output = -1;
        const unsigned first = lut->first_reliable_index;
        assert(motor_feedforward_get_pwm_from_lut(lut, 0, &output) == MOTOR_FEEDFORWARD_OK && output == 0);
        assert(motor_feedforward_get_pwm_from_lut(lut, lut->points[first].rpm, &output) == MOTOR_FEEDFORWARD_OK);
        assert(output == lut->points[first].pwm);
        assert(motor_feedforward_get_pwm_from_lut(lut, lut->points[lut->count-1].rpm+1, &output) == MOTOR_FEEDFORWARD_ERR);
    }
    return 0;
}
''', encoding="utf-8")
        executable = Path(self.temp.name) / ("generated.exe" if os.name == "nt" else "generated")
        compile_native([source, ROOT / "Controllers/motor_feedforward/motor_feedforward.c"],
                       executable, ["-include", str(header)])
        subprocess.run([str(executable)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generated-header")
    args, unittest_args = parser.parse_known_args()
    GENERATED_HEADER = args.generated_header
    unittest.main(argv=[__file__] + unittest_args, verbosity=2)
