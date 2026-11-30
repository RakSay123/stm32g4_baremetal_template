"""Compile and exercise the real C state machine without STM32 hardware."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent

def main():
    compiler = shutil.which("gcc") or shutil.which("clang")
    if not compiler:
        raise SystemExit("Install native GCC or Clang and put it on PATH.")
    with tempfile.TemporaryDirectory(prefix="characterization-native-") as directory:
        executable = Path(directory) / "firmware_tests.exe"
        subprocess.run([
            compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-I" + str(HERE / "stubs"), "-I" + str(ROOT / "App"),
            str(ROOT / "App" / "characterization.c"),
            str(HERE / "firmware_harness.c"), "-lm", "-o", str(executable),
        ], check=True, cwd=ROOT)
        subprocess.run([str(executable)], check=True, cwd=ROOT)

if __name__ == "__main__":
    main()
