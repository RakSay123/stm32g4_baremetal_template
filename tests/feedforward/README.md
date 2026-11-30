# Native feedforward regression tests

Run `python tests/feedforward/run_native_tests.py` with a native GCC compiler on
PATH, or set `CC` to its executable. This compiles the real feedforward lookup,
motor-controller, PID, DC-motor, and generic motor-driver implementations with
`-Wall -Wextra -Werror`. Only encoder I/O is substituted; no serial port or
hardware is accessed. Build products are placed in a temporary directory.

The assertions cover every original calibration point, the skipped provisional
point, zero and range policies, interpolation, invalid tables (including errors
after the requested segment), independent controller tables, logical encoder
polarity, and logical motor polarity.

After generating calibration artifacts, also run:

```powershell
python tests/feedforward/run_native_tests.py --generated-header path/to/motor_calibration.h
```

The extra test compiles all four direction tables and the two explicit runtime
aliases against the actual public `MOTOR_FEEDFORWARD_LUT_t` and exercises lookup
boundaries. Native tests establish software behavior, not hardware validation.
