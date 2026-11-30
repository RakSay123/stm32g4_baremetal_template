# Native firmware characterization tests

Run from the repository root with Python 3 and native GCC or Clang on PATH:

```powershell
python tests/characterization/run_native_tests.py
```

This compiles the **real** `App/characterization.c` with warnings treated as
errors. Only its board boundary is mocked: a serial queue, motor/PWM commands,
standby, and encoder measurement calls. It does not open a serial port, invoke
OpenOCD, flash the MCU, or move physical motors. The executable is created in a
temporary directory and removed after the test.

The suite checks boot shutdown, acknowledgments before movement, command and
configuration rejection, complete ascending/from-rest and descending sweeps
for both motors and directions, sample sequence and statistics, encoder epoch,
safe stop/rearm, heartbeat expiry, malformed and overflowing RX, full TX queue,
UART/encoder/actuator failure, RPM limits, wrong direction, missed sampling
deadlines, stationary confirmation timeout, and 32-bit timestamp rollover.

The mocked encoder has no inertia. These tests establish application protocol
and state-machine behavior, not actual MCU timing, encoder correctness,
electrical operation, mechanical stopping time, or hardware validation.
