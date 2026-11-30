# STM32G474 Bare-Metal Firmware

## Project
Firmware framework for a Rutgers IEEE Micromouse built
around the STM32G474CEU6.

## Architecture
- Peripherals/: CMSIS register-level peripheral drivers
- Devices/: Hardware device abstractions
- Controllers/: PID, feedforward, and motor control
- Algorithms/: Reusable algorithms
- Board/: Pin mappings and device instances
- App/: Application logic and integration tests

## Engineering conventions
- Use C and CMSIS register-level programming.
- Do not introduce STM32 HAL unless explicitly requested.
- Preserve existing APIs unless a refactor is requested.
- Follow existing naming and error-handling conventions.
- Keep peripheral drivers independent of application logic.
- Keep device configuration in Board/device_instances.c.
- Avoid dynamic memory allocation in firmware.
- Explain hardware register changes and their rationale.

## Development workflow
- Inspect relevant code before proposing changes.
- Prefer minimal, modular changes over large rewrites.
- Do not alter motor polarity or pin mappings without approval.
- Review Git diffs before committing.
- Do not automatically flash hardware or modify Git history.
- Document assumptions and provide a hardware test plan.
- Distinguish successful compilation from hardware validation.