# MovingHead modular extraction v0.1 (Blue Pill / unipolar / 1 axis)

Status: **EXPERIMENTAL; host-stub syntax/link checks and simple deterministic host tests passed. NOT compiled against STM32duino and NOT bench or hardware verified.** This is a deliberately conservative first extraction from the user-supplied `BluePill_1Axis_DMX_Unipolar - Copy.txt`, interpreted from its formatted text. Keep the original hardware-proven version untouched and available for rollback.

## What stays the same

- STM32F103C8 Blue Pill, USART1/Serial1 115200 console (PA9/PA10), USART3 RX PB11 through RS-485, 250 kbaud DMX; DMX channel 1 only.
- The original direct-register USART3 polling inside TIM2's 50 kHz interrupt; 1 kHz planner update inside the same timer ISR, same priority call.
- Four-output unipolar full-step coil sequence on PB12..PB15. Use appropriate protected motor driver transistors, NOT direct motor windings.
- The original integer braking-distance ramp, signed velocity, Q16 phase accumulator, travel clamp, startup disabled motor, legacy ASCII commands, and timeout behavior. 0 DMX maps to START and 255 to END, even for reversed ranges.
- Defaults: DMX START=0, END=1400, MIN=50, MAX=1000 full steps/s, ACC=DEC=2000 steps/s^2, max allowable speed=2000 full steps/s, DMX timeout=1000 ms.

## Files/modules

- `MovingHead_Modular_v0_1.ino`: setup/loop and STM32 timer initialization.
- `BoardConfig.h`: compile-time board/feature guard; **AXIS_COUNT must equal 1** until multi-axis work is implemented and tested.
- `FirmwareState.h`: shared legacy state and constants. This temporary shared state is an extraction seam, NOT a finished encapsulated API.
- `DmxReceiver.h/.cpp`: original USART3 register setup, break/start-code/channel-1 state machine, and counters.
- `PositionMapper.h/.cpp`: pure signed integer DMX-to-target mapping and clamp; separately host-testable.
- `ControlRouter.h/.cpp`: existing DMX application/timeout behavior plus legacy safe motor setters. This is a seam for later master UART source selection.
- `MotionPlanner.h/.cpp`: unchanged legacy 1 kHz acceleration/braking/reversal planner.
- `StepScheduler.h/.cpp`: unchanged 50 kHz TIM2 handler calling the driver, DMX receiver and planner in the original order.
- `MotorDriver.h/.cpp`: existing unipolar transistor GPIO sequence and step commit.
- `CommandSerial.h/.cpp`: original interactive serial command parser and status output.
- `original_reference.ino.txt`: unmodified-by-refactor recovered reference program, retained as text only. **Do not rename it to .ino inside the sketch folder** (would cause duplicate definitions).
- `tests/`: host-only tests and minimal mock Arduino API, not board tools.

## Use in Arduino IDE

1. Extract this package into a directory called `MovingHead_Modular_v0_1`.
2. Open `MovingHead_Modular_v0_1.ino` in Arduino IDE. Arduino IDE compiles all `.cpp` files in the sketch directory and sees local `.h` files.
3. Select the official STM32duino STM32F103C8 Blue Pill board and existing known-working clock, serial and upload settings. Record the precise installed STM32duino core version; no version was supplied here.
4. Compile for the actual board; compare build diagnostics and pin allocations against the saved working sketch. **Host-stub tests are NOT a substitute for a real core build.**
5. Bench test with the original wiring. Start with `STATUS`, `ENABLE`, `M1 POS 700`, `M1 POS 0`, DMX 0/255, direction reversal, DMX timeout, and a sustained 250 kbaud DMX stream. Capture motor position/step timing and ISR latency before declaring parity.

## Present limitations and next staged work (from spec 1.1)

- Multi-axis (`AXIS_COUNT` 2..4), 16-channel DMX atomic snapshots, configurable DMX start address/mapping, runtime per-axis backends, admission control and driver event-rate budgets are NOT implemented. Do not lift the AXIS_COUNT guard without completing them.
- The DMX FE detection/USART3 register logic is hardware-specific; this extraction deliberately keeps it with the original TIM2 servicing strategy. Proper full-universe frame completeness/atomic publication remains future work.
- The v1.1 loss-policy discussion suggests holding last target; the **legacy** behavior at DMX timeout instead sets target to the *current software position* for decelerated stop. v0.1 retains legacy behavior, so the mechanism's desired policy remains a design decision.
- The comment in v1.1 calls for hard-real-time stepping to preempt other work. No new timing separation has occurred yet: the planner and DMX polling still run inside the step ISR, matching the baseline. Do not add blocking code to it.
- Optional master UART/polled telemetry, explicit source selection, LCD, limit-switch/hard-stop homing, persistence, STM32G0 board profiles, L293D PWM and A4988 are **not implemented**. They belong in later independently testable modules once this extraction passes bench tests.
- The original `M1 ...` / `ZERO` / `DMX ON` command grammar is retained rather than silently replacing it with the illustrative `AXIS 1 ...` syntax in the specification.

## Host-only validation

Using `g++` and the stub headers under `tests/host_stubs`:
- Each `.cpp` and the `.ino` parses with `-std=c++17 -Wall -Wextra -Werror` (using test stubs).
- All production modules link together and execute mocked startup once.
- `host_test.cpp` checks 1,792 DMX mapping cases (including reversed/signed ranges) against the legacy algorithm, exact endpoints, monotonicity and clamping.
- `host_motion_test.cpp` checks startup disabled, target motions, in-flight reversal, range clamping, immediate stop and disable with 50 kHz tick simulation.

These tests do **not** validate actual USART BREAK detection, timing jitter, pulse widths, interrupt priorities, reliable peripheral setup, current/thermal behavior, or silicon-specific toolchain compatibility. Each requires the stated hardware tests.

## Suggested next pull requests/bench gates

1. Archive exact proven board/core/settings and compare v0.1 on Blue Pill using one-axis unipolar driver. Tag extraction separately, do not overwrite proven code.
2. Expose DMX snapshot (start-address 1..512, up to 16 channels, atomic frames), preserving hardware-specific RX polling until DMX regression passes.
3. Wrap shared state behind coherent snapshot / validated update APIs; maintain ISR atomicity.
4. Add unit-tested fixed-size axis arrays and one additional driver/backend, checking pin conflicts and ISR event budget. Enable AXIS_COUNT=2 only after hardware tests, then 3/4 as applicable.
5. Add separate `SerialTransport`, `DisplayInterface`, `HomingController`, `ConfigStore`, `Diagnostics` implementations as feature-gated modules.
