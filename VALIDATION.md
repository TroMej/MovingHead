# Validation record

Validation date: 8 December 2026

## Completed checks

### Firmware syntax

`BluePill_1Axis_DMX_Unipolar.ino` was compiled as GNU C++17 with local STM32/Arduino API stubs and the following flags:

```text
-Wall -Wextra -Werror
```

Result: **PASS**.

This validates C++ syntax and internal type use against the exercised API surface. It is not a substitute for compiling with the selected STM32duino board package.

### Host-side logic tests

`tools/logic_self_test.py` completed successfully.

Covered invariants:

- all 256 DMX values for normal and reversed ranges;
- exact mapping of DMX 0 to START and DMX 255 to STOP;
- monotonic mapping and bounds for positive, negative, reversed, equal and extreme endpoints;
- expected example values for `RANGE 0 1400`;
- 20 us priority-timer period versus the 44 us DMX slot;
- 25 timer ticks per step at the 2000 steps/s ceiling;
- exact one-second phase-accumulator counts at 1, 20, 50, 1000 and 2000 steps/s;
- required PB11-PB15, USART3 and TIM2 priority configuration in the source.

Result: **PASS**.

### Documentation

The DOCX was rendered to eight page images and every page was visually inspected. No clipping, overlap, missing glyphs, broken tables or misplaced headers/footers were observed.

An accessibility audit found no high-severity issues. Medium findings relate to layout-only one-cell warning boxes, the two-column title-page summary, and the footer table not being marked as data-table header rows.

Result: **PASS for delivery**.

### Package

The final ZIP is checked with `unzip -t` after creation. SHA-256 checksums are recorded in `SHA256SUMS.txt` inside the archive.

## Still required on target hardware

- Compile with the installed official STM32duino board package and exact Blue Pill board selection.
- Confirm the selected board exposes `Serial1` on PA9/PA10.
- Verify USART3/DMX timing and break recognition with a real DMX transmitter and, ideally, an oscilloscope or logic analyzer.
- Verify the RS-485 receiver polarity and 3.3 V logic levels.
- Verify winding identification, low-side driver polarity, flyback network and thermal margins.
- Start unloaded at reduced speed and confirm direction, range, acceleration, deceleration, reversal and signal-loss behavior.
- Confirm that no target-specific library or interrupt changes make the 50 kHz TIM2 service exceed its timing budget.
