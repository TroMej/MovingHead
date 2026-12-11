# Blue Pill 1-axis DMX unipolar stepper test project

This STM32duino test project controls one four-phase unipolar stepper motor and uses DMX512 channel 1 as the position command.

- **Target:** STM32F103C8/C6 Blue Pill with the official STM32duino core
- **Motor outputs:** PB12, PB13, PB14, PB15
- **DMX input:** PB11 / USART3 RX, through an external RS-485 receiver
- **Command console:** USART1 at 115200 bit/s, PA9 TX and PA10 RX
- **Motion:** absolute position, minimum/maximum speed, acceleration, deceleration and controlled reversal
- **DMX mapping:** value 0 maps exactly to `START`; value 255 maps exactly to `STOP`

## Files

- `BluePill_1Axis_DMX_Unipolar.ino` - complete Arduino sketch
- `BluePill_1Axis_DMX_Unipolar_Documentation.docx` - wiring, architecture, commands and commissioning guide
- `SERIAL_COMMANDS.txt` - printable command summary
- `VALIDATION.md` - checks performed before packaging
- `tools/logic_self_test.py` - host-side tests for the DMX mapping and motion constraints

## Electrical connections

### DMX receiver

A DMX cable carries differential RS-485 signals. **Do not connect DMX D+ or D- directly to PB11.** Use a 3.3 V RS-485 receiver/transceiver such as a MAX3485/SP3485-class device.

| DMX receiver | Connection |
|---|---|
| A/B (or D+/D-, according to the receiver datasheet) | DMX differential pair |
| RO | PB11 |
| /RE | Low (receiver enabled) |
| DE | Low (transmitter disabled) |
| VCC | 3.3 V for a 3.3 V part |
| GND | Blue Pill GND and controller common |

Use a 120 ohm termination across the DMX pair only at the end of the bus. Check A/B naming against the actual transceiver datasheet because manufacturers do not use the labels consistently.

### Unipolar motor driver

PB12-PB15 are logic signals only. Each must drive a protected low-side transistor or MOSFET stage.

| Blue Pill pin | Winding connection (through driver) |
|---|---|
| PB12 | Phase A, end 1 (A1) |
| PB13 | Phase A, end 2 (A2) |
| PB14 | Phase B, end 1 (B1) |
| PB15 | Phase B, end 2 (B2) |

Connect both winding centre taps to the motor supply. Fit suitable flyback paths and supply decoupling. Never power a winding from an STM32 pin. The sequence assumes the pin order A1, A2, B1, B2; if the motor only vibrates, identify and reorder the winding ends. Swapping the two ends of one phase reverses direction.

### Serial command port

| Function | Pin |
|---|---|
| USART1 TX | PA9 |
| USART1 RX | PA10 |
| Ground | GND |

Use a 3.3 V USB-UART adapter. PA9/PA10 can also be used by the STM32 ROM serial bootloader. After reset into the application, the sketch uses the same pins for its command console.

## Build and upload

1. Install a recent official **STM32 MCU based boards** package in Arduino IDE.
2. Select the Generic STM32F1/Blue Pill STM32F103C8 target that matches the board.
3. Open `BluePill_1Axis_DMX_Unipolar.ino`.
4. Select the required upload method. For the ROM serial bootloader, use PA9/PA10 and set BOOT0 as required by the board.
5. Upload, return BOOT0 to normal execution, and reset.
6. Open USART1 at **115200, 8 data bits, no parity, 1 stop bit**, with newline termination.

The firmware configures PB11 directly as USART3 receive at DMX512's 250000 bit/s, 8N2. Do not create another `Serial3` object in the sketch.

## First bench test

Start with the motor unloaded and a current-limited supply.

```text
DMX OFF
RANGE 0 200
MIN 20
MAX 200
ACC 400
DEC 400
ZERO
ENABLE
POS 50
STATUS
POS 0
```

If the sequence is correct, the motor should move to 50 full steps and return to zero. If it moves in the opposite physical direction, swap A1/A2 or use a reversed DMX range.

Then test DMX:

```text
RANGE 0 1400
MIN 50
MAX 1000
ACC 2000
DEC 2000
DMX TIMEOUT 1000
DMX ON
ENABLE
STATUS
```

DMX channel 1 now controls the target. For `RANGE 0 1400`, typical mappings are:

| DMX | Target |
|---:|---:|
| 0 | 0 |
| 1 | 5 |
| 127 | 697 |
| 128 | 703 |
| 255 | 1400 |

`RANGE 1400 0` reverses the mapping without changing motor wiring.

## Serial commands

The optional `M1` prefix is accepted for compatibility with the previous three-axis project.

```text
M1 RANGE <start> <stop>  DMX 0 -> start and 255 -> stop
M1 START <steps>         Change only the DMX 0 endpoint
M1 END <steps>           Change only the DMX 255 endpoint
M1 POS <steps>           Manual absolute target; automatically turns DMX OFF
M1 MIN <steps/s>         Minimum moving speed, 1..2000
M1 MAX <steps/s>         Maximum speed, 1..2000
M1 ACC <steps/s^2>       Acceleration, 1..100000
M1 DEC <steps/s^2>       Deceleration, 1..100000
DMX ON                   Enable channel-1 position tracking
DMX OFF                  Leave the current target active but stop DMX updates
DMX STATUS               Print complete motor and DMX status
DMX TIMEOUT <ms>         0 disables loss timeout; otherwise 0..60000 ms
ZERO [1|ALL]             Set stationary software position to zero
STOP [1|ALL]             Immediate hold and DMX OFF
ENABLE [1|ALL]           Energize coils and allow movement
DISABLE [1|ALL]          Stop, release coils and turn DMX OFF
RANGE?                   Print the two DMX endpoints
STATUS [1]               Print motor configuration and DMX diagnostics
HELP                     Print the command list
```

The unprefixed forms (`RANGE`, `POS`, `MIN`, and so on) are also accepted.

## Runtime behavior

- Motors power up **disabled**.
- DMX tracking is selected by default, but no movement occurs until the motor is enabled.
- `DMX 0` maps exactly to `START`; `DMX 255` maps exactly to `STOP`.
- Intermediate values use 64-bit arithmetic and nearest-step rounding. Every result stays between the two endpoints.
- `START` may be greater than `STOP` for reversed motion.
- A valid DMX frame must have start code 0. Only channel 1 is stored; remaining slots are ignored.
- At the default 1000 ms timeout, loss of valid channel-1 frames commands a decelerated hold at the current software position. A new valid frame resumes tracking. Set `DMX TIMEOUT 0` to hold the last DMX target indefinitely.
- `POS`, `STOP`, and `DISABLE` turn DMX control off so that a new frame cannot immediately undo the manual command.
- `ZERO` changes only the software position reference. There is no homing switch or position feedback.

## Real-time design

TIM2 runs at 50 kHz with the highest interrupt priority. Each 20 us tick:

1. services any due motor step;
2. reads the USART3 status/data registers if a DMX byte is waiting;
3. runs the acceleration planner every 50 ticks (1 kHz).

A DMX slot lasts 44 us, so the 20 us polling interval reads each byte before the following slot arrives. Serial parsing, formatted output and future LCD work remain in `loop()` and cannot delay the step deadline.

## Limits

- This is an STM32F103-specific test project because it accesses USART3 registers directly.
- Maximum configured step rate is 2000 full steps/s.
- The drive is two-phase-on full-step, with no microstepping or PWM current regulation.
- Software position is open loop. A stall or missed step makes the position count wrong.
- The configured range is a software constraint, not a substitute for a mechanical limit switch.
- The code has been host syntax-checked and logic-tested, but it still requires an Arduino target build and electrical/mechanical testing on the actual Blue Pill, receiver and driver hardware.
