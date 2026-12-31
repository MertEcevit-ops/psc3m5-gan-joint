# GaN robot joint on a PSC3M5, with Zephyr

Firmware for a humanoid joint drive: field-oriented control at 25 kHz, 100 kHz GaN switching, and the MIT Mini Cheetah
CAN protocol (position, speed, two gains, torque).

> **Not tested on hardware.** It compiles without warnings and the control code passes its tests against a simulated
> motor. Dead time, analog values and protections still have to be measured on a real board, in the order of
> [First power-up](#first-power-up).

## Hardware it is written for

Infineon's humanoid joint board [REF_HUMA_MTR_48V_25A](https://www.infineon.com/evaluation-board/REF-HUMA-MTR-48V-25A)
(PSC3M5FDS2LHQ1, 256 KB flash), changed in two places:

| | Infineon's board | here |
|---|---|---|
| power stage per phase | 1 x IGJ022H10SA2 GaN half bridge | **2 x TI [LMG2100R044](https://www.ti.com/product/LMG2100R044) in parallel** (100 V, 35 A, 4.4 mOhm), same gate signals |
| current sensing | 2 x TLE49771 magnetic sensors | **3 x INA241A4** with a 0.2 mOhm shunt in each motor wire |

Clocks, encoder (TLI5012B) and most pins are as on Infineon's board. Own parts of this board (rev 0.5), all in `board.h`:

| | pin | what the firmware does with it |
|---|---|---|
| supply switch LM5069 | P0.1 on, P1.0 good | starts the motor only when the switch is closed, stops when it opens, `joint stop` unlocks it |
| bridge voltage, battery voltage | AN_A3, AN_A4 | controls with the first, shows both |
| two NTCs at the half bridges | AN_B6, AN_B5 | the hotter one counts |
| holding brake, 12 V | P0.0 | released while calibrating and running |
| NTC in the motor winding | plug J3 | fades the torque out from 100 to 120 deg C; works without a sensor too |
| encoder data | P5.0 through 470 Ohm | drives ones while the encoder answers: the board has no pull-up |

**Example motor: [CubeMars AKE90-8 KV35](https://img.cubemars.com/products/cubemars-product-parameter/AKE90-8-KV35.pdf)**,
a motor with an 8:1 planetary gear and no electronics of its own. Put your motor into `motor.h`.

| | value | source |
|---|---|---|
| pole pairs, gear | 21, 8:1 | data sheet |
| rated / peak torque | 55 / 170 Nm | data sheet |
| rated / peak current | 21 / 72 A, read as A rms | data sheet (calls them "ADC") |
| back-EMF | 28.5 V per 1000 rpm of the motor shaft | data sheet |
| resistance, inductance | 164 mOhm, 235 uH between two wires | data sheet |
| how fast the winding heats up | 30 % within 15 s, 70 % within 300 s | **estimate**, no public overload times |

This board allows 56.6 A peak, so about 100 of the 170 Nm.

**More than the rated 55 Nm is allowed, for a while.** The firmware has no sensor in the winding, so it calculates the
heat of each phase from its current. Up to 90 % of the heat limit the joint gets the full 56.6 A; from there the allowed
current sinks, and it returns while the motor cools.

| | current (peak) | about |
|---|---|---|
| short peaks | 56.6 A | 100 Nm |
| the same without a pause, from a cold motor | sinks after 18 s | |
| forever, joint turning | 29 A | 54 Nm |
| forever, joint holding still, worst rotor angle | 21 A | 39 Nm |

Holding still is worse because one phase may then carry the peak current all the time. How much of that heat flows to
the other phases is not known, so the firmware assumes none.

## How to read the code

Start at `main.c`. Every file runs from top to bottom, and the steps are numbered.

```
app/src/main.c            boot in 8 steps, then the slow loop (1 kHz)
app/src/fast_loop.c       the motor control in 12 steps, 25 000 times per second   <- the heart
app/src/config/           all numbers, as macros
    board.h                 pins, shunt, amplifier
    timing.h                PWM, dead time, sample points, checked by the compiler
    motor.h                 motor, gearbox, loop speeds         <- put your motor here
    limits.h                current, motor heat, voltage, temperature, CAN ranges
app/src/control/          the formulas as macros (foc_macros.h), CAN frames, all state (joint.h)
app/src/hw/               the chip: hw.h = the macros the loop uses, hw.c = setup
app/src/comms/            CAN and the serial shell
tests/                    control + CAN on the PC, and the first test for a new board
```

## Why Zephyr, and where not

Zephyr already supports this chip: clocks, CAN FD, serial port and shell work out of the box, and the control code can
be tested on a PC. It has no driver for PWM with dead time, for a timer-triggered ADC or for the flash of this chip, so
`hw.c` sets those up with Infineon's low-level library, which Zephyr includes. The control loop runs in a zero-latency
interrupt that Zephyr can never delay. Infineon's motor library is not used: it brings its own interrupts and state
machine and has no MIT control.

## Timing

| | value | reason |
|---|---|---|
| switching | 100 kHz | Infineon rates the board for it; the INA241 ends at 125 kHz |
| control loop | 25 kHz | every 4th switching period |
| dead time | 41.7 ns | 21 ns on Infineon's board + 20 ns because two bridges never switch at exactly the same moment. **The 20 ns are an estimate** |
| new duties active | exactly at the next control period | a timer swaps them in, not the CPU |

**Sampling with an INA241 in the motor wire.** After its own phase switches, the amplifier needs about 2 us (1 us output
hold + 1 us settling). At 100 kHz and high speed one phase is always too fresh. The firmware therefore

1. samples in the middle of the period with all low sides on or all high sides on, whichever gives the second-worst
   phase more time,
2. drops the one phase that is still too fresh and rebuilds it from the other two (their sum is zero).

This works for at most one blind phase, so a quarter switching period must be longer than 2.04 us. `timing.h` refuses to
compile otherwise.

**Stopping without the CPU.** Two paths switch all six gates off in hardware: the ADC checks every current sample against
a window (65 A), and the fault pin P8.0 goes straight to the PWM timers. The supply switch (LM5069) opens by itself above 55 A
and stays open, so the loop watches its "good" pin. The example
motor draws at most 37 A from the battery in the simulation.

## Build and test

```bash
./build.sh          # firmware: 94 KB flash, 18 KB RAM
./build.sh test     # 36 tests on the PC
./build.sh board    # test program for the first power-up
```

Developed with Zephyr commit `8076e9d493a` (4.4.99) and SDK 1.0.1.

The PC tests run the same `fast_loop.c` as the chip against a simulated motor with dead time, encoder and amplifiers that
give a 25 A error when they are read too early. Results with the example motor:

| | result |
|---|---|
| 20 A current step | 63 % after 120 us, 9 % overshoot |
| encoder calibration | within 0.2 electrical degrees, both directions |
| MIT spring, 100 Nm/rad with 9 Nm load | 0.0900 rad, exactly as calculated |
| 89 % modulation (19 rad/s) | one blind amplifier in every loop, never two, no wrong current used |
| heat model at rated current | follows the exact solution, never above 100 % |
| motor at its heat limit | 29 A turning, 24 A holding still at rotor angle 0 |
| lost master, over- and undervoltage, dead encoder, hot bridge, hardware stop, open supply switch | stops or brakes as intended |

## CAN

Classic CAN, 1 Mbit/s. Frames, temperature and error codes are those of the CubeMars AK actuators in MIT mode
([manual V1.0.17](https://www.cubemars.com/images/file/20250522/1747899365958473.pdf)), so a master written for them only needs
the ranges of this joint: position 12.5 rad, speed 25 rad/s, torque 110 Nm, kp 500, kd 5 (`limits.h`). Node 1 answers with its own
ID 1; set `CAN_REPLY_ID` to 0 for a Mini Cheetah master.

| frame | content |
|---|---|
| command, 8 bytes | position 16 bit, speed 12, kp 12, kd 12, torque 12 |
| answer, 8 bytes | node, position 16 bit, speed 12, torque 12, temperature + 40 deg C, error code |
| `FF FF FF FF FF FF FF xx` | `FC` run, `FD` stop and clear faults, `FE` zero here, `FB` calibrate (**motor turns**) |
| CAN FD, 20 bytes | the same five values as plain floats |

| code | meaning | what triggers it here |
|---|---|---|
| 0 | no fault | |
| 1 | motor too hot | winding sensor in J3 at 120 deg C: the torque is zero, the joint does not switch off |
| 2 | over-current | phase current, hardware stop, open supply switch |
| 3 / 4 | over- / undervoltage | above 60 V / below 20 V |
| 5 | encoder | 5 bad frames in a row |
| 6 | power stage too hot | 105 deg C at the half bridges |
| 7 | motor blocked | found during the calibration only: holding still under load is normal for a robot joint |
| 8 | the drive itself | not in the manual: ADC, current amplifier, control loop. `joint state` tells which |

The temperature is the winding if a sensor is connected, else the power stage.

Without a command for 20 ms the joint stops holding its position and only brakes softly.

## First power-up

1. No motor, bench supply 24 V / 0.1 A. Run the board test (`./build.sh board`); all 10 steps have to pass.
2. Step 9 switches the bridge on: measure the dead time at both paralleled bridges of each phase with a scope. Raise
   `DEADTIME_PARALLEL_NS` if they overlap, lower it only when both are clearly apart.
3. Short the fault input P8.0 to ground through 1 kOhm: `joint state` must report a hardware stop.
4. Measure R and L of your motor and correct `motor.h`, connect it unloaded, current limit of the supply 1 A: `joint cal`.
5. `joint run` with small gains over CAN, then raise supply current and gains step by step.

## Open points

- The dead time (41.7 ns) covers the delay spread of the LMG2100R044 data sheet (typical 35 ns, at most 50 ns, 8 ns between
  high and low side). The minimum pulse (150 ns) and the 80 % current sharing of two bridges are assumptions.
- The LMG2100R044 has no protection of its own: no over-current or temperature switch-off, and no interlock. High side and
  low side on together short the supply.
- One shunt per phase cannot show how the current splits between the two bridges. Their own current outputs could.
- CPU load is estimated from the code (about 1100 instructions of 7200 cycles per loop), not measured.
  `joint state` shows the real number.
- Without a sensor in J3 the heat of the winding is calculated, and its three numbers in `motor.h` are estimates. Measure them
  before you rely on this protection, or connect a winding sensor (10 k, B 3950; else change `board.h`).
- After power-up the firmware assumes a half-warm motor (`HEAT_AT_START`). Switching a hot joint off and on fools it.
- The magnet of the encoder has to sit on the motor shaft, before the gearbox.
- The TLI5012B wants 130 ns between command and answer. The SPI sends its three words without a pause: check that on a
  scope, and lower the SPI clock if the encoder reports errors.
- The brake opens at the same moment the motor takes over; its opening time is not waited for.
- No field weakening, no cogging compensation.

## Sources

Own code, Apache-2.0. Pin map, clocks and timing values were read from Infineon's
[board package](https://github.com/Infineon/TARGET_KIT_PSC3M5_MTR_48V_25A) and
[example](https://github.com/Infineon/mtb-example-ce243399-48v-25a-motor-solution); the MIT frame format and control law
come from [Ben Katz's controller](https://github.com/bgkatz/motorcontrol) (MIT license), the command timeout and the
fade-out limits follow [moteus](https://github.com/mjbots/moteus). No code was copied from them. INA241 timing: TI
datasheet SBOSA30.
