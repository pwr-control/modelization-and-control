# inv_im_sensorless — sensorless drive of a fan with any standard induction motor

## Overview

| Item | Description |
|---|---|
| What it simulates | Diode rectifier + two-level inverter + standard induction motor (22 kW, 4 poles) + fan, without speed sensor. The control knows only the nameplate; it can measure the rest by itself. |
| Model | `inv_im_sensorless.slx` |
| Init | `init_model.m` (choice of the case and of the motor), `setup_param.m` (struct `param`) |
| Control | C code in `ccode`, the same files for Simulink (C Caller) and for the microcontroller |
| Post-processing | `plotting_results.m`; all the cases in a row: `run_cases.m` |
| Check without MATLAB | `check/check_drive.py`, output in `check/check_drive_output.txt` |
| Theory | note [`im_sensorless_fan`](https://github.com/pwr-control/repositories-documentation/tree/main/research/power_electronics/im_sensorless_fan) of `repositories-documentation` |

## How to use

| Step | Action |
|---|---|
| 1 | Add the `library` repository to the MATLAB path (the init script looks for `C:\github\library`). |
| 2 | Choose case and motor in `init_model.m` and run it (fills `param`, opens the model). |
| 3 | Run the simulation, then `plotting_results.m`. One simulated second takes 14 to 17 s of computing. |

| Case | What happens |
|---|---|
| `rest` | start from rest |
| `identify` | the same, but first the drive measures the motor (11 s) |
| `wind` | the wind turns the fan backwards at 300 r/min |
| `coast` | the fan turns forwards at 900 r/min when the drive is switched on |
| `dip` | the mains fails for 1 s at rated speed |
| `slow_down` | the reference goes from 1475 to 750 r/min, without brake chopper |

![Diagram of the model](results/inv_im_sensorless.svg)

## Results in Simulink

Motor ABB M3BP IE3, only its nameplate is given to the control; 1475 r/min asked for, 750 r/min in `slow_down`. No fault in any case
(`results/run_cases_output.txt`, MATLAB R2026b).

| Case | Closed loop for good at | Speed at the end, real / estimated | Error of the flux angle at the end | Peak current | DC link |
|---|---|---|---|---|---|
| `rest` | 3.3 s | 1477.2 / 1475.7 r/min | -0.5° | 71.9 A | 520 to 590 V |
| `identify` | 15.4 s | 1475.8 / 1476.2 r/min | 0.1° | 72.0 A | 520 to 590 V |
| `wind` | 5.2 s | 1476.1 / 1474.5 r/min | -0.4° | 72.3 A | 519 to 591 V |
| `coast` | 0.3 s | 1476.5 / 1476.1 r/min | 3.3° | 72.2 A | 520 to 590 V |
| `dip` | 4.9 s, that is 0.9 s after the mains comes back | 1472.4 / 1471.4 r/min | 3.3° | 72.8 A | 368 to 710 V |
| `slow_down` | 0.3 s | 747.4 / 748.2 r/min | 1.6° | 71.7 A | 522 to 589 V |

`identify` measures resistances and leakage inductance within 1 % and the magnetizing inductance within 2 %. The motor of the library
has neither saturation nor skin effect; with both, and with other motors and values, see `check/check_drive_output.txt`. Nothing has
run on a real motor.

## Main simulation parameters

| Parameter | Value | Note |
|---|---|---|
| `param.time.fpwm` | 4 kHz | samples at both ends of the carrier, duty cycles applied one sample later |
| `param.time.ts` | 125 µs | control |
| `param.time.tc` | 1 µs | power stage: Simscape local solver, Partitioning. Half the step with Backward Euler gives the same signals and takes 5 times as long |
| `param.time.dead_time` | 3 µs | 6.5 V lost in each phase at 540 V, given back by the control |
| `param.motor.plate` | 6 numbers | the nameplate: all that the control knows about the motor |
| `param.ctrl.settings` | 31 numbers | settings of the control in per unit, the same for all the motors |

## The motor

Six catalogue motors of 22 kW, 4 poles (ABB, WEG, Cantoni; IE2 to IE4) are in the table of `setup_param.m`. Their circuits come
from the catalogue data (`check/motors.py`, with the links). They are quite different, although they are all "standard":

| | Smallest | Largest |
|---|---|---|
| no-load current / rated current | 0.34 (ABB IE2) | 0.50 (WEG IE3, 415 V) |
| starting current / rated current | 6.8 (WEG IE2) | 8.7 (WEG IE4) |
| rated slip | 1.1 % (WEG IE4) | 2.3 % (WEG IE2) |
| resistance of the rotor (relative) | 1 (WEG IE4) | 2 (WEG IE2) |

For this reason the control does not use a fixed set of parameters. Two ways:

- **nameplate only**: resistance of the rotor and magnetizing inductance from the rated point; the resistance of the stator is
  measured at every start, the leakage inductance (typically 0.20 pu) at every start with the rotor at rest;
- **measured** (`param.ctrl.identify = 1`): at the first start with the fan at rest the drive measures in 11 s, without torque,
  resistances, leakage, magnetizing curve and voltage error of the inverter (`ccode/im_ident.h`).

The settings of the control are in per unit and do not change with the motor: with the nameplate only it also starts motors of
4 to 30 kW with 2 to 8 poles (part `sizes` of `check/check_drive.py`; usual nameplates, not of a catalogue).

A motor in star instead of delta has 3 times the leakage inductance, in delta instead of star a third: the drive refuses it with the
fault 13 before it turns, and the same if a wire is missing (part `connection`). Star and delta are told apart with the rotor at rest
or stopped by the brake, not when the drive takes over a fan that already turns forwards; a missing wire is seen in any case.

## What the drive does

| State | What it does | Goes on when |
|---|---|---|
| 1 `LISTEN` | constant current: the voltage of the current regulators turns with the rotor, whatever the motor is. It gives speed, direction, flux and resistance of the stator, at rest also the leakage inductance (`ccode/im_listen.h`) | after 0.1 to 0.3 s |
| 2 `IDENT` | measures the motor, only if asked and with the rotor at rest | 10.6 s |
| 3 `FLUX` | rotor that turns forwards: current along the flux until the motor is magnetized | flux at 90 % |
| 4 `BRAKE` | rotor at rest, slow or backwards: constant current; at the end the resistance of the stator is measured. If the rotor was turning, `LISTEN` checks that it has stopped | 2 s and more |
| 5 `IMPOSED` | current that turns with an imposed frequency, up to 10 % of the rated speed | 1 s |
| 6 `CLOSED` | closed loop: speed, flux, currents in the frame of the flux estimated by `bemf_obsv` of the library | |
| 7 `PAUSE` | inverter off until the flux has decayed: after a loss of the mains or of the flux; then again `LISTEN` | about 1 s |
| 8 `FAULT` | overcurrent, overvoltage, nameplate that makes no sense, motor that does not match the nameplate or is not well connected, too many attempts | reset |

Observer: `bemf_obsv` of the library, unchanged. It works on the inverse-gamma circuit (all the leakage in the stator), the
amplitude of the flux comes at every step from a scalar current model with saturation, the slip is subtracted outside.

## Files

| File | Content |
|---|---|
| `ccode/im_drive.[ch]` | the drive: sequence, supervision, regulators, modulation. `im_drive_process()` at every sample: currents and DC link voltage in, duty cycles out |
| `ccode/im_motor.[ch]` | nameplate, base values, parameters of a standard motor |
| `ccode/im_listen.[ch]`, `im_ident.[ch]` | speed before the start; measurement of the motor |
| `ccode/im_obsv.[ch]` | flux and speed with `bemf_obsv` |
| `ccode/im_vec.h` | space vectors |
| `ccode/im_drive_simulink.[ch]` | the C Caller of the control |
| `ccode/im_pwm_simulink.[ch]` | the C Caller of the PWM timer with the dead time, only for the simulation |
| `build_model.m` | writes the .slx by script; needed only to change its structure |
| `results/` | the six cases run in Simulink with `run_cases.m`: signals every 20 ms, printed summary (`run_cases_output.txt`), diagrams of the model |
| `check/` | simulated motor in C with saturation, bars with skin effect, temperature (`plant.c`), motor data (`motors.py`), checks: `check_drive.py` on the PC, `check_arm.py` on an emulated Cortex-M33 |

On the microcontroller: `im_drive.c`, `im_motor.c`, `im_listen.c`, `im_ident.c`, `im_obsv.c` and `bemf_obsv.c` of the library.
Single precision, no dynamic memory; the inverter is described by the seven numbers of `im_inverter_t`.
Compiled for a Cortex-M33 with single precision unit: 12.2 kB of code, 0.88 kB of data, at most 1880 instructions in a sample, that
is about 15 µs of the 125 µs at 250 MHz with 2 cycles for each instruction; in the emulator the results are those of the PC
(`check/check_arm_output.txt`). The time on the real microcontroller is still to be measured.
