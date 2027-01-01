# inv_psm_sensorless — sensorless drive of a low-speed permanent magnet machine, from standstill

## Overview

| Item | Description |
|---|---|
| What it simulates | DC source + two-level inverter + synchronous machine with interior magnets (288 kW, 15 r/min, 120 poles) + wind turbine, without position sensor at any speed, standstill included. Two versions of the machine, little and strong saliency, with the same control code |
| Model | `inv_psm_sensorless.slx`, written by `build_model.m`. **Not built yet: nothing of this folder has run in MATLAB** |
| Init | `init_model.m` (choice of the case and of the version), `setup_param.m` (struct `param`) |
| Task of the control | the TRGO of the block `three_phase_pwm_modulator` of the library starts it, as in `inv_psm` |
| Control | C code in `ccode`, the same files for Simulink (C Caller) and for the microcontroller |
| Post-processing | `plotting_results.m`; all the cases in a row: `run_cases.m` |
| Check without MATLAB | `check/check_drive.py`, output in `check/check_drive_output.txt` |
| Theory | note `psm_nonlinear_observer` of `repositories-documentation` (`research/control_system_engineering`) |

## How to use

| Step | Action |
|---|---|
| 1 | Add the `library` repository to the MATLAB path (the init script looks for `C:\github\library`). |
| 2 | Choose case and version in `init_model.m` and run it (fills `param`, opens the model). |
| 3 | Run the simulation, then `plotting_results.m`. |

| Case | What happens |
|---|---|
| `rest` | start from rest |
| `wind` | the wind turns the turbine backwards at 3 r/min |
| `coast` | the turbine turns forwards at 7.5 r/min when the drive is switched on, and the wind gives the rated torque: generator |
| `dip` | motor at the rated speed, the DC source is missing for 1 s |
| `slow_down` | generator, the reference goes from 15 to 7.5 r/min |
| `stop` | the reference is zero and the wind gives the rated torque |

## The machine

One of the six three-phase systems of a direct-drive wind generator. The two versions differ only in the inductance along q.

| | Version 1 | Version 2 | Where it comes from |
|---|---|---|---|
| speed, torque, poles, current | 15 r/min, 1100/6 kNm, 120, 309 A rms | the same | given |
| flux of the magnets | 4.66 Vs (peak of a phase) | the same | from torque and current, with i_d = 0 |
| back-EMF at 15 r/min | 439 V (peak of a phase), 15 Hz | the same | from the flux |
| R_s | 47 mΩ | the same | chosen, as in the note |
| L_d | 3.18 mH | the same | chosen, as in the note |
| L_q | 4.38 mH | 7.95 mH | chosen, as in the note |
| L_d/L_q with the output inductor (0.23 mH) | 0.74 | 0.42 | |
| inertia | 25 t m² the machine, 500 t m² the turbine | the same | assumption |

The output inductor carries the same current: in the model and for the control it is a part of the machine. The block `pmsm_uvw` has
constant inductances: the iron does not saturate.

## The task of the control

The block `three_phase_pwm_modulator` of the library makes carrier, dead time and gate commands, and a TRGO at both ends of the
carrier (every 125 µs). The rising edge of the TRGO starts the triggered subsystem `control`; inside, one C Caller runs
`psm_drive_process()`: phase currents, DC link voltage and speed reference in, duty cycles out. They are applied from the next TRGO,
as with the shadow registers of a timer.

## What the drive does

| State | What it does | Goes on when |
|---|---|---|
| 1 `LISTEN` | keeps the current at zero: the voltage is the back-EMF of the magnets, which gives speed, direction, angle and flux (`ccode/psm_listen.h`) | 0.3 s at high speed, 1.6 s at most |
| 2 `BRAKE` | version 1, rotor that turns backwards: torque against it | speed above -1.5 r/min |
| 3 `ALIGN` | version 1, rotor at rest: a constant current turns the magnets to the axis of the phase u; the voltage gives the resistance of the stator | the rotor does not swing any more, about 3 s |
| 4 `IMPOSED` | version 1: the current turns faster and faster up to 3 r/min and the rotor follows; the estimated speed damps its swinging | the observer has found flux, speed and angle |
| 5 `INJECT` | version 2, rotor at rest: a voltage at 500 Hz finds the axis of the magnets, then a little torque turns the rotor by half a degree and tells north from south (`ccode/psm_inject.h`) | about 0.5 s |
| 6 `CLOSED` | speed and currents in the frame of the observer. Version 2 uses the injection below 1.5 r/min, the back-EMF above 3 r/min, both in between | |
| 7 `PAUSE` | inverter off: DC link too low or rotor lost; then again `LISTEN` | 50 ms, DC link above 850 V |
| 8 `FAULT` | overcurrent, overvoltage, data that make no sense, machine that does not match them, too many attempts | reset |

Observer (`ccode/psm_obsv.h`): the adaptive one of the note, one function for the two versions, with L_d along d and L_q along q (for
version 1 the note uses L_q alone: the angle is the same, row `ld = lq` of the part `data` of the check).
Its gains and the injection are those of the note. The speed regulator is slower: with the inertia of the turbine a fast one has such a
high gain that an error of L_q makes the speed swing. The settings are in per unit (`psm_settings_default()`).

## Results

From `check/check_drive.py`: the same C code against the same circuit written in C (`check/plant.c`). The results of Simulink will take
their place.

| Case | Version | Closed loop at | Speed at the end, real / estimated | Largest error of the angle in closed loop | Peak current | DC link |
|---|---|---|---|---|---|---|
| `rest` | 1 | 9.4 s | 15.05 / 15.05 r/min | 0.7° | 571 A | 1066 to 1072 V |
| | 2 | 2.1 s | 15.00 / 15.00 r/min | 3.0° | 535 A | 1066 to 1071 V |
| `wind` | 1 | 9.0 s | 15.09 / 15.09 r/min | 1.0° | 571 A | 1066 to 1072 V |
| | 2 | 0.7 s | 15.01 / 15.01 r/min | 3.2° | 551 A | 1066 to 1071 V |
| `coast` | 1 | 0.3 s | 15.01 / 15.01 r/min | 3.1° | 523 A | 1069 to 1073 V |
| | 2 | 0.3 s | 15.01 / 15.01 r/min | 3.1° | 492 A | 1069 to 1073 V |
| `dip` | 1 | 0.3 s | 13.95 / 13.92 r/min, still speeding up | 1.2° | 549 A | 900 to 1196 V |
| | 2 | 0.3 s | 14.04 / 14.01 r/min, still speeding up | 1.5° | 528 A | 900 to 1196 V |
| `slow_down` | 1 | 0.3 s | 7.35 / 7.34 r/min | 1.5° | 496 A | 1069 to 1072 V |
| | 2 | 0.3 s | 7.40 / 7.39 r/min | 1.7° | 461 A | 1069 to 1073 V |
| `stop` | 1 | 0.6 s | 1.49 / 1.49 r/min, its lowest speed | 7.0° | 570 A | 1069 to 1072 V |
| | 2 | 0.6 s | -0.01 / -0.02 r/min | 7.1° | 577 A | 1068 to 1073 V |

In `dip` the DC link goes up to 1196 V when the source comes back: the capacitors charge from 900 V through its small inductance.

Other runs of the same script: 208 starts from -9 to +18 r/min with 8 positions of the rotor; 400 runs with machine, load, wind, source
and sensors drawn at random (starts from rest, against the wind, coasting, source missing, short stops); wrong data of the machine. All
of them reach the closed loop at the first attempt.

## Limits

| Limit | Why |
|---|---|
| Version 1 does not go below 1.5 r/min in closed loop, and starts only against a load torque well below the rated one (tried up to 20 kNm) | at low speed there is no back-EMF, and its saliency is too small for the injection |
| L_q wrong by 20 % gives an error of the angle of 5° (version 1) or 7.5° (version 2) at the rated torque | the observer takes L_q i for a flux. The other data count much less |
| If the source disappears at 15 r/min while the generator gives more than 0.8 (version 1) or 0.6 (version 2) of the rated torque, the DC link goes above 1300 V: fault | there is no brake chopper. The current takes 5 to 10 ms to fall, because the inverter has little voltage above the back-EMF, and meanwhile the shaft charges the capacitors (part `lost` of the check) |
| Above about 1.3 times the rated speed `LISTEN` does not keep the current at zero | the back-EMF is higher than the voltage that the inverter can give. The loop closes all the same, tried up to 1.5 times |
| No short circuit of the machine to brake it | the current would be three times the rated one, above the trip of the inverter |
| Not simulated: saturation, flux harmonics, cross coupling | the block `pmsm_uvw` has none of them; they change the angle that the injection finds |

Nothing has run on a real machine.

## Main simulation parameters

| Parameter | Value | Note |
|---|---|---|
| `param.time.fpwm` | 4 kHz | TRGO at both ends of the carrier |
| `param.time.ts` | 125 µs | control |
| `param.time.tc` | 1 µs | power stage: Simscape local solver, Backward Euler |
| `param.time.dead_time` | 3 µs | 12.8 V lost in each phase at 1070 V, given back by the control |
| `param.motor.data` | 7 numbers | what the control knows about the machine |
| `param.inv.data` | 14 numbers | the inverter of `inv_psm` (`inv690V_250kW`) and the thresholds of the DC link |
| `param.ctrl.settings` | 34 numbers | settings of the control in per unit; the versions differ only in `injection` |

## Files

| File | Content |
|---|---|
| `ccode/psm_drive.[ch]` | the drive: sequence, supervision, regulators, modulation. `psm_drive_process()` at every TRGO |
| `ccode/psm_machine.[ch]` | data, base values, current along d for the smallest total current |
| `ccode/psm_listen.[ch]` | speed, angle and flux of the rotor before the start |
| `ccode/psm_obsv.[ch]` | the observer |
| `ccode/psm_inject.[ch]` | angle from the injection |
| `ccode/psm_vec.h` | space vectors |
| `ccode/psm_drive_simulink.[ch]` | the C Caller |
| `build_model.m` | writes the .slx by script with the blocks of the library: `three_phase_pwm_modulator`, `bridges_ssc`, `pmsm_uvw`, `propeller` |
| `results/` | written by `run_cases.m` |
| `check/` | the circuit in C (`plant.c`), data of the two machines (`machines.py`), test vectors of the note (`vectors/`), checks: `check_drive.py` on the PC, `check_arm.py` on an emulated Cortex-M33 |

On the microcontroller: all the files of `ccode` except `psm_drive_simulink.[ch]`. Single precision, no dynamic memory.
Compiled for a Cortex-M33 with single precision unit: 11.3 kB of code, 0.9 kB of data, at most 2230 instructions in a sample, that is
about 18 µs of the 125 µs at 250 MHz with 2 cycles for each instruction (`check/check_arm_output.txt`). The time on the real
microcontroller is still to be measured.
