# inv_psm_sensorless — sensorless drive of a low-speed permanent magnet machine, from standstill

## Overview

| Item | Description |
|---|---|
| What it simulates | DC source + two-level inverter + synchronous machine with interior magnets (288 kW, 15 r/min, 120 poles) + wind turbine, without position sensor at any speed, standstill included |
| What can be compared | two versions of the machine (little and strong saliency), two observers, IGBT and SiC, two ways to start; the code of the control is always the same |
| Model | `inv_psm_sensorless.slx`, written by `build_model.m` |
| Init | `init_model.m` (choice of what to simulate), `setup_param.m` (struct `param`) |
| Task of the control | the TRGO of the block `three_phase_pwm_modulator` of the library starts it, as in `inv_psm` |
| Control | C code in `ccode`, the same files for Simulink (C Caller) and for the microcontroller; `bemf_obsv_ipm.c` comes from the library |
| Post-processing | `plotting_results.m`; several cases in a row: `run_cases.m` |
| Check without MATLAB | `check/check_drive.py`, output in `check/check_drive_output.txt` |
| Theory | note `psm_nonlinear_observer` of `repositories-documentation` (`research/control_system_engineering`) |

## How to use

| Step | Action |
|---|---|
| 1 | Add the `library` repository to the MATLAB path (the init script looks for `C:\github\library`). It must contain `bemf_obsv_ipm.c`, in `user_defined_functions/ccaller`. |
| 2 | Choose what to simulate in `init_model.m` and run it (fills `param`, opens the model). |
| 3 | Run the simulation, then `plotting_results.m`. One simulated second takes 10 s with the IGBT, 27 s if four MATLAB run at once; with SiC 31 s with two at once. Compiling takes about 100 s. |

| Choice | Values |
|---|---|
| version | `1`: L_d/L_q = 0.74. `2`: L_d/L_q = 0.42 |
| modules | `'igbt'`: the inverter of `inv_psm`, 4 kHz. `'sic'`: SiC MOSFET, 10 kHz |
| start | `'injection'`: an injected voltage shows where the magnets are, also at zero speed. `'imposed'`: an imposed current (I-f) turns the rotor until the back-EMF is large enough; only with `psm_obsv` |
| observer | `'psm_obsv'`: the adaptive one of the note, equations of G. Cignali. `'bemf_obsv_ipm'`: `bemf_obsv` of the library extended to L_d ≠ L_q, with its own injection |

| Case | What happens |
|---|---|
| `rest` | start from rest |
| `wind` | the wind turns the turbine backwards at 3 r/min |
| `coast` | the turbine turns forwards at 7.5 r/min when the drive is switched on, and the wind gives the rated torque: generator |
| `dip` | motor at the rated speed, the DC source is missing for 1 s |
| `slow_down` | generator, the reference goes from 15 to 7.5 r/min |
| `stop` | the reference is zero and the wind gives the rated torque |
| `resistance` | generator at 15 r/min with the rated torque; the control believes half of the resistance, and the gains of `psm_obsv` are high |

![Diagram of the model](results/inv_psm_sensorless.svg)

## Results in Simulink

The 39 cases end in closed loop, without any fault (`results/run_cases_output.txt`, MATLAB R2026b). IGBT, start with the injection; where
there are two numbers the first is with `psm_obsv`, the second with `bemf_obsv_ipm`:

| Case | Version | Closed loop at [s] | Speed at the end [r/min] | Largest error of the angle [deg] | Peak current [A] | DC link [V] |
|---|---|---|---|---|---|---|
| `rest` | 1 | 0.86 | 15.03 | 3.5 / 3.4 | 569 | 1067 to 1071 |
|  | 2 | 0.85 / 0.84 | 15.02 | 3.2 / 3.1 | 534 / 536 | 1067 to 1070 |
| `wind` | 1 | 0.71 | 15.04 | 3.5 / 4.4 | 569 | 1067 to 1071 |
|  | 2 | 0.71 | 15.02 | 3.2 / 4.0 | 551 / 554 | 1067 to 1070 |
| `coast` | 1 | 0.32 | 15.01 | 3.3 / 1.8 | 521 | 1070 to 1072 |
|  | 2 | 0.32 | 15.01 | 3.4 / 1.7 | 490 | 1070 to 1072 |
| `dip` | 1 | 0.32 | 13.95 / 13.97 | 1.2 / 8.8 | 547 / 549 | 899 to 1187 |
|  | 2 | 0.32 | 14.04 / 14.07 | 1.5 / 9.0 | 528 / 532 | 900 to 1186 |
| `slow_down` | 1 | 0.32 | 7.35 | 1.8 / 2.2 | 495 / 498 | 1069 to 1072 |
|  | 2 | 0.32 | 7.40 | 2.0 / 2.3 | 461 | 1069 to 1072 |
| `stop` | 1 | 0.55 | -0.08 / -0.07 | 6.7 / 4.0 | 577 / 580 | 1068 to 1072 |
|  | 2 | 0.55 | -0.02 | 7.0 / 3.3 | 577 | 1068 to 1072 |
| `resistance` | 1 | 0.32 | 15.01 | 7.4 / 1.2 | 442 / 439 | 1069 to 1072 |
|  | 2 | 0.32 | 15.01 | 7.5 / 1.1 | 424 / 426 | 1070 to 1073 |

The same with the other choices:

| Choice | Case | Version | Closed loop at [s] | Speed at the end [r/min] | Largest error of the angle [deg] | Peak current [A] | DC link [V] |
|---|---|---|---|---|---|---|---|
| SiC | `rest` | 1 | 0.85 / 0.84 | 15.03 | 2.2 / 2.5 | 569 | 1068 to 1071 |
|  |  | 2 | 0.84 / 0.83 | 15.02 | 1.7 / 2.0 | 534 / 539 | 1067 to 1070 |
|  | `stop` | 1 | 0.55 | -0.09 / -0.08 | 7.5 / 2.4 | 575 / 576 | 1068 to 1072 |
|  |  | 2 | 0.55 | -0.02 | 7.7 / 2.7 | 576 | 1068 to 1072 |
| imposed current, `psm_obsv` | `rest` | 1 | 9.43 | 15.05 | 0.8 | 569 | 1067 to 1071 |
|  | `wind` | 1 | 8.98 | 15.09 | 0.8 | 570 | 1067 to 1071 |
|  | `stop` | 1 | 0.55 | 1.49 | 6.7 | 569 | 1069 to 1071 |

The error of the angle counts from 0.1 s after the closing of the loop. In `dip` the turbine is still speeding up at the end, and the DC
link goes up to 1187 V when the source comes back: the capacitors charge from 900 V through its small inductance.

`check/check_drive.py` runs the same C code against the same circuit written in C (`check/plant.c`). In the cases above it gives the same
speeds within 0.06 r/min and the same peak currents within 7 A (part `simulink`), so it is used for the runs that would take too
long in Simulink:

| Runs | Result |
|---|---|
| 616 starts from -9 to +21 r/min, 4 or 8 positions of the rotor, all the choices | closed loop at the first attempt |
| 516 runs with machine, load, wind, source, modules and sensors drawn at random: starts from rest, against the wind, coasting, source missing, short stops | closed loop at the first attempt |
| injection, zero speed against the rated torque | held in all the cases, error of the angle 5° at most |
| wrong data of the machine, machine 100 K warmer | see the next table and Limits |

## The two observers

Only the observer changes: listening before the start, regulators and supervision are the same. Versions 1 and 2, IGBT and SiC together,
where nothing else is written; from the parts `speed`, `data`, `warm`, `offset` and `idle` of the check.

| | `psm_obsv` | `bemf_obsv_ipm` |
|---|---|---|
| Estimated speed in steady state, rated torque, wrong data | exact (0.03 %) if x₀ is added to the state ω̂; ω̂ alone is not | exact (0.05 %) |
| Error of the angle at the rated torque: right data | 0.8° | 0.3° |
| R_s ±30 %, L_d ±20 %, ψ_m ±10 % | 1.7° | 0.7° |
| L_q ±20 %, version 1 / 2 | 5.6° / 7.5° | 5.0° / 7.0° |
| Largest error when R_s and ψ_m change at once, as with +100 K | 6.0 to 10.6° | 3.8 to 5.5° |
| DC source missing (`dip`) | 1.2 to 2.2° | 8.7 to 9.8° |
| No load, 4.5 to 15 r/min: ripple of the current, of the speed | 3 to 10 A, 0.01 to 0.04 r/min | 9 to 32 A, 0.03 to 0.12 r/min |
| Instructions for a sample, Cortex-M33 | 1815 on average, 2078 at most | 1858 on average, 2124 at most |

- With both the angle has the error of L_q, because both take L_q i for a flux.
- Near zero current the voltage that the dead time takes away is not known well, and a part of the error stays still in the stator.
  `bemf_obsv_ipm` integrates it against its weak feedback fb_p: the flux gets an offset and the angle swings at the electrical frequency.
  This is its error in `dip`; without dead time it would be 0.5 to 0.6°. With fb_p = 0.4 it is 3 to 5° with the IGBT and 7 to 8° with
  SiC; with the poles of its PLL (`w_pll`) four times lower as well, 1 to 5° with both. The values used here are those that the library
  recommends, good also for a machine with little inertia.

**The speed of `psm_obsv`.** The regulator gets ω̂ + x₀, with the integral x₀ of the loop that keeps the frame on the back-EMF: in steady
state this is the speed of the frame, without error. The adaptive state ω̂ alone has an error that grows with k_ψ, with the bandwidth ω_χ
of the auxiliary variable and with the error of R_s. Generator at 15 r/min with the rated torque, version 1, the control believes half of
R_s (part `speed` of the check; the last row is the case `resistance`):

| k_ψ | ω_χ | Error of ω̂ | Error of ω̂ + x₀ |
|---|---|---|---|
| 0.2 (used here) | 30 rad/s (used here) | -0.36 % | below 0.01 % |
| 0.7 | 60 rad/s | -2.10 % | below 0.01 % |
| 0.7 | 120 rad/s | -4.04 % | below 0.01 % |

In Simulink, case `resistance`, ω̂ alone is 14.42 r/min with version 1 and 14.54 r/min with version 2, at 15.01 r/min real. The signal is
`n_adapt`, fourth curve of the first scope.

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

## The inverter

| | `'igbt'` | `'sic'` | Where the values for SiC come from |
|---|---|---|---|
| modules | those of `inv_psm` (`inv690V_250kW`) | SKM1700MB20R4S2I4, 2000 V | library, `danfoss_SKM1700MB20R4S2I4` |
| carrier, control | 4 kHz, every 125 µs | 10 kHz, every 50 µs | assumption |
| dead time | 3 µs | 1.5 µs | chosen: at 200 A the turn-off ends 1.1 µs after the signal, later with less current |
| voltage lost in each phase because of the dead time, at 1070 V | 12.8 V | 16 V | given back by the control |
| resistance of the switches | 1.85 mΩ | 2.39 mΩ | datasheet, chip at 150 °C and terminals (the data set of the library has the largest value at 25 °C, 1.04 mΩ) |
| diodes | 0.35 V + 1.85 mΩ | 2.29 V + 2.24 mΩ | datasheet, the same |
| injected voltage, version 1 / 2 | 351 / 176 V, 500 Hz | the same | chosen: at 1 kHz its current is half as large and the largest error of the angle in a start from rest about twice as large (part `inject` of the check) |
| its current, peak, version 1 / 2 | 33 / 16 A | the same | |

The SiC module is much larger than this machine needs: 1000 A rms against 309 A. Output inductor, DC link and limits of the current are
the same as with the IGBT. The switches of the model are ideal: delays and losses of the modules are not simulated.

## The task of the control

The block `three_phase_pwm_modulator` of the library makes carrier, dead time and gate commands, and a TRGO at both ends of the
carrier. The rising edge of the TRGO starts the triggered subsystem `control`; inside, one C Caller runs `psm_drive_process()`: phase
currents, DC link voltage and speed reference in, duty cycles out. They are applied from the next TRGO, as with the shadow registers of a
timer.

## What the drive does

| State | What it does | Goes on when |
|---|---|---|
| 1 `LISTEN` | keeps the current at zero: the voltage is the back-EMF of the magnets, which gives speed, direction, angle and flux (`ccode/psm_listen.h`). A rotor that turns is taken over as it is | 0.3 s above half of the rated speed, later if the rotor is slower; with the injection also 0.3 s below 2.3 r/min, where the injection finds the rotor |
| 2 `BRAKE` | imposed current, rotor that turns backwards: torque against it | speed above -1.5 r/min |
| 3 `ALIGN` | imposed current, rotor at rest: a constant current turns the magnets to the axis of the phase u; the voltage gives the resistance of the stator | the rotor does not swing any more, about 3 s |
| 4 `IMPOSED` | the current turns faster and faster up to 3 r/min and the rotor follows; the estimated speed damps its swinging | the observer has found flux, speed and angle |
| 5 `INJECT` | injection, rotor at rest or slow: the injected voltage finds the axis of the magnets (`ccode/psm_inject.h`), then a torque moves the rotor by half a degree and the back-EMF tells north from south | about 0.55 s |
| 6 `CLOSED` | speed and currents in the frame of the observer. The angle comes from the injection below 1.5 r/min, from the back-EMF above 3 r/min, from both in between; without the injection the speed does not go below 1.5 r/min | |
| 7 `PAUSE` | inverter off: DC link too low or rotor lost; then again `LISTEN` | 50 ms, DC link above 850 V |
| 8 `FAULT` | overcurrent, overvoltage, data that make no sense, machine that does not match them, too many attempts | reset |

`psm_obsv` (`ccode/psm_obsv.h`) is one function for the two versions, with L_d along d and L_q along q; its gains and the injection are
those of the note. `bemf_obsv_ipm` is used with fb_p = 0.2, fb_compensation = 1 and the poles of its PLL at 1 and 4 times the rated
electrical speed; its own search for a rotor that turns is not used, because `LISTEN` has already found speed and angle. The speed
regulator is slower than in the note: with the inertia of the turbine a fast one has such a high gain that an error of L_q makes the
speed swing. All the settings are in per unit (`psm_settings_default()`).

## Limits

| Limit | Why |
|---|---|
| The injection needs a difference between L_d and L_q also with current. With both observers version 1 starts and holds the rated torque at 0.75 r/min up to a real L_d/L_q of 0.96, with an error of the angle of 3 to 4° at 0.74, 7 to 11° at 0.92, 12 to 18° at 0.96; at 0.99 only 1 start of 32 works | the signal is proportional to 1/L_d - 1/L_q (part `saliency` of the check). For a machine without saliency there is the imposed current |
| With the imposed current the speed does not go below 1.5 r/min, and the start works only against a load torque well below the rated one (tried up to 20 kNm) | at low speed there is no back-EMF |
| If the source disappears at 15 r/min while the generator gives more than 0.8 (version 1) or 0.6 (version 2) of the rated torque, the DC link goes above 1300 V: fault | there is no brake chopper. The current takes 5 to 10 ms to fall, because the inverter has little voltage above the back-EMF, and meanwhile the shaft charges the capacitors (part `lost` of the check) |
| Above 1.2 times the rated speed `LISTEN` does not keep the current at zero: 500 to 700 A at 1.4 times. The loop closes all the same up to there (part `starts`); at 1.5 times version 2 does not start | the back-EMF is higher than the voltage that the inverter can give |
| No short circuit of the machine to brake it | the current would be three times the rated one, above the trip of the inverter |
| Not simulated: saturation, flux harmonics, cross coupling | the block `pmsm_uvw` has none of them; they change the angle that the injection finds |

Nothing has run on a real machine.

## Main simulation parameters

| Parameter | Value (IGBT; SiC) | Note |
|---|---|---|
| `param.time.fpwm` | 4 kHz; 10 kHz | TRGO at both ends of the carrier |
| `param.time.ts` | 125 µs; 50 µs | control |
| `param.time.tc` | 1 µs; 0.5 µs | power stage: Simscape local solver, Partitioning. Backward Euler takes some forty times as long and gives the same signals: halving the step changes them more |
| `param.time.dead_time` | 3 µs; 1.5 µs | |
| `param.motor.data` | 7 numbers | what the control knows about the machine |
| `param.inv.data` | 14 numbers | the inverter and the thresholds of the DC link |
| `param.ctrl.settings` | 38 numbers | settings of the control in per unit; the choices change only `injection`, `observer` and `u_inject`, the case `resistance` also `k_psi` and `w_chi` |

## Files

| File | Content |
|---|---|
| `ccode/psm_drive.[ch]` | the drive: sequence, supervision, regulators, modulation. `psm_drive_process()` at every TRGO |
| `ccode/psm_machine.[ch]` | data, base values, current along d for the smallest total current |
| `ccode/psm_listen.[ch]` | speed, angle and flux of the rotor before the start |
| `ccode/psm_obsv.[ch]` | the observer of the note |
| `ccode/psm_inject.[ch]` | angle from the injection, for `psm_obsv` |
| `ccode/psm_vec.h` | space vectors |
| `ccode/psm_drive_simulink.[ch]` | the C Caller |
| `build_model.m` | writes the .slx by script with the blocks of the library: `three_phase_pwm_modulator`, `bridges_ssc`, `pmsm_uvw`, `propeller` |
| `results/` | signals of the cases in Simulink (`run_cases.m`; `_sic`, `_bemf`, `_imposed` in the names are the choices), diagrams of the model (`build_model.m`) |
| `check/` | the circuit in C (`plant.c`), data of machines and inverters (`machines.py`), test vectors of the note (`vectors/`), checks: `check_drive.py` on the PC, `check_arm.py` on an emulated Cortex-M33 |

On the microcontroller: all the files of `ccode` except `psm_drive_simulink.[ch]`, and `bemf_obsv_ipm.[ch]` with `math_f.h` of the
library. Single precision, no dynamic memory. Compiled for a Cortex-M33 with single precision unit: 12.8 kB of code and 5.1 kB for
`bemf_obsv_ipm`, 3.1 kB of data, at most 2602 instructions in a sample, that is about 21 µs at 250 MHz with 2 cycles for each
instruction: 17 % of the 125 µs, 42 % of the 50 µs with SiC (`check/check_arm_output.txt`). The time on the real microcontroller is still
to be measured.
