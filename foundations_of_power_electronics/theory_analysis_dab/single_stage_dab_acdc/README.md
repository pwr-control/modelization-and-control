# single_stage_dab_acdc — 1 kW single-stage DAB AC/DC converter with real-time mode transition

A model of the converter of D. Sha, D. Zhang, J. Zhang, *"A Single-Stage Dual-Active-Bridge AC–DC Converter
Employing Mode Transition Based on Real-Time Calculation"*, IEEE Trans. Power Electron., vol. 36, no. 9,
pp. 10081–10088, Sept. 2021: 220 V / 50 Hz grid to a 60 V battery or DC bus, 1 kW, 100 kHz, in **one stage**
(no PFC boost, no DC link), with a power factor close to 1 and zero-voltage switching (ZVS) of the primary.

The idea of the paper: a DAB whose primary bridge works directly on the **ac** grid voltage, so that no rectifier
and no DC link are needed. The primary is a half bridge of two bidirectional switches (anti-series MOSFET pairs) across split capacitors
C1, C2; the secondary is a full bridge on the 60 V side. The secondary bridge makes a three-level voltage with
two phase shifts **x** and **y** (per unit of the switching period). For a sinusoidal grid current the average
transferred current must follow iref = A |sin θ|; the paper computes x and y in real time at every control
period from iref and from the ZVS boundary of the primary, in **mode 1** (circle, near the peak of the grid
voltage) or **mode 2** (hyperbola, near the zero crossing). There is **no current loop**: a slow voltage PI
with a 100 Hz notch sets only the amplitude A.

Note: [`research/power_electronics/single_stage_dab_acdc`](https://github.com/pwr-control/repositories-documentation/tree/main/research/power_electronics/single_stage_dab_acdc)
of repositories-documentation (`single_stage_dab_acdc.pdf`) derives the modulation, describes this model and
collects the results below, with the ZVS margin of the primary set by the dead time (draft PR #42 of
repositories-documentation until it is merged into main).

| File | Content |
|---|---|
| `init_model.m` | initialization (plain-text live script): every number in the struct `param`, design figures, then it opens the model, closes the scopes and checks the `param.*` references. Run it **from this folder**. |
| `single_stage_dab_acdc_private.m` | handles to the functions of `private/` (`prv.<name>`), so that the init also runs in the Live Editor (it does not see `./private`), as in `../three_phase_dab` |
| `private/` | `ssdab_pwm_param`, `ssdab_ctrl_param` (gains, notch, PLL, the struct read by the control block), `ssdab_design` + `plot_modulation_map` (lossless operating points), `ssdab_modulation` (same code as the block), `check_model_param_refs` |
| `single_stage_dab_acdc.slx` | the model (power stage, control, PWM, logging, scopes) |
| `plot_results.m` | figures and figures of merit of a run (power, efficiency, power factor, THD, output ripple, switching waveforms) |
| `tools/mfcn_src/` | the code of the two MATLAB Function blocks (`ssdab_control.m`, `ssdab_pwm.m`) |
| `tools/generate_model.py`, `tools/check_model.py` | the generator of the `.slx` (no MATLAB needed) and its structural checks (see "Regenerating the model") |
| `claude_analysis/` | Python twin of the model (`ssdab_twin.py`: same circuit, same control code), the runs behind "Simulation results" (`ssdab_runs.py`, output in `ssdab_runs_output.txt`), their figures (`ssdab_figures.py`, `figures/`), the Octave test of the block code (`test_mfcn.py`) |

## The model

The model uses **Simscape Foundation blocks only** (no block of `pwr-control/library`, which is not needed).

**Power stage** (`power_stage`), Table III of the paper:

| Part | Value | Note |
|---|---|---|
| grid | 220 V rms, 50 Hz | `grid_voltage` (Sine Wave) → Controlled Voltage Source |
| L1 | 100 µH, 50 mΩ | filter inductor; the resistance is an estimate |
| C1, C2 | 10 µF each, 10 mΩ ESR | split capacitors; the midpoint b is the return of the HF current |
| S1a–S1b, S2a–S2b | C3M0030090K (900 V SiC) | two bidirectional switches (anti-series pairs, common source) |
| Lk | 10 µH, 40 mΩ | leakage inductance, primary side (resistance estimated) |
| Lm | 121 µH | magnetizing inductance, primary side, after Lk |
| transformer | n = 2.8 (n:1) | Foundation Ideal Transformer |
| S3–S6 | IPT015N10N5 (100 V Si) | full bridge: leg c = S5/S6, leg d = S3/S4 |
| C3 | 30.12 mF, 5 mΩ ESR | output capacitor (ESR estimated), starts at 60 V |
| load | 10 Ω (360 W) + 5.625 Ω from 0.15 s (1 kW) | Fig. 16 of the paper |

Each MOSFET (`S1a` … `S6`, one subsystem each) is a Foundation Switch (Ron when the gate is high, 1e-8 S when
low), a piecewise-linear body diode (Vf, Rd) and a linear Coss in series with 1 mΩ, from drain D to source S:

| Device | Ron | body diode Vf + Rd | Coss | Source |
|---|---|---|---|---|
| C3M0030090K | 30 mΩ (typ, 25 °C) | 3.0 V + 86 mΩ (4.5 V at 17.5 A) | 200 pF (linear estimate) | Wolfspeed datasheet rev. 07 |
| IPT015N10N5 | 1.5 mΩ (max, 25 °C) | 0.7 V + 2 mΩ | 3.9 nF (Qoss ≈ 235 nC at 60 V) | Infineon datasheet |

The Simscape local solver is Backward Euler at `param.sim.tc` = 25 ns (400 steps per switching period,
8 steps of dead time), fixed cost, 5 nonlinear and 4 mode iterations.

**Control** (`control`, masked, parameter `pc = param.ctrl.mlf`): MATLAB Function block `ssdab_control`,
discrete at 50 kHz (Tc = 20 µs = two switching periods), behind a unit delay of vac and vdc (one control
period of sampling and computation delay):
1. PLL: SOGI quadrature generator (gain √2) + PI on the normalized phase error (20 Hz, ζ 0.707) → angle θ and
   amplitude of vac.
2. Voltage loop: notch at 100 Hz (Q = 1) on vdc, then a PI with clamping anti-windup → A in [0, 1/8]. Gains
   from the lossless plant of the paper, io = k_io·A with k_io = n·V1/(4·fs·Lk) = 217.8 A: crossover 15 Hz,
   zero at 3.75 Hz (kp = 0.0130 1/V, ki = 0.307 1/(V·s)). The paper does not give its gains.
3. Real-time modulation, equations (3)–(12) of the paper: iref = A |sin θm| with θm the PLL angle advanced
   by 1.5 control periods (middle of the period in which x, y are used); radius C of (6); angle φ on the ZVS
   boundary of the primary (11) with the current Ip.zvs = |vac|·√(Ceq_ac/Lk) of (7); x, y from (4) (mode 1)
   when its x ≥ 0, else from (5) (mode 2); clamps of (12).
4. Polarity of the ac-side switches from the sign of vac (0.5 V hysteresis) and no switching while
   |vac| < 10 V.

**PWM** (`pwm`, masked, parameter `pp = param.pwm`): MATLAB Function block `ssdab_pwm` at the solver step;
x, y, polarity and enable are latched at the start of each switching period (Fig. 3 of the paper):
- vac > 0: S1a on in the first half period, S2a in the second, S1b and S2b always on (vac < 0: S2b, S1b, and
  S1a, S2a always on). The primary makes ±vac/2 across a–b.
- leg c (S5 upper) high on [x, 0.5 + x)·Ts, leg d (S3 upper) high on [1 − y, 1.5 − y)·Ts: vcd = +Vdc on
  [0.5 − y, 0.5 + x)·Ts and −Vdc half a period later. Leg d makes the leading edges, leg c the trailing edges.
- dead time 200 ns on every rising gate edge.

Gate order of the vector `g`: S1a, S1b, S2a, S2b, S3, S4, S5, S6.

**Logging**: `log_slow` (To Workspace, 1 µs: vg, iac, vac, vdc, iload, vC2 and the 11 control signals),
`log_fast` (every solver step, last 2 ms of the run: vab, iLk, iLm, vcd, is, vac and the 8 gates), four
scopes (grid, DC, modulation, switching).

## How to run

1. From this folder run `init_model.m` (Command Window or Live Editor). It fills `param`, prints the PWM, the
   control gains and the lossless operating points, plots x, y and the mode over a quarter of the grid period,
   opens `single_stage_dab_acdc.slx`, closes the scopes and checks that every `param.*` name of the model
   exists.
2. Run the model (0.3 s). Then `plot_results.m` prints, for two grid periods before the load step and at the
   end of the run: input and output power, efficiency, power factor, THD of the grid current, output voltage
   and ripple; and draws the grid side, the modulation over the last grid period and the last switching
   periods.

**Run time.** 0.3 s at tc = 25 ns is 12 million solver steps. `param.sim.tc = 50e-9` runs about twice faster
(Np = 200, Nd = 4) but the numerical loss of Backward Euler doubles ("Solver step" below); `param.sim.simlength`
and `param.load.t_on` set the length of the run and of the load step.

## Parameter structure

| Group | Content |
|---|---|
| `param.sim` | `simlength`, `tc`, Simscape iterations, logging (`t_log`, `t_fast`, `n_fast`, channel names `log_slow`, `log_fast`), `check_param_refs`, `plot_design` |
| `param.grid` | `Vrms`, `fg`, `V1` (peak), `w0` |
| `param.hw` | `L1`, `R1`, `C1`, `C2`, `rC`, `Lk`, `Rk`, `Lm`, `n`, `C3`, `rC3` |
| `param.dev` | `primary` and `secondary` (`name`, `Ron`, `Vf`, `Rd`, `Coss`), `rCoss` |
| `param.load` | `R_base`, `R_step`, `t_on`, `t_off`, `vdc0` |
| `param.pwm` | `fs`, `t_dead`, `tc`, `Ts`, `Np`, `Nd` — numeric only: read by the PWM block |
| `param.ctrl` | control frequency, voltage PI, notch, PLL, ZVS margin `Ceq_ac`, zero-crossing block, and `mlf`: the numeric struct read by the control block |
| `param.design_in`, `param.design` | lossless operating points (informative) |

## Simulation results

The numbers and figures below come from the Python twin of the model, `claude_analysis/ssdab_twin.py`: the same
circuit (nodal equations, Backward Euler at the same step, the same models of the switches, body diodes and Coss)
and the same control code (the code of the two MATLAB Function blocks, run in Octave on the same inputs, gives the
same outputs as the twin: `claude_analysis/test_mfcn.py`). The Simulink model itself was not run here (no MATLAB);
after a run, `plot_results.m` prints the same figures of merit, so the two can be compared.
`claude_analysis/ssdab_runs.py` makes all the runs in about 2 minutes (output in `ssdab_runs_output.txt`, data in
`results/`, not tracked), then `claude_analysis/ssdab_figures.py` draws the figures (`figures/*.pdf`; the `.png`
copies are not tracked). Each window is two grid
periods; the THD takes the harmonics 2 to 40 of the grid current; a "hard turn-on" is a turn-on with a
drain-source voltage above half the blocked voltage; angles are grid angles (0° at a zero crossing), and the
angle ranges of the tables are folded into 0°–90° from the nearest zero crossing.

### Steady state

Runs of 0.1 s that start at the load, window 0.06–0.10 s, model as in `init_model.m`:

| | 360 W | 1 kW | paper (prototype) |
|---|---|---|---|
| input / output power | 379.4 / 360.8 W | 1048.0 / 1000.0 W | |
| efficiency at tc = 25 ns | 95.1 % | 95.4 % | about 94.6 % at 1 kW, 95.75 % at the peak (Fig. 15) |
| efficiency without the numerical loss (tc → 0) | | 97.2 % | |
| power factor | 0.970 | 0.994 | 0.98 and 0.99 (Fig. 12) |
| THD of the grid current | 16.7 % (3rd 13.8 %) | 7.1 % (3rd 2.5 %, 5th 2.8 %) | |
| 100 Hz ripple of the output voltage, pk-pk | 0.75 V | 1.84 V (3.1 %) | 3.6 % at 1 kW (Fig. 16) |
| modulation | mode 2 over the whole period | mode 1 from 45° to 135° | mode 2 only below about 410 W (Fig. 9) |
| peak of iLk | 10.9 A | 20.7 A | 19.4 A lossless, (8) |
| hard turn-ons of the primary | 2.6 % (4°–13°) | 17.0 % (4°–20° and 45°–60°) | ZVS on all switches at 1 kW |
| hard turn-ons of S5, S6 | 19.5 % (72°–90°) | none | S5, S6 hard near the peak at 360 W |
| hard turn-ons of S3, S4 | 0.1 % | none | |

- The power factor is close to the one of the paper. It is below 1 mostly because of the 50 Hz current of C1 and
  C2 (0.49 A peak; with an ideal current shape and the input power of the twin 0.981 at 360 W and 0.997 at 1 kW),
  the rest is the distortion.
- The current shape comes from the modulation only (no current loop), and the modulation assumes ideal edges. A
  real edge comes either when the outgoing switch turns off (the current charges the Coss in the right direction)
  or when the incoming switch turns on, one dead time later (it does not). Near the zero crossing the secondary
  pulses are a few hundred ns long, so the dead time changes the transferred current a lot. With 100 ns of dead
  time instead of 200 ns the THD falls from 7.1 % to 2.2 % at 1 kW and from 16.7 % to 8.8 % at 360 W (table in
  "ZVS margin"). At 360 W the top of the current is also flattened from 72°, where S5 and S6 lose ZVS.
- Near the zero crossing the blocked voltage is small (below 100 V at 18°): the hard turn-ons of the primary there
  cost little energy. The ones at 45°–60° at 1 kW are at full voltage: see "ZVS margin".
- The efficiency without the numerical loss is above the measured one: the model has no core loss, no gate-drive
  loss, and its only switching loss is the Coss energy at a hard turn-on.

### Load step (bench of init_model.m)

Figure [`claude_analysis/figures/bench.pdf`](claude_analysis/figures/bench.pdf): grid current, output voltage and
A of the voltage PI around the load step.

360 W to 1 kW at 0.15 s. The output voltage falls to 56.0 V (the 10 ms average to 57.0 V at 0.170 s) and is back
within 0.5 V of 60 V 100 ms after the step. A goes from 0.026 to 0.085 in 30 ms and settles at 0.081. The paper shows a
small dip but gives no gains: the dip is set by the crossover of the voltage PI (15 Hz here, an estimate),
ΔP / (2π fc C3 Vdc) ≈ 3.8 V. The grid current follows A without a current loop.

### Mode transition and current shape

Figure [`claude_analysis/figures/line_period.pdf`](claude_analysis/figures/line_period.pdf): grid current at 1 kW
and at 360 W, x and y at 1 kW, and the mode over one grid period.

At 1 kW mode 1 runs from 45° to 135° (Fig. 9 of the paper: 47.5°); at 360 W the converter stays in mode 2 (the
360 W curve of the mode panel is drawn slightly above 2). x and y change steeply in the first degrees of mode 1:
the arcsin of (11) has a vertical tangent where it reaches −1 (about 52°); from 52° to 128° x + y = 0.5
(square-wave secondary, single phase shift). The grid current has a small step at each mode change and a 7 kHz oscillation, up to 0.7 A in mode 1: the
resonance of L1 with C1 and C2 in series (7.1 kHz), excited at the mode changes and damped only by the estimated
resistances of L1, C1 and C2 (70 mΩ in all: quality factor about 60, decay in about 3 ms).

Figure [`claude_analysis/figures/switching.pdf`](claude_analysis/figures/switching.pdf): vab, n vcd, iLk and iLm
over three switching periods at 1 kW.

Left: the peak of the grid voltage (mode 1, square-wave secondary). Right: mode 2, three-level secondary with the
edge of the primary in the zero level of the secondary. The magnetizing current iLm (±3.5 A at the peak) is part
of iLk; at the edge of the primary it has the sign that helps ZVS.

### ZVS margin

Equation (7) of the paper sets the current of the primary at its edge to Ip.zvs = |vac| √(Ceq_ac / Lk), the
current that charges the output capacitances of the half bridge. The paper does not give Ceq_ac: 1.0 nF
reproduces the mode boundaries of its Fig. 9, 4.1 nF the ones of its Fig. 7 (two C3M0030090K have about 0.35 nF).

In the model the edge itself is not the problem: 2.5 A charge the 0.4 nF of the two switches in about 40 ns. The
problem is the dead time. After the edge, the body diode of the incoming switch conducts while the current goes
back towards zero; the gate turns on one dead time after the turn-off of the outgoing switch, and the turn-on is
soft only if the current still flows in the body diode then. So the current at the edge must be at least

    Ip.dt = (|vac|/2 + n |vcd(0)|) t_dead / Lk

with vcd(0) the secondary voltage at the edge of the primary: −Vdc in mode 1 (the negative pulse of the
secondary is still on), 0 in mode 2 (the edge falls in the zero level of the secondary).

- Mode 2: Ip.dt = |vac| t_dead / (2 Lk), which is (7) with Ceq_ac = t_dead² / (4 Lk) = 1.0 nF: the margin of
  Fig. 9.
- Mode 1: Ip.dt = (|vac|/2 + n Vdc) t_dead / Lk: 6.5 A at the peak, i.e. 0.0208 |vac|, close to the margin of
  Fig. 7 (0.0203 |vac|, 4.1 nF); 5.6 A at the start of mode 1 (45°), 2.5 times the 2.2 A of (7) with 1.0 nF.

With the margin of Fig. 9 (the model) the primary therefore turns on hard in the first 15° of mode 1:

Figure [`claude_analysis/figures/primary_edge.pdf`](claude_analysis/figures/primary_edge.pdf): vab and iLk around
the edge of the primary at 1 kW, at 235° and at the peak.

At 235° (55° after the zero crossing) the current is −2.6 A at the turn-off: the voltage swings over, but the
current reverses after about 80 ns, the body diode stops conducting and the voltage swings back before the gate
turns on at 200 ns. At the peak the current is −14 A and stays negative. Over a whole grid period (figure
`edge_current.pdf` of the note) the current at the edge is even about zero from 45° to 55°: once the turn-on is
hard, the voltage of the half bridge changes only when the gate turns on, one dead time late, and this delay moves
the current of the whole period (lossless: −2.4 A). From 55° the current grows quickly and it reaches the
dead-time condition at about 60°. In mode 2 the current is at most the condition (on it before the zero crossing,
up to 1.5 A below it after), so the voltage swings back partly (10–30 % of the blocked voltage).

With the margin of Fig. 7 the primary is ZVS in mode 1, but the larger margin also moves the edges in mode 2, and
S5 and S6 turn on hard at 38°–52° (as the lossless check of Fig. 7 predicts, 41°–53°).

The two conditions suggest one margin per mode: (7) with 1.0 nF in mode 2, the dead-time one in mode 1. The twin
has it as an option, `zvs_dt = 1`; **it is not in the model**, which follows the paper. The mode is still chosen
with (7), then in mode 1 x and y are computed again with Ip.zvs + n vdc t_dead / Lk. It is a first try: near the
mode boundary x can become slightly negative (a short zero level appears while (4) assumes mode 1).

Figure [`claude_analysis/figures/zvs.pdf`](claude_analysis/figures/zvs.pdf): drain-source voltage at every turn-on
against the grid angle (1 kW with the two margins, 360 W).

| 1 kW | margin of the paper, 1.0 nF (model) | margin of Fig. 7, 4.1 nF | dead time 100 ns | dead-time margin in mode 1 (twin) |
|---|---|---|---|---|
| efficiency (tc = 25 ns) | 95.4 % | 96.0 % | 95.8 % | 95.8 % |
| power factor | 0.994 | 0.996 | 0.997 | 0.996 |
| THD | 7.1 % | 6.2 % | 2.2 % | 4.3 % |
| hard turn-ons of the primary | 17.0 % (4°–60°) | 1.1 % (4°–7°) | 10.8 % (4°–56°) | 4.6 % (4°–16°) |
| hard turn-ons of S5, S6 | none | 14.0 % (38°–52°) | 1.2 % | 4.9 % (47°–54°) |
| mode 1 from | 45° | 51° | 46° | 47° |

| 360 W | margin of the paper, 1.0 nF (model) | margin of Fig. 7, 4.1 nF | dead time 100 ns |
|---|---|---|---|
| efficiency (tc = 25 ns) | 95.1 % | 95.1 % | 94.9 % |
| power factor | 0.970 | 0.970 | 0.978 |
| THD | 16.7 % | 14.2 % | 8.8 % |
| hard turn-ons of the primary | 2.6 % | 0.2 % | 3.5 % |
| hard turn-ons of S5, S6 | 19.5 % (72°–90°) | 20.4 % (72°–90°) | 17.6 % |

At 360 W the dead-time margin in mode 1 changes nothing: the converter stays in mode 2.

### Solver step

Backward Euler loses energy at every edge (the ringing of Lk with the Coss and the fast transitions are damped
numerically), and the loss grows with the step. At 1 kW:

| tc | 50 ns | 25 ns (default) | 10 ns | → 0 (straight line) |
|---|---|---|---|---|
| input power | 1066.2 W | 1048.0 W | 1036.9 W | |
| efficiency | 93.7 % | 95.4 % | 96.5 % | 97.2 % |
| THD | 7.4 % | 7.1 % | 6.8 % | |
| peak of iLk | 22.0 A | 20.7 A | 20.4 A | |

The numerical loss is 1.7 points at 25 ns and 3.4 points at 50 ns; the other figures of merit change little. For
the efficiency use tc ≤ 10 ns or this extrapolation.

### Estimates and open points

- The paper gives no resistances, no device models, no ZVS margin (Ceq_ac) and no gains of the voltage loop and
  of the PLL: the values used are marked "estimate" in `init_model.m`. The Coss of both devices is linear (the
  real one of the C3M0030090K is larger at low voltage).
- ZVS margin per mode (above): only in the twin. It could become an option of the control block; a cleaner
  version should keep x ≥ 0 in mode 1 and also look at the edges of S5 and S6.
- Dead time: the distortion of the grid current comes mainly from the edges that wait for the dead time. A shorter
  dead time (100 ns: THD 2.2 % at 1 kW) or a correction of x and y by the expected edge delay would reduce it.
- The input filter (L1 with C1, C2 in series, 7.1 kHz) is lightly damped: its oscillation is visible on the grid
  current at 1 kW.

## Regenerating the model

The `.slx` was written by `tools/generate_model.py` (Python, no MATLAB), with the generic `.slx` writer of
`pwr-control/library` (`library/masked_models/semiconductors_bridges/tools/slxlib.py`) and the MATLAB Function
rules of `library/masked_models/power_supply_emulators/tools`. It is in the R2026a format; Simulink re-saves
it in its own format. `python3 tools/check_model.py` checks the connections, the Stateflow parts of the two
MATLAB Function blocks, that the code in the blocks is the code of `tools/mfcn_src/`, and lists the `param.*`
names of the model (`tools/param_refs.txt`).

When the model is edited in Simulink, the `.slx` becomes the reference: the generator is only needed for a
new start, and the code of the MATLAB Function blocks must then be copied back to `tools/mfcn_src/` if it is
changed in the block.
