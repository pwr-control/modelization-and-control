# single_phase_afe — single-phase AFE with active power decoupling

Full-bridge active front end (AFE) between two phases of a 690 V grid, 225 kW class, 5 kHz
unipolar PWM with double update (control at 10 kHz), with a second full bridge — the *ripple port* —
that takes the 100 Hz power pulsation of the single-phase connection away from the DC link. The
method is described in the note *Active power decoupling of a single-phase AFE with a ripple port*
(`repos_doc/single_phase_afe_power_decoupling/` of `repositories-documentation`, copy in
`library/library/documentation/single_phase_afe_power_decoupling/`).

| File | Content |
|---|---|
| `init_model.m` | initialization: every number in the struct `param`, then it opens the model. Run it **from this folder** (the functions of `private/` are visible only to the files of this folder). |
| `private/` | the parameter functions of this model (table below) |
| `single_phase_afe.slx` | the model: three-phase grid emulator behind a transformer impedance, LCL filter, two full bridges with IGBT loss and thermal models, DC link, current-source load, the whole control |
| `plotting_results.m` | figures of a run in gray levels, saved as PDF or EPS (vector graphics) with a settable line width: see *Plotting the results* |
| `decoupling_video.m` | video (MP4) of the start of the active power decoupling, from the steady state without decoupling into the steady state with it: DC-link voltage, output current of the inverter, buffer current and voltage in a 60 ms window that moves by whole grid periods (the waveforms stand still, each new picture fades in over the last one), with the DC-link voltage of the whole video below and a box on the window, and readouts such as P, Q and THDi of the grid current; dark or light: see *Video of the decoupling* |
| `plotting_results_sim_results.m` | older post-processing script copied from another model: it loads `sim_results_50Hz_10kHz_2.mat`, which is not in this folder, and reads signals this model does not log (`mosfet_*`, `diode_bridge_rectifier_data_sim`, `grid_metering_sim`) |
| `debug_models/single_phase_afe_ideal.slx`, `debug_models/dcdc_buffer.slx` | companion study models on the legacy names of the old flat init `init_model_legacy.m` (removed in 190d32f); `single_phase_afe_ideal` also reads names the legacy init never defined: `Vdc_nom`, `Vac_FS`, `Xbez`, `adc11_quantization`, `Ld_fht1`, ... |
| `debug_models/test_thd.slx` | test of the online THD MATLAB Function; reads `glb_time.ts_afe` and a `grid_current` signal from the workspace |
| `spectrum.m`, `power_losses_calculation.m`, `plant_estimator.m`, `virtual_phase_shift_filter_analysis.m` | older scripts, left as they were (the first two reference legacy variables that neither init defines) |
| `claude_analysis/` | dimensioning check of October 2026: Python script, its printed output and the figures (PDF and PNG); `single_phase_afe_grid_fixes_figure.py` draws `figures/single_phase_afe_grid_fixes.pdf` (grid side before and after, December 2026) from two saved runs |
| `figures/` | PDF and EPS figures of `plotting_results.m`, one folder per run (git-ignored) |

## The model

**Power stage.** The grid emulator gives the three phase voltages of a 690 V, 50 Hz grid (ideal
sources) behind the short-circuit impedance of a 1 MVA transformer (ucc 5 %, ur 1 %: 74.2 µH with
4.76 mΩ per phase, blocks `Ltr_a`, `Ltr_b`, `Ltr_c` of the subsystem `grid`). The AFE is a full
bridge connected between phases *a* and *b* through an LCL filter: 250 µH on the bridge side
(`LFu1`, + line), 200 µF with 50 mΩ (`CFu`), 250 µH on the grid side (`LFu2`, − line); resonance
1007 Hz on a stiff grid, 908 Hz with the transformer. The DC link is 2.4 mF
(`hwdata.afe.CFi/3` of the legacy data set) and has a current source (block `load_current` of the
subsystem `load`) that ramps to 222 A, 275 kW, in 0.25 s. The source injects this power into the
DC link: the AFE works as an inverter and delivers about 272 kW to the grid (open point 10). The ripple port is a second full bridge whose DC side is the buffer (1500 V reference)
and whose AC side is tied to the DC-link rails through two 250 µH inductors: seen from the DC link
it is a boost stage, so the buffer voltage must stay above `udc`. Since December 2026 its two legs
are T-type three-level legs (library `full_bridge_three_level_ttype_ideal_switch`, driven by
`single_phase_three_levels_PWM_modulator`), and the buffer is two 7.2 mF capacitors in series
(3.6 mF in total) with a 10 kΩ bleeder across each half: upper half `u1`, lower half `u2`, neutral
point between them (see *Neutral-point balancing of the buffer* below). The grid bridge uses the
Infineon FF1200R17IP5 (1700 V) with the loss and thermal model of the library
(`use_thermal_model`, 0 in the init at present).

**Control** (all at `ts = 100 µs`, trigger at the bottom and at the top of the carrier):

- FHT-PLL on the three grid voltages; the block `add_theta_offset` adds
  `param.afe.ctrl.pll.theta_offset` = +30° to its angle, so θ is the angle of `u_ab`, the voltage of
  the AFE (the PLL itself locks to `u_a`);
- DC-link voltage PI (2/35, limit ±1.65 pu, reference step at 1 ms and 20 ms low-pass) → amplitude
  of the grid current, in phase with the voltage;
- grid current: the measured current is α, the virtual β is built by a first harmonic tracker
  (variants: SOGI or phase-shift filter, Simulink or C-Caller), αβ→dq at θ, dq vector PI (0.5/45,
  limit 1 with the vector clamp, output divided by `udc_pu`), dq→αβ, unipolar PWM;
- buffer voltage PI (2/18, ±1, 20 ms reference low-pass) → DC component of the buffer current
  reference;
- ripple loop: double-integrator observer of `udc_pu` (a wide band-pass around 100 Hz, output
  `v_hat/omega_base`) → phase-shift filter at 2·f (+90°, sign changed) gives the quadrature signal →
  αβ→dq at 2θ → vector PI (1/18, limit 1, enabled at `param.sim.t_apd_enable` = 1.5 s) → dq→αβ at 2θ, **β output** → 100 Hz
  component of the buffer current reference. The β output lags the detected vector by 90° and
  compensates the integrator of the DC-link capacitor, so the vector PI sees a plant with almost
  no phase (−9° in total);
- buffer current PI (1/18, ±1, base 750 A) with the feed-forward `udc_pu`; the sign of the loop is
  inverted (Gain −1 on reference and measurement) because the plant gain from the duty to the
  current is negative; output = duty of the ripple-port bridge;
- neutral-point balancing of the buffer (Variant Source `balancing_variant`): either
  `dclink_balancing` (PI 0.25/18 on `(u1 − u2)·sign(i)` added to the duty) or
  `dclink_balancing_mfcn` (MATLAB Function `np_balancing_ctrl`, common-mode offset of the two legs,
  default), see below.

## How to run

1. Add the `library` repository to the MATLAB path with subfolders (blocks, C-Caller sources,
   device data sets).
2. From this folder run `init_model.m`: it fills `param`, prints the list of the local overrides of
   `private/`, opens `single_phase_afe.slx`, closes the scopes and checks that every `param.*` name
   read by the model exists (`check_model_param_refs`).
3. Run the simulation (`param.sim.simlength = 2.5` s; the ripple loop is enabled at
   `param.sim.t_apd_enable = 1.5` s, which `afe_ctrl_param` puts in `param.afe.ctrl.apd.t_enable`:
   it starts from a settled state and has 1 s to settle; the run takes about 26 min on R12),
   save it if you want to keep it (`save sim_results_1`) and plot it with `plotting_results` (next
   section) or make the video with `decoupling_video` (see *Video of the decoupling*). The results
   below that say 1.25 s were made with the earlier defaults, a run of 1.25 s with the ripple loop
   enabled at 0.5 s.

## Plotting the results

`plotting_results.m` draws the logged signals in gray levels and saves each figure as vector
graphics (PDF or EPS) in `figures/<name of the run>/`:

```matlab
plotting_results                         % right after a simulation (variables in the workspace)
plotting_results('sim_results_2.mat')    % a saved run
plotting_results('sim_results_2.mat', 'format', {'pdf', 'eps'}, 'line_width', 1.5, 'titles', false)
```

Settings (name-value pairs; the defaults are at the top of the file): `format` (`'pdf'`, `'eps'`
or both), `line_width` and `axes_line_width` [pt], `gray_levels` and `line_styles` of the 1st to
4th trace of one axes, `font_size`, `width` and `row_height` [cm], `titles`, `legend_location`,
the windows (`n_periods`: steady state at the end of the run, `t_zoom`, `n_fft_periods`),
`n_harmonics`, `f_max_spectrum`, `max_points`, `out_dir`, `visible`.

Figures: `startup`, `grid`, `afe_bridge`, `afe_bridge_zoom`, `dclink_buffer`, `current_control`,
`dclink_voltage_control`, `buffer_control`, `grid_current_thd`, `grid_current_spectrum`, and
`igbt` when the thermal model is on. A trace keeps at most `max_points` points (the min and the
max of each time bin, so the envelope of the switching ripple stays): one figure is 25 to 410 kB
in PDF. The grid current is drawn from the AFE into the grid (`−i_a`: the grid emulator measures `i_a`
positive from the grid into the AFE), in the same direction as the bridge current, which is
positive from the bridge towards the grid. In this model the AFE delivers the power (open point
10): P > 0 is the power delivered to the grid, and Q > 0 (current behind `u_ab`) is reactive power
delivered to the grid. The script also prints the active and reactive
power of the fundamental at the AFE terminals and the THD of the grid current.

## Video of the decoupling

`decoupling_video.m` writes a video (MP4, H.264, 1920 × 1080 px, 60 frames/s, 12 s) of the start of
the active power decoupling, from the steady state without decoupling into the steady state with it.
On top, four panels with one trace each and fixed y axes, in a window of 60 ms (3 grid periods):
DC-link voltage `u_dc`, output current of the inverter into the grid (after the LCL filter, `−i_a` as in
`plotting_results`), buffer current `i_buf`, buffer voltage `u_buf`. At the bottom, the DC-link voltage
over the video, or over `overview_range` (0.5 to 2.5 s in the example below: the whole steady state
before the start), as a band from its lowest to its highest value in one grid period, with a box on the
window shown on top; the right edge of the box is the time of the frame. In the
default `'trigger'` mode the window moves by whole grid periods from the start of the decoupling, as on
an oscilloscope triggered by the grid voltage: the waveforms stand still while their amplitude changes,
and the time labels run (one grid line per grid period). The 1.2 s of the run shown play 10 times slower
than real time: the window moves on 5 times per second of video, and each new picture fades in over
the last one in 0.15 s (`crossfade`; inside the panels only, the texts and the time labels change at
once), so the amplitudes change smoothly; the frames in between repeat the picture. In the `'sweep'`
mode the window is fixed (time axis 0 to 60 ms) and a cursor writes the data of the current sweep over the
previous one; in the `'scroll'` mode the window slides at constant speed over the run. The data with
the decoupling on is shaded, and the numbers on the right of each panel title are computed over the
last grid period before the time of the frame: peak-to-peak ripple of `u_dc`; P and Q, active and
reactive power of the fundamental at the AFE terminals delivered to the grid (from `u_ab` and the grid
current, as in `plotting_results`), and THDi, the THD of the grid current (harmonics 2 to 50); 100 Hz
amplitude of `i_buf`; peak-to-peak swing of `u_buf`. The default `'dark'` theme draws on a dark
background, as on a scope screen, the `'light'` theme on white. Two settings draw more behind the
trace: `afterglow` (trigger mode: the windows of the last grid periods, fading, as on an oscilloscope
with persistence; one window by default) and `reference` (trigger and sweep modes: the last window
before the decoupling, in gray, once the decoupling is on; on by default).

The run needs a steady state before the ripple loop starts, and the defaults of `init_model.m`
(`param.sim.simlength = 2.5` and `param.sim.t_apd_enable = 1.5`) give it: the current source reaches
its full power at 0.25 s, the mean voltage of the buffer settles by about 0.6 s and the balance of its
two halves by about 1.3 s (within 0.1 V), so the ripple loop starts from a settled state at 1.5 s and
has 1 s to settle. Then

```matlab
init_model                                  % simlength = 2.5 and t_apd_enable = 1.5 (defaults)
sim(model);
save sim_results_video
ov = {'overview_range', [0.5 2.5]};         % overview from the end of the start-up
decoupling_video('sim_results_video.mat', ov{:})   % -> figures/sim_results_video/decoupling_video.mp4
decoupling_video('sim_results_video.mat', ov{:}, 'theme', 'light', ...
    'out_file', 'figures/sim_results_video/decoupling_video_light.mp4')
plain = {'afterglow', 0, 'reference', false, 'crossfade', 0};   % only the trace, the pictures jump
decoupling_video('sim_results_video.mat', ov{:}, plain{:}, ...
    'out_file', 'figures/sim_results_video/decoupling_video_plain.mp4')
decoupling_video('sim_results_video.mat', 'mode', 'scroll', 'current', 'bridge', 'overview', 0)
```

Settings (name-value pairs; the defaults are at the top of the file): `mode` (`'trigger'`, `'sweep'`
or `'scroll'`), `duration`, `window` (a whole number of grid periods in the sweep mode), `t_first` and
`t_last` (time of the first and of the last frame, at the right edge of the window or at the cursor:
by default 200 ms, and at least one window, before the start of the decoupling, and the end of the
run), `frame_rate`,
`width`, `height`, `current` (`'grid'`, or `'bridge'` for the AFE bridge current with its switching
ripple), `t_enable` (read from `param` by default), `overview` (number of the panel shown at the
bottom, 0 for none), `overview_range` (by default the time of the video), `readouts`, `shade`,
`afterglow` (number of earlier windows, 0 for none), `reference`, `crossfade` (time over which a new
picture fades in, trigger mode, 0 for none), `theme` (`'dark'` or `'light'`),
`line_width`, `font_size`, `color`, `quality`, `out_file`, `preview` (frames
also saved as PNG, to check the layout), `visible`. The frames are drawn off screen with
`print -RGBImage` at 100 dpi, so the size of the video does not depend on the screen; each trace is
reduced once to the min and max of fixed time bins of about one pixel, so the switching ripple keeps
its envelope and the traces do not flicker in the scroll mode.

Run of the video (R12, MATLAB R2026b): the 2.5 s run takes 26 min, then the video about 1 min in the
trigger mode, where only 61 of the 720 frames are drawn (7.3 MB; 4.4 MB without the cross-fade, as a
repeated frame costs almost nothing and the frames of a fade all differ). The sweep and scroll modes
draw every frame: about 3 min for a 10 s video (light theme, a 200 ms window and no overview: 5 MB in the
sweep mode, 70 MB in the scroll mode, whose size hardly depends on `quality`). Before the start (1.1 to
1.5 s) `u_dc` has 315 V peak to peak at 100 Hz and the grid current 12.6 % THD (397 A rms), and the two
halves of the buffer are within 0.1 V of each other from 1.3 s on (at 1 s, the start of a 2 s run, they
were still 0.56 V apart). After the start the ripple of `u_dc` is 100 V peak to peak after 0.28 s and 40 V
after 0.56 s; in the last 200 ms (2.3 to 2.5 s) `u_dc` has 21 V peak to peak and the grid current
1.4 % THD, while the buffer carries 225 A at 100 Hz and swings 248 V peak to peak around 1500 V
(halves balanced within 0.1 V). The ripple is still going down slowly at 2.5 s (13 V in the last grid
period). The readouts of the video (one grid period each) show P at 271.8 to 272.7 kW and Q near
30 kvar (the filter capacitor; 34 kvar just after the start), while THDi goes from 12.7 % at 1.3 s to
6.9 % at 1.64 s, 2.7 % at 2.0 s and 1.7 % at 2.5 s.

## Parameter structure

| Group | Content |
|---|---|
| `param.sim` | `simlength`, `t_apd_enable` (start of the ripple loop), `tc` (Simscape step 1 µs), `use_thermal_model`, `nonlinear_iterations`, `check_param_refs` |
| `param.time`, `param.glb_time` | PWM frequency, trigger, dead time, `tc_factor`; `glb_time = timing_param(param.time)` gives `ts_afe`, `fPWM_AFE`, `TRGO_AFE_double_update`, `dead_time_AFE`, `tc`, `Ns_afe`, ... (the names the blocks read) |
| `param.grid` | application voltage, `f_nom`, `omega_nom`, `pwr_nom` (transformer, 1 MVA), `ucc` 5 %, `ur` 1 %; `emu = grid_emulator_param(...)` (bases `u2bez`, `i2bez`, references, `sof_50Hz` state space, transformer impedance per phase `R_eq`, `L_eq` of the blocks `Ltr_a/b/c`); `frt = grid_fault_param(...)` (fault of the legacy test, both enables at 0) |
| `param.afe.hw` | `afe_hw_param(690, 225e3, fpwm)`: the legacy single-phase data set (bases `ubez` 838.4 V, `ibez` 536.8 A, `udc_nom` 1239.4 V, `CFi`, LCL values) plus the grid figures (`u_pu` 1.164, `i_pu`, `m_nom`, `f_res`, ...) |
| `param.afe.buffer` | ripple port: `C` (series value, each half is `2·C`), `L`, `RL`, `L_tot`, `udc_ref` 1500 V, `ibez` 750 A, `udc_pu_ref` (these were hard-coded in the blocks) |
| `param.afe.pwm` | `fpwm`, `double_update`, `dead_time`, `tc` |
| `param.afe.ctrl` | `afe_ctrl_param(ts, omega, t_apd_enable)`: all the gains (udc loop, current loop, FHT, SOGI, PLL, `di_obs` observer gains `ktheta`/`komega`, `apd` ripple loop, `buffer` loops); `pll.theta_offset` = π/6 (angle of `u_ab` from the PLL angle, set in the init); `balancing = np_balancing_param(ts, C_half, udc_nom, 750)`: neutral-point balancing (mask parameter `p` of `dclink_balancing_mfcn`) |
| `param.afe.variant` | `current_ctrl_ccaller`, `beta_fht` (1), `beta_sogi`, `beta_phsh`, `beta_sogi_ccaller`, `beta_phsh_ccaller` (exactly one β variant active); `balancing_mfcn` (1: MATLAB Function balancing, 0: `dclink_balancing`) |
| `param.afe.design` | informative figures: power pulsation, DC-link ripple, buffer energy and swing, switching ripples, LCL resonance with the transformer (`f_res`, limit `f_res_lim` = fs/6), static loop estimates |
| `param.afe.igbt`, `param.dev` | IGBT data set (`device_igbt_param`, FF1200R17IP5 embedded, other names through `device_data_load`) |
| `param.meas` | ADC full scales and quantization |
| `param.thermal` | heatsink object read by the bridge masks, ambient (water) temperature, loss estimate of the grid bridge |
| `param.load` | `pwr` 275 kW, `i_max`, `i_slope`, `R` |
| `param.battery` | `battery_param(...)` for the block `battery_1` (commented out in the model) |

### Functions of `private/`

| Function | Role |
|---|---|
| `timing_param(t)` | clock domain of the two bridges (and the legacy DAB domain of the battery estimator) |
| `afe_hw_param(V, P, fpwm)` | hardware data and per-unit bases of the AFE, LCL and grid figures |
| `afe_ctrl_param(ts, omega, t_apd_enable)` | every control gain and the start of the ripple loop; FHT and observer gains by closed-form pole placement (no toolbox) |
| `np_balancing_param(ts, C_half, U_base, I_base)` | gains and limits of the neutral-point balancing (`param.afe.ctrl.balancing`) |
| `grid_emulator_param(V, f, S, ucc, ur, fault)`, `grid_fault_param(...)` | grid emulator bases and references, transformer impedance per phase, fault definition |
| `device_igbt_param(name, fpwm, udc)` | IGBT data set and derived thermal/snubber values |
| `battery_param(...)` | battery pack (copied from `interleaved_buck_converter/private`) |
| `check_model_param_refs(model, param)` | lists the `param.*` names read by the model and reports the missing ones |

## What changed in the model (October 2026)

- 353 block parameters re-pointed from the flat names (`hwdata.*`, `glb_time.*`, `afe_ctrl.*`,
  `grid_emu.*`, `frt_data.*`, `single_phase_inverter_ctrl.*`, `igbt.afe.*`, `heatsink.*`, ...) to
  `param.*`; the variant conditions read `param.afe.variant.*`.
- Configuration set: `StopTime = param.sim.simlength`, `FixedStep = param.sim.tc`,
  `MaxStep = param.glb_time.tc`; Solver Configuration `MaxNonlinIter = param.sim.nonlinear_iterations`.
- Numbers that were typed inside the blocks are now parameters: buffer capacitor and inductors,
  buffer current base (750 A), all the gains of the buffer loops and of the ripple loop, the enable
  time of the ripple loop, the reference filters.
- Bases: the DC-link voltage scaling `Vdc_scale` of the `dclink` block was 1070 V while the control
  works with `udc_nom = 1239.4 V`; it now reads `param.afe.hw.udc_nom`. The grid measurements are
  scaled by `1/param.grid.emu.u2bez` and `1/param.afe.hw.ibez` as before (same values).
- `glb_time.Ns_inv` → `param.glb_time.Ns_afe`.

## Neutral-point balancing of the buffer (December 2026)

The two T-type legs of the ripple port split the buffer in two halves: `u1` (from `udc(+)` to the
neutral point `np`) and `u2` (from `np` to `udc(−)`), 7.2 mF each. Only the two 10 kΩ bleeders hold
`np` in the middle by themselves (time constant about 70 s), so a controller has to keep
`u1 − u2 ≈ 0`.

**How the bridge moves the neutral point.** The three-level modulator gives leg 1 the reference
`r1` and leg 2 the reference `r2` (states P, O, N). A leg with reference `r` spends the fraction
`1 − |r|` of the period in the O state, connected to `np`. With the buffer current `i` entering
leg 1 and leaving leg 2, the average current that the bridge pushes into `np` is

    i_np = (|r2| − |r1|)·i          C_half·d(u1 − u2)/dt = −i_np

- Up to now `r1 = m` and `r2 = −m`: `|r1| = |r2|`, so `i_np = 0` for any `m`.
- `dclink_balancing` adds its PI output `Δm` to `m`: `r1 = m + Δm`, `r2 = −(m + Δm)`. Still
  `|r1| = |r2|` and `i_np = 0`: it changes the bridge voltage (and the buffer current PI takes the
  change back), not the neutral point. Two more points: the error is multiplied by `sign(i)` before
  the PI, so with the 100 Hz current the integrator input changes sign every 5 ms and its average is
  about zero; the integral part only follows the small DC part of the current (in the disturbance
  run below it climbs to 0.11 before 0.5 s, while the current has a DC part, and then stays there).
  And the hard `sign(i)` switches at every zero crossing of the current.
- Adding the **same** offset `c` to both legs, `r1 = m + c`, `r2 = −m + c`, keeps the bridge voltage
  (`r1 − r2 = 2m`) and gives `i_np = −2·c·sign(m)·i` (while `|c| < |m|`). This is the actuator. The
  library modulator now takes `m12 = [m; c]` (a scalar `m12` works as before).

**The new controller** (`dclink_balancing_mfcn`, MATLAB Function `np_balancing_ctrl`; the code
explains every step):

1. error `e = du_ref − (u1 − u2)` in pu of `udc_nom`;
2. PI → requested balancing current `i_req` (pu of 750 A);
3. with `c = k·sign(m·i)` the bridge gives on average `i_bal = 2·k·mean|i|`, so
   `k = i_req/(2·mean|i|)`; `mean|i|` is a 20 ms low-pass of `|i|` with a floor `i_min = 0.05` pu, so
   the loop gain does not depend on the load and `k` does not blow up at light load;
4. `|k| ≤ min(c_lim, 1 − |m| − margin, |m| − margin)`: both legs stay inside the modulator range
   and keep their sign (`c_lim = 0.15`, margin 0.02);
5. `c = k·sign(m)·sat(i/i_band)`: the sign of the current is linear inside ±15 A, no chattering at
   the zero crossings;
6. anti-windup by back-calculation: the integrator gets `ki·e + k_aw·(i_ach − i_req)`, where
   `i_ach = 2·k_limited·mean|i|` is the balancing current that the bridge can really give. It stops
   when `c` is at its limit and when there is too little buffer current to work with.

Design (`private/np_balancing_param.m`): averaged over 10 ms the plant is an integrator,
`d(du)/dt = K_np·i_bal` with `K_np = 750 A/(7.2 mF·1239.4 V) = 84 1/s` in pu. PI crossover 5 Hz
(20 times below the 100 Hz ripple): `kp = 0.374`, `ki = 2.94 1/s` (zero at 1.25 Hz, phase margin
76°), `k_aw = ki/kp = 7.85 1/s`. The variant is chosen in the init:
`param.afe.variant.balancing_mfcn = 1` (new, default) or `0` (`dclink_balancing`).

**Results** (R12, MATLAB R2026b, 1.25 s, 275 kW load, ripple loop on at 0.5 s; disturbance =
100 V initial imbalance and 1 kΩ instead of 10 kΩ across the lower half, which drains 0.68 A more
from `u2` than from `u1`; figure `claude_analysis/figures/single_phase_afe_np_balancing.pdf`):

| Case | `u1 − u2`, mean 0.45–0.5 s | mean 1.2–1.25 s | THD grid current, last 0.25 s | `udc` ripple pk-pk |
|---|---|---|---|---|
| `dclink_balancing`, no disturbance | +0.76 V | +0.77 V | 1.53 % | 37.5 V |
| `dclink_balancing`, disturbance | +142 V | +199 V | 1.43 % | 33.0 V |
| no balancing (`dclink_balancing` gains set to 0), disturbance | +142 V | +198 V | 1.52 % | 36.8 V |
| new balancing, no disturbance | 0.00 V | −0.01 V | 1.53 % | 37.6 V |
| new balancing, disturbance | +2.2 V | −0.5 V | 1.55 % | 37.2 V |

`dclink_balancing` and no balancing give the same drift (the difference of `u1 − u2` stays below
1 V over 1.25 s), although the PI of `dclink_balancing` puts 0.10–0.11 on average (0.18 peak) on the
duty.
With the new balancing and the disturbance `|u1 − u2|` is below 5 V after 0.31 s and below 2 V
after 0.62 s. In the first 0.3 s the buffer current is small (mean `|i|` 16–22 A), so `|c|` goes
up to 0.14 and follows the sign of the small current (the anti-windup keeps `i_req` bounded); later
the 100 Hz buffer current (mean `|i|` 117–163 A) gives plenty of authority and `|c| ≈ 0.002` holds
the 0.6 A balancing current.
The grid current THD and the DC-link ripple do not change. With a scalar `m12` the new library
modulator gives bit-identical results to the old one (whole 1.25 s run with `dclink_balancing`).

## Grid side: PLL angle, LCL filter and transformer impedance (December 2026)

Three changes in the model and in the init (open points 8 and 9 below):

1. **Angle of the control.** The FHT-PLL locks to the positive sequence of the three phase voltages,
   that is to the angle of `u_a`. The AFE is connected between phases *a* and *b*, and its voltage
   `u_ab = u_a − u_b` leads `u_a` by 30°. The new block `add_theta_offset` (subsystem `phase PLL`,
   with the Constant `theta_offset`) adds `param.afe.ctrl.pll.theta_offset = π/6` to the PLL angle
   before the Goto `phase`, so the current reference, the dq current PI and the 100 Hz ripple loop
   (at 2θ) work on the angle of `u_ab`. `theta_offset = 0` gives back the old behaviour. The scope
   `grid_phase_hat_performance` now shows θ 30° ahead of the emulator angle. During an unbalanced
   dip θ follows the positive sequence + 30°, not `u_ab` itself; a single-phase PLL on `u_ab` would
   follow it exactly.
2. **LCL filter.** In `single_phase_inverter/grid_filter` the capacitor `CFu` now sits between the
   grid side of `LFu1` (+ line) and the bridge side of `LFu2` (− line): `LFu1` is the converter-side
   inductor and `LFu2` the grid-side inductor. Before, both inductors were on the bridge side and
   `CFu` was across the grid terminals. Resonance 1007 Hz on a stiff grid, 908 Hz with the
   transformer (`param.afe.design.f_res`). The current loop feeds back the bridge current with 1.5
   samples of delay: this is stable without active damping while the resonance is below fs/6 =
   1667 Hz. Discrete model of the loop (kp 0.5, LCL + transformer): gain margin 5.1 dB, slowest
   closed-loop pole |z| = 0.86 at 1320 Hz. The switching ripple of the bridge current doubles
   (250 µH instead of 500 µH on the bridge side), the grid current gets almost none.
3. **Transformer impedance.** Three inductors `Ltr_a`, `Ltr_b`, `Ltr_c` (inductance
   `param.grid.emu.L_eq` with series resistance `param.grid.emu.R_eq`) between `grid_emulator` and
   `threephase_vi_measures` in the subsystem `grid`: the short-circuit impedance of a 1 MVA
   transformer with ucc 5 % (minimum of IEC 60076-5 for 631–1250 kVA) and ur 1 % (10 kW of load
   losses; the EU limits for 1000 kVA are 10.5 kW from 2015 and 7.6 kW from 2021, regulation
   548/2014): 4.76 mΩ and 74.2 µH per phase, X/R 4.9, short-circuit current 16.7 kA. The grid
   measurements (PLL, power meter, logged `ug_abc`) are now at the AFE side of the transformer. The
   emulator itself is still an ideal source. `grid_emulator_param` has the new argument `ur`.

**Results** (R12, MATLAB R2026b, 1.25 s, 275 kW load, ripple loop on at 0.5 s, values over the
last 10 periods; *before* = the model of dev f4a96a8 with the same init, *after* = this model; both
with the unbalanced buffer of f4a96a8, 7.2 mF upper half and 3.6 mF lower half). The AFE works as
an inverter (open point 10): P and Q are delivered to the grid, and the grid current is the current
from the AFE into the grid:

| | before | after |
|---|---|---|
| AFE terminals (`u_ab`, grid current): P, Q delivered to the grid | 272.0 kW, 181.8 kvar | 272.1 kW, 30.0 kvar |
| power factor | 0.831 (grid current 33.8° behind `u_ab`) | 0.994 (grid current 6.3° behind `u_ab`) |
| bridge current against `u_ab` | 29.2° behind | in phase (0.1° ahead) |
| grid current rms / peak | 474 A / 713 A | 394 A / 571 A |
| switching ripple of the grid current (above 2 kHz, pk-pk) | 62.8 A | 3.5 A |
| largest line of the grid current near 10 kHz (9.6–10.4 kHz) | 12.1 A | 0.10 A |
| switching ripple of the bridge current (pk-pk) | 62.8 A | 130 A |
| largest line 600–2000 Hz in the grid current | 0.77 A (850 Hz) | 0.53 A (1250 Hz) |
| 3rd, 5th, 7th harmonic of the grid current | 9.4, 2.6, 1.5 A | 10.2, 2.2, 1.3 A |
| THD of the grid current (2–50) | 1.51 % | 1.92 % |
| THD of `u_ab` at the AFE terminals | 0 (ideal source) | 0.22 % |
| 100 Hz buffer current / buffer swing pk-pk | 262 A / 291 V | 220 A / 245 V |
| 100 Hz ripple of `udc` | 13.6 V | 12.4 V |

The 30 kvar left are the 200 µF capacitor (62 A peak at 50 Hz, 90° ahead of `u_ab`): the dq PI
keeps the bridge current in phase with `u_ab`, the capacitor takes its current from it, and the
current into the grid lags `u_ab` by 6.3°. A q-current reference equal to the capacitor current (the
Constant `iq_ref` is 0) would cancel it. The harmonic currents hardly change in amperes; the THD in
percent grows because the fundamental is 17 % smaller. The 3rd harmonic comes from the 100 Hz ripple
of `udc` through the DC-link voltage PI (open point 6). With less apparent power the 100 Hz power
pulsation is smaller, and so are the buffer current and swing.
Figures: `plotting_results` on the two runs, and `claude_analysis/figures/single_phase_afe_grid_fixes.pdf`
(grid voltage and current, ripple at the current peak, spectrum of the grid current, before and
after).

## Dimensioning check

`claude_analysis/single_phase_afe_design_check.py` (Python 3 with numpy, scipy, matplotlib; run it
from its folder) prints the numbers of `init_model.m`, the margins of the four loops and runs an
averaged simulation of the DC-link side with the discrete control of the model (ideal PLL, no
switching). Output in `single_phase_afe_design_check_output.txt`, figures in `figures/`. Main results:

- 690 V between phases a and b is 1.164 pu of the legacy base `ubez`; 225 kW is 0.86 pu of `ibez`,
  the 275 kW load is 1.05 pu (122 % of the rating); modulation index 0.79.
- Power pulsation at 100 Hz: 182 A into the DC link (222 A at 275 kW), 716 J peak-to-peak; the DC
  link alone would ripple by 9.7 % (11.9 % at 275 kW); the buffer swings 1950–2049 V (5 %).
- Loops: grid current 325 Hz / 70° (LCL resonance at 15 dB of loop gain, gain margin 5 dB),
  DC-link voltage 23 Hz / 79°, buffer current 848 Hz / 44°, buffer voltage 33 Hz / 84°; ripple loop
  envelope pole −4.3 rad/s (90 % of the ripple removed in about 0.4 s).
- Averaged simulation: before the decoupling the 100 Hz ripple of `udc` (16 %) passes through the
  voltage PI (|PI| = 2 at 100 Hz) into the current amplitude and gives 13 % of third harmonic in the
  grid current; with the decoupling the ripple is 0.8 %, the THD 0.5 %, the buffer current 221 A
  peak, the buffer swing 121 V.

## Open points found during the check

1. The ripple-port bridge used the same 1700 V module at 2000 V (118 % of the blocking voltage).
   December 2026: the buffer is at 1500 V with T-type legs (ideal switches in the model). In a
   T-type leg the outer switches block the whole buffer voltage: up to 1596 V in steady state at
   275 kW and 2063 V in the start-up (point 2), 94 % and 121 % of a 1700 V module. With NPC legs
   every switch blocks one half (about 800 V, 1032 V in the start-up); the library has NPC bridges
   since 2026-12-05 (`semiconductors_bridges`, same gate bus and the same three-level modulator).
2. The buffer starts at 0 V and both voltage references ramp from 0 while the DC link is already at
   the rectified peak: the first milliseconds are a resonant precharge through the inductors and
   the udc PI asks for an inverting current until the reference passes the measured voltage.
   December 2026: the buffer halves are now precharged to 750 V each, but the references still ramp
   from 0: the DC link reaches 2023 V at 32 ms, the buffer 2063 V at 29 ms, the buffer current
   −806/+749 A, and the buffer modulation sits at 1. Starting the buffer reference at the precharge
   voltage (and the DC-link reference at the measured voltage) would avoid this.
3. The feed-forward of the buffer current loop is `udc_pu` (≈ 1) while the duty of the ripple port
   is `udc/V_buffer` ≈ 0.62: the PI integrator holds the difference.
4. The buffer voltage PI (kp 2) sees the 100 Hz swing of the buffer voltage and adds a 100 Hz
   component to the current reference, which the ripple loop has to absorb.
5. The ripple loop is slow (time constant 0.23 s): a larger `ki` of the ripple vector PI, or an
   explicit feed-forward of the pulsating power, would make it faster.
6. The DC-link voltage PI passes the 100 Hz ripple into the grid current reference; a notch at 100
   Hz or a moving average over 10 ms would help when the ripple loop is off.
7. Dead time 1 µs against td_off + tf = 1.74 µs of the FF1200R17IP5 at 125 °C.
8. Load 275 kW on a 225 kW converter; bases of the legacy data set (838 V) against a 976 V grid
   peak; the PLL reads three phase voltages while the converter is single-phase; the grid has no
   impedance (no line inductance, no transformer).
   December 2026 (`plotting_results` on `sim_results_2.mat`): because of that PLL the AFE current
   is in phase with `u_a`, while the AFE is connected to `u_ab`, which leads `u_a` by 30°. At the
   AFE terminals the current into the grid lags the voltage by 34°: P = 272 kW and Q = 182 kvar
   delivered to the grid (the AFE works as an inverter, open point 10), cos φ = 0.83,
   474 A rms instead of about 395 A. The 100 Hz pulsation the buffer has to take grows with it.
   A +30° shift of the PLL angle, or a single-phase PLL on `u_ab`, would bring cos φ close to 1.
   **Fixed** (see *Grid side* above): the PLL angle gets +30° (`add_theta_offset`), and the grid
   now has the short-circuit impedance of a 1 MVA transformer (5 %, `Ltr_a/b/c`). At the AFE
   terminals: cos φ 0.994, 394 A rms, 30 kvar left from the filter capacitor. Still open: the load
   above the rating, the legacy bases, and the three-phase PLL during unbalanced dips.
9. December 2026 (`plotting_results` on `sim_results_2.mat`): the grid filter does not work as an
   LCL. In `single_phase_inverter/grid_filter` the two 250 µH inductors are in the + and − lines on
   the bridge side and the 200 µF capacitor is across the grid terminals, which sit on the ideal
   grid source. The capacitor carries only its 50 Hz current (61 A peak) and none of the switching
   ripple: the grid current has the same ripple as the bridge current (about 60 A peak-to-peak; the
   10 kHz line is 1.5 % of the fundamental). The filter acts as one 500 µH inductor and there is no
   resonance at 1007 Hz. For an LCL, one inductor (or a part of both) must be between the
   capacitor and the grid.
   **Fixed** (see *Grid side* above): `CFu` now sits between `LFu1` (bridge side) and `LFu2` (grid
   side). The switching ripple of the grid current falls from 62.8 A to 3.5 A peak-to-peak (10 kHz
   line 0.10 A), resonance 908 Hz with the transformer, no sign of it in the grid current (largest
   line between 600 and 2000 Hz: 0.53 A).
10. December 2026: the current source on the DC link (`load_current` in the subsystem `load`, PS
    Ramp → PS Saturation → Controlled Current Source) injects its 222 A into the DC link, so the AFE
    works as an inverter: in steady state the bridge gives 273.5 kW and the grid gets 272.1 kW (the
    1.4 kW in between are the filter losses), while at the start-up, when the DC link charges, the
    AFE takes power from the grid. The source is named a load and the October check assumed a
    rectifier. The decoupling works in both directions (the averaged simulation of October ran as a
    rectifier, the runs of December as an inverter). If a load is meant, set the slope of `PS Ramp`
    to `-param.load.i_slope` (the saturation limits are already ±`param.load.i_max`).
