%[text] # Single-stage DAB AC/DC converter, 1 kW (single\_stage\_dab\_acdc)
%[text] Initialization of single\_stage\_dab\_acdc.slx, the converter of D. Sha, D. Zhang, J. Zhang, "A Single-Stage Dual-Active-Bridge AC-DC Converter Employing Mode Transition Based on Real-Time Calculation", IEEE Trans. Power Electron., vol. 36, no. 9, pp. 10081-10088, Sept. 2021: 220 V, 50 Hz grid to 60 V, 1 kW, 100 kHz, in one stage, with power factor correction and zero-voltage switching.
%[text] Power stage: grid, filter inductor L1, split capacitors C1 and C2, a half bridge of two bidirectional switches (anti-series MOSFET pairs S1a-S1b and S2a-S2b, C3M0030090K), leakage inductance Lk, transformer n:1 with magnetizing inductance Lm, full bridge S3 ... S6 (IPT015N10N5) on the 60 V output with C3 and the load. Each MOSFET is a Simscape Foundation switch with its body diode and its output capacitance Coss: the model uses no block of the library.
%[text] Control (no current loop): a voltage PI with a 100 Hz notch gives the amplitude A of the reference iref = A abs(sin); the two phase shifts x and y of the secondary bridge come in real time from iref and from the zero-voltage-switching boundary of the primary (equations 3 to 12 of the paper), in mode 1 near the peak of the grid voltage and in mode 2 near the zero crossing. The control runs at 50 kHz in the MATLAB Function block control/ssdab\_control, the gates come from the MATLAB Function block pwm/ssdab\_pwm at the solver step.
%[text] Bench: 360 W load from t = 0, 1 kW from 0.15 s (Fig. 16 of the paper). Numbers of the paper in Table III; the estimates (resistances, device models, ZVS margin) are marked below and listed in the README.
%[text] All the numbers are in this script; the functions are in ./private, called through the handles of single\_stage\_dab\_acdc\_private.m (prv.name), because the Live Editor does not see ./private.

clear;
model = 'single_stage_dab_acdc';
prv = single_stage_dab_acdc_private();   % handles to the functions of ./private
close all; clc;
param = struct();
fprintf('%s init: functions of ./private, called as prv.<name>: %s\n', model, strjoin(fieldnames(prv)', ', '));
%%
%[text] ## Simulation
param.sim.simlength = 0.3;                  % [s] model StopTime
param.sim.tc = 25e-9;                       % [s] step of the Simscape local solver (Backward Euler), MaxStep of
                                            % the solver, sample time of the PWM block: 400 steps per switching
                                            % period, 8 steps of dead time. 50e-9 runs about twice faster, but the
                                            % numerical loss of Backward Euler grows (README, "Solver step")
param.sim.nonlinear_iterations = 5;         % Simscape Solver Configuration (fixed cost)
param.sim.mode_iterations = 4;              % switched linear network: diode mode changes per step
param.sim.t_log = 1e-6;                     % [s] sample time of log_slow (grid, output, control signals)
param.sim.t_fast = 2e-3;                    % [s] log_fast keeps the last t_fast of the run at every solver step
param.sim.n_fast = round(param.sim.t_fast/param.sim.tc);
param.sim.log_slow = {'vg', 'iac', 'vac', 'vdc', 'iload', 'vC2', 'A', 'x', 'y', 'mode', 'iref', 'vdc_f', ...
    'vamp', 'theta', 'w', 'pol', 'en'};     % channels of log_slow (plot_results.m)
param.sim.log_fast = {'vab', 'iLk', 'iLm', 'vcd', 'is', 'vac', 'g_S1a', 'g_S1b', 'g_S2a', 'g_S2b', ...
    'g_S3', 'g_S4', 'g_S5', 'g_S6'};        % channels of log_fast
param.sim.check_param_refs = true;          % at the end: check that every param.* read by the model exists
param.sim.plot_design = true;               % figure of the modulation (lossless)
%%
%[text] ## Grid
param.grid.Vrms = 220;                      % [V]
param.grid.fg = 50;                         % [Hz]
param.grid.V1 = sqrt(2)*param.grid.Vrms;    % [V] peak
param.grid.w0 = 2*pi*param.grid.fg;         % [rad/s]
%%
%[text] ## Power stage
% Table III of the paper; the resistances are estimates (the paper gives none)
param.hw.L1 = 100e-6;                       % [H] filter inductor
param.hw.R1 = 50e-3;                        % [Ohm] its resistance (estimate)
param.hw.C1 = 10e-6;                        % [F] split capacitors of the half bridge
param.hw.C2 = 10e-6;
param.hw.rC = 10e-3;                        % [Ohm] ESR of C1 and C2 (estimate)
param.hw.Lk = 10e-6;                        % [H] leakage inductance, primary side
param.hw.Rk = 40e-3;                        % [Ohm] windings and layout, primary side (estimate)
param.hw.Lm = 121e-6;                       % [H] magnetizing inductance, primary side
param.hw.n = 2.8;                           % turns ratio n:1 (primary to secondary)
param.hw.C3 = 30.12e-3;                     % [F] output capacitor
param.hw.rC3 = 5e-3;                        % [Ohm] its ESR (estimate)
%[text] ### MOSFETs
% Foundation switch (Ron when the gate is high, 1e-8 S when low) + piecewise-linear body diode (Vf, Rd) + Coss
% (linear, in series with rCoss), between drain and source. Values at 25 degC from the datasheets.
param.dev.primary.name = 'C3M0030090K';     % 900 V SiC, Wolfspeed (S1a, S1b, S2a, S2b)
param.dev.primary.Ron = 30e-3;              % [Ohm] typical at 25 degC (41 mOhm at 150 degC)
param.dev.primary.Vf = 3.0;                 % [V] body diode: 4.5 V at 17.5 A with Rd
param.dev.primary.Rd = 86e-3;               % [Ohm]
param.dev.primary.Coss = 200e-12;           % [F] linear estimate of the nonlinear Coss (energy equivalent ~170 pF
                                            % at 600 V, larger at lower voltage)
param.dev.secondary.name = 'IPT015N10N5';   % 100 V Si, Infineon (S3 ... S6)
param.dev.secondary.Ron = 1.5e-3;           % [Ohm] maximum at 25 degC
param.dev.secondary.Vf = 0.7;               % [V] body diode (0.85 V typical with Rd)
param.dev.secondary.Rd = 2e-3;              % [Ohm]
param.dev.secondary.Coss = 3.9e-9;          % [F] charge equivalent of Qoss ~ 235 nC at 60 V
param.dev.rCoss = 1e-3;                     % [Ohm] in series with Coss (numerical damping of the ringing)
%%
%[text] ## Load and initial state
param.load.R_base = 10;                     % [Ohm] 360 W at 60 V, from t = 0
param.load.R_step = 5.625;                  % [Ohm] added in parallel from t_on: 3.6 Ohm in total, 1 kW at 60 V
param.load.t_on = 0.15;                     % [s] load step (Fig. 16 of the paper: 360 W to 1000 W)
param.load.t_off = 1e3;                     % [s] R_step off again (after the end of the run: not used)
param.load.vdc0 = 60;                       % [V] initial voltage of C3 (and of Coss of S3 and S5)
%%
%[text] ## Modulation and PWM
param.pwm.fs = 100e3;                       % [Hz] switching frequency
param.pwm.t_dead = 200e-9;                  % [s] dead time of every gate (paper: 200 ns)
param.pwm.tc = param.sim.tc;                % [s] sample time of the PWM block
param.pwm = prv.ssdab_pwm_param(param.pwm); % adds Ts, Np, Nd (numeric struct, read by the block)
%%
%[text] ## Control
param.ctrl.f_ctrl = 50e3;                   % [Hz] control frequency (paper: sampling at 50 kHz)
param.ctrl.vdc_ref = 60;                    % [V] output voltage reference
param.ctrl.fc_v = 15;                       % [Hz] crossover of the voltage loop (estimate, not in the paper)
param.ctrl.pm_zero = 4;                     % PI zero at fc_v / pm_zero
param.ctrl.A_max = 0.125;                   % top of mode 1, (6): iref = 1/8 at most
param.ctrl.f_notch = 2*param.grid.fg;       % [Hz] notch on vdc at the power ripple
param.ctrl.Q_notch = 1;
param.ctrl.k_sogi = sqrt(2);                % SOGI gain of the PLL
param.ctrl.f_pll = 20;                      % [Hz] PLL natural frequency
param.ctrl.zeta_pll = 0.7071;
% ZVS margin of (7): Ip.zvs = abs(vac) sqrt(Ceq_ac / Lk). The paper does not give Ceq_ac: 1.0 nF reproduces the
% mode boundary of its Fig. 9, 4.1 nF the one of Fig. 7 (two C3M0030090K are ~0.35 nF). README, "ZVS margin"
param.ctrl.Ceq_ac = 1.0e-9;                 % [F]
param.ctrl.v_zc = 10;                       % [V] no switching while abs(vac) < v_zc (secondary pulses shorter than
                                            % the dead time near the zero crossing)
param.ctrl.v_hyst = 0.5;                    % [V] hysteresis of the polarity of the ac-side switches
param.ctrl.vdc_min = 10;                    % [V] floor of vdc in the modulation (start-up)
param.ctrl.t_adv = 1.5;                     % [control periods] angle advance of the modulation: the samples are
                                            % one period old, x and y are used for the next period
param.ctrl.t_enable = 0;                    % [s] switching enabled from t_enable
param.ctrl = prv.ssdab_ctrl_param(param.ctrl, param.grid, param.hw, param.pwm, param.load);
%%
%[text] ## Design figures (informative)
% lossless operating points at the nominal and light load of the paper, with the modulation of the control block
param.design_in.P_nom = 1000;               % [W]
param.design_in.P_light = 360;              % [W]
param.design = prv.ssdab_design(param);
if param.sim.plot_design
    prv.plot_modulation_map(param.design);
end
%%
%[text] ## Model setup
open_system(model);
%[text] ### Scopes closed at start
open_scopes = find_system(model, 'BlockType', 'Scope');
for k = 1:numel(open_scopes)
    set_param(open_scopes{k}, 'Open', 'off');
end
clear open_scopes k
%[text] ### Check of the param.\* references of the model
if param.sim.check_param_refs
    [missing_refs, model_refs] = prv.check_model_param_refs(model, param);
    if isempty(missing_refs)
        fprintf('%s init: all %d param.* references of the model blocks resolve\n', model, numel(model_refs));
    else
        warning('%s init: %d param.* references of the model blocks do not exist in param:', model, numel(missing_refs));
        disp(missing_refs);
    end
    clear missing_refs model_refs
end

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":33.8}
%---
