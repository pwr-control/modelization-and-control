function ctrl = ssdab_ctrl_param(ctrl, grid, hw, pwm, load)
%SSDAB_CTRL_PARAM  Gains and filter coefficients of the control (MATLAB Function ssdab_control).
%
%   ctrl = ssdab_ctrl_param(ctrl, grid, hw, pwm, load)
%     in:  ctrl.f_ctrl, vdc_ref, fc_v, pm_zero, A_max, f_notch, Q_notch, k_sogi, f_pll, zeta_pll, Ceq_ac,
%          v_zc, v_hyst, vdc_min, t_adv, t_enable (set in init_model.m); grid.V1, grid.w0; hw.Lk, hw.n,
%          hw.C3; pwm.fs, pwm.Ts, pwm.tc; load.vdc0, load.R_base
%     out: adds Tc, Nc, Z, k_io, kp_v, ki_v, the notch coefficients, kp_pll, ki_pll, A0 and the struct
%          ctrl.mlf (numeric fields only) read by the block through its mask (parameter pc)
%
%   Voltage loop. Lossless plant of the paper: the average output current is io = k_io A with
%   k_io = n V1 / (4 fs Lk) (A is the amplitude of iref = A abs(sin), P = k_io A Vdc), so
%   Vdc(s) / A(s) = k_io / (s C3) above the load corner. The PI kp_v + ki_v/s crosses over at fc_v
%   (kp_v k_io / (2 pi fc_v C3) = 1) with its zero at fc_v / pm_zero. The 2 fg ripple of vdc is removed by
%   a notch (bilinear, prewarped at f_notch, quality Q_notch) before the PI, so A is flat over the line period
%   and the grid current follows abs(sin).
%   PLL. SOGI (gain k_sogi) and a PI on the normalized phase error: closed loop s^2 + kp s + ki with
%   natural frequency 2 pi f_pll and damping zeta_pll.

    ctrl.Tc = 1/ctrl.f_ctrl;
    ctrl.Nc = round(ctrl.Tc/pwm.tc);
    r = ctrl.Tc/pwm.Ts;
    if abs(r - round(r)) > 1e-9 || abs(ctrl.Nc*pwm.tc - ctrl.Tc) > 1e-6*ctrl.Tc
        error('ssdab_ctrl_param:Tc', ['the control period %g s must be a whole number of switching periods ' ...
            'and of solver steps (x and y change at the start of a switching period)'], ctrl.Tc);
    end
    ctrl.Z = 2*pwm.fs*hw.Lk;                            % [Ohm] Z of (11)
    ctrl.k_io = hw.n*grid.V1/(4*pwm.fs*hw.Lk);          % [A] average output current per unit of A
    wc = 2*pi*ctrl.fc_v;
    ctrl.kp_v = wc*hw.C3/ctrl.k_io;                     % [1/V]
    ctrl.ki_v = ctrl.kp_v*wc/ctrl.pm_zero;              % [1/(V s)]
    % notch at f_notch (bilinear with prewarping), direct form II transposed in the block
    wn = 2*pi*ctrl.f_notch;
    K = wn/tan(wn*ctrl.Tc/2);
    D = K^2 + wn/ctrl.Q_notch*K + wn^2;
    ctrl.notch_b0 = (K^2 + wn^2)/D;
    ctrl.notch_b1 = 2*(wn^2 - K^2)/D;
    ctrl.notch_b2 = ctrl.notch_b0;
    ctrl.notch_a1 = ctrl.notch_b1;
    ctrl.notch_a2 = (K^2 - wn/ctrl.Q_notch*K + wn^2)/D;
    % PLL
    wp = 2*pi*ctrl.f_pll;
    ctrl.kp_pll = 2*ctrl.zeta_pll*wp;                   % [rad/s]
    ctrl.ki_pll = wp^2;                                 % [rad/s^2]
    % integrator of the PI at start: A of the initial load (lossless)
    P0 = load.vdc0^2/load.R_base;
    ctrl.A0 = min(P0/(ctrl.k_io*ctrl.vdc_ref), ctrl.A_max);

    f = {'Tc', 'V1', 'w0', 'k_sogi', 'kp_pll', 'ki_pll', 'notch_b0', 'notch_b1', 'notch_b2', 'notch_a1', ...
        'notch_a2', 'vdc0', 'vdc_ref', 'kp_v', 'ki_v', 'A_max', 'A0', 't_adv', 'Ceq_ac', 'Lk', 'n', 'Z', ...
        'vdc_min', 'v_hyst', 'v_zc', 't_enable'};
    src = struct('V1', grid.V1, 'w0', grid.w0, 'vdc0', load.vdc0, 'Lk', hw.Lk, 'n', hw.n);
    mlf = struct();
    for k = 1:numel(f)
        if isfield(src, f{k})
            mlf.(f{k}) = src.(f{k});
        else
            mlf.(f{k}) = ctrl.(f{k});
        end
    end
    ctrl.mlf = mlf;
    fprintf(['Control at %.0f kHz (Tc = %.0f us, %d switching periods): voltage PI kp = %.4g 1/V, ki = %.4g ' ...
        '1/(V s) (crossover %.0f Hz, zero %.2f Hz, plant k_io = %.1f A per unit of A), notch %.0f Hz Q %.1f, ' ...
        'PLL %.0f Hz; A0 = %.4f\n'], ctrl.f_ctrl/1e3, ctrl.Tc*1e6, round(r), ctrl.kp_v, ctrl.ki_v, ctrl.fc_v, ...
        ctrl.fc_v/ctrl.pm_zero, ctrl.k_io, ctrl.f_notch, ctrl.Q_notch, ctrl.f_pll, ctrl.A0);
end
