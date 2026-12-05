function bal = np_balancing_param(ts, C_half, U_base, I_base)
%NP_BALANCING_PARAM  Parameters of the neutral-point balancing of the buffer (MATLAB Function
%   np_balancing_ctrl inside dclink_power_decoupling/dclink_balancing_mfcn, mask parameter p).
%
%   bal = np_balancing_param(ts, C_half, U_base, I_base)
%     ts     : [s] control sample time (ts_afe)
%     C_half : [F] capacitance of one half of the buffer (upper half u1, lower half u2)
%     U_base : [V] base of the acquisition of u1 and u2 (udc_nom)
%     I_base : [A] base of the acquisition of the buffer current (750 A)
%
%   Plant, averaged over one 100 Hz period. The controller gives the common-mode offset
%   c = k*sign(m*i) to the two legs; the current that the bridge then pushes out of the neutral
%   point is i_bal = 2*k*mean|i|, and
%       C_half*d(u1 - u2)/dt = i_bal
%   In per unit: d(du)/dt = K_np*i_bal with K_np = I_base/(C_half*U_base) (84 1/s here): the
%   plant is an integrator.
%   PI: crossover f_c (kp = 2*pi*f_c/K_np), zero at f_c/4 (phase margin 76 deg). The
%   back-calculation gain of the anti-windup is k_aw = ki/kp = 1/Ti.

    bal.ts = ts;                                % [s]
    bal.K_np = I_base/(C_half*U_base);          % [1/s] gain of the plant (integrator), per unit
    bal.f_c = 5;                                % [Hz] crossover of the balancing loop (well below 100 Hz)
    bal.kp = 2*pi*bal.f_c/bal.K_np;             % [pu/pu] 0.37
    bal.ki = bal.kp*2*pi*bal.f_c/4;             % [1/s] 2.9, PI zero at f_c/4
    bal.k_aw = bal.ki/bal.kp;                   % [1/s] back-calculation gain of the anti-windup
    bal.c_lim = 0.15;                           % [-] largest common-mode offset
    bal.m_margin = 0.02;                        % [-] margin to the limits of the modulator (+-1)
    bal.i_band = 0.02;                          % [pu] sign(i) is linear inside +-i_band (15 A)
    bal.i_min = 0.05;                           % [pu] floor of mean|i| (37.5 A)
    bal.tau_i = 0.02;                           % [s] time constant of the filter of |i|
    bal.du_ref = 0;                             % [pu] reference of u1 - u2
    bal.t_enable = 0;                           % [s] the balancing starts at this time (Step block)
end
