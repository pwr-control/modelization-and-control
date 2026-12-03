function design = ssdab_design(param, P_list)
%SSDAB_DESIGN  Lossless operating points of the modulation (informative, printed by init_model.m).
%
%   design = ssdab_design(param)            P_list = [param.design_in.P_nom, param.design_in.P_light]
%   design = ssdab_design(param, P_list)    other output powers [W]
%
%   For each power P at Vdc = param.ctrl.vdc_ref: A = P / (k_io Vdc) (lossless plant of the paper), then
%   x, y and the mode over a quarter of the grid period (same function as the control block,
%   ssdab_modulation, with the ZVS margin Ceq_ac). Out, per power: A, the grid angle where mode 1
%   starts (mode 2 below it), x and y at the peak of the grid voltage, the shortest secondary pulse
%   (x + y) Ts while the converter switches (|vac| > v_zc) against the dead time, and the current Ip.zvs
%   of (7) at the peak. Also the largest power of mode 1 (A = 1/8).

    if nargin < 2
        P_list = [param.design_in.P_nom, param.design_in.P_light];
    end
    c = param.ctrl;
    pc = c.mlf;
    V1 = param.grid.V1;
    vdc = c.vdc_ref;
    th = linspace(1e-4, pi/2, 2000);
    design = struct();
    design.P_max = c.k_io*c.A_max*vdc;
    design.Ip_zvs_peak = V1*sqrt(c.Ceq_ac/param.hw.Lk);
    design.cases = struct('P', {}, 'A', {}, 'theta_mode1_deg', {}, 'x_peak', {}, 'y_peak', {}, ...
        'pulse_min_ns', {}, 'theta', {}, 'x', {}, 'y', {}, 'mode', {});
    for k = 1:numel(P_list)
        A = P_list(k)/(c.k_io*vdc);
        x = zeros(size(th)); y = x; md = x;
        for j = 1:numel(th)
            s = sin(th(j));
            [x(j), y(j), md(j)] = ssdab_modulation(A, s, V1*s, vdc, pc);
        end
        i1 = find(md == 1, 1);
        if isempty(i1)
            thm1 = NaN;
        else
            thm1 = th(i1)*180/pi;
        end
        sw = V1*sin(th) > c.v_zc;
        design.cases(k) = struct('P', P_list(k), 'A', A, 'theta_mode1_deg', thm1, 'x_peak', x(end), ...
            'y_peak', y(end), 'pulse_min_ns', min(x(sw) + y(sw))*param.pwm.Ts*1e9, 'theta', th, 'x', x, ...
            'y', y, 'mode', md);
        if isnan(thm1)
            mtxt = 'mode 2 over the whole period';
        else
            mtxt = sprintf('mode 1 from %.1f deg of the grid angle (mode 2 below)', thm1);
        end
        fprintf(['Lossless %.0f W at %.0f V: A = %.4f; %s; peak: x = %.4f, y = %.4f; shortest secondary ' ...
            'pulse while switching %.0f ns (dead time %.0f ns)\n'], P_list(k), vdc, A, mtxt, x(end), y(end), ...
            design.cases(k).pulse_min_ns, param.pwm.t_dead*1e9);
    end
    fprintf(['Largest power of the modulation (A = %.3f): %.0f W at %.0f V; Ip.zvs of (7) at the grid peak: ' ...
        '%.2f A with Ceq_ac = %.2f nF\n'], c.A_max, design.P_max, vdc, design.Ip_zvs_peak, c.Ceq_ac*1e9);
end
