%PLOT_RESULTS  Figures and figures of merit of a run of single_stage_dab_acdc.slx.
%
%   Run init_model.m, then the model (out = sim('single_stage_dab_acdc'), or the Run button: the outputs are
%   returned in out), then this script. It reads out.log_slow (sample time param.sim.t_log: grid, output and
%   control signals) and out.log_fast (every solver step, last param.sim.t_fast of the run: high-frequency
%   waveforms and gates); the channel names are param.sim.log_slow and param.sim.log_fast.
%
%   Printed for two windows of two grid periods (before the load step and at the end of the run): input power,
%   output power, efficiency, power factor, THD of the grid current (harmonics 2 to 40), output voltage and its
%   peak-to-peak ripple. The efficiency includes the numerical loss of Backward Euler (README, "Solver step").

if ~exist('out', 'var') || ~exist('param', 'var')
    error('plot_results: run init_model.m and the simulation first (variables param and out)');
end
[ts, S] = log_read(out.log_slow, param.sim.log_slow);
[tf, F] = log_read(out.log_fast, param.sim.log_fast);
Tg = 1/param.grid.fg;
T_end = ts(end);

% --- figures of merit
win = [param.load.t_on - 2*Tg, param.load.t_on; T_end - 2*Tg, T_end];
lbl = {'before the load step', 'end of the run'};
fprintf('\n%-22s %8s %8s %7s %7s %7s %8s %9s\n', 'window', 'Pin [W]', 'Pout [W]', 'eta', 'PF', 'THD', 'Vdc [V]', 'ripple [V]');
for k = 1:2
    m = ts >= win(k, 1) - 1e-12 & ts < win(k, 2) - 1e-12;
    if win(k, 1) < 0 || nnz(m) < 10
        continue
    end
    vg = S.vg(m); ig = S.iac(m);
    Pin = mean(vg.*ig);
    Pout = mean(S.vdc(m).*S.iload(m));
    pf = Pin/(sqrt(mean(vg.^2))*sqrt(mean(ig.^2)));
    I = abs(fft(ig))/numel(ig)*2;
    h = I(1 + 2*(1:40));                % two grid periods in the window: harmonic n is bin 2n
    thd = sqrt(sum(h(2:end).^2))/h(1);
    fprintf('%-22s %8.1f %8.1f %7.4f %7.4f %6.1f%% %8.2f %9.2f\n', lbl{k}, Pin, Pout, Pout/Pin, pf, 100*thd, ...
        mean(S.vdc(m)), max(S.vdc(m)) - min(S.vdc(m)));
end

% --- grid side
figure('Name', 'single_stage_dab_acdc: grid', 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact');
nexttile; plot(ts, S.iac, ts, S.vg/20); grid on; ylabel('A, V/20'); legend('i_{ac}', 'v_g / 20');
title('Grid current and voltage');
nexttile; plot(ts, S.vdc, ts, S.vdc_f); grid on; ylabel('V'); legend('v_{dc}', 'v_{dc} after the notch');
nexttile; plot(ts, S.A); grid on; ylabel('A'); xlabel('t [s]'); title('Amplitude of i_{ref} (voltage PI)');

% --- last grid period: current shape, modulation
m = ts >= T_end - Tg;
th = mod(S.theta(m), 2*pi)*180/pi;
figure('Name', 'single_stage_dab_acdc: modulation, last grid period', 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact');
nexttile; plot(ts(m), S.iac(m), ts(m), S.vg(m)/20); grid on; ylabel('A, V/20'); legend('i_{ac}', 'v_g / 20');
nexttile; plot(th, S.x(m), '.', th, S.y(m), '.'); grid on; ylabel('pu of T_s'); legend('x', 'y'); xlim([0 360]);
nexttile; plot(th, S.mode(m), '.', th, S.en(m), '.'); grid on; ylim([-0.2 2.2]); xlim([0 360]);
xlabel('PLL angle [deg]'); legend('mode', 'switching enabled');

% --- high-frequency waveforms: last 3 switching periods
m = tf >= tf(end) - 3*param.pwm.Ts;
figure('Name', 'single_stage_dab_acdc: switching periods', 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact');
nexttile; plot(tf(m)*1e6, F.vab(m), tf(m)*1e6, param.hw.n*F.vcd(m)); grid on; ylabel('V');
legend('v_{ab}', 'n v_{cd}'); title(sprintf('Last switching periods (v_{ac} = %.0f V)', F.vac(find(m, 1))));
nexttile; plot(tf(m)*1e6, F.iLk(m), tf(m)*1e6, F.is(m)/param.hw.n, tf(m)*1e6, F.iLm(m)); grid on; ylabel('A');
legend('i_{Lk}', 'i_s / n', 'i_{Lm}');
nexttile; g = [F.g_S1a, F.g_S1b, F.g_S2a, F.g_S2b, F.g_S3, F.g_S4, F.g_S5, F.g_S6];
plot(tf(m)*1e6, g(m, :) + (0:7)*1.5); grid on; xlabel('t [\mus]');
yticks((0:7)*1.5 + 0.5); yticklabels({'S1a', 'S1b', 'S2a', 'S2b', 'S3', 'S4', 'S5', 'S6'});

function [t, S] = log_read(v, names)
%LOG_READ  Time and named channels of a To Workspace output (timeseries, or struct with time).
    if isa(v, 'timeseries')
        t = v.Time; d = v.Data;
    elseif isstruct(v)
        t = v.time; d = v.signals.values;
    else
        error('plot_results: unknown logging format %s', class(v));
    end
    d = squeeze(d);
    if size(d, 1) ~= numel(t)
        d = d.';
    end
    S = struct();
    for k = 1:numel(names)
        S.(names{k}) = d(:, k);
    end
end
