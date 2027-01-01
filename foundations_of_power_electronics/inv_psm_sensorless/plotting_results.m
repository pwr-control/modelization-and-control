% Figure of the last simulation of inv_psm_sensorless (log_ts and param in the workspace): speed, angle error, torque, current.
% Black and white, markers on thin lines, ticks inside.

names = param.sim.log_names;
column = @(name) double(log_ts.Data(:, strcmp(names, name)));
t = log_ts.Time(:);
state = column('state');
seen = state >= 2 & state <= 6;                         % the observer runs
angle_error = 180/pi*angle(exp(1i*(column('theta_hat') - column('theta'))));
angle_error(~seen) = NaN;
current = sqrt(2/3*(column('i_u').^2 + column('i_v').^2 + column('i_w').^2));

figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 22]);
speeds = {column('n'), 'real'; column('n_hat'), 'estimated'; column('n_ref'), 'reference'};
if strcmp(param.sim.observer, 'psm_obsv')
    speeds(4, :) = {column('n_adapt'), 'state of psm\_obsv alone'};
end
panels = {
    'speed [r/min]',      speeds
    'angle error [deg]',  {angle_error, 'estimated - real'}
    'torque [N m]',       {column('tau_m'), 'machine'; column('tau_load'), 'turbine'}
    'current [A]',        {current, 'amplitude'}};
markers = {'o', 's', '^', 'd'};
faces = {'w', 'k', 'w', 'k'};
styles = {'-', '-', '--', ':'};
fine = 1:8:numel(t);
for k = 1:size(panels, 1)
    subplot(size(panels, 1), 1, k);
    hold on
    curves = panels{k, 2};
    n = size(curves, 1);
    h = zeros(1, n);
    for m = 1:n
        y = curves{m, 1};
        plot(t(fine), y(fine), 'k', 'LineStyle', styles{m}, 'LineWidth', 0.6);
        at = round(linspace(1, numel(t), 22) + (m - 1)*numel(t)/22/n);
        at = at(at <= numel(t));
        plot(t(at), y(at), 'k', 'LineStyle', 'none', 'Marker', markers{m}, 'MarkerSize', 5, 'MarkerFaceColor', faces{m});
        h(m) = plot(NaN, NaN, 'k', 'LineStyle', styles{m}, 'LineWidth', 0.6, 'Marker', markers{m}, 'MarkerSize', 5, ...
            'MarkerFaceColor', faces{m});
    end
    hold off
    set(gca, 'Box', 'on', 'TickDir', 'in', 'XMinorTick', 'on', 'YMinorTick', 'on', 'TickLength', [0.015 0.03], ...
        'FontName', 'Times', 'FontSize', 10, 'LineWidth', 0.8, 'XLim', [0 t(end)]);
    ylabel(panels{k, 1});
    if n > 1
        legend(h, curves(:, 2), 'Location', 'best', 'Box', 'off');
    end
    if k == 1
        title(sprintf('%s, %s, %s, %s, case %s', param.motor.name, param.sim.modules, param.sim.start, ...
            strrep(param.sim.observer, '_', '\_'), strrep(param.sim.case, '_', ' ')), 'FontWeight', 'normal');
    end
end
xlabel('time [s]');
