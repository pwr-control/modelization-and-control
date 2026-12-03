function plot_modulation_map(design)
%PLOT_MODULATION_MAP  x, y and mode over a quarter of the grid period for the powers of ssdab_design
%   (the lossless operating points; the paper shows the same curves in Figs. 7, 9 and 13).

    figure('Name', 'single_stage_dab_acdc: modulation', 'Color', 'w');
    tiledlayout(2, 1, 'TileSpacing', 'compact');
    nexttile; hold on; grid on; box on;
    leg = {};
    for k = 1:numel(design.cases)
        cs = design.cases(k);
        plot(cs.theta*180/pi, cs.x, '-', 'LineWidth', 1.2);
        plot(cs.theta*180/pi, cs.y, '--', 'LineWidth', 1.2);
        leg = [leg, {sprintf('x, %.0f W', cs.P), sprintf('y, %.0f W', cs.P)}]; %#ok<AGROW>
    end
    ylabel('x, y [pu of Ts]'); legend(leg, 'Location', 'best'); xlim([0 90]);
    title('Phase shifts of the secondary bridge (lossless, Vdc = reference)');
    nexttile; hold on; grid on; box on;
    for k = 1:numel(design.cases)
        cs = design.cases(k);
        stairs(cs.theta*180/pi, cs.mode, 'LineWidth', 1.2);
    end
    xlabel('grid angle [deg]'); ylabel('mode'); ylim([0.5 2.5]); xlim([0 90]); yticks([1 2]);
    legend(arrayfun(@(c) sprintf('%.0f W', c.P), design.cases, 'UniformOutput', false), 'Location', 'best');
end
