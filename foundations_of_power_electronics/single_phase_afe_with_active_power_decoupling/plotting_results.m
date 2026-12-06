function plotting_results(results_file, varargin)
%PLOTTING_RESULTS  Plot the simulation results of single_phase_afe in grayscale and save each figure
%   as a pdf or eps file (vector graphics, ready for a document).
%
%   plotting_results                          results of the last simulation: the variables *_sim,
%                                             *_sim_mod1 and param in the base workspace
%   plotting_results('sim_results_2.mat')     results saved with "save sim_results_2"
%   plotting_results(..., 'name', value)      change a setting, for example
%       plotting_results('sim_results_2.mat', 'format', 'eps', 'line_width', 1.5)
%       plotting_results('sim_results_2.mat', 'format', {'pdf', 'eps'}, 'titles', false)
%
%   Settings (the defaults are in the first section of the code, change them there or pass them
%   as name-value pairs):
%     format           'pdf', 'eps' or {'pdf', 'eps'}
%     line_width       [pt] line width of the traces
%     axes_line_width  [pt] line width of the axes box and of the grid
%     gray_levels      gray level of the 1st, 2nd, 3rd, 4th trace of one axes (0 black, 1 white)
%     line_styles      line style of the 1st, 2nd, 3rd, 4th trace ('-', '--', '-.', ':')
%     font_size        [pt]
%     width            [cm] width of a figure
%     row_height       [cm] height of one row of axes
%     titles           true: a title on each axes; false: no titles (figure with a caption)
%     legend_location  'northwestoutside', 'northeastoutside', 'northeast', 'best', ... or 'none'
%     n_periods        grid periods of the steady-state window (at the end of the run)
%     t_zoom           [s] length of the zoom window, centered on the last peak of the grid current
%     n_fft_periods    grid periods used for the spectrum of the grid current (end of the run)
%     n_harmonics      last harmonic order in the harmonic plot and in the THD
%     f_max_spectrum   [Hz] last frequency of the spectrum plot
%     max_points       most points of one trace in one axes (min and max of each bin are kept,
%                      so the envelope of the switching ripple stays and the files stay small)
%     out_dir          output folder; '' = figures/<name of the results file> in this folder
%     visible          'on' or 'off': figures on the screen or not
%
%   Figures (one file each, in out_dir):
%     startup                 DC-link and buffer voltages, grid current, buffer current (whole run)
%     grid                    grid voltage u_ab and grid current (steady state)
%     afe_bridge              AFE bridge voltage, bridge and grid currents (steady state)
%     afe_bridge_zoom         the same in the zoom window
%     dclink_buffer           DC-link voltage, buffer voltage, buffer and DC-link capacitor currents
%                             (steady state): the buffer takes the 100 Hz power pulsation
%     current_control         d and q components of the AFE bridge current, outputs of the current PI
%     dclink_voltage_control  DC-link voltage and its reference (pu)
%     buffer_control          references of the buffer current and duty of the ripple port
%     grid_current_thd        online THD of the grid current computed by the model
%     grid_current_spectrum   harmonics and spectrum of the grid current (FFT, end of the run)
%     igbt                    IGBT losses and temperatures (only when the thermal model is on)
%
%   The grid current is phase a of the grid emulator with the sign changed: it flows from the AFE
%   into the grid, in the same direction as the bridge current (the AFE is connected between
%   phases a and b: i_b = -i_a, i_c = 0). The script also prints the active and reactive power of
%   the fundamental at the AFE terminals, delivered to the grid (the current source on the DC link
%   of single_phase_afe.slx injects 275 kW, so the AFE works as an inverter), and the THD of the
%   grid current. All the colors are gray levels and the files are exported with 'Colorspace'
%   'gray'.

%% Settings (defaults)
plt.format = 'pdf';
plt.line_width = 1.0;                       % [pt]
plt.axes_line_width = 0.5;                  % [pt]
plt.gray_levels = [0 0.5 0.3 0.7];          % 1st trace black, 2nd mid gray, 3rd dark gray, 4th light gray
plt.line_styles = {'-', '-', '--', ':'};
plt.font_size = 11;                         % [pt]
plt.width = 16;                             % [cm]
plt.row_height = 4.5;                       % [cm]
plt.titles = true;
plt.legend_location = 'northwestoutside';
plt.n_periods = 2;                          % steady-state window = last 2 grid periods
plt.t_zoom = 1e-3;                          % [s]
plt.n_fft_periods = 10;                     % [-] 10 periods: frequency resolution f_grid/10 = 5 Hz
plt.n_harmonics = 50;
plt.f_max_spectrum = 25e3;                  % [Hz]
plt.max_points = 10000;
plt.out_dir = '';
plt.visible = 'on';

% name-value pairs replace the defaults
if mod(numel(varargin), 2) ~= 0
    error('plotting_results: settings must be name-value pairs');
end
for k = 1:2:numel(varargin)
    name = varargin{k};
    if ~isfield(plt, name)
        error('plotting_results: unknown setting ''%s''', name);
    end
    plt.(name) = varargin{k+1};
end

%% Results
here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(results_file)
    res = workspace_results();
    run_name = 'last_run';
else
    if ~isfile(results_file) && isfile(fullfile(here, results_file))
        results_file = fullfile(here, results_file);
    end
    % only the logged signals (*_sim, *_sim_mod1) and param: the file also holds bus objects and
    % transfer functions
    res = load(results_file, '-regexp', '_sim($|_)|^param$');
    [~, run_name] = fileparts(results_file);
end
if isempty(plt.out_dir)
    plt.out_dir = fullfile(here, 'figures', run_name);
end
fprintf('plotting_results: %s -> %s\n', run_name, plt.out_dir);

f_grid = 50;                                % [Hz] if the results have no param
if isfield(res, 'param')
    f_grid = res.param.grid.f_nom;
end

% time base of the power stage (step tc) and windows
t = res.time_tc_sim(:);
t_end = t(end);
win_full = [0, t_end];
win_steady = [t_end - plt.n_periods/f_grid, t_end];

% grid current: phase a, from the AFE into the grid. The grid emulator measures i_a positive from
% the grid into the AFE (mean(u_ab*i_a) > 0 at the start-up, while the DC link charges; < 0 in
% steady state, when the AFE delivers the power of the DC source), and the AFE bridge current is
% positive from the bridge towards the grid: with the sign changed both currents have the same
% direction in the plots.
ig = -res.ig_abc_sim(:, 1);
k_last = t >= t_end - 1/f_grid;
t_last = t(k_last);
[~, i_peak] = max(abs(ig(k_last)));
win_zoom = t_last(i_peak) + plt.t_zoom*[-0.5, 0.5];
win_zoom = win_zoom - max(0, win_zoom(2) - t_end);

%% startup: DC-link and buffer voltages, grid current, buffer current (whole run)
fprintf('startup\n');
if has(res, {'dclink_voltage_sim', 'udc_buffer_sim', 'i_buffer_sim'})
    fig = new_figure(3, plt);
    ax = gobjects(3, 1);
    ax(1) = panel(fig, 3, 1, t, [res.dclink_voltage_sim, res.udc_buffer_sim], ...
        {'$u_{dc}$', '$u_{buf}$'}, win_full, '$u/\mathrm{V}$', 'DC-link and buffer voltages', plt);
    ax(2) = panel(fig, 3, 2, t, ig, {'$i^{g}$'}, win_full, '$i/\mathrm{A}$', 'Grid current', plt);
    ax(3) = panel(fig, 3, 3, t, res.i_buffer_sim, {'$i_{buf}$'}, win_full, '$i/\mathrm{A}$', ...
        'Buffer current', plt);
    save_figure(fig, ax, 'startup', plt);
end

%% grid: grid voltage u_ab and grid current (steady state)
fprintf('grid\n');
if has(res, {'ug_abc_sim'})
    u_ab = res.ug_abc_sim(:, 1) - res.ug_abc_sim(:, 2);    % [V] grid voltage seen by the AFE
    % fundamental of u_ab and of the grid current over the last n_fft_periods grid periods
    N = round(plt.n_fft_periods/f_grid/(t(2) - t(1)));
    k = numel(t)-N+1:numel(t);
    rot = exp(-1j*2*pi*f_grid*t(k));
    U1 = 2*sum(u_ab(k).*rot)/N;                             % [V] peak phasor
    I1 = 2*sum(ig(k).*rot)/N;                               % [A] peak phasor
    P = real(U1*conj(I1))/2;
    Q = imag(U1*conj(I1))/2;                                % > 0: the current lags u_ab
    fprintf(['  fundamental at the AFE terminals, delivered to the grid: U = %.1f V rms, I = %.1f A rms, ' ...
        'P = %.1f kW, Q = %.1f kvar, cos(phi) = %.3f\n'], abs(U1)/sqrt(2), abs(I1)/sqrt(2), P/1e3, Q/1e3, ...
        abs(P)/hypot(P, Q));
    fig = new_figure(2, plt);
    ax = gobjects(2, 1);
    ax(1) = panel(fig, 2, 1, t, u_ab, {'$u_{ab}^{g}$'}, win_steady, '$u/\mathrm{V}$', ...
        'Grid voltage', plt);
    ax(2) = panel(fig, 2, 2, t, ig, {'$i^{g}$'}, win_steady, '$i/\mathrm{A}$', 'Grid current', plt);
    save_figure(fig, ax, 'grid', plt);
end

%% afe_bridge and afe_bridge_zoom: bridge voltage, bridge and grid currents
fprintf('afe_bridge\n');
if has(res, {'inverter_voltage_output_sim', 'inverter_current_output_sim'})
    windows = {win_steady, win_zoom};
    names = {'afe_bridge', 'afe_bridge_zoom'};
    for w = 1:2
        fig = new_figure(2, plt);
        ax = gobjects(2, 1);
        ax(1) = panel(fig, 2, 1, t, res.inverter_voltage_output_sim, {'$u^{afe}$'}, windows{w}, ...
            '$u/\mathrm{V}$', 'AFE bridge voltage', plt);
        % grid current first (black, on top), bridge current with the switching ripple behind it
        ax(2) = panel(fig, 2, 2, t, [ig, res.inverter_current_output_sim], ...
            {'$i^{g}$', '$i^{afe}$'}, windows{w}, '$i/\mathrm{A}$', 'Grid and AFE bridge currents', plt);
        save_figure(fig, ax, names{w}, plt);
    end
end

%% dclink_buffer: the buffer takes the 100 Hz power pulsation (steady state)
fprintf('dclink_buffer\n');
if has(res, {'dclink_voltage_sim', 'udc_buffer_sim', 'i_buffer_sim', 'CFi_dc_current_sim'})
    fig = new_figure(3, plt);
    ax = gobjects(3, 1);
    ax(1) = panel(fig, 3, 1, t, res.dclink_voltage_sim, {'$u_{dc}$'}, win_steady, ...
        '$u/\mathrm{V}$', 'DC-link voltage', plt);
    ax(2) = panel(fig, 3, 2, t, res.udc_buffer_sim, {'$u_{buf}$'}, win_steady, ...
        '$u/\mathrm{V}$', 'Buffer voltage', plt);
    ax(3) = panel(fig, 3, 3, t, [res.i_buffer_sim, res.CFi_dc_current_sim], ...
        {'$i_{buf}$', '$i_{C_{dc}}$'}, win_steady, '$i/\mathrm{A}$', ...
        'Buffer current and DC-link capacitor current', plt);
    save_figure(fig, ax, 'dclink_buffer', plt);
end

%% control signals (step ts of the control)
if isfield(res, 'time_ts_inv_sim')
    ts_time = res.time_ts_inv_sim(:);
    win_full_ctrl = [0, ts_time(end)];
    win_steady_ctrl = [ts_time(end) - plt.n_periods/f_grid, ts_time(end)];
end

%% current_control: d and q components of the AFE bridge current, outputs of the current PI (whole run)
fprintf('current_control\n');
if has(res, {'time_ts_inv_sim', 'id_pu_ref_sim', 'id_pu_sim', 'iq_pu_sim', 'ud_ctrl_out_sim', ...
        'uq_ctrl_out_sim'})
    fig = new_figure(3, plt);
    ax = gobjects(3, 1);
    ax(1) = panel(fig, 3, 1, ts_time, [res.id_pu_ref_sim, res.id_pu_sim], ...
        {'$i_{d}^{ref}$', '$i_{d}$'}, win_full_ctrl, '$\mathrm{pu}$', 'AFE bridge current, d axis', plt);
    ax(2) = panel(fig, 3, 2, ts_time, res.iq_pu_sim, {'$i_{q}$'}, win_full_ctrl, ...
        '$\mathrm{pu}$', 'AFE bridge current, q axis (reference 0)', plt);
    ax(3) = panel(fig, 3, 3, ts_time, [res.ud_ctrl_out_sim, res.uq_ctrl_out_sim], ...
        {'$u_{d}^{ctrl}$', '$u_{q}^{ctrl}$'}, win_full_ctrl, '$\mathrm{pu}$', ...
        'Outputs of the current controller', plt);
    save_figure(fig, ax, 'current_control', plt);
end

%% dclink_voltage_control: DC-link voltage and its reference (whole run)
fprintf('dclink_voltage_control\n');
if has(res, {'time_ts_inv_sim', 'udc_pu_ref_sim_mod1', 'udc_pu_sim_mod1'})
    fig = new_figure(1, plt);
    ax = panel(fig, 1, 1, ts_time, [res.udc_pu_ref_sim_mod1, res.udc_pu_sim_mod1], ...
        {'$u_{dc}^{ref}$', '$u_{dc}$'}, win_full_ctrl, '$\mathrm{pu}$', 'DC-link voltage control', plt);
    save_figure(fig, ax, 'dclink_voltage_control', plt);
end

%% buffer_control: references of the buffer current and duty of the ripple port (steady state)
fprintf('buffer_control\n');
if has(res, {'time_ts_inv_sim', 'dclink_buffer_voltage_ctrl_out_sim', ...
        'dclink_buffer_dc_voltage_ctrl_out_sim', 'dclink_buffer_ac_voltage_ctrl_out_sim', ...
        'dclink_buffer_current_ctrl_out_sim'})
    fig = new_figure(2, plt);
    ax = gobjects(2, 1);
    ax(1) = panel(fig, 2, 1, ts_time, [res.dclink_buffer_voltage_ctrl_out_sim, ...
        res.dclink_buffer_dc_voltage_ctrl_out_sim, res.dclink_buffer_ac_voltage_ctrl_out_sim], ...
        {'$i_{buf}^{ref}$', '$i_{buf,dc}^{ref}$', '$i_{buf,ac}^{ref}$'}, win_steady_ctrl, ...
        '$\mathrm{pu}$', 'Buffer current reference (total, dc part, ac part)', plt);
    ax(2) = panel(fig, 2, 2, ts_time, res.dclink_buffer_current_ctrl_out_sim, {'$m_{buf}$'}, ...
        win_steady_ctrl, '$\mathrm{pu}$', 'Duty of the ripple port (output of the buffer current PI)', plt);
    save_figure(fig, ax, 'buffer_control', plt);
end

%% grid_current_thd: online THD of the model (whole run)
fprintf('grid_current_thd\n');
if has(res, {'thd_grid_current_sim'})
    fig = new_figure(1, plt);
    ax = panel(fig, 1, 1, t, res.thd_grid_current_sim, {'$\mathrm{THD}(i^{g})$'}, win_full, ...
        '$\mathrm{THD}/\%$', 'THD of the grid current (computed by the model)', plt);
    % the start-up values are much larger than the steady-state ones: limit the y axis
    thd_steady = res.thd_grid_current_sim(t >= win_steady(1));
    ylim(ax, [0, max(5, ceil(3*mean(thd_steady)))]);
    save_figure(fig, ax, 'grid_current_thd', plt);
end

%% grid_current_spectrum: harmonics and spectrum of the grid current (FFT, end of the run)
fprintf('grid_current_spectrum\n');
dt = t(2) - t(1);                                   % [s] uniform step of the logging
N = round(plt.n_fft_periods/f_grid/dt);             % samples in n_fft_periods grid periods
if N <= numel(ig)
    x = ig(end-N+1:end);
    A = abs(fft(x))/N;
    A = [A(1); 2*A(2:floor(N/2))];                  % [A] one-sided peak amplitudes
    f = (0:numel(A)-1)'/(N*dt);                     % [Hz] resolution f_grid/n_fft_periods
    i1 = plt.n_fft_periods + 1;                     % index of the fundamental
    h = (2:plt.n_harmonics)';
    A_h = A(h*plt.n_fft_periods + 1);
    thd = 100*sqrt(sum(A_h.^2))/A(i1);
    fprintf('  grid current: fundamental %.1f A peak, THD (harmonics 2 to %d) %.2f %%\n', ...
        A(i1), plt.n_harmonics, thd);
    fig = new_figure(2, plt);
    ax = gobjects(2, 1);
    ax(1) = subplot(2, 1, 1, 'Parent', fig);
    bar(ax(1), h, 100*A_h/A(i1), 0.6, 'FaceColor', plt.gray_levels(1)*[1 1 1], 'EdgeColor', 'none');
    xlim(ax(1), [1.5, plt.n_harmonics + 0.5]);
    format_axes(ax(1), '$h$', '$\hat{i}_{h}/\hat{i}_{1}$ in \%', ...
        sprintf('Harmonics of the grid current: $\\hat{i}_{1}$ = %.0f A, THD = %.2f \\%%', ...
        A(i1), thd), plt);
    ax(2) = subplot(2, 1, 2, 'Parent', fig);
    k = f <= plt.f_max_spectrum;
    semilogy(ax(2), f(k)/1e3, A(k), plt.line_styles{1}, 'LineWidth', plt.line_width, ...
        'Color', plt.gray_levels(1)*[1 1 1]);
    xlim(ax(2), [0, plt.f_max_spectrum/1e3]);
    y_lim = [1e-4, 2]*A(i1);
    ylim(ax(2), y_lim);
    set(ax(2), 'YTick', 10.^(ceil(log10(y_lim(1))):floor(log10(y_lim(2)))), 'YMinorTick', 'off', ...
        'YMinorGrid', 'off');
    format_axes(ax(2), '$f/\mathrm{kHz}$', '$\hat{i}/\mathrm{A}$', ...
        sprintf('Spectrum of the grid current (last %d periods)', plt.n_fft_periods), plt);
    save_figure(fig, ax, 'grid_current_spectrum', plt);
end

%% igbt: losses and temperatures of the grid bridge (only with the thermal model)
fprintf('igbt\n');
igbt_names = {'igbt_ploss_afeQ1_sim', 'igbt_ploss_afeQ2_sim', 'igbt_JH_temp_afeQ1_sim', ...
    'igbt_HA_temp_afeQ1_sim', 'igbt_JH_temp_afeQ2_sim', 'igbt_HA_temp_afeQ2_sim'};
if has(res, igbt_names)
    if any(res.igbt_ploss_afeQ1_sim ~= 0)
        fig = new_figure(2, plt);
        ax = gobjects(2, 1);
        ax(1) = panel(fig, 2, 1, t, [res.igbt_ploss_afeQ1_sim, res.igbt_ploss_afeQ2_sim], ...
            {'$p_{Q1}$', '$p_{Q2}$'}, win_full, '$p/\mathrm{W}$', 'IGBT losses', plt);
        ax(2) = panel(fig, 2, 2, t, [res.igbt_JH_temp_afeQ1_sim, res.igbt_HA_temp_afeQ1_sim, ...
            res.igbt_JH_temp_afeQ2_sim, res.igbt_HA_temp_afeQ2_sim], ...
            {'$T_{JH,Q1}$', '$T_{HA,Q1}$', '$T_{JH,Q2}$', '$T_{HA,Q2}$'}, win_full, ...
            '$T/^{\circ}\mathrm{C}$', 'IGBT temperatures', plt);
        save_figure(fig, ax, 'igbt', plt);
    else
        fprintf('  skipped: the IGBT signals are zero (param.sim.use_thermal_model = 0)\n');
    end
end
end

%% ------------------------------------------------------------------------------------------------
function res = workspace_results()
%WORKSPACE_RESULTS  The logged signals (*_sim, *_sim_mod1) and param of the last simulation, from
%   the base workspace.
names = evalin('base', 'who');
names = names(~cellfun(@isempty, regexp(names, '_sim($|_)|^param$', 'once')));
if ~any(strcmp(names, 'time_tc_sim'))
    error(['plotting_results: no simulation results in the workspace (time_tc_sim is missing): ' ...
        'run the model first or give a .mat file']);
end
res = struct();
for k = 1:numel(names)
    res.(names{k}) = evalin('base', names{k});
end
end

function ok = has(res, names)
%HAS  True if the results hold all the variables in names; otherwise print what is missing.
found = isfield(res, names);
ok = all(found);
if ~ok
    fprintf('  skipped: missing %s\n', strjoin(names(~found), ', '));
end
end

function fig = new_figure(n_rows, plt)
%NEW_FIGURE  White figure of plt.width x (n_rows*plt.row_height + 1) cm.
fig = figure('Color', 'w', 'Visible', plt.visible);
if isprop(fig, 'Theme')
    fig.Theme = 'light';            % R2025a and later: light figure also when MATLAB is in dark mode
end
fig.Units = 'centimeters';
fig.Position = [2, 2, plt.width, n_rows*plt.row_height + 1];
end

function ax = panel(fig, n_rows, row, t, Y, labels, win, y_label, ttl, plt)
%PANEL  One row of a figure: the columns of Y against t inside the window win = [t1 t2].
%   The 1st column is drawn last, so it lies on top of the others (put the reference or the
%   smooth signal first). The time label is written only under the last row.
ax = subplot(n_rows, 1, row, 'Parent', fig);
k = t >= win(1) & t <= win(2);
n = size(Y, 2);
h = gobjects(n, 1);
hold(ax, 'on');
for c = n:-1:1
    [tt, yy] = reduce_points(t(k), Y(k, c), plt.max_points);
    g = plt.gray_levels(mod(c - 1, numel(plt.gray_levels)) + 1);
    s = plt.line_styles{mod(c - 1, numel(plt.line_styles)) + 1};
    h(c) = plot(ax, tt, yy, s, 'LineWidth', plt.line_width, 'Color', g*[1 1 1]);
end
hold(ax, 'off');
xlim(ax, win);
x_label = '';
if row == n_rows
    x_label = '$t/\mathrm{s}$';
end
format_axes(ax, x_label, y_label, ttl, plt);
if ~strcmp(plt.legend_location, 'none')
    legend(ax, h, labels, 'Interpreter', 'latex', 'Location', plt.legend_location, ...
        'FontSize', plt.font_size, 'TextColor', 'k', 'EdgeColor', 'k', 'Color', 'w', ...
        'LineWidth', plt.axes_line_width);
end
end

function format_axes(ax, x_label, y_label, ttl, plt)
%FORMAT_AXES  Fonts, LaTeX labels, grid and black axes.
set(ax, 'FontSize', plt.font_size, 'TickLabelInterpreter', 'latex', 'LineWidth', plt.axes_line_width, ...
    'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', 'k', 'GridAlpha', 0.15, 'Box', 'on');
grid(ax, 'on');
if ~isempty(x_label)
    xlabel(ax, x_label, 'Interpreter', 'latex', 'Color', 'k');
end
ylabel(ax, y_label, 'Interpreter', 'latex', 'Color', 'k');
if plt.titles
    title(ax, ttl, 'Interpreter', 'latex', 'FontWeight', 'normal', 'Color', 'k');
end
end

function [tt, yy] = reduce_points(t, y, n_max)
%REDUCE_POINTS  At most about n_max points of one trace: the time axis is cut into n_max/2 equal
%   bins and the min and the max of y in each bin are kept, in time order. The plot looks the same
%   as the one with all the points (the envelope of the switching ripple stays) and the vector file
%   stays small.
n = numel(y);
if n <= n_max
    tt = t;
    yy = y;
    return
end
n_bins = floor(n_max/2);
n_bin = ceil(n/n_bins);                             % samples in one bin
y_pad = [y; repmat(y(end), n_bins*n_bin - n, 1)];   % the last bin is filled with the last value
Y = reshape(y_pad, n_bin, n_bins);
[~, i_min] = min(Y, [], 1);
[~, i_max] = max(Y, [], 1);
idx = [min(i_min, i_max); max(i_min, i_max)] + (0:n_bins-1)*n_bin;   % 2 x n_bins, time order
idx = unique(min([1; idx(:); n], n));               % first and last sample, no index past the end
tt = t(idx);
yy = y(idx);
end

function save_figure(fig, ax, name, plt)
%SAVE_FIGURE  Same left edge and width for all the axes (the legends outside take different room),
%   then export the figure as vector graphics in gray levels.
drawnow;
pos = vertcat(ax.Position);
x1 = max(pos(:, 1));
x2 = min(pos(:, 1) + pos(:, 3));
for k = 1:numel(ax)
    ax(k).Position([1 3]) = [x1, x2 - x1];
end
if ~isfolder(plt.out_dir)
    mkdir(plt.out_dir);
end
formats = cellstr(plt.format);
for k = 1:numel(formats)
    file = fullfile(plt.out_dir, [name '.' formats{k}]);
    exportgraphics(fig, file, 'ContentType', 'vector', 'Colorspace', 'gray', 'BackgroundColor', 'white');
    fprintf('  %s\n', file);
end
end
