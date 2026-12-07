function varargout = decoupling_video(results_file, varargin)
%DECOUPLING_VIDEO  Video of the start of the active power decoupling of single_phase_afe, from the steady
%   state without decoupling into the steady state with it. On top: DC-link voltage, output current of
%   the single-phase inverter, buffer current and buffer voltage in a window of 60 ms. At the bottom:
%   the DC-link voltage over the whole video, with a box that marks the window shown on top. In the
%   'trigger' mode (default) the window moves by whole grid periods, as on an oscilloscope triggered by
%   the grid voltage: the waveforms stand still while their amplitude changes and the time labels run;
%   each new picture fades in over the last one in the panels, so the waveforms change smoothly.
%   In the 'sweep' mode the window is fixed and a cursor writes the new data over the old one; in the
%   'scroll' mode the window slides over the run. The video is an MP4 file (H.264) written with
%   VideoWriter.
%
%   decoupling_video                            results of the last simulation: the variables *_sim
%                                               and param in the base workspace
%   decoupling_video('sim_results_video.mat')   results saved with "save sim_results_video"
%   decoupling_video(..., 'name', value)        change a setting, for example
%       decoupling_video('sim_results_video.mat', 'theme', 'light', 'current', 'bridge')
%   file = decoupling_video(...)                also returns the name of the video file
%
%   The run needs a steady state without decoupling before the ripple loop starts. The defaults of
%   init_model.m give it, param.sim.simlength = 2.5 and param.sim.t_apd_enable = 1.5: the current
%   source on the DC link reaches its full power at 0.25 s, the two halves of the buffer are balanced
%   within 0.1 V from 1.3 s on, the ripple loop starts at 1.5 s and has 1 s to settle. With the earlier
%   defaults (1.25 s, ripple loop from 0.5 s) the first window falls in the ramp of the source.
%
%   Settings (the defaults are in the first section of the code, change them there or pass them as
%   name-value pairs):
%     mode          'trigger': the right edge of the window moves by whole grid periods from t_enable,
%                   so every frame shows the waveforms in the same phase (time axis: time of the run,
%                   one grid line per grid period); 'sweep': fixed window of whole grid periods, the
%                   data of the current sweep is written over the previous sweep by a cursor (time
%                   axis: time in the sweep; the sweeps start at t_enable + k*window); 'scroll': the
%                   window slides over the run at constant speed (time axis: time of the run)
%     duration      [s] length of the video
%     window        [s] time span of the panels on top (sweep: a whole number of grid periods,
%                   otherwise the waveforms drift)
%     t_first       [s] time of the first frame (right edge of the window, or cursor); [] =
%                   t_enable - max(window, 0.2 s), so the video starts with at least 200 ms and one
%                   whole window of steady state before the decoupling
%     t_last        [s] time of the last frame; [] = end of the run
%     frame_rate    [1/s] frames per second; the time moves at the average speed
%                   (t_last - t_first)/duration (trigger: in steps of one grid period)
%     width, height [px] size of the frames
%     current       'grid': output current of the inverter into the grid, after the LCL filter
%                   (phase a of the grid emulator with the sign changed, as in plotting_results);
%                   'bridge': current of the AFE bridge, before the filter capacitor, with the
%                   switching ripple
%     t_enable      [s] start of the decoupling; [] = param.afe.ctrl.apd.t_enable of the run
%     overview      number of the signal (1 to 4, in the order of the panels on top) shown at the
%                   bottom over overview_range, as a band from its lowest to its highest value in the
%                   last grid period, with a box on the window of the panels on top; 0 = no overview
%     overview_range  [s] [from, to] of the overview; [] = from the start of the first window to t_last
%     readouts      true: numbers of the last grid period before the time of the frame on the right
%                   of each panel title: peak-to-peak ripple of u_dc; P and Q, active and reactive power
%                   of the fundamental at the AFE terminals delivered to the grid (from u_ab of
%                   ug_abc_sim and the grid current, as in plotting_results: Q > 0 when the current
%                   lags u_ab), and THDi, THD of the grid current up to the 50th harmonic; 100 Hz
%                   amplitude of the buffer current; peak-to-peak swing of the buffer voltage
%     shade         true: light background where the data shown is with the decoupling on
%     afterglow     trigger mode: number of earlier windows (one grid period apart) also drawn behind the
%                   trace, fading, as on an oscilloscope with persistence; 0 = none
%     reference     true: once the decoupling is on, the last window before it in gray behind the trace,
%                   in the same phase (trigger and sweep modes)
%     crossfade     [s] trigger mode: time over which each new picture fades in over the last one in the
%                   panels (the texts and the time labels change at once); 0 = the picture jumps
%     theme         'light' or 'dark' (dark background, as on a scope screen)
%     line_width    [pt] line width of the traces on top
%     font_size     [pt] text of the panels (the title of the video is larger)
%     color         RGB color of the traces; [] = blue of the theme
%     quality       quality of the MPEG-4 compression, 0 to 100
%     out_file      '' = figures/<name of the run>/decoupling_video.mp4 in this folder
%     preview       numbers of the frames also saved as PNG next to the video ([] = none), to check
%                   the layout without playing the video
%     visible       'off' or 'on': figure on the screen while the video is written
%
%   The frames are drawn with print -RGBImage at 100 dpi on a figure of width/100 x height/100
%   inches, so the size of the video does not depend on the screen. Each trace is reduced once to the
%   min and the max of fixed time bins of about one pixel (the envelope of the switching ripple
%   stays); the bins do not move with the window, so the traces do not flicker in the scroll mode.
%   The y axes are fixed for the whole video. In the trigger mode a frame is drawn only when the
%   window moves on; the frames in between repeat it, the first ones blended with the last picture
%   inside the axes (crossfade).

%% Settings (defaults)
vid.mode = 'trigger';
vid.duration = 12;                          % [s] 1.2 s of the run: 10 times slower, 5 steps per second
vid.window = 0.06;                          % [s] 3 grid periods
vid.t_first = [];                           % [s]
vid.t_last = [];                            % [s]
vid.frame_rate = 60;                        % [1/s]
vid.width = 1920;                           % [px]
vid.height = 1080;                          % [px]
vid.current = 'grid';
vid.t_enable = [];                          % [s]
vid.overview = 1;                           % DC-link voltage
vid.overview_range = [];                    % [s]
vid.readouts = true;
vid.shade = true;
vid.afterglow = 1;                          % earlier windows behind the trace (trigger mode)
vid.reference = true;                       % last window before the decoupling, in gray
vid.crossfade = 0.15;                       % [s] new pictures fade in (trigger mode)
vid.theme = 'dark';
vid.line_width = 2.0;                       % [pt]
vid.font_size = 16;                         % [pt]
vid.color = [];                             % blue of the theme
vid.quality = 95;
vid.out_file = '';
vid.preview = [];
vid.visible = 'off';                        % 'on': watch the frames being drawn

% name-value pairs replace the defaults
if mod(numel(varargin), 2) ~= 0
    error('decoupling_video: settings must be name-value pairs');
end
for k = 1:2:numel(varargin)
    name = varargin{k};
    if ~isfield(vid, name)
        error('decoupling_video: unknown setting ''%s''', name);
    end
    vid.(name) = varargin{k+1};
end
if ~any(strcmp(vid.mode, {'trigger', 'sweep', 'scroll'}))
    error('decoupling_video: mode must be ''trigger'', ''sweep'' or ''scroll''');
end
if ~any(strcmp(vid.current, {'grid', 'bridge'}))
    error('decoupling_video: current must be ''grid'' or ''bridge''');
end
if ~any(strcmp(vid.theme, {'light', 'dark'}))
    error('decoupling_video: theme must be ''light'' or ''dark''');
end
trigger = strcmp(vid.mode, 'trigger');
sweep = strcmp(vid.mode, 'sweep');
passed = varargin(1:2:end);                 % settings given in the call: a warning only for those
if ~isscalar(vid.afterglow) || vid.afterglow < 0 || vid.afterglow ~= round(vid.afterglow)
    error('decoupling_video: afterglow must be a whole number of windows, 0 or more');
end
if vid.afterglow > 0 && ~trigger
    if any(strcmp(passed, 'afterglow'))
        warning('decoupling_video: afterglow is drawn only in the trigger mode');
    end
    vid.afterglow = 0;
end
vid.reference = logical(vid.reference);
if vid.reference && ~(trigger || sweep)
    if any(strcmp(passed, 'reference'))
        warning('decoupling_video: reference is drawn only in the trigger and sweep modes');
    end
    vid.reference = false;
end
if ~isscalar(vid.crossfade) || vid.crossfade < 0
    error('decoupling_video: crossfade must be a time of 0 s or more');
end
if vid.crossfade > 0 && ~trigger && any(strcmp(passed, 'crossfade'))
    warning('decoupling_video: crossfade is used only in the trigger mode');
end
n_fade = trigger*round(vid.crossfade*vid.frame_rate);   % frames of each cross-fade
t_start = tic;

%% Results
here = fileparts(mfilename('fullpath'));
% the grid current and the grid voltage are loaded with both settings of current: the readouts P, Q and
% THDi are those of the grid current, as in plotting_results
names = {'time_tc_sim', 'dclink_voltage_sim', 'ig_abc_sim', 'i_buffer_sim', 'udc_buffer_sim', 'param', ...
    'ug_abc_sim'};
needed = names(1:5);
if strcmp(vid.current, 'bridge')
    names{end + 1} = 'inverter_current_output_sim';
    needed{end + 1} = 'inverter_current_output_sim';
end
if nargin < 1 || isempty(results_file)
    res = workspace_results(names);
    run_name = 'last_run';
else
    if ~isfile(results_file) && isfile(fullfile(here, results_file))
        results_file = fullfile(here, results_file);
    end
    in_file = who('-file', results_file);
    res = load(results_file, names{ismember(names, in_file)});
    [~, run_name] = fileparts(results_file);
end
missing = needed(~isfield(res, needed));
if ~isempty(missing)
    error('decoupling_video: the results have no %s', strjoin(missing, ', '));
end
if isempty(vid.out_file)
    vid.out_file = fullfile(here, 'figures', run_name, 'decoupling_video.mp4');
end
fprintf('decoupling_video: %s -> %s\n', run_name, vid.out_file);

% time base of the power stage: uniform step tc
t = res.time_tc_sim(:);
n = numel(t);
dt = (t(end) - t(1))/(n - 1);               % [s]
if max(abs(diff(t) - dt)) > 1e-3*dt
    error('decoupling_video: time_tc_sim has no uniform step');
end

% the four signals, one per panel
prm = [];                                   % param of the run, if the results have it
f_grid = 50;                                % [Hz] if the results have no param
if isfield(res, 'param')
    prm = res.param;
    f_grid = prm.grid.f_nom;
end
ig = res.ig_abc_sim;
if size(ig, 1) ~= n
    ig = ig.';
end
i_grid = -ig(:, 1);                         % [A] grid current, from the inverter into the grid
u_ab = [];                                  % [V] grid voltage seen by the AFE (if the results have it)
if isfield(res, 'ug_abc_sim')
    ug = res.ug_abc_sim;
    if size(ug, 1) ~= n
        ug = ug.';
    end
    u_ab = ug(:, 1) - ug(:, 2);
end
if strcmp(vid.current, 'grid')
    i_out = i_grid;
    i_title = 'Output current of the inverter into the grid  i_{g}  (A)';
else
    i_out = res.inverter_current_output_sim(:);
    i_title = 'Current of the AFE bridge  i_{afe}  (A)';
end
Y = [res.dclink_voltage_sim(:), i_out, res.i_buffer_sim(:), res.udc_buffer_sim(:)];
titles = {'DC-link voltage  u_{dc}  (V)', i_title, 'Buffer current  i_{buf}  (A)', ...
    'Buffer voltage  u_{buf}  (V)'};
n_panels = size(Y, 2);
clear res ig ug i_out
p_ov = double(vid.overview);                % signal of the overview (0: none)
if ~isscalar(p_ov) || ~any(p_ov == 0:n_panels)
    error('decoupling_video: overview must be 0 (none) or the number of a panel, 1 to %d', n_panels);
end

%% Time line of the video
t_enable = vid.t_enable;
if isempty(t_enable)
    if isempty(prm)
        error('decoupling_video: the results have no param: give t_enable');
    end
    t_enable = prm.afe.ctrl.apd.t_enable;
end
t_last = vid.t_last;
if isempty(t_last)
    t_last = t(end);
end
t_first = vid.t_first;
if isempty(t_first)
    t_first = t_enable - max(vid.window, 0.2);
end
T = 1/f_grid;                               % [s] grid period
n_frames = max(2, round(vid.duration*vid.frame_rate));
t_right = linspace(t_first, t_last, n_frames);          % [s] time of each frame
if trigger
    % right edge of the window on whole grid periods from t_enable: the waveforms keep their phase
    x_right = t_enable + T*floor((t_right - t_enable)/T + 1e-6);
else
    x_right = t_right;                      % right edge of the window (scroll) or cursor (sweep)
end
if x_right(1) - vid.window < t(1) - dt/2 || t_last > t(end) + dt/2 || t_first >= t_last
    error(['decoupling_video: the windows go from %.4f s to %.4f s, the run from %.4f s to %.4f s ' ...
        '(set t_first and t_last, or use a longer run)'], x_right(1) - vid.window, t_last, t(1), t(end));
end
if vid.reference && t_enable - vid.window < t(1) - dt/2
    warning('decoupling_video: the run starts less than one window before t_enable: no reference');
    vid.reference = false;
end
n_periods = vid.window*f_grid;              % grid periods in the window
if sweep && abs(n_periods - round(n_periods)) > 1e-6
    warning('decoupling_video: the window is %.3f grid periods: in the sweep mode the waveforms drift', ...
        n_periods);
end
gap = 0.02*vid.window;                      % [s] sweep: blank ahead of the cursor
slow_down = vid.duration/(t_last - t_first);            % [-] video time/run time
n_period = round(T/dt);                                 % samples of one grid period
do_readouts = vid.readouts && x_right(1) - t(1) >= (n_period - 1)*dt;
if p_ov > 0
    ov_range = vid.overview_range;
    if isempty(ov_range)
        ov_range = [x_right(1) - vid.window, t_last];
    end
    if numel(ov_range) ~= 2 || ov_range(1) < t(1) - dt/2 || ov_range(2) > t(end) + dt/2 || ...
            ov_range(1) >= ov_range(2)
        error('decoupling_video: overview_range must be [from, to] inside the run, %.4f s to %.4f s', ...
            t(1), t(end));
    end
end
fprintf(['decoupling_video: %s mode, decoupling from %.4f s, window of %.0f ms, frames from %.4f s to %.4f s, ' ...
    '%d frames at %g frames/s, %.2f times slower than real time\n'], vid.mode, t_enable, vid.window*1e3, ...
    x_right(1), x_right(end), n_frames, vid.frame_rate, slow_down);

%% Layout (normalized units of the figure)
lay.left = 0.07;
lay.right = 0.025;
if p_ov > 0
    lay.top = 0.10;                         % title and subtitle of the video
    lay.title = 0.032;                      % title line of each panel
    lay.gap = 0.012;                        % between a panel and the title line of the next one
    lay.ticks = 0.034;                      % tick labels under the last panel on top
    lay.ov_gap = 0.026;                     % between those and the title line of the overview
    lay.ov_h = 0.11;                        % overview
    lay.bottom = 0.075;                     % tick labels and label of the time axis
    ax_h = (1 - lay.top - n_panels*lay.title - (n_panels - 1)*lay.gap - lay.ticks - lay.ov_gap ...
        - lay.title - lay.ov_h - lay.bottom)/n_panels;
else
    lay.top = 0.115;
    lay.title = 0.036;
    lay.gap = 0.016;
    lay.bottom = 0.085;
    ax_h = (1 - lay.top - lay.bottom - n_panels*lay.title - (n_panels - 1)*lay.gap)/n_panels;
end
ax_w = 1 - lay.left - lay.right;

% bins of the traces: at most one pixel of the axes wide, fixed in time
n_bin = max(1, floor(vid.window/(ax_w*vid.width)/dt));  % samples per bin
[tb, Yb] = envelope(t, Y, n_bin);
t_bin = n_bin*dt;                                       % [s]
n_bins = size(tb, 1)/2;

%% Figure
if strcmp(vid.theme, 'dark')
    bg = [25 25 25]/255;                    % background
    ink = [239 239 239]/255;                % text, box of the overview
    ink2 = [156 156 156]/255;               % secondary text, tick labels, axes, cursor
    grid_color = [48 48 48]/255;
    blue = [51 140 237]/255;
    shade_alpha = 0.12;
    ref_mix = 0.70;                         % gray of the reference: ref_mix of the way from bg to ink2
else
    bg = [1 1 1];
    ink = [25 25 25]/255;
    ink2 = [102 102 102]/255;
    grid_color = [231 231 231]/255;
    blue = [37 125 224]/255;
    shade_alpha = 0.07;
    ref_mix = 0.45;
end
if isempty(vid.color)
    vid.color = blue;
end
glow_color = zeros(vid.afterglow, 3);       % row j: window j grid periods before, fading with the age
for j = 1:vid.afterglow
    glow_color(j, :) = bg + 0.6*(1 - (j - 1)/vid.afterglow)*(vid.color - bg);
end
ref_color = bg + ref_mix*(ink2 - bg);       % gray of the reference
font = 'Helvetica';
if any(strcmpi(listfonts, 'Segoe UI'))
    font = 'Segoe UI';
end
fig = figure('Visible', vid.visible, 'Units', 'pixels', ...
    'Position', [20, 20, vid.width, vid.height], 'MenuBar', 'none', 'ToolBar', 'none', ...
    'PaperUnits', 'inches', 'PaperPositionMode', 'manual', ...
    'PaperPosition', [0, 0, vid.width/100, vid.height/100]);
if isprop(fig, 'Theme')
    fig.Theme = vid.theme;                  % R2025a and later: the same look whatever the mode of MATLAB
end
fig.Color = bg;

% overlay for the texts of the whole frame (normalized coordinates of the figure)
if trigger
    time_text = sprintf('window of %.0f ms moving by whole grid periods, %.1f times slower than real time', ...
        vid.window*1e3, slow_down);
elseif sweep
    time_text = sprintf('sweep of %.0f ms (%d grid periods), %.1f times slower than real time', ...
        vid.window*1e3, round(n_periods), slow_down);
else
    time_text = sprintf('window of %.0f ms, %.1f times slower than real time', vid.window*1e3, slow_down);
end
top_ax = axes(fig, 'Position', [0, 0, 1, 1], 'Visible', 'off', 'XLim', [0, 1], 'YLim', [0, 1], ...
    'HitTest', 'off');
y_title = 1 - 0.33*lay.top;
y_sub = 1 - 0.70*lay.top;
text(top_ax, lay.left, y_title, 'Single-phase AFE with active power decoupling', ...
    'FontName', font, 'FontSize', vid.font_size + 9, 'FontWeight', 'bold', 'Color', ink, ...
    'VerticalAlignment', 'middle', 'Interpreter', 'none');
h_sub = text(top_ax, lay.left, y_sub, subtitle_text(prm, time_text), ...
    'FontName', font, 'FontSize', vid.font_size, 'Color', ink2, 'VerticalAlignment', 'middle', ...
    'Interpreter', 'none');
h_time = text(top_ax, 1 - lay.right, y_title, '', 'FontName', font, 'FontSize', vid.font_size + 7, ...
    'Color', ink, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'Interpreter', 'none');
h_state = text(top_ax, 1 - lay.right, y_sub, sprintf('decoupling on from %.3f s (shaded)', t_enable), ...
    'FontName', font, 'FontSize', vid.font_size, 'Color', ink2, 'HorizontalAlignment', 'right', ...
    'VerticalAlignment', 'middle', 'Interpreter', 'none');
% the subtitle must end before the longer state text on its right: a smaller font if they overlap. Extent
% is measured on the screen (ScreenPixelsPerInch), the frame is printed at 100 dpi: in the frame a text
% is k_print times as wide (1.04 at 96 pixels per inch)
k_print = 100/get(groot, 'ScreenPixelsPerInch');
w_state = k_print*h_state.Extent(3);        % normalized to the figure
while lay.left + k_print*h_sub.Extent(3) > 1 - lay.right - w_state - 0.01 && h_sub.FontSize > 0.6*vid.font_size
    h_sub.FontSize = h_sub.FontSize - 0.5;
end
h_state.String = '';

% axes style shared by the panels and the overview
ax_style = {'Color', bg, 'Box', 'off', 'Layer', 'bottom', 'FontName', font, ...
    'FontSize', vid.font_size - 1, 'XColor', ink2, 'YColor', ink2, 'LineWidth', 0.75, 'TickDir', 'out', ...
    'TickLength', [0.004, 0.004], 'XGrid', 'on', 'YGrid', 'on', 'GridColor', grid_color, 'GridAlpha', 1};
title_style = {'Units', 'normalized', 'FontName', font, 'FontSize', vid.font_size, 'Color', ink, ...
    'VerticalAlignment', 'bottom', 'Interpreter', 'tex', 'Margin', 4};
note_style = {'Units', 'normalized', 'FontName', font, 'FontSize', vid.font_size, 'Color', ink2, ...
    'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'Interpreter', 'none', 'Margin', 4};

% panels on top
ax = gobjects(n_panels, 1);
h_trace = gobjects(n_panels, 1);
h_shade = gobjects(n_panels, 1);
h_cursor = gobjects(n_panels, 1);
h_readout = gobjects(n_panels, 1);
h_glow = gobjects(n_panels, vid.afterglow);
h_ref = gobjects(n_panels, 1);
h_ref_note = gobjects(0);
ref_x = cell(n_panels, 1);                  % [s] points of the reference: the last window before t_enable
ref_y = cell(n_panels, 1);
span = tb(:, 1) >= x_right(1) - vid.window - t_bin & tb(:, 1) <= t_last + t_bin;
for p = 1:n_panels
    y_top = 1 - lay.top - (p - 1)*(lay.title + ax_h + lay.gap) - lay.title;
    ax(p) = axes(fig, 'Position', [lay.left, y_top - ax_h, ax_w, ax_h]);
    hold(ax(p), 'on');
    y_lim = [min(Yb(span, p)), max(Yb(span, p))];
    [y_lim, y_ticks] = nice_limits(y_lim);
    if vid.shade
        if sweep
            x_shade = [0, 0, 0, 0];         % set in each frame
        else
            x_shade = [t_enable, t(end), t(end), t_enable];
        end
        h_shade(p) = patch(ax(p), x_shade, y_lim([1 1 2 2]), vid.color, 'FaceAlpha', shade_alpha, ...
            'EdgeColor', 'none');
    end
    if sweep
        h_cursor(p) = plot(ax(p), [0, 0], y_lim, '-', 'Color', ink2, 'LineWidth', 1.0);
    else
        xline(ax(p), t_enable, '-', 'Color', ink2, 'LineWidth', 1.0);
    end
    if vid.reference
        k_ref = bin_points(tb(:, p), t_enable - vid.window, t_enable, t(1), t_bin, n_bins);
        ref_x{p} = tb(k_ref, p);
        ref_y{p} = Yb(k_ref, p);
        h_ref(p) = plot(ax(p), NaN, NaN, '-', 'Color', ref_color, 'LineWidth', vid.line_width);
    end
    for j = vid.afterglow:-1:1              % the oldest first, under the newer ones
        h_glow(p, j) = plot(ax(p), NaN, NaN, '-', 'Color', glow_color(j, :), 'LineWidth', vid.line_width);
    end
    h_trace(p) = plot(ax(p), NaN, NaN, '-', 'Color', vid.color, 'LineWidth', vid.line_width);
    hold(ax(p), 'off');
    set(ax(p), 'YLim', y_lim, 'YTick', y_ticks, 'YTickLabel', compose('%g', y_ticks), ...
        'XLim', [x_right(1) - vid.window, x_right(1)], 'XTickLabel', {}, ax_style{:});
    h_title = text(ax(p), 0, 1, titles{p}, title_style{:});
    if vid.reference && p == 1
        % key of the gray trace, after the title of the first panel (shown while the reference is)
        ext = get(h_title, 'Extent');       % on the screen: k_print times as wide in the frame
        h_ref_note = text(ax(p), ext(1) + k_print*ext(3) + 0.015, 1, ...
            'gray: the last window before the decoupling', ...
            note_style{:}, 'HorizontalAlignment', 'left', 'Visible', 'off');
    end
    h_readout(p) = text(ax(p), 1, 1, '', note_style{:}, 'Interpreter', 'tex');   % values in ink
end
if sweep
    % fixed time axis: time in the sweep, one tick per grid period
    x_ticks = (0:round(n_periods))/f_grid;
    x_ticks = x_ticks(x_ticks <= vid.window*(1 + 1e-9));
    set(ax, 'XLim', [0, vid.window], 'XTick', x_ticks);
    set(ax(end), 'XTickLabel', compose('%g', round(x_ticks*1e3, 6)));
    x_label = 'time in the sweep  (ms)';
    x_unit = 't (ms)';
else
    if trigger
        n_ticks = floor(vid.window/T + 1e-6);   % a grid line every grid period
        lab_step = max(1, ceil(n_ticks/6));     % a label every lab_step grid periods
        x_format = sprintf('%%.%df', min(3, decimals(T)));
    else
        x_step = nice_step(vid.window/4);
        x_format = sprintf('%%.%df', decimals(x_step));
    end
    x_label = 'time  t  (s)';
    x_unit = 't (s)';
end
if p_ov == 0
    xlabel(ax(end), x_label, 'FontName', font, 'FontSize', vid.font_size, 'Color', ink2);
else
    % no room for a label under the panels on top: the unit on the left of their tick labels
    pos = get(ax(end), 'Position');
    text(top_ax, lay.left - 0.02, pos(2) - 0.016, x_unit, 'FontName', font, ...
        'FontSize', vid.font_size - 1, 'Color', ink2, 'HorizontalAlignment', 'right', ...
        'VerticalAlignment', 'middle', 'Interpreter', 'none');
end

% overview: band from the lowest to the highest value in the last grid period, box on the window
if p_ov > 0
    ax_ov = axes(fig, 'Position', [lay.left, lay.bottom, ax_w, lay.ov_h]);
    hold(ax_ov, 'on');
    n_bin_px = max(1, floor(diff(ov_range)/(ax_w*vid.width)/dt));  % samples of one pixel
    k_period = max(1, ceil(n_period/n_bin_px));                     % bins in one grid period
    [t_ov, lo, hi] = period_band(t, Y(:, p_ov), max(1, round(n_period/k_period)), k_period);
    in = t_ov >= ov_range(1) - T & t_ov <= ov_range(2) + T;
    t_ov = t_ov(in);
    lo = lo(in);
    hi = hi(in);
    [y_lim, y_ticks] = nice_limits([min(lo), max(hi)]);
    if vid.shade
        patch(ax_ov, [t_enable, t(end), t(end), t_enable], y_lim([1 1 2 2]), vid.color, ...
            'FaceAlpha', shade_alpha, 'EdgeColor', 'none');
    end
    patch(ax_ov, [t_ov; flipud(t_ov)], [hi; flipud(lo)], bg + 0.3*(vid.color - bg), 'EdgeColor', 'none');
    plot(ax_ov, t_ov, hi, '-', 'Color', vid.color, 'LineWidth', 1);
    plot(ax_ov, t_ov, lo, '-', 'Color', vid.color, 'LineWidth', 1);
    xline(ax_ov, t_enable, '-', 'Color', ink2, 'LineWidth', 1.0);
    x2 = x_right(1);
    h_box = patch(ax_ov, [x2 - vid.window, x2, x2, x2 - vid.window], y_lim([1 1 2 2]), ink, ...
        'FaceAlpha', 0.10, 'EdgeColor', 'none');
    h_now = plot(ax_ov, [x2, x2], y_lim, '-', 'Color', ink, 'LineWidth', 1.5);
    hold(ax_ov, 'off');
    x_ov_step = nice_step(diff(ov_range)/7);
    x_ov_ticks = (ceil(ov_range(1)/x_ov_step - 1e-9):floor(ov_range(2)/x_ov_step + 1e-9))*x_ov_step;
    set(ax_ov, 'XLim', ov_range, 'YLim', y_lim, 'XTick', x_ov_ticks, ...
        'XTickLabel', compose(sprintf('%%.%df', decimals(x_ov_step)), x_ov_ticks), 'YTick', y_ticks, ...
        'YTickLabel', compose('%g', y_ticks), ax_style{:});
    xlabel(ax_ov, 'time  t  (s)', 'FontName', font, 'FontSize', vid.font_size, 'Color', ink2);
    text(ax_ov, 0, 1, titles{p_ov}, title_style{:});
    text(ax_ov, 1, 1, 'band: lowest to highest value in one grid period;  box: the window shown above', ...
        note_style{:});
end

% cross-fade (trigger mode): rectangles of the frame, in pixels, where a new picture fades in over the
% last one: the plot areas of the panels and of the overview (the texts outside them change at once)
fade_rect = zeros(0, 4);                    % [first row, last row, first column, last column]
if n_fade > 0
    fade_ax = ax(:);
    if p_ov > 0
        fade_ax(end + 1) = ax_ov;
    end
    for q = 1:numel(fade_ax)
        pos = fade_ax(q).Position;          % [left, bottom, width, height] normalized to the figure
        fade_rect(end + 1, :) = [max(1, floor((1 - pos(2) - pos(4))*vid.height) + 1), ...
            min(vid.height, ceil((1 - pos(2))*vid.height)), max(1, floor(pos(1)*vid.width) + 1), ...
            min(vid.width, ceil((pos(1) + pos(3))*vid.width))]; %#ok<AGROW>
    end
end

%% Frames
out_dir = fileparts(vid.out_file);
if ~isempty(out_dir) && ~isfolder(out_dir)
    mkdir(out_dir);
end
writer = VideoWriter(vid.out_file, 'MPEG-4');
writer.FrameRate = vid.frame_rate;
writer.Quality = vid.quality;
open(writer);
n_drawn = 0;
on_off = {'off', 'on'};                     % Visible of the key of the reference
try
    frame = [];                             % the last picture drawn
    shown = [];                             % the last frame written (during a cross-fade, a blend)
    prev_shown = [];                        % the frame written before the last picture came
    k_fade = n_fade;                        % frames of the cross-fade written since the last picture
    for f = 1:n_frames
        x2 = x_right(f);
        x1 = x2 - vid.window;
        if f == 1 || x2 ~= x_right(f - 1)
            % a new picture (in the trigger mode only when the window moves on by a grid period)
            if sweep
                % sweep that holds the cursor (a frame on the end of a sweep shows that sweep complete)
                k_s = ceil((x2 - t_enable)/vid.window - 1e-9) - 1;
                s = t_enable + k_s*vid.window;                      % [s] start of the sweep
                x_c = x2 - s;                                       % [s] cursor, 0 to window
                x_s = (k_s >= 0)*x_c + (k_s >= 1)*(vid.window - x_c);   % [s] shaded: 0, to the cursor, all
                for p = 1:n_panels
                    k_new = bin_points(tb(:, p), s, x2, t(1), t_bin, n_bins);
                    k_old = bin_points(tb(:, p), x2 - vid.window + gap, s, t(1), t_bin, n_bins);
                    set(h_trace(p), 'XData', [tb(k_new, p) - s; NaN; tb(k_old, p) - s + vid.window], ...
                        'YData', [Yb(k_new, p); NaN; Yb(k_old, p)]);
                    set(h_cursor(p), 'XData', [x_c, x_c]);
                    if vid.shade
                        set(h_shade(p), 'XData', [0, x_s, x_s, 0]);
                    end
                    if vid.reference && k_s >= 0
                        set(h_ref(p), 'XData', ref_x{p} - (t_enable - vid.window), 'YData', ref_y{p});
                    elseif vid.reference
                        set(h_ref(p), 'XData', NaN, 'YData', NaN);
                    end
                end
                if vid.reference
                    set(h_ref_note, 'Visible', on_off{1 + (k_s >= 0)});
                end
            else
                % points of the bins in the window (and one bin more on each side)
                j1 = max(1, floor((x1 - t(1))/t_bin));
                j2 = min(n_bins, ceil((x2 - t(1))/t_bin) + 1);
                k = 2*j1 - 1:2*j2;
                % afterglow: the windows j grid periods before, moved on by j periods (the same phase)
                k_glow = cell(1, vid.afterglow);
                for j = 1:vid.afterglow
                    k_glow{j} = 2*max(1, floor((x1 - j*T - t(1))/t_bin)) - 1: ...
                        2*min(n_bins, ceil((x2 - j*T - t(1))/t_bin) + 1);
                end
                ref_on = vid.reference && x2 > t_enable + dt/2;
                for p = 1:n_panels
                    set(h_trace(p), 'XData', tb(k, p), 'YData', Yb(k, p));
                    for j = 1:vid.afterglow
                        set(h_glow(p, j), 'XData', tb(k_glow{j}, p) + j*T, 'YData', Yb(k_glow{j}, p));
                    end
                    if ref_on
                        % the last window before the decoupling, moved on by whole grid periods
                        set(h_ref(p), 'XData', ref_x{p} + (x2 - t_enable), 'YData', ref_y{p});
                    elseif vid.reference
                        set(h_ref(p), 'XData', NaN, 'YData', NaN);
                    end
                end
                if vid.reference
                    set(h_ref_note, 'Visible', on_off{1 + ref_on});
                end
                if trigger
                    % grid lines on whole grid periods from the left edge: they stand still too
                    x_ticks = x1 + (0:n_ticks)*T;
                    labels = compose(x_format, x_ticks);
                    labels(mod(0:n_ticks, lab_step) ~= 0) = {''};
                else
                    x_ticks = (ceil(x1/x_step - 1e-9):floor(x2/x_step + 1e-9))*x_step;
                    labels = compose(x_format, x_ticks);
                end
                set(ax, 'XLim', [x1, x2], 'XTick', x_ticks);
                set(ax(end), 'XTickLabel', labels);
            end
            if p_ov > 0
                set(h_box, 'XData', [x1, x2, x2, x1]);
                set(h_now, 'XData', [x2, x2]);
            end
            h_time.String = sprintf('t = %.3f s', x2);
            if x2 > t_enable + dt/2
                set(h_state, 'String', sprintf('decoupling on from %.3f s (shaded)', t_enable), 'Color', ink);
            else
                set(h_state, 'String', 'decoupling off', 'Color', ink2);
            end
            if do_readouts
                k2 = min(n, round((x2 - t(1))/dt) + 1);
                kk = k2 - n_period + 1:k2;                      % the last grid period
                u_seg = [];
                if ~isempty(u_ab)
                    u_seg = u_ab(kk);
                end
                r = readouts(Y(kk, :), i_grid(kk), u_seg);
                h_readout(1).String = tex_pairs({'peak-to-peak ripple'}, {sprintf('%.0f V', r.pp(1))}, ink2, ink);
                if isempty(u_seg)
                    h_readout(2).String = tex_pairs({'THDi'}, {sprintf('%.1f %%', r.thd)}, ink2, ink);
                else
                    h_readout(2).String = tex_pairs({'P', 'Q', 'THDi'}, {sprintf('%.0f kW', r.P/1e3), ...
                        sprintf('%.0f kvar', round(r.Q/1e3) + 0), sprintf('%.1f %%', r.thd)}, ink2, ink);
                end
                h_readout(3).String = tex_pairs({'100 Hz amplitude'}, {sprintf('%.0f A', r.a100)}, ink2, ink);
                h_readout(4).String = tex_pairs({'peak-to-peak swing'}, {sprintf('%.0f V', r.pp(4))}, ink2, ink);
            end
            frame = print(fig, '-RGBImage', '-r100');
            frame = fit_frame(frame, vid.height, vid.width, bg);
            n_drawn = n_drawn + 1;
            prev_shown = shown;             % the frame on the screen when the new picture comes
            k_fade = 0;
        end
        shown = frame;
        if k_fade < n_fade && ~isempty(prev_shown)
            % cross-fade: inside the axes the new picture comes in over the last frame, eased in and out
            k_fade = k_fade + 1;
            w_new = 0.5 - 0.5*cos(pi*k_fade/(n_fade + 1));
            for q = 1:size(fade_rect, 1)
                rows = fade_rect(q, 1):fade_rect(q, 2);
                cols = fade_rect(q, 3):fade_rect(q, 4);
                shown(rows, cols, :) = uint8((1 - w_new)*double(prev_shown(rows, cols, :)) + ...
                    w_new*double(frame(rows, cols, :)));
            end
        end
        writeVideo(writer, shown);
        if any(f == vid.preview)
            imwrite(shown, fullfile(out_dir, sprintf('decoupling_video_frame_%04d.png', f)));
        end
        if mod(f, round(n_frames/10)) == 0 || f == 1
            fprintf('decoupling_video: frame %d of %d (t = %.4f s), %.1f s', f, n_frames, x2, toc(t_start));
            if do_readouts
                fprintf('; u_dc %.1f V pk-pk, P %.2f kW, Q %.2f kvar, THDi %.2f %%, i_buf %.1f A at 100 Hz', ...
                    r.pp(1), r.P/1e3, r.Q/1e3, r.thd, r.a100);
            end
            fprintf('\n');
        end
    end
catch ME
    close(writer);
    close(fig);
    rethrow(ME);
end
close(writer);
close(fig);
info = dir(vid.out_file);
fprintf(['decoupling_video: written %s, %d frames (%d drawn) of %d x %d px, %.1f s, %.1f MB, ' ...
    '%.1f s in all\n'], vid.out_file, n_frames, n_drawn, vid.width, vid.height, n_frames/vid.frame_rate, ...
    info.bytes/1e6, toc(t_start));
if nargout > 0
    varargout{1} = vid.out_file;
end
end

%% ------------------------------------------------------------------------------------------------
function res = workspace_results(names)
%WORKSPACE_RESULTS  The variables in names (those that exist) from the base workspace.
res = struct();
for k = 1:numel(names)
    if evalin('base', sprintf('exist(''%s'', ''var'')', names{k}))
        res.(names{k}) = evalin('base', names{k});
    end
end
if ~isfield(res, 'time_tc_sim')
    error(['decoupling_video: no simulation results in the workspace (time_tc_sim is missing): ' ...
        'run the model first or give a .mat file']);
end
end

function [tt, yy] = envelope(t, Y, n_bin)
%ENVELOPE  Min and max of each column of Y in bins of n_bin samples counted from the first sample,
%   in time order (two points per bin; the last incomplete bin is left out).
[n, m] = size(Y);
n_bins = floor(n/n_bin);
offset = (0:n_bins - 1)*n_bin;
tt = zeros(2*n_bins, m);
yy = zeros(2*n_bins, m);
for c = 1:m
    Yc = reshape(Y(1:n_bins*n_bin, c), n_bin, n_bins);
    [y_min, i_min] = min(Yc, [], 1);
    [y_max, i_max] = max(Yc, [], 1);
    min_first = i_min <= i_max;
    ia = min(i_min, i_max) + offset;
    ib = max(i_min, i_max) + offset;
    ya = y_max;
    ya(min_first) = y_min(min_first);
    yb = y_min;
    yb(min_first) = y_max(min_first);
    tt(:, c) = reshape([t(ia).'; t(ib).'], [], 1);
    yy(:, c) = reshape([ya; yb], [], 1);
end
end

function [tb, lo, hi] = period_band(t, y, n_bin, k_period)
%PERIOD_BAND  Lowest and highest value of y in the last k_period bins of n_bin samples (one grid
%   period), at the end of each bin (bins counted from the first sample; columns).
n_bins = floor(numel(y)/n_bin);
Yc = reshape(y(1:n_bins*n_bin), n_bin, n_bins);
lo = movmin(min(Yc, [], 1).', [k_period - 1, 0]);
hi = movmax(max(Yc, [], 1).', [k_period - 1, 0]);
tb = t((1:n_bins)*n_bin);
tb = tb(:);
end

function k = bin_points(tb_p, a, b, t1, t_bin, n_bins)
%BIN_POINTS  Indices of the points of the envelope tb_p (two per bin, bins of t_bin from t1) with a time
%   from a to b (a column, empty when a > b).
j1 = max(1, floor((a - t1)/t_bin));
j2 = min(n_bins, ceil((b - t1)/t_bin) + 1);
k = (2*j1 - 1:2*j2).';
k = k(tb_p(k) >= a & tb_p(k) <= b);
end

function [y_lim, ticks] = nice_limits(y_lim)
%NICE_LIMITS  Limits with 5 % of margin on each side and a few round ticks inside them.
span = diff(y_lim);
if span <= 0
    span = max(1, 0.1*abs(y_lim(2)));
end
y_lim = y_lim + [-0.05, 0.05]*span;
step = nice_step(diff(y_lim)/4);
ticks = (ceil(y_lim(1)/step - 1e-9):floor(y_lim(2)/step + 1e-9))*step + 0;  % + 0: no label '-0'
end

function step = nice_step(raw)
%NICE_STEP  Smallest step of the form 1, 2, 2.5 or 5 times a power of 10 that is not below raw.
p = 10^floor(log10(raw));
m = [1, 2, 2.5, 5, 10];
step = m(find(m*p >= raw*(1 - 1e-9), 1))*p;
end

function d = decimals(step)
%DECIMALS  Decimals needed to write the multiples of step.
d = 0;
while d < 6 && abs(round(step*10^d) - step*10^d) > 1e-6
    d = d + 1;
end
end

function r = readouts(x, i_g, u_ab)
%READOUTS  Numbers of one grid period (one row per sample): peak-to-peak values of the panels (columns
%   u_dc, i, i_buf, u_buf of x), amplitude of the 100 Hz part of the buffer current, THDi of the grid
%   current i_g (harmonics 2 to 50) and, with the grid voltage u_ab (or [] without it), active and
%   reactive power P and Q of the fundamental, delivered to the grid (NaN without u_ab). Same
%   definitions as plotting_results: S = U1*conj(I1)/2 with the peak phasors, Q > 0 when the current
%   lags u_ab.
N = size(x, 1);
r.pp = max(x, [], 1) - min(x, [], 1);
X = fft([i_g, x(:, 3), u_ab])/N;            % bin h+1 = harmonic h of the grid frequency
h_max = min(50, floor(N/2) - 1);
a_i = 2*abs(X(2:h_max + 1, 1));             % [A] harmonics 1 to h_max of the grid current
r.thd = 100*sqrt(sum(a_i(2:end).^2))/a_i(1);
r.a100 = 2*abs(X(3, 2));                    % [A] 100 Hz amplitude of the buffer current
r.P = NaN;
r.Q = NaN;
if ~isempty(u_ab)
    S = 2*X(2, 3)*conj(X(2, 1));            % [VA] U1*conj(I1)/2, peak phasors U1 = 2*X(2, 3), I1 = 2*X(2, 1)
    r.P = real(S);
    r.Q = imag(S);
end
end

function s = tex_pairs(labels, values, c_label, c_value)
%TEX_PAIRS  Text 'label value    label value ...' for the tex interpreter, the labels in the color
%   c_label and the values in the color c_value (RGB triplets).
parts = cell(1, numel(labels));
for k = 1:numel(labels)
    parts{k} = sprintf('\\color[rgb]{%.3f,%.3f,%.3f}%s \\color[rgb]{%.3f,%.3f,%.3f}%s', c_label, ...
        labels{k}, c_value, values{k});
end
s = strjoin(parts, '    ');
end

function s = subtitle_text(prm, time_text)
%SUBTITLE_TEXT  Second line of the frame: operating point of the run and time scale of the video.
s = time_text;
try
    s = sprintf('%.0f V, %.0f Hz grid; %.0f kW source on the DC link; buffer %.0f V; %s', ...
        prm.grid.application_voltage, prm.grid.f_nom, prm.load.pwr/1e3, prm.afe.buffer.udc_ref, time_text);
catch
    % results without param (or with other names): only the time scale
end
end

function frame = fit_frame(frame, h, w, bg)
%FIT_FRAME  Crop or pad (with the background color bg) the image to h x w pixels: the video needs the
%   same size in every frame.
frame = frame(1:min(end, h), 1:min(end, w), :);
if size(frame, 1) < h || size(frame, 2) < w
    out = repmat(reshape(uint8(round(255*bg)), 1, 1, 3), h, w);
    out(1:size(frame, 1), 1:size(frame, 2), :) = frame;
    frame = out;
end
end
