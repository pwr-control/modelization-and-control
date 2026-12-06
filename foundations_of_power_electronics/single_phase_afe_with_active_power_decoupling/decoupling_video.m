function varargout = decoupling_video(results_file, varargin)
%DECOUPLING_VIDEO  Video of the start of the active power decoupling of single_phase_afe, from the steady
%   state without decoupling into the steady state with it: DC-link voltage, output current of the
%   single-phase inverter, buffer current and buffer voltage in a window of 200 ms. In the 'sweep' mode
%   (default) the window is fixed, 10 grid periods long, and a cursor writes the new data over the old
%   one from left to right, as on an oscilloscope: the waveforms stand still while their amplitude
%   changes. In the 'scroll' mode the window slides over the run. The video is an MP4 file (H.264)
%   written with VideoWriter.
%
%   decoupling_video                            results of the last simulation: the variables *_sim
%                                               and param in the base workspace
%   decoupling_video('sim_results_video.mat')   results saved with "save sim_results_video"
%   decoupling_video(..., 'name', value)        change a setting, for example
%       decoupling_video('sim_results_video.mat', 'mode', 'scroll', 'current', 'bridge')
%   file = decoupling_video(...)                also returns the name of the video file
%
%   The run needs a steady state without decoupling before the ripple loop starts. The run of the
%   video has param.sim.simlength = 2 and param.sim.t_apd_enable = 1 in init_model.m: the current
%   source on the DC link reaches its full power at 0.25 s, the ripple loop starts at 1 s and has 1 s
%   to settle. With the default run (1.25 s, ripple loop from 0.5 s) the first window falls in the
%   ramp of the source.
%
%   Settings (the defaults are in the first section of the code, change them there or pass them as
%   name-value pairs):
%     mode          'sweep': fixed window of whole grid periods, the data of the current sweep is
%                   written over the previous sweep by a cursor (time axis: time in the sweep; the
%                   sweeps start at t_enable + k*window, so the decoupling starts at the left edge);
%                   'scroll': the window slides over the run (time axis: time of the run)
%     duration      [s] length of the video
%     window        [s] time span shown in one frame (sweep: a whole number of grid periods, otherwise
%                   the waveforms drift)
%     t_first       [s] time of the first frame (right edge of the window, or cursor); [] =
%                   t_enable - window, so the video starts with one window of steady state before the
%                   decoupling
%     t_last        [s] time of the last frame; [] = end of the run
%     frame_rate    [1/s] frames per second; the time moves at the constant speed
%                   (t_last - t_first)/duration
%     width, height [px] size of the frames
%     current       'grid': output current of the inverter into the grid, after the LCL filter
%                   (phase a of the grid emulator with the sign changed, as in plotting_results);
%                   'bridge': current of the AFE bridge, before the filter capacitor, with the
%                   switching ripple
%     t_enable      [s] start of the decoupling; [] = param.afe.ctrl.apd.t_enable of the run
%     readouts      true: a number of the last grid period before the time of the frame on the right
%                   of each panel title (peak-to-peak ripple of u_dc, THD of the current up to the 50th
%                   harmonic, 100 Hz amplitude of the buffer current, peak-to-peak swing of the buffer
%                   voltage)
%     shade         true: light background where the data shown is with the decoupling on
%     line_width    [pt] line width of the traces
%     font_size     [pt] text of the panels (the title of the video is larger)
%     color         RGB color of the traces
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
%   The y axes are fixed for the whole video.

%% Settings (defaults)
vid.mode = 'sweep';
vid.duration = 10;                          % [s]
vid.window = 0.2;                           % [s]
vid.t_first = [];                           % [s]
vid.t_last = [];                            % [s]
vid.frame_rate = 60;                        % [1/s]
vid.width = 1920;                           % [px]
vid.height = 1080;                          % [px]
vid.current = 'grid';
vid.t_enable = [];                          % [s]
vid.readouts = true;
vid.shade = true;
vid.line_width = 1.5;                       % [pt]
vid.font_size = 15;                         % [pt]
vid.color = [37 125 224]/255;               % blue
vid.quality = 95;
vid.out_file = '';
vid.preview = [];
vid.visible = 'off';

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
if ~any(strcmp(vid.mode, {'sweep', 'scroll'}))
    error('decoupling_video: mode must be ''sweep'' or ''scroll''');
end
if ~any(strcmp(vid.current, {'grid', 'bridge'}))
    error('decoupling_video: current must be ''grid'' or ''bridge''');
end
sweep = strcmp(vid.mode, 'sweep');
t_start = tic;

%% Results
here = fileparts(mfilename('fullpath'));
if strcmp(vid.current, 'grid')
    current_name = 'ig_abc_sim';
else
    current_name = 'inverter_current_output_sim';
end
names = {'time_tc_sim', 'dclink_voltage_sim', current_name, 'i_buffer_sim', 'udc_buffer_sim', 'param'};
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
missing = names(1:5);
missing = missing(~isfield(res, missing));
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
if strcmp(vid.current, 'grid')
    ig = res.ig_abc_sim;
    if size(ig, 1) ~= n
        ig = ig.';
    end
    i_out = -ig(:, 1);                      % from the inverter into the grid
    i_title = 'Output current of the inverter into the grid  i_{g}  (A)';
else
    i_out = res.inverter_current_output_sim(:);
    i_title = 'Current of the AFE bridge  i_{afe}  (A)';
end
Y = [res.dclink_voltage_sim(:), i_out, res.i_buffer_sim(:), res.udc_buffer_sim(:)];
titles = {'DC-link voltage  u_{dc}  (V)', i_title, 'Buffer current  i_{buf}  (A)', ...
    'Buffer voltage  u_{buf}  (V)'};
n_panels = size(Y, 2);
clear res ig i_out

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
    t_first = t_enable - vid.window;
end
if t_first - vid.window < t(1) - dt/2 || t_last > t(end) + dt/2 || t_first >= t_last
    error(['decoupling_video: the windows go from %.4f s to %.4f s, the run from %.4f s to %.4f s ' ...
        '(set t_first and t_last, or use a longer run)'], t_first - vid.window, t_last, t(1), t(end));
end
n_periods = vid.window*f_grid;              % grid periods in the window
if sweep && abs(n_periods - round(n_periods)) > 1e-6
    warning('decoupling_video: the window is %.3f grid periods: in the sweep mode the waveforms drift', ...
        n_periods);
end
gap = 0.02*vid.window;                      % [s] sweep: blank ahead of the cursor
n_frames = max(2, round(vid.duration*vid.frame_rate));
t_right = linspace(t_first, t_last, n_frames);          % [s] time of each frame (right edge or cursor)
slow_down = vid.duration/(t_last - t_first);            % [-] video time/run time
n_period = round(1/f_grid/dt);                          % samples of one grid period
do_readouts = vid.readouts && t_first - t(1) >= (n_period - 1)*dt;
fprintf(['decoupling_video: %s mode, decoupling from %.4f s, window of %.0f ms, frames from %.4f s to %.4f s, ' ...
    '%d frames at %g frames/s, %.2f times slower than real time\n'], vid.mode, t_enable, vid.window*1e3, ...
    t_first, t_last, n_frames, vid.frame_rate, slow_down);

%% Layout (normalized units of the figure)
lay.left = 0.07;
lay.right = 0.025;
lay.top = 0.115;                            % title and subtitle of the video
lay.bottom = 0.085;                         % tick labels and label of the time axis
lay.title = 0.036;                          % title line of each panel
lay.gap = 0.016;                            % between a panel and the title line of the next one
ax_h = (1 - lay.top - lay.bottom - n_panels*lay.title - (n_panels - 1)*lay.gap)/n_panels;
ax_w = 1 - lay.left - lay.right;

% bins of the traces: at most one pixel of the axes wide, fixed in time
n_bin = max(1, floor(vid.window/(ax_w*vid.width)/dt));  % samples per bin
[tb, Yb] = envelope(t, Y, n_bin);
t_bin = n_bin*dt;                                       % [s]
n_bins = size(tb, 1)/2;

%% Figure
ink = [25 25 25]/255;                       % text
ink2 = [102 102 102]/255;                   % secondary text, tick labels, cursor
grid_color = [231 231 231]/255;
font = 'Helvetica';
if any(strcmpi(listfonts, 'Segoe UI'))
    font = 'Segoe UI';
end
fig = figure('Visible', vid.visible, 'Color', 'w', 'Units', 'pixels', ...
    'Position', [20, 20, vid.width, vid.height], 'MenuBar', 'none', 'ToolBar', 'none', ...
    'PaperUnits', 'inches', 'PaperPositionMode', 'manual', ...
    'PaperPosition', [0, 0, vid.width/100, vid.height/100]);
if isprop(fig, 'Theme')
    fig.Theme = 'light';                    % R2025a and later: light figure also when MATLAB is in dark mode
end

% overlay for the texts of the whole frame (normalized coordinates of the figure)
if sweep
    time_text = sprintf('sweep of %.0f ms (%d grid periods), %.1f times slower than real time', ...
        vid.window*1e3, round(n_periods), slow_down);
else
    time_text = sprintf('window of %.0f ms, %.1f times slower than real time', vid.window*1e3, slow_down);
end
top_ax = axes(fig, 'Position', [0, 0, 1, 1], 'Visible', 'off', 'XLim', [0, 1], 'YLim', [0, 1], ...
    'HitTest', 'off');
text(top_ax, lay.left, 1 - 0.038, 'Single-phase AFE with active power decoupling', ...
    'FontName', font, 'FontSize', vid.font_size + 9, 'FontWeight', 'bold', 'Color', ink, ...
    'VerticalAlignment', 'middle', 'Interpreter', 'none');
text(top_ax, lay.left, 1 - 0.080, subtitle_text(prm, time_text), ...
    'FontName', font, 'FontSize', vid.font_size, 'Color', ink2, 'VerticalAlignment', 'middle', ...
    'Interpreter', 'none');
h_time = text(top_ax, 1 - lay.right, 1 - 0.038, '', 'FontName', font, 'FontSize', vid.font_size + 7, ...
    'Color', ink, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'Interpreter', 'none');
h_state = text(top_ax, 1 - lay.right, 1 - 0.080, '', 'FontName', font, 'FontSize', vid.font_size, ...
    'Color', ink2, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'Interpreter', 'none');

% panels
ax = gobjects(n_panels, 1);
h_trace = gobjects(n_panels, 1);
h_shade = gobjects(n_panels, 1);
h_cursor = gobjects(n_panels, 1);
h_readout = gobjects(n_panels, 1);
span = tb(:, 1) >= t_first - vid.window - t_bin & tb(:, 1) <= t_last + t_bin;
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
        h_shade(p) = patch(ax(p), x_shade, y_lim([1 1 2 2]), vid.color, 'FaceAlpha', 0.07, ...
            'EdgeColor', 'none');
    end
    if sweep
        h_cursor(p) = plot(ax(p), [0, 0], y_lim, '-', 'Color', ink2, 'LineWidth', 1.0);
    else
        xline(ax(p), t_enable, '-', 'Color', ink2, 'LineWidth', 1.0);
    end
    h_trace(p) = plot(ax(p), NaN, NaN, '-', 'Color', vid.color, 'LineWidth', vid.line_width);
    hold(ax(p), 'off');
    set(ax(p), 'YLim', y_lim, 'YTick', y_ticks, 'YTickLabel', compose('%g', y_ticks), ...
        'XLim', [t_first - vid.window, t_first], 'Color', 'w', 'Box', 'off', 'Layer', 'bottom', ...
        'FontName', font, 'FontSize', vid.font_size - 1, 'XColor', ink2, 'YColor', ink2, ...
        'LineWidth', 0.75, 'TickDir', 'out', 'TickLength', [0.004, 0.004], ...
        'XGrid', 'on', 'YGrid', 'on', 'GridColor', grid_color, 'GridAlpha', 1, 'XTickLabel', {});
    text(ax(p), 0, 1, titles{p}, 'Units', 'normalized', 'FontName', font, 'FontSize', vid.font_size, ...
        'Color', ink, 'VerticalAlignment', 'bottom', 'Interpreter', 'tex', 'Margin', 4);
    h_readout(p) = text(ax(p), 1, 1, '', 'Units', 'normalized', 'FontName', font, ...
        'FontSize', vid.font_size, 'Color', ink2, 'HorizontalAlignment', 'right', ...
        'VerticalAlignment', 'bottom', 'Interpreter', 'none', 'Margin', 4);
end
if sweep
    % fixed time axis: time in the sweep, one tick per grid period
    x_ticks = (0:round(n_periods))/f_grid;
    x_ticks = x_ticks(x_ticks <= vid.window*(1 + 1e-9));
    set(ax, 'XLim', [0, vid.window], 'XTick', x_ticks);
    set(ax(end), 'XTickLabel', compose('%g', round(x_ticks*1e3, 6)));
    xlabel(ax(end), 'time in the sweep  (ms)', 'FontName', font, 'FontSize', vid.font_size, 'Color', ink2);
else
    xlabel(ax(end), 'time  t  (s)', 'FontName', font, 'FontSize', vid.font_size, 'Color', ink2);
    x_step = nice_step(vid.window/4);
    x_format = sprintf('%%.%df', decimals(x_step));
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
try
    for f = 1:n_frames
        x2 = t_right(f);
        if sweep
            % sweep that holds the cursor (a frame on the end of a sweep shows that sweep complete)
            k_s = ceil((x2 - t_enable)/vid.window - 1e-9) - 1;
            s = t_enable + k_s*vid.window;                      % [s] start of the sweep
            x_c = x2 - s;                                       % [s] cursor, 0 to window
            x_s = (k_s >= 0)*x_c + (k_s >= 1)*(vid.window - x_c);   % [s] shaded part: 0, to the cursor, all
            for p = 1:n_panels
                k_new = bin_points(tb(:, p), s, x2, t(1), t_bin, n_bins);
                k_old = bin_points(tb(:, p), x2 - vid.window + gap, s, t(1), t_bin, n_bins);
                set(h_trace(p), 'XData', [tb(k_new, p) - s; NaN; tb(k_old, p) - s + vid.window], ...
                    'YData', [Yb(k_new, p); NaN; Yb(k_old, p)]);
                set(h_cursor(p), 'XData', [x_c, x_c]);
                if vid.shade
                    set(h_shade(p), 'XData', [0, x_s, x_s, 0]);
                end
            end
        else
            x1 = x2 - vid.window;
            % points of the bins in the window (and one bin more on each side)
            j1 = max(1, floor((x1 - t(1))/t_bin));
            j2 = min(n_bins, ceil((x2 - t(1))/t_bin) + 1);
            k = 2*j1 - 1:2*j2;
            x_ticks = (ceil(x1/x_step - 1e-9):floor(x2/x_step + 1e-9))*x_step;
            for p = 1:n_panels
                set(h_trace(p), 'XData', tb(k, p), 'YData', Yb(k, p));
            end
            set(ax, 'XLim', [x1, x2], 'XTick', x_ticks);
            set(ax(end), 'XTickLabel', compose(x_format, x_ticks));
        end
        h_time.String = sprintf('t = %.3f s', x2);
        if x2 >= t_enable
            set(h_state, 'String', sprintf('decoupling on from %.3f s (shaded)', t_enable), 'Color', ink);
        else
            set(h_state, 'String', 'decoupling off', 'Color', ink2);
        end
        if do_readouts
            k2 = min(n, round((x2 - t(1))/dt) + 1);
            r = readouts(Y(k2 - n_period + 1:k2, :));
            h_readout(1).String = sprintf('ripple %.0f V peak to peak', r.pp(1));
            h_readout(2).String = sprintf('THD %.1f %%', r.thd);
            h_readout(3).String = sprintf('100 Hz amplitude %.0f A', r.a100);
            h_readout(4).String = sprintf('swing %.0f V peak to peak', r.pp(4));
        end
        frame = print(fig, '-RGBImage', '-r100');
        frame = fit_frame(frame, vid.height, vid.width);
        writeVideo(writer, frame);
        if any(f == vid.preview)
            imwrite(frame, fullfile(out_dir, sprintf('decoupling_video_frame_%04d.png', f)));
        end
        if mod(f, round(n_frames/10)) == 0 || f == 1
            fprintf('decoupling_video: frame %d of %d (t = %.4f s), %.1f s\n', f, n_frames, x2, toc(t_start));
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
fprintf('decoupling_video: written %s, %d frames of %d x %d px, %.1f s, %.1f MB, %.1f s in all\n', ...
    vid.out_file, n_frames, vid.width, vid.height, n_frames/vid.frame_rate, info.bytes/1e6, toc(t_start));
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
ticks = (ceil(y_lim(1)/step - 1e-9):floor(y_lim(2)/step + 1e-9))*step;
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

function r = readouts(x)
%READOUTS  Numbers of one grid period (one row per sample, columns u_dc, i, i_buf, u_buf): peak-to-peak
%   values, THD of the current (harmonics 2 to 50), amplitude of the 100 Hz part of the buffer current.
N = size(x, 1);
r.pp = max(x, [], 1) - min(x, [], 1);
X = fft(x(:, 2:3))/N;                       % bin h+1 = harmonic h of the grid frequency
h_max = min(50, floor(N/2) - 1);
a_i = 2*abs(X(2:h_max + 1, 1));             % [A] harmonics 1 to h_max of the current
r.thd = 100*sqrt(sum(a_i(2:end).^2))/a_i(1);
r.a100 = 2*abs(X(3, 2));                    % [A] 100 Hz amplitude of the buffer current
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

function frame = fit_frame(frame, h, w)
%FIT_FRAME  Crop or pad (white) the image to h x w pixels: the video needs the same size in every frame.
frame = frame(1:min(end, h), 1:min(end, w), :);
if size(frame, 1) < h || size(frame, 2) < w
    frame(end + 1:h, :, :) = 255;
    frame(:, end + 1:w, :) = 255;
end
end
