function run_cases(versions, cases, modules, start, observer, tc)
%RUN_CASES  Simulates several cases in a row and writes results/version_<version>_<case>.csv, for check/check_drive.py.
%
%   run_cases                                          all the cases of setup_param, the two versions of the machine
%   run_cases(1)                                       all the cases of this version
%   run_cases([1 2], {'rest', 'wind'})                 only these
%   run_cases([1 2], {'rest', 'stop'}, 'sic')          SiC MOSFET: version_<version>_sic_<case>.csv
%   run_cases(1, {'rest', 'stop'}, 'igbt', 'imposed')  start with the imposed current: version_1_imposed_<case>.csv
%   run_cases([1 2], {}, 'igbt', 'injection', 'bemf_obsv_ipm')     observer of the library: version_<version>_bemf_<case>.csv
%   run_cases(versions, cases, modules, start, observer, tc)       another step of the power stage [s]
%
%   One row every 20 ms, names of the columns in the first line of the file; torque of the machine, i_d and i_q are means of these 20 ms,
%   without the injection. The start from rest is also written more closely, one row every 0.5 ms up to 1.2 s, without means:
%   ..._rest_start.csv. For each case a summary is printed.

    if nargin < 1 || isempty(versions)
        versions = [1 2];
    end
    if nargin < 2 || isempty(cases)
        cases = {'rest', 'wind', 'coast', 'dip', 'slow_down', 'stop', 'resistance'};
    end
    if nargin < 3 || isempty(modules)
        modules = 'igbt';
    end
    if nargin < 4 || isempty(start)
        start = 'injection';
    end
    if nargin < 5 || isempty(observer)
        observer = 'psm_obsv';
    end
    kind = '';
    if ~strcmp(modules, 'igbt')
        kind = ['_' modules];
    end
    if ~strcmp(start, 'injection')
        kind = [kind '_' start];
    end
    if ~strcmp(observer, 'psm_obsv')
        kind = [kind '_bemf'];
    end
    mdl = 'inv_psm_sensorless';
    here = fileparts(mfilename('fullpath'));
    folder = fullfile(here, 'results');
    if ~exist(folder, 'dir')
        mkdir(folder);
    end
    load_system(fullfile(here, [mdl '.slx']));
    Simulink.importExternalCTypes(mdl, 'Names', {'psm_drive_output_t'});
    for version = versions
        for k = 1:numel(cases)
            param = setup_param(cases{k}, version, modules, start, observer);
            if nargin > 5
                param.time.tc = tc;
            end
            assignin('base', 'param', param);
            started = tic;
            out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
            r = results_of(out.log_ts, param);
            summary(r, param, toc(started));
            name = fullfile(folder, sprintf('version_%d%s_%s', version, kind, cases{k}));
            every = round(0.02/param.time.ts);
            slow = r;
            for x = {'tau_m', 'i_d', 'i_q'}
                slow.(x{1}) = movmean(r.(x{1}), [every - 1, 0]);
            end
            write_csv([name '.csv'], slow, 1:every:numel(r.t), {'t', 'n', 'n_hat', 'n_adapt', 'n_ref', 'angle_error', ...
                'tau_m', 'tau_load', 'i', 'i_d', 'i_q', 'psi_hat', 'u_dc', 'state'});
            if strcmp(cases{k}, 'rest')
                write_csv([name '_start.csv'], r, 1:round(5e-4/param.time.ts):find(r.t <= 1.2, 1, 'last'), {'t', 'n', 'n_hat', ...
                    'angle_error', 'i', 'i_d', 'i_q', 'u', 'state'});
            end
        end
    end
end

function r = results_of(log_ts, param)
%RESULTS_OF  Columns of log_ts by name, with the amplitude of the current and the error of the angle.
    names = param.sim.log_names;
    r.t = log_ts.Time(:);
    for k = 1:numel(names)
        r.(names{k}) = double(log_ts.Data(:, k));
    end
    seen = r.state >= 2 & r.state <= 6;                 % the observer runs
    r.angle_error = 180/pi*angle(exp(1i*(r.theta_hat - r.theta))).*seen;
    r.i = sqrt(2/3*(r.i_u.^2 + r.i_v.^2 + r.i_w.^2));
end

function summary(r, param, elapsed)
    states = {'OFF', 'LISTEN', 'BRAKE', 'ALIGN', 'IMPOSED', 'INJECT', 'CLOSED', 'PAUSE', 'FAULT'};
    change = [1; find(diff(r.state) ~= 0) + 1];
    text = arrayfun(@(k) sprintf('%s %.3f', states{r.state(k) + 1}, r.t(k)), change, 'UniformOutput', false);
    fprintf('%s, %s, %s, %s, %s (%.0f s of computing for %.0f s)\n  states: %s\n', param.sim.case, param.motor.name, param.sim.modules, ...
        param.sim.start, param.sim.observer, elapsed, r.t(end), strjoin(text.', ', '));
    closed = r.state == 6;
    closed = closed & r.t > r.t(max([1; find(~closed, 1, 'last')])) + 0.1;
    last = r.t > r.t(end) - 0.5;
    fprintf('  largest angle error from 0.1 s after the closing of the loop: %.1f deg; peak current %.1f A; DC link %.0f to %.0f V; fault %d\n', ...
        max([0; abs(r.angle_error(closed))]), max(r.i), min(r.u_dc), max(r.u_dc), r.fault(end));
    fprintf(['  mean of the last 0.5 s: speed %.3f r/min, error of the estimated speed %.3f, of the state of psm_obsv alone %.3f, ' ...
        'angle error %.2f deg, current %.1f A\n'], mean(r.n(last)), mean(r.n_hat(last) - r.n(last)), mean(r.n_adapt(last) - r.n(last)), ...
        mean(r.angle_error(last)), mean(r.i(last)));
end

function write_csv(file, r, rows, names)
    data = zeros(numel(rows), numel(names));
    for k = 1:numel(names)
        data(:, k) = r.(names{k})(rows);
    end
    f = fopen(file, 'w');
    fprintf(f, '%s\n', strjoin(names, ','));
    fprintf(f, [strjoin(repmat({'%.5g'}, 1, numel(names)), ',') '\n'], data.');
    fclose(f);
end
