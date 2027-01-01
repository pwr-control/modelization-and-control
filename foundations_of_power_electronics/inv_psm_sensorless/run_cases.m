function run_cases(versions, cases, modules, start, tc)
%RUN_CASES  Simulates several cases in a row and writes results/version_<version>_<case>.csv, for check/check_drive.py.
%
%   run_cases                                          all the cases of setup_param, the two versions of the machine
%   run_cases(1)                                       all the cases of this version
%   run_cases([1 2], {'rest', 'wind'})                 only these
%   run_cases([1 2], {'rest', 'stop'}, 'sic')          SiC MOSFET: version_<version>_sic_<case>.csv
%   run_cases(1, {'rest', 'stop'}, 'igbt', 'imposed')  start with the imposed current: version_1_imposed_<case>.csv
%   run_cases(versions, cases, modules, start, tc)     another step of the power stage [s]
%
%   One row every 20 ms, names of the columns in the first line of the file. For each case a summary is printed.

    if nargin < 1 || isempty(versions)
        versions = [1 2];
    end
    if nargin < 2 || isempty(cases)
        cases = {'rest', 'wind', 'coast', 'dip', 'slow_down', 'stop'};
    end
    if nargin < 3 || isempty(modules)
        modules = 'igbt';
    end
    if nargin < 4 || isempty(start)
        start = 'injection';
    end
    kind = '';
    if ~strcmp(modules, 'igbt')
        kind = ['_' modules];
    end
    if ~strcmp(start, 'injection')
        kind = [kind '_' start];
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
            param = setup_param(cases{k}, version, modules, start);
            if nargin > 4
                param.time.tc = tc;
            end
            assignin('base', 'param', param);
            started = tic;
            out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
            r = results_of(out.log_ts, param);
            summary(r, param, toc(started));
            write_csv(fullfile(folder, sprintf('version_%d%s_%s.csv', version, kind, cases{k})), r, param);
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
    fprintf('%s, %s, %s, %s (%.0f s of computing for %.0f s)\n  states: %s\n', param.sim.case, param.motor.name, param.sim.modules, ...
        param.sim.start, elapsed, r.t(end), strjoin(text.', ', '));
    fprintf(['  at the end: speed %.2f r/min, estimated %.2f, angle error %.1f deg; peak current %.1f A; ' ...
        'DC link %.0f to %.0f V; fault %d\n'], r.n(end), r.n_hat(end), r.angle_error(end), max(r.i), min(r.u_dc), ...
        max(r.u_dc), r.fault(end));
end

function write_csv(file, r, param)
    names = {'t', 'n', 'n_hat', 'n_ref', 'angle_error', 'tau_m', 'tau_load', 'i', 'i_d', 'i_q', 'psi_hat', 'u_dc', 'state'};
    rows = 1:round(0.02/param.time.ts):numel(r.t);
    data = zeros(numel(rows), numel(names));
    for k = 1:numel(names)
        data(:, k) = r.(names{k})(rows);
    end
    f = fopen(file, 'w');
    fprintf(f, '%s\n', strjoin(names, ','));
    fprintf(f, ['%.3f' repmat(',%.5g', 1, numel(names) - 1) '\n'], data.');
    fclose(f);
end
