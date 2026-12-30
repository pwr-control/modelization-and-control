function run_cases(cases, motor_name, tc)
%RUN_CASES  Simulates several cases in a row and writes results/<case>.csv, for check/check_drive.py and for the plots.
%
%   run_cases                          all the cases of setup_param, motor ABB M3BP IE3
%   run_cases({'rest', 'wind'})        only these
%   run_cases({'rest'}, motor_name)    another motor
%   run_cases(cases, motor_name, tc)   another step of the power stage [s]
%
%   One row every 20 ms, names of the columns in the first line of the file. For each case a summary is printed.

    if nargin < 1 || isempty(cases)
        cases = {'rest', 'identify', 'wind', 'coast', 'dip', 'slow_down'};
    end
    if nargin < 2 || isempty(motor_name)
        motor_name = 'ABB M3BP IE3';
    end
    mdl = 'inv_im_sensorless';
    here = fileparts(mfilename('fullpath'));
    folder = fullfile(here, 'results');
    if ~exist(folder, 'dir')
        mkdir(folder);
    end
    load_system(fullfile(here, [mdl '.slx']));
    Simulink.importExternalCTypes(mdl, 'Names', {'im_drive_output_t', 'im_pwm_output_t'});
    for k = 1:numel(cases)
        param = setup_param(cases{k}, motor_name);
        if nargin > 2
            param.time.tc = tc;
        end
        assignin('base', 'param', param);
        started = tic;
        out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
        r = results_of(out.log_ts, param);
        summary(r, param, toc(started));
        write_csv(fullfile(folder, [cases{k} '.csv']), r);
    end
end

function r = results_of(log_ts, param)
%RESULTS_OF  Columns of log_ts by name, with the flux and the error of its angle.
    names = param.sim.log_names;
    r.t = log_ts.Time(:);
    for k = 1:numel(names)
        r.(names{k}) = double(log_ts.Data(:, k));
    end
    kr = param.motor.Lm/param.motor.Lr;
    psi = r.psi_alpha + 1i*r.psi_beta;
    r.psi = kr*abs(psi)/param.motor.psi_bez;
    r.angle_error = 180/pi*angle(exp(1i*r.theta_hat).*conj(psi)).*(r.psi_hat > 0);
    r.i = sqrt(2/3*(r.i_u.^2 + r.i_v.^2 + r.i_w.^2));
end

function summary(r, param, elapsed)
    states = {'OFF', 'LISTEN', 'IDENT', 'FLUX', 'BRAKE', 'IMPOSED', 'CLOSED', 'PAUSE', 'FAULT'};
    change = [1; find(diff(r.state) ~= 0) + 1];
    text = arrayfun(@(k) sprintf('%s %.3f', states{r.state(k) + 1}, r.t(k)), change, 'UniformOutput', false);
    fprintf('%s, %s (%.0f s of computing for %.0f s)\n  states: %s\n', param.sim.case, param.motor.name, elapsed, ...
        r.t(end), strjoin(text.', ', '));
    fprintf(['  at the end: speed %.1f r/min, estimated %.1f, angle error of the flux %.1f deg; peak current %.1f A; ' ...
        'DC link %.0f to %.0f V; fault %d\n'], r.n(end), r.n_hat(end), r.angle_error(end), max(r.i), min(r.u_dc), ...
        max(r.u_dc), r.fault(end));
    if r.identified(end) == 1
        w = param.motor.omega_bez;
        z = param.motor.u_bez/param.motor.i_bez;
        kr = param.motor.Lm/param.motor.Lr;
        fprintf('  measured over true: rs %.3f, lsigma %.3f, rr %.3f, lm %.3f\n', ...
            r.rs(end)*z/(param.motor.Rs + param.inv.Ron), ...
            r.lsigma(end)*z/w/(param.motor.Ls - param.motor.Lm^2/param.motor.Lr), ...
            r.rr(end)*z/(kr^2*param.motor.Rr), r.lm(end)*z/w/(kr*param.motor.Lm));
    end
end

function write_csv(file, r)
    names = {'t', 'n', 'n_hat', 'n_ref', 'psi', 'psi_hat', 'angle_error', 'tau_m', 'tau_load', 'i', 'u_dc', 'state'};
    rows = 1:160:numel(r.t);
    data = zeros(numel(rows), numel(names));
    for k = 1:numel(names)
        data(:, k) = r.(names{k})(rows);
    end
    f = fopen(file, 'w');
    fprintf(f, '%s\n', strjoin(names, ','));
    fprintf(f, ['%.3f' repmat(',%.5g', 1, numel(names) - 1) '\n'], data.');
    fclose(f);
end
