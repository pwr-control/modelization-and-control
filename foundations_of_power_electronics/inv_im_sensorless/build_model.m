function build_model
%BUILD_MODEL  Writes inv_im_sensorless.slx: mains and DC link, inverter, motor and fan, control, PWM, scopes.
%
%   The model is in the repository: this function is only needed to change its structure by script. The library must be on the
%   path. Power stage: blocks bridges_ssc, im_uvw_2 and propeller of the library, linked. Control and PWM: C Caller blocks on
%   the files in ccode.

    mdl = 'inv_im_sensorless';
    here = fileparts(mfilename('fullpath'));
    cd(here);
    assignin('base', 'param', setup_param);
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    new_system(mdl);
    model_settings(mdl);
    save_system(mdl, fullfile(here, [mdl '.slx']));     % the folder of the C code is relative to that of the model
    Simulink.importExternalCTypes(mdl, 'Names', {'im_drive_output_t', 'im_pwm_output_t'});

    grid = subsystem(mdl, 'grid_and_dclink', [60 80 200 200]);
    grid_and_dclink(grid);
    inverter = subsystem(mdl, 'inverter', [320 80 440 200]);
    fill_inverter(inverter);
    motor = subsystem(mdl, 'motor_and_fan', [560 80 700 200]);
    motor_and_fan(motor);
    control = subsystem(mdl, 'control', [200 300 340 400]);
    fill_control(control);
    pwm = subsystem(mdl, 'pwm', [440 310 540 350]);
    fill_pwm(pwm);
    scopes = subsystem(mdl, 'scopes_and_log', [820 80 960 300]);
    scopes_and_log(scopes);

    tie(grid, 'udc(+)', inverter, 'udc(+)');
    tie(grid, 'udc(-)', inverter, 'udc(-)');
    for x = 'uvw'
        tie(inverter, x, motor, x);
    end
    % signals: tags for the measurements, lines for the control
    tag_from_output(mdl, grid, 1, 'u_dc', [235 175 285 195]);
    for k = 1:4                                         % i_uvw, n, torques, psi_r
        add_line(mdl, port(motor, 'Outport', k), port(scopes, 'Inport', k), 'autorouting', 'smart');
    end
    tag_from_output(mdl, motor, 1, 'i_uvw', [740 40 790 60]);
    tag_to_input(mdl, control, 1, 'i_uvw', [80 315 130 335]);
    tag_to_input(mdl, control, 2, 'u_dc', [80 365 130 385]);
    add_line(mdl, port(control, 'Outport', 1), port(pwm, 'Inport', 1), 'autorouting', 'smart');
    tag_from_output(mdl, pwm, 1, 'gates', [580 320 630 340]);
    tag_to_input(mdl, inverter, 1, 'gates', [235 85 285 105]);
    tag_from_output(mdl, control, 2, 'drive', [440 370 490 390]);
    tag_to_input(mdl, scopes, 5, 'u_dc', [740 225 790 245]);
    tag_to_input(mdl, scopes, 6, 'drive', [740 262 790 282]);
    label(mdl, [60 20], sprintf(['inv_im_sensorless: sensorless drive of a fan with a standard induction motor, 22 kW, 4 poles.\n' ...
        'Run init_model.m first; after the simulation plotting_results.m.']));

    save_system(mdl);
    n = numel(find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Virtual', 'off'));
    fprintf('build_model: %s.slx written, %d nonvirtual blocks\n', mdl, n);
end

function model_settings(mdl)
    code = {'im_drive_simulink.c', 'im_drive.c', 'im_ident.c', 'im_listen.c', 'im_motor.c', 'im_obsv.c', 'im_pwm_simulink.c'};
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'param.time.tc', ...
        'StopTime', 'param.sim.t_end', 'EnableMultiTasking', 'off', 'SimscapeLogType', 'none', ...
        'ReturnWorkspaceOutputs', 'off', 'SaveTime', 'off', 'SaveOutput', 'off', 'SignalLogging', 'off', ...
        'SimTargetLang', 'C', ...
        'SimCustomHeaderCode', sprintf('#include "im_drive_simulink.h"\n#include "im_pwm_simulink.h"'), ...
        'SimUserIncludeDirs', sprintf('ccode\ninclude'), ...
        'SimUserSources', strjoin([strcat('ccode/', code), {'bemf_obsv.c'}], newline));
end

% ======================================================================================================= subsystems
function grid_and_dclink(sys)
%GRID_AND_DCLINK  Diode rectifier as a voltage source (largest line voltage) with a diode, inductance and resistance.
    sine = put('built-in/Sin', sys, 'line voltages', [30 40 60 70], 'Amplitude', 'sqrt(2)*param.grid.u_nom', ...
        'Frequency', '2*pi*param.grid.f', 'Phase', '[0 -2*pi/3 2*pi/3]', 'SampleTime', 'param.time.tc');
    rect = put('built-in/Abs', sys, 'Abs', [90 40 120 70]);
    top = put('built-in/MinMax', sys, 'largest', [150 40 180 70], 'Function', 'max', 'Inputs', '1');
    off = put('built-in/Step', sys, 'mains fails', [30 110 60 140], 'Time', 'param.grid.dip_from', 'Before', '1', ...
        'After', '0', 'SampleTime', 'param.time.tc');
    back = put('built-in/Step', sys, 'mains back', [30 170 60 200], 'Time', 'param.grid.dip_to', 'Before', '0', ...
        'After', '1', 'SampleTime', 'param.time.tc');
    on = put('built-in/Sum', sys, 'mains on', [105 130 125 150], 'IconShape', 'round', 'Inputs', '++');
    mul = put('built-in/Product', sys, 'rectified voltage', [210 47 240 78]);
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'to PS', [270 55 290 71], 'Unit', 'V');
    join(sys, {sine, rect, top, mul, conv});
    add_line(sys, port(off, 'Outport', 1), port(on, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(back, 'Outport', 1), port(on, 'Inport', 2), 'autorouting', 'smart');
    add_line(sys, port(on, 'Outport', 1), port(mul, 'Inport', 2), 'autorouting', 'smart');

    source = put(library_block('fl_lib', 'Controlled Voltage Source'), sys, 'rectifier', [320 140 360 180], ...
        'Orientation', 'down');
    r = put(library_block('fl_lib', 'Resistor'), sys, 'R mains', [380 100 420 120], 'R', 'param.grid.R');
    l = put(library_block('fl_lib', 'Inductor'), sys, 'L mains', [450 100 490 120], 'l', 'param.grid.L');
    d = put(library_block('fl_lib', 'Diode'), sys, 'diodes', [520 100 560 120]);
    c = put(library_block('fl_lib', 'Capacitor'), sys, 'C dclink', [600 140 640 180], 'Orientation', 'down', ...
        'c', 'param.dclink.C');
    start_at(c, 'vc', 'param.dclink.u_0');
    v = put(library_block('fl_lib', 'Voltage Sensor'), sys, 'voltage of the dclink', [680 140 720 180], ...
        'Orientation', 'down');
    ground = put(library_block('fl_lib', 'Electrical Reference'), sys, 'reference', [330 240 350 260]);
    solver = put(library_block('nesl_utility', 'Solver Configuration'), sys, 'solver', [400 235 440 265], ...
        'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_BACKWARD_EULER_ADVANCER', 'LocalSolverSampleTime', ...
        'param.time.tc', 'DoFixedCost', 'on', 'MaxNonlinIter', '3');
    plus = connection(sys, 'udc(+)', [800 100 830 114], 'Right');
    minus = connection(sys, 'udc(-)', [800 210 830 224], 'Right');
    meas = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, 'to Simulink', [760 152 780 168], 'Unit', 'V');
    out = put('built-in/Outport', sys, 'u_dc', [820 153 850 167]);

    tie(conv, '', source, {'vT', 'S', 'v'});
    tie(source, 'p', r, 'p');
    tie(r, 'n', l, 'p');
    tie(l, 'n', d, 'p');
    tie(d, 'n', c, 'p');
    tie(c, 'p', v, 'p');
    tie(v, 'p', plus, 'port');
    tie(source, 'n', ground, {'V', 'n', 'p'});
    tie(source, 'n', solver, 'port');
    tie(source, 'n', c, 'n');
    tie(c, 'n', v, 'n');
    tie(v, 'n', minus, 'port');
    tie(v, 'V', meas, '');
    add_line(sys, port(meas, 'Outport', 1), port(out, 'Inport', 1));
end

function fill_inverter(sys)
    in = put('built-in/Inport', sys, 'gates', [40 43 70 57]);
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'to PS', [110 42 130 58]);
    bridge = put(library_block('bridges_ssc_lib', 'Three-Phase Bridge Two-Level Ideal Switch'), sys, 'bridge', ...
        [200 40 300 160], 'Ron', 'param.inv.Ron', 'Vf', 'param.inv.Vf', 'Rd', 'param.inv.Rd', 'Vth', '0.5');
    add_line(sys, port(in, 'Outport', 1), port(conv, 'Inport', 1));
    tie(conv, '', bridge, 'G');
    tie(connection(sys, 'udc(+)', [40 93 70 107], 'Left'), 'port', bridge, 'dcp');
    tie(connection(sys, 'udc(-)', [40 143 70 157], 'Left'), 'port', bridge, 'dcm');
    for k = 1:3
        x = 'uvw';
        tie(bridge, x(k), connection(sys, x(k), [380, 13 + 50*k, 410, 27 + 50*k], 'Right'), 'port');
    end
end

function motor_and_fan(sys)
    motor = put(library_block('im_uvw_2_lib', 'im in three phase representation'), sys, 'motor', [200 60 340 780], ...
        'Lm', 'param.motor.Lm', 'Rs', 'param.motor.Rs', 'Lr', 'param.motor.Lr', 'Ls', 'param.motor.Ls', ...
        'Rr', 'param.motor.Rr', 'Jm', 'param.motor.J', 'bm', '0', 'pp', 'param.motor.pp');
    start_at(motor, 'omega_m', 'param.motor.omega_0');
    fan = put(library_block('propeller_lib', 'propeller'), sys, 'fan', [440 20 540 120], 'P_nom', 'param.fan.P_nom', ...
        'n_nom', 'param.fan.n_nom', 'J', 'param.fan.J', 'tau_brk', 'param.fan.tau_brk', 'tau_c', 'param.fan.tau_c', ...
        'n_wind', 'param.fan.n_wind');
    start_at(fan, 'omega_m', 'param.fan.omega_0');
    for k = 1:3
        x = 'uvw';
        tie(connection(sys, x(k), [60, 60*k + 13, 90, 60*k + 27], 'Left'), 'port', motor, ['u' x(k) '_p']);
    end
    tie(motor, 'uu_n', motor, 'uv_n');                      % star, not connected
    tie(motor, 'uv_n', motor, 'uw_n');
    tie(motor, 'S', fan, 'S');
    measure(sys, {motor, 'isu_out', 'A'; motor, 'isv_out', 'A'; motor, 'isw_out', 'A'}, 'i_uvw', 180);
    measure(sys, {fan, 'omega_m_out', 'rpm'}, 'n', 330);
    measure(sys, {motor, 'tau_m_out', 'N*m'; fan, 'tau_load_out', 'N*m'}, 'torques', 420);
    measure(sys, {motor, 'psi_r_alpha_out', 'V*s'; motor, 'psi_r_beta_out', 'V*s'}, 'psi_r', 540);
end

function fill_control(sys)
%FILL_CONTROL  Sensors, reference, C function of the control, duty cycles one sample later.
    ts = 'param.time.ts';
    in = put('built-in/Inport', sys, 'i_uvw', [30 83 60 97]);
    hold = put('built-in/ZeroOrderHold', sys, 'sample currents', [90 75 120 105], 'SampleTime', ts);
    gain = put('built-in/Gain', sys, 'gain errors', [150 75 180 105], 'Gain', 'param.meas.i_gain');
    noise = put('built-in/RandomNumber', sys, 'noise and offsets', [150 25 180 55], 'Mean', 'param.meas.i_offset', ...
        'Variance', 'param.meas.i_noise^2*[1 1 1]', 'Seed', '[1 2 3]', 'SampleTime', ts);
    add = put('built-in/Sum', sys, 'sensors', [215 80 235 100], 'IconShape', 'round', 'Inputs', '++');
    quant = put('built-in/Quantizer', sys, 'converter', [265 75 295 105], 'QuantizationInterval', 'param.meas.i_lsb');
    type = put('built-in/DataTypeConversion', sys, 'single', [325 78 365 102], 'OutDataTypeStr', 'single');
    split = put('built-in/Demux', sys, 'phases', [395 65 400 115], 'Outputs', '3');
    join(sys, {in, hold, gain});
    add_line(sys, port(noise, 'Outport', 1), port(add, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(gain, 'Outport', 1), port(add, 'Inport', 2), 'autorouting', 'smart');
    join(sys, {add, quant, type, split});
    udc = put('built-in/Inport', sys, 'u_dc', [30 143 60 157]);
    hold2 = put('built-in/ZeroOrderHold', sys, 'sample voltage', [90 135 120 165], 'SampleTime', ts);
    type2 = put('built-in/DataTypeConversion', sys, 'single1', [325 138 365 162], 'OutDataTypeStr', 'single');
    join(sys, {udc, hold2, type2});

    zero = constant(sys, 'zero', 'uint8(0)', 'uint8', 200);
    reset = put('built-in/UnitDelay', sys, 'first sample', [150 200 180 230], 'InitialCondition', 'uint8(1)', ...
        'SampleTime', ts);
    join(sys, {zero, reset});
    run = constant(sys, 'run', '1', 'uint8', 250);
    identify = constant(sys, 'identify', 'param.ctrl.identify', 'uint8', 300);
    ref = put('built-in/Step', sys, 'reference of the speed', [40 350 90 380], 'Time', 'param.ctrl.t_ref2', ...
        'Before', 'param.ctrl.n_ref', 'After', 'param.ctrl.n_ref2', 'SampleTime', ts);
    type3 = put('built-in/DataTypeConversion', sys, 'single2', [325 353 365 377], 'OutDataTypeStr', 'single');
    join(sys, {ref, type3});
    plate = constant(sys, 'nameplate', 'param.motor.plate', 'single', 400);
    inverter = constant(sys, 'data of the inverter', 'param.inv.data', 'single', 450);
    settings = constant(sys, 'settings', 'param.ctrl.settings_data', 'single', 500);

    drive = c_function(sys, 'im_drive', 'im_drive_process_simulink', [520 60 740 540], ts);
    from = {reset, 1; run, 1; identify, 1; type3, 1; split, 1; split, 2; split, 3; type2, 1; plate, 1; inverter, 1; settings, 1};
    for k = 1:size(from, 1)
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(drive, 'Inport', k), 'autorouting', 'smart');
    end
    pick = put('built-in/BusSelector', sys, 'duty cycles', [800 60 805 140], 'OutputSignals', 'duty_u,duty_v,duty_w,pwm_on');
    add_line(sys, port(drive, 'Outport', 1), port(pick, 'Inport', 1), 'autorouting', 'smart');
    pack = put('built-in/Mux', sys, 'mux', [840 60 845 140], 'Inputs', '4');
    for k = 1:4
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    later = put('built-in/UnitDelay', sys, 'applied from the next sample', [880 85 910 115], 'InitialCondition', ...
        'single([0.5 0.5 0.5 0])', 'SampleTime', ts);
    out = put('built-in/Outport', sys, 'duty', [950 93 980 107]);
    join(sys, {pack, later, out});
    bus = put('built-in/Outport', sys, 'drive', [950 293 980 307]);
    add_line(sys, port(drive, 'Outport', 1), port(bus, 'Inport', 1), 'autorouting', 'smart');
end

function fill_pwm(sys)
    tc = 'param.time.tc';
    in = put('built-in/Inport', sys, 'duty', [30 113 60 127]);
    split = put('built-in/Demux', sys, 'demux', [100 80 105 160], 'Outputs', '4');
    join(sys, {in, split});
    zero = constant(sys, 'zero', 'uint8(0)', 'uint8', 20);
    reset = put('built-in/UnitDelay', sys, 'first step', [150 20 180 50], 'InitialCondition', 'uint8(1)', 'SampleTime', tc);
    join(sys, {zero, reset});
    half = constant(sys, 'steps in half a period', 'param.time.ts/param.time.tc', 'single', 200);
    dead = constant(sys, 'steps of the dead time', 'param.time.dead_time/param.time.tc', 'single', 250);
    timer = c_function(sys, 'im_pwm', 'im_pwm_process_simulink', [260 20 420 280], tc);
    from = {reset, 1; split, 1; split, 2; split, 3; split, 4; half, 1; dead, 1};
    for k = 1:size(from, 1)
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(timer, 'Inport', k), 'autorouting', 'smart');
    end
    pick = put('built-in/BusSelector', sys, 'gates of the bridge', [470 80 475 220], 'OutputSignals', 'q1,q2,q3,q4,q5,q6');
    add_line(sys, port(timer, 'Outport', 1), port(pick, 'Inport', 1), 'autorouting', 'smart');
    pack = put('built-in/Mux', sys, 'mux', [520 80 525 220], 'Inputs', '6');
    for k = 1:6
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    type = put('built-in/DataTypeConversion', sys, 'double', [560 138 600 162], 'OutDataTypeStr', 'double');
    column = put('built-in/Reshape', sys, 'column', [630 135 660 165], 'OutputDimensionality', 'Column vector (2-D)');
    out = put('built-in/Outport', sys, 'gates', [700 143 730 157]);
    join(sys, {pack, type, column, out});
end

function scopes_and_log(sys)
    names = {'i_uvw', 'n', 'torques', 'psi_r', 'u_dc', 'drive'};
    p = evalin('base', 'param');
    held = cell(1, 5);
    for k = 1:6
        in = put('built-in/Inport', sys, names{k}, [30, 60*k + 3, 60, 60*k + 17]);
        if k < 6
            held{k} = put('built-in/ZeroOrderHold', sys, ['sample ' names{k}], [100, 60*k - 5, 130, 60*k + 25], ...
                'SampleTime', 'param.time.ts');
            join(sys, {in, held{k}});
        end
    end
    n = numel(p.sim.log_drive);
    pick = put('built-in/BusSelector', sys, 'signals of the control', [100 420 105 420 + 25*n], 'OutputSignals', ...
        strjoin(p.sim.log_drive, ','));
    add_line(sys, port(in, 'Outport', 1), port(pick, 'Inport', 1), 'autorouting', 'smart');
    pack = put('built-in/Mux', sys, 'mux', [200 420 205 420 + 25*n], 'Inputs', num2str(n));
    for k = 1:n
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    type = put('built-in/DataTypeConversion', sys, 'double', [240 608 280 632], 'OutDataTypeStr', 'double');
    join(sys, {pack, type});
    all = put('built-in/Mux', sys, 'all', [400 60 405 640], 'Inputs', '6');
    order = [2 3 4 1 5];                                    % n, torques, psi_r, i_uvw, u_dc: as in param.sim.log_names
    for k = 1:5
        add_line(sys, port(held{order(k)}, 'Outport', 1), port(all, 'Inport', k), 'autorouting', 'smart');
    end
    add_line(sys, port(type, 'Outport', 1), port(all, 'Inport', 6), 'autorouting', 'smart');
    log = put('built-in/ToWorkspace', sys, 'log_ts', [460 335 530 365], 'VariableName', 'log_ts', 'SaveFormat', ...
        'Timeseries', 'MaxDataPoints', 'inf', 'SampleTime', 'param.time.ts');
    join(sys, {all, log});

    at = @(name) find(strcmp(p.sim.log_drive, name));
    scope(sys, 'speed [rpm]: real, estimated, reference', [600 40 630 90], ...
        {held{2}, 1; pick, at('n_hat'); pick, at('n_ref')});
    scope(sys, 'currents [A]', [600 130 630 180], {held{1}, 1});
    scope(sys, 'torques [Nm]: motor, fan', [600 220 630 270], {held{3}, 1});
    scope(sys, 'state', [600 310 630 360], {pick, at('state')});
    scope(sys, 'flux [pu]: estimated, reference', [600 400 630 450], {pick, at('psi_hat'); pick, at('psi_ref')});
    scope(sys, 'dclink [V]', [600 490 630 540], {held{5}, 1});
end

% ========================================================================================================== helpers
function blk = put(source, sys, name, position, varargin)
    blk = [sys '/' name];
    add_block(source, blk, 'Position', position, varargin{:});
end

function sys = subsystem(parent, name, position)
    sys = put('built-in/SubSystem', parent, name, position);
end

function blk = constant(sys, name, value, type, y)
    blk = put('built-in/Constant', sys, name, [40 y 90 y + 30], 'Value', value, 'OutDataTypeStr', type, 'VectorParams1D', 'on');
end

function blk = connection(sys, name, position, side)
    blk = put(library_block('nesl_utility', 'Connection Port'), sys, name, position, 'Side', side);
end

function blk = c_function(sys, name, fcn, position, ts)
    blk = put('built-in/CCaller', sys, name, position);
    set_param(blk, 'FunctionName', fcn);
    set_param(blk, 'SampleTime', ts);
end

function scope(sys, name, position, from)
%SCOPE  One axis with the signals of from: block, number of the output.
    n = size(from, 1);
    blk = put('built-in/Scope', sys, name, position);
    if n == 1
        add_line(sys, port(from{1, 1}, 'Outport', from{1, 2}), port(blk, 'Inport', 1), 'autorouting', 'smart');
        return
    end
    pack = put('built-in/Mux', sys, [name ' mux'], [position(1) - 60, position(2), position(1) - 55, position(4)], ...
        'Inputs', num2str(n), 'ShowName', 'off');
    for k = 1:n
        type = put('built-in/DataTypeConversion', sys, sprintf('%s %d', name, k), [position(1) - 110, position(2) + 20*k - 18, ...
            position(1) - 80, position(2) + 20*k - 6], 'OutDataTypeStr', 'double', 'ShowName', 'off');
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(type, 'Inport', 1), 'autorouting', 'smart');
        add_line(sys, port(type, 'Outport', 1), port(pack, 'Inport', k), 'autorouting', 'smart');
    end
    join(sys, {pack, blk});
end

function measure(sys, from, name, y)
%MEASURE  Physical signals (block, port, unit) to one output of the subsystem.
    n = size(from, 1);
    out = put('built-in/Outport', sys, name, [700, y + 3, 730, y + 17]);
    if n > 1
        pack = put('built-in/Mux', sys, [name ' mux'], [650, y - 10, 655, y + 30], 'Inputs', num2str(n), 'ShowName', 'off');
        join(sys, {pack, out});
    end
    for k = 1:n
        conv = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, sprintf('%s to Simulink %d', name, k), ...
            [600, y + 25*k - 33, 620, y + 25*k - 17], 'Unit', from{k, 3}, 'ShowName', 'off');
        tie(from{k, 1}, from{k, 2}, conv, '');
        if n > 1
            add_line(sys, port(conv, 'Outport', 1), port(pack, 'Inport', k), 'autorouting', 'smart');
        else
            add_line(sys, port(conv, 'Outport', 1), port(out, 'Inport', 1), 'autorouting', 'smart');
        end
    end
end

function join(sys, blocks)
%JOIN  First output of each block to the first input of the next one.
    for k = 2:numel(blocks)
        add_line(sys, port(blocks{k - 1}, 'Outport', 1), port(blocks{k}, 'Inport', 1), 'autorouting', 'smart');
    end
end

function h = port(blk, kind, k)
    h = get_param(blk, 'PortHandles');
    h = h.(kind)(k);
end

function tag_from_output(mdl, blk, k, tag, position)
    to = put('built-in/Goto', mdl, ['to ' tag], position, 'GotoTag', tag, 'ShowName', 'off');
    add_line(mdl, port(blk, 'Outport', k), port(to, 'Inport', 1), 'autorouting', 'smart');
end

function tag_to_input(mdl, blk, k, tag, position)
    from = put('built-in/From', mdl, sprintf('%s of %s', tag, get_param(blk, 'Name')), position, 'GotoTag', tag, ...
        'ShowName', 'off');
    add_line(mdl, port(from, 'Outport', 1), port(blk, 'Inport', k), 'autorouting', 'smart');
end

function label(mdl, position, text)
    a = Simulink.Annotation(mdl, text);
    a.Position = [position, position(1) + 600, position(2) + 30];
end

function start_at(blk, variable, value)
%START_AT  Initial target of a variable, with priority High.
    set_param(blk, [variable '_specify'], 'on', variable, value, [variable '_priority'], 'High');
end

function tie(a, port_a, b, port_b)
%TIE  Physical connection between two ports given by name. '': the only one of the block. Several names: the first that exists.
    simscape.addConnection(a, physical(a, port_a), b, physical(b, port_b), 'autorouting', 'smart');
end

function name = physical(blk, wanted)
    try
        p = simscape.connectionPortProperties(blk);
        have = arrayfun(@(x) char(x.Name), p, 'UniformOutput', false);
    catch                                               % Connection Port: its port is called port
        have = cellstr(wanted);
    end
    if isempty(wanted)
        assert(isscalar(have), 'build_model: %s has the ports %s', blk, strjoin(have, ', '));
        name = have{1};
        return
    end
    wanted = cellstr(wanted);
    k = find(ismember(wanted, have), 1);
    assert(~isempty(k), 'build_model: %s has the ports %s, not %s', blk, strjoin(have, ', '), strjoin(wanted, ', '));
    name = wanted{k};
end

function src = library_block(lib, name)
%LIBRARY_BLOCK  Path of the block of lib with this name (some names have line breaks).
    persistent found
    if isempty(found)
        found = containers.Map;
    end
    key = [lib '/' name];
    if ~isKey(found, key)
        load_system(lib);
        b = find_system(lib, 'LookUnderMasks', 'all', 'Type', 'Block');
        n = regexprep(get_param(b, 'Name'), '\s+', ' ');
        k = find(strcmp(n, name));
        assert(isscalar(k), 'build_model: %d blocks %s in %s', numel(k), name, lib);
        found(key) = b{k};
    end
    src = found(key);
end
