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
    pwm = subsystem(mdl, 'pwm', [440 305 540 345]);
    fill_pwm(pwm);
    scopes = subsystem(mdl, 'scopes_and_log', [820 80 960 260]);
    scopes_and_log(scopes);
    set_param(scopes, 'Position', [820 80 960 260]);    % it had grown with its ports
    set_param(mdl, 'SimscapeLogType', 'none');          % this setting exists only when the model has Simscape blocks

    tie(grid, 'udc(+)', inverter, 'udc(+)');
    tie(grid, 'udc(-)', inverter, 'udc(-)');
    for x = 'uvw'
        tie(inverter, x, motor, x);
    end
    % signals: tags for the measurements, lines for the control
    tag_from_output(mdl, grid, 1, 'u_dc', [240 30 290 50]);
    for k = 1:4                                         % i_uvw, n, torques, psi_r
        add_line(mdl, port(motor, 'Outport', k), port(scopes, 'Inport', k), 'autorouting', 'smart');
    end
    to = put('built-in/Goto', mdl, 'to i_uvw', [740 30 790 50], 'GotoTag', 'i_uvw', 'ShowName', 'off');
    p = where(motor, 'Outport', 1);
    add_line(mdl, [p(1) + 15, p(2); p(1) + 15, 40; where(to, 'Inport', 1)]);
    tag_to_input(mdl, control, 1, 'i_uvw', [80 315 130 335]);
    tag_to_input(mdl, control, 2, 'u_dc', [80 365 130 385]);
    add_line(mdl, port(control, 'Outport', 1), port(pwm, 'Inport', 1), 'autorouting', 'smart');
    tag_from_output(mdl, pwm, 1, 'gates', [580 315 630 335]);
    tag_to_input(mdl, inverter, 1, 'gates', [240 90 290 110]);
    tag_from_output(mdl, control, 2, 'drive', [440 365 490 385]);
    tag_to_input(mdl, scopes, 5, 'u_dc', [740 205 790 225]);
    tag_to_input(mdl, scopes, 6, 'drive', [740 235 790 255]);
    label(mdl, [60 -30], sprintf(['inv_im_sensorless: sensorless drive of a fan with a standard induction motor, 22 kW, 4 poles.\n' ...
        'Run init_model.m first; after the simulation plotting_results.m.']));

    save_system(mdl);
    n = numel(find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Virtual', 'off'));
    fprintf('build_model: %s.slx written, %d nonvirtual blocks\n', mdl, n);
end

function model_settings(mdl)
    code = {'im_drive_simulink.c', 'im_drive.c', 'im_ident.c', 'im_listen.c', 'im_motor.c', 'im_obsv.c', 'im_pwm_simulink.c'};
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'param.time.tc', ...
        'StopTime', 'param.sim.t_end', 'EnableMultiTasking', 'off', ...
        'ReturnWorkspaceOutputs', 'off', 'SaveTime', 'off', 'SaveOutput', 'off', 'SignalLogging', 'off', ...
        'SimTargetLang', 'C', ...
        'Creator', 'pwr-control', 'ModifiedByFormat', 'pwr-control', ...           % not the name of the user of the computer
        'SimCustomHeaderCode', sprintf(['#include "bemf_obsv.h"\n' ...      % of the library: its folder is found on the path
        '#include "im_drive_simulink.h"\n#include "im_pwm_simulink.h"']), ...
        'SimUserIncludeDirs', 'ccode', ...
        'SimUserSources', strjoin([strcat('ccode/', code), {'bemf_obsv.c'}], newline));
end

% ======================================================================================================= subsystems
function grid_and_dclink(sys)
%GRID_AND_DCLINK  Diode rectifier as a voltage source (largest line voltage) with a diode, inductance and resistance.
    sine = put('built-in/Sin', sys, 'line voltages', row(30, 205, 30, 30), 'Amplitude', 'sqrt(2)*param.grid.u_nom', ...
        'Frequency', '2*pi*param.grid.f', 'Phase', '[0 -2*pi/3 2*pi/3]', 'SampleTime', 'param.time.tc');
    rect = put('built-in/Abs', sys, 'Abs', row(90, 205, 30, 30));
    top = put('built-in/MinMax', sys, 'largest', row(150, 205, 30, 30), 'Function', 'max', 'Inputs', '1');
    off = put('built-in/Step', sys, 'mains fails', row(30, 90, 30, 30), 'Time', 'param.grid.dip_from', 'Before', '1', ...
        'After', '0', 'SampleTime', 'param.time.tc');
    back = put('built-in/Step', sys, 'mains back', row(30, 140, 30, 30), 'Time', 'param.grid.dip_to', 'Before', '0', ...
        'After', '1', 'SampleTime', 'param.time.tc');
    on = put('built-in/Sum', sys, 'mains on', row(105, 90, 20, 20), 'IconShape', 'round', 'Inputs', '|++', ...
        'NamePlacement', 'alternate');
    mul = put('built-in/Product', sys, 'rectified voltage', [240 182 270 213]);
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'to PS', row(330, 200, 20, 16), 'Unit', 'V');
    join(sys, {off, on});
    add_line(sys, port(back, 'Outport', 1), port(on, 'Inport', 2), 'autorouting', 'smart');
    add_line(sys, [where(on, 'Outport', 1); 210 90; 210 190; where(mul, 'Inport', 1)]);
    join(sys, {sine, rect, top});
    add_line(sys, port(top, 'Outport', 1), port(mul, 'Inport', 2), 'autorouting', 'smart');
    join(sys, {mul, conv});

    % a line given by points is connected to the port, or to the line, where it starts and ends
    plus = 90;                                          % height of the two wires of the DC link
    minus = 250;
    source = put(library_block('fl_lib', 'Controlled Voltage Source'), sys, 'rectifier', [390 130 430 170], ...
        'Orientation', 'down');
    r = put(library_block('fl_lib', 'Resistor'), sys, 'R mains', row(470, plus, 40, 20), 'R', 'param.grid.R');
    l = put(library_block('fl_lib', 'Inductor'), sys, 'L mains', row(550, plus, 40, 20), 'l', 'param.grid.L');
    d = put(library_block('fl_lib', 'Diode'), sys, 'diodes', row(630, plus, 40, 20), 'Vf', 'param.grid.Vf', ...
        'Ron', '1e-3');                                 % the default of the block, 0.3 Ohm, is too much here
    c = put(library_block('fl_lib', 'Capacitor'), sys, 'C dclink', [730 140 770 180], 'Orientation', 'down', ...
        'c', 'param.dclink.C');
    start_at(c, 'vc', 'param.dclink.u_0');
    v = put(library_block('fl_lib', 'Voltage Sensor'), sys, 'voltage of the dclink', [840 140 880 180], ...
        'BlockRotation', 90, 'BlockMirror', 'off');     % plus above, minus and output below, the output on the right
    ground = put(library_block('fl_lib', 'Electrical Reference'), sys, 'reference', [410 275 430 295]);
    % Partitioning: three times as fast as Backward Euler with the same step, and the same signals
    solver = put(library_block('nesl_utility', 'Solver Configuration'), sys, 'solver', row(290, minus, 40, 30), ...
        'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_PARTITIONING_ADVANCER', 'LocalSolverSampleTime', 'param.time.tc');
    meas = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, 'to Simulink', row(910, 215, 20, 16), 'Unit', 'V');
    out = put('built-in/Outport', sys, 'u_dc', row(970, 215, 30, 14));

    tie(r, 'n', l, 'p');
    tie(l, 'n', d, 'p');
    tie(d, 'n', connection(sys, 'udc(+)', row(970, plus, 30, 14), 'Right'), 'port');
    tie(solver, 'port', connection(sys, 'udc(-)', row(970, minus, 30, 14), 'Right'), 'port');
    add_line(sys, [where(source, 'p'); 410 plus; where(r, 'p')]);
    add_line(sys, [where(conv); 400 200; where(source, 'vT')]);
    up_or_down(c, 'p', plus);
    up_or_down(v, 'p', plus);
    up_or_down(source, 'n', minus);
    up_or_down(ground, 'V', minus);
    up_or_down(c, 'n', minus);
    up_or_down(v, 'n', minus);
    add_line(sys, [where(v, 'V'); 870 215; where(meas)]);
    join(sys, {meas, out});
end

function fill_inverter(sys)
    bridge = put(library_block('bridges_ssc_lib', 'Three-Phase Bridge Two-Level Ideal Switch'), sys, 'bridge', ...
        [200 40 500 240], 'Ron', 'param.inv.Ron', 'Vf', 'param.inv.Vf', 'Rd', 'param.inv.Rd', 'Vth', '0.5');
    y = height(bridge, 'G');
    in = put('built-in/Inport', sys, 'gates', row(40, y, 30, 14));
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'to PS', row(110, y, 20, 16));
    join(sys, {in, conv});
    tie(conv, '', bridge, 'G');
    tie(connection(sys, 'udc(+)', row(40, height(bridge, 'dcp'), 30, 14), 'Left'), 'port', bridge, 'dcp');
    tie(connection(sys, 'udc(-)', row(40, height(bridge, 'dcm'), 30, 14), 'Left'), 'port', bridge, 'dcm');
    for x = 'uvw'
        tie(bridge, x, connection(sys, x, row(570, height(bridge, x), 30, 14), 'Right'), 'port');
    end
end

function motor_and_fan(sys)
    motor = put(library_block('im_uvw_2_lib', 'im in three phase representation'), sys, 'motor', [200 190 360 1030], ...
        'Lm', 'param.motor.Lm', 'Rs', 'param.motor.Rs', 'Lr', 'param.motor.Lr', 'Ls', 'param.motor.Ls', ...
        'Rr', 'param.motor.Rr', 'Jm', 'param.motor.J', 'bm', '0', 'pp', 'param.motor.pp');
    start_at(motor, 'omega_m', 'param.motor.omega_0');
    fan = put(library_block('propeller_lib', 'propeller'), sys, 'fan', [500 15 640 165], 'P_nom', 'param.fan.P_nom', ...
        'n_nom', 'param.fan.n_nom', 'J', 'param.fan.J', 'tau_brk', 'param.fan.tau_brk', 'tau_c', 'param.fan.tau_c', ...
        'n_wind', 'param.fan.n_wind');
    start_at(fan, 'omega_m', 'param.fan.omega_0');
    for x = 'uvw'
        tie(connection(sys, x, row(60, height(motor, ['u' x '_p']), 30, 14), 'Left'), 'port', motor, ['u' x '_p']);
    end
    a = where(motor, 'uu_n');                               % star, not connected
    c = where(motor, 'uw_n');
    add_line(sys, [a; a(1) - 20, a(2); c(1) - 20, c(2); c]);
    add_line(sys, [where(motor, 'uv_n'); a(1) - 20, height(motor, 'uv_n')]);
    add_line(sys, [where(motor, 'S'); 430, height(motor, 'S'); 430, height(fan, 'S'); where(fan, 'S')]);
    measure(sys, {motor, 'isu_out', 'A'; motor, 'isv_out', 'A'; motor, 'isw_out', 'A'}, 'i_uvw', 420);
    measure(sys, {fan, 'omega_m_out', 'rpm'}, 'n', 720);
    measure(sys, {motor, 'tau_m_out', 'N*m'; fan, 'tau_load_out', 'N*m'}, 'torques', 720);
    measure(sys, {motor, 'psi_r_alpha_out', 'V*s'; motor, 'psi_r_beta_out', 'V*s'}, 'psi_r', 420);
end

function fill_control(sys)
%FILL_CONTROL  Sensors, reference, C function of the control, duty cycles one sample later.
    ts = 'param.time.ts';
    drive = c_function(sys, 'im_drive', 'im_drive_process_simulink', [560 40 800 700], ts);
    y = @(k) 10 + 60*k;                                     % height of the input k of im_drive
    zero = constant(sys, 'zero', '0', 'uint8', y(1));
    reset = put('built-in/UnitDelay', sys, 'first sample', row(210, y(1), 30, 30), 'InitialCondition', 'uint8(1)', ...
        'SampleTime', ts);
    join(sys, {zero, reset});
    run = constant(sys, 'run', '1', 'uint8', y(2));
    identify = constant(sys, 'identify', 'param.ctrl.identify', 'uint8', y(3));
    ref = put('built-in/Step', sys, 'reference of the speed', row(40, y(4), 50, 30), 'Time', 'param.ctrl.t_ref2', ...
        'Before', 'param.ctrl.n_ref', 'After', 'param.ctrl.n_ref2', 'SampleTime', ts);
    type3 = convert(sys, 'n_ref to single', 'single', 410, y(4));
    join(sys, {ref, type3});

    in = put('built-in/Inport', sys, 'i_uvw', row(40, y(6), 30, 14));
    hold = put('built-in/ZeroOrderHold', sys, 'sample currents', row(120, y(6), 30, 30), 'SampleTime', ts);
    gain = put('built-in/Gain', sys, 'gain errors', row(210, y(6), 30, 30), 'Gain', 'param.meas.i_gain');
    noise = put('built-in/RandomNumber', sys, 'noise and offsets', row(210, y(5), 30, 30), 'Mean', 'param.meas.i_offset', ...
        'Variance', 'param.meas.i_noise^2*[1 1 1]', 'Seed', '[1 2 3]', 'SampleTime', ts);
    add = put('built-in/Sum', sys, 'sensors', row(280, y(6), 20, 20), 'IconShape', 'round', 'Inputs', '++|');
    quant = put('built-in/Quantizer', sys, 'converter', row(340, y(6), 30, 30), 'QuantizationInterval', 'param.meas.i_lsb');
    type = convert(sys, 'currents to single', 'single', 410, y(6));
    split = put('built-in/Demux', sys, 'phases', row(490, y(6), 5, 180), 'Outputs', '3');
    join(sys, {in, hold, gain});
    add_line(sys, port(noise, 'Outport', 1), port(add, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(gain, 'Outport', 1), port(add, 'Inport', 2), 'autorouting', 'smart');
    join(sys, {add, quant, type, split});

    udc = put('built-in/Inport', sys, 'u_dc', row(40, y(8), 30, 14));
    hold2 = put('built-in/ZeroOrderHold', sys, 'sample voltage', row(120, y(8), 30, 30), 'SampleTime', ts);
    type2 = convert(sys, 'voltage to single', 'single', 410, y(8));
    join(sys, {udc, hold2, type2});
    plate = constant(sys, 'nameplate', 'param.motor.plate', 'single', y(9));
    inverter = constant(sys, 'data of the inverter', 'param.inv.data', 'single', y(10));
    settings = constant(sys, 'settings', 'param.ctrl.settings_data', 'single', y(11));

    from = {reset, 1; run, 1; identify, 1; type3, 1; split, 1; split, 2; split, 3; type2, 1; plate, 1; inverter, 1; settings, 1};
    for k = 1:size(from, 1)
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(drive, 'Inport', k), 'autorouting', 'smart');
    end
    bus = put('built-in/Outport', sys, 'drive', row(1200, 370, 30, 14));
    add_line(sys, port(drive, 'Outport', 1), port(bus, 'Inport', 1), 'autorouting', 'smart');
    pick = put('built-in/BusSelector', sys, 'duty cycles', row(880, 160, 5, 120), 'OutputSignals', 'duty_u,duty_v,duty_w,pwm_on');
    p = where(drive, 'Outport', 1);
    add_line(sys, [p(1) + 25, p(2); p(1) + 25, 160; where(pick, 'Inport', 1)]);
    pack = mux(sys, 'mux', row(1000, 160, 5, 120), 4);
    for k = 1:4
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    later = put('built-in/UnitDelay', sys, 'applied from the next sample', row(1090, 160, 30, 30), 'InitialCondition', ...
        'single([0.5 0.5 0.5 0])', 'SampleTime', ts);
    out = put('built-in/Outport', sys, 'duty', row(1200, 160, 30, 14));
    join(sys, {pack, later, out});
    set_param(out, 'Port', '1');
end

function fill_pwm(sys)
    tc = 'param.time.tc';
    timer = c_function(sys, 'im_pwm', 'im_pwm_process_simulink', [320 40 600 460], tc);
    y = @(k) 10 + 60*k;                                     % height of the input k of im_pwm
    zero = constant(sys, 'zero', '0', 'uint8', y(1));
    reset = put('built-in/UnitDelay', sys, 'first step', row(200, y(1), 30, 30), 'InitialCondition', 'uint8(1)', 'SampleTime', tc);
    join(sys, {zero, reset});
    in = put('built-in/Inport', sys, 'duty', row(50, y(3.5), 30, 14));
    split = put('built-in/Demux', sys, 'demux', row(160, y(3.5), 5, 240), 'Outputs', '4');
    join(sys, {in, split});
    half = constant(sys, 'steps in half a period', 'round(param.time.ts/param.time.tc)', 'single', y(6));
    dead = constant(sys, 'steps of the dead time', 'round(param.time.dead_time/param.time.tc)', 'single', y(7));
    from = {reset, 1; split, 1; split, 2; split, 3; split, 4; half, 1; dead, 1};
    for k = 1:size(from, 1)
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(timer, 'Inport', k), 'autorouting', 'smart');
    end
    pick = put('built-in/BusSelector', sys, 'gates of the bridge', row(680, 250, 5, 180), 'OutputSignals', 'q1,q2,q3,q4,q5,q6');
    add_line(sys, port(timer, 'Outport', 1), port(pick, 'Inport', 1), 'autorouting', 'smart');
    pack = mux(sys, 'mux', row(790, 250, 5, 180), 6);
    for k = 1:6
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    type = convert(sys, 'to double', 'double', 850, 250);
    column = put('built-in/Reshape', sys, 'column', row(940, 250, 30, 30), 'OutputDimensionality', 'Column vector (2-D)');
    out = put('built-in/Outport', sys, 'gates', row(1020, 250, 30, 14));
    join(sys, {pack, type, column, out});
end

function scopes_and_log(sys)
%SCOPES_AND_LOG  One vector with everything, at every sample of the control: to the workspace and, by columns, to the scopes.
    names = {'i_uvw', 'n', 'torques', 'psi_r', 'u_dc', 'drive'};
    place = [4 1 2 3 5];                                    % columns of param.sim.log_names: n, torques, psi_r, i_uvw, u_dc
    p = evalin('base', 'param');
    all = mux(sys, 'all', row(420, 210, 5, 360), 6);
    for k = 1:5
        y = 60*place(k);
        in = put('built-in/Inport', sys, names{k}, row(30, y, 30, 14));
        held = put('built-in/ZeroOrderHold', sys, ['sample ' names{k}], row(110, y, 30, 30), 'SampleTime', 'param.time.ts');
        join(sys, {in, held});
        add_line(sys, port(held, 'Outport', 1), port(all, 'Inport', place(k)), 'autorouting', 'smart');
    end
    n = numel(p.sim.log_drive);
    pick = put('built-in/BusSelector', sys, 'signals of the control', row(120, 640, 5, 25*n), 'OutputSignals', ...
        strjoin(p.sim.log_drive, ','));
    y = where(pick, 'Inport', 1);
    in = put('built-in/Inport', sys, names{6}, row(30, y(2), 30, 14));
    pack = mux(sys, 'mux', get_param(pick, 'Position') + [120 0 120 0], n);
    for k = 1:n
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    type = convert(sys, 'to double', 'double', 300, y(2));
    join(sys, {in, pick});
    join(sys, {pack, type});
    add_line(sys, [where(type, 'Outport', 1); 380 y(2); 380 360; where(all, 'Inport', 6)]);

    log = put('built-in/ToWorkspace', sys, 'log_ts', row(500, 210, 70, 30), 'VariableName', 'log_ts', 'SaveFormat', ...
        'Timeseries', 'MaxDataPoints', 'inf', 'SampleTime', 'param.time.ts');
    join(sys, {all, log});
    tag = put('built-in/Goto', sys, 'to the scopes', row(500, 270, 50, 20), 'GotoTag', 'log', 'ShowName', 'off');
    add_line(sys, [460 210; 460 270; where(tag, 'Inport', 1)]);

    scope(sys, 'speed [rpm]: real, estimated, reference', 60, {'n', 'n_hat', 'n_ref'});
    scope(sys, 'currents [A]', 150, {'i_u', 'i_v', 'i_w'});
    scope(sys, 'torques [Nm]: motor, fan', 240, {'tau_m', 'tau_load'});
    scope(sys, 'state', 330, {'state'});
    scope(sys, 'flux [pu]: estimated, reference', 420, {'psi_hat', 'psi_ref'});
    scope(sys, 'dclink [V]', 510, {'u_dc'});
end

% ========================================================================================================== helpers
function blk = put(source, sys, name, position, varargin)
    blk = [sys '/' name];
    add_block(source, blk, 'Position', position, varargin{:});
end

function p = row(x, y, w, h)
%ROW  Position of a block: left side at x, middle at the height y, width w, height h.
    p = [x, y - h/2, x + w, y + h/2];
    p([2 4]) = floor(p([2 4]));
end

function sys = subsystem(parent, name, position)
    sys = put('built-in/SubSystem', parent, name, position);
    set_param(sys, 'ContentPreviewEnabled', 'off');
end

function blk = constant(sys, name, value, type, y)
    blk = put('built-in/Constant', sys, name, row(40, y, 50, 30), 'Value', [type '(' value ')'], 'OutDataTypeStr', type, ...
        'VectorParams1D', 'on');
end

function blk = convert(sys, name, type, x, y)
    blk = put('built-in/DataTypeConversion', sys, name, row(x, y, 40, 24), 'OutDataTypeStr', type, 'ShowName', 'off');
end

function blk = mux(sys, name, position, n)
    blk = put('built-in/Mux', sys, name, position, 'Inputs', num2str(n), 'DisplayOption', 'bar', 'ShowName', 'off');
end

function blk = connection(sys, name, position, side)
%CONNECTION  Physical port of the subsystem, on its side 'Left' or 'Right'.
    blk = put(library_block('nesl_utility', 'Connection Port'), sys, name, position, 'Side', side);
    if strcmp(side, 'Right')
        set_param(blk, 'Orientation', 'left');
    end
end

function blk = c_function(sys, name, fcn, position, ts)
    blk = put('built-in/CCaller', sys, name, position);
    set_param(blk, 'FunctionName', fcn);
    set_param(blk, 'SampleTime', ts);
end

function scope(sys, name, y, columns)
%SCOPE  One axis with some columns of the log.
    from = put('built-in/From', sys, ['log for ' name], row(660, y, 50, 20), 'GotoTag', 'log', 'ShowName', 'off');
    pick = put('built-in/Selector', sys, ['columns for ' name], row(750, y, 40, 30), 'IndexMode', 'One-based', ...
        'IndexOptions', 'Index vector (dialog)', 'InputPortWidth', 'numel(param.sim.log_names)', 'Indices', ...
        sprintf('cellfun(@(x) find(strcmp(param.sim.log_names, x)), {''%s''})', strjoin(columns, ''', ''')), 'ShowName', 'off');
    join(sys, {from, pick, put('built-in/Scope', sys, name, row(860, y, 30, 40))});
end

function measure(sys, from, name, x)
%MEASURE  Physical signals (block, port, unit) to one output of the subsystem: converters at x, from the height of the first port.
    n = size(from, 1);
    y = height(from{1, 1}, from{1, 2});
    out = put('built-in/Outport', sys, name, row(x + 120, y + 10*(n - 1), 30, 14));
    if n > 1
        pack = mux(sys, [name ' mux'], row(x + 60, y + 10*(n - 1), 5, 20*n), n);
        join(sys, {pack, out});
    end
    for k = 1:n
        conv = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, sprintf('%s to Simulink %d', name, k), ...
            row(x, y + 20*(k - 1), 20, 14), 'Unit', from{k, 3}, 'ShowName', 'off');
        a = where(from{k, 1}, from{k, 2});
        b = where(conv);
        if a(2) == b(2)
            add_line(sys, [a; b]);
        else
            add_line(sys, [a; x - 30, a(2); x - 30, b(2); b]);
        end
        if n > 1
            add_line(sys, port(conv, 'Outport', 1), port(pack, 'Inport', k), 'autorouting', 'smart');
        else
            join(sys, {conv, out});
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

function p = where(blk, name, k)
%WHERE  Point [x y] of a port: 'Inport' or 'Outport' and its number, or the name of a physical port (none if it has only one).
    if nargin == 3
        p = get_param(port(blk, name, k), 'Position');
        return
    end
    h = get_param(blk, 'PortHandles');
    h = [h.LConn, h.RConn];
    if nargin == 2 && ~isscalar(h)
        h = h(strcmp(get_param(h, 'PortId'), name));
    end
    assert(isscalar(h), 'build_model: port of %s not found', blk);
    p = get_param(h, 'Position');
end

function y = height(blk, name)
%HEIGHT  Height of a physical port: the blocks beside it are placed there, so the lines are straight.
    p = where(blk, name);
    y = p(2);
end

function up_or_down(blk, name, y)
%UP_OR_DOWN  Vertical wire from a physical port to a horizontal wire at the height y.
    p = where(blk, name);
    add_line(get_param(blk, 'Parent'), [p; p(1), y]);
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
