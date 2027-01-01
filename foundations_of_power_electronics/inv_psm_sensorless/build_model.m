function build_model
%BUILD_MODEL  Writes inv_psm_sensorless.slx: DC link, inverter, machine and load, sensors, control, PWM, scopes.
%
%   The model is in the repository: this function is only needed to change its structure by script. The library must be on the
%   path. Power stage: blocks bridges_ssc, pmsm_uvw and propeller of the library, linked. PWM: block three_phase_pwm_modulator
%   of the library, linked; its TRGO starts the subsystem control, where a C Caller block runs the files in ccode and
%   bemf_obsv_ipm.c of the library.

    mdl = 'inv_psm_sensorless';
    here = fileparts(mfilename('fullpath'));
    cd(here);
    assignin('base', 'param', setup_param);
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    new_system(mdl);
    model_settings(mdl);
    save_system(mdl, fullfile(here, [mdl '.slx']));     % the folder of the C code is relative to that of the model
    Simulink.importExternalCTypes(mdl, 'Names', {'psm_drive_output_t'});

    dclink = subsystem(mdl, 'source_and_dclink', [60 80 200 200]);
    source_and_dclink(dclink);
    inverter = subsystem(mdl, 'inverter', [340 80 460 200]);
    fill_inverter(inverter);
    machine = subsystem(mdl, 'machine_and_load', [600 80 740 200]);
    machine_and_load(machine);
    sensors = subsystem(mdl, 'sensors', [60 390 180 470]);
    fill_sensors(sensors);
    control = subsystem(mdl, 'control', [340 350 480 470]);
    fill_control(control);
    pwm = subsystem(mdl, 'pwm', [600 330 740 430]);
    fill_pwm(pwm);
    scopes = subsystem(mdl, 'scopes_and_log', [880 80 1020 260]);
    scopes_and_log(scopes);
    set_param(scopes, 'Position', [880 80 1020 260]);   % it had grown with its ports
    set_param(mdl, 'SimscapeLogType', 'none');          % this setting exists only when the model has Simscape blocks

    % power stage
    tie(dclink, 'udc(+)', inverter, 'udc(+)');
    tie(dclink, 'udc(-)', inverter, 'udc(-)');
    for x = 'uvw'
        tie(inverter, x, machine, x);
    end
    tag_to_input(mdl, inverter, 1, 'gates', [260 90 310 110]);

    % measurements
    tag_from_output(mdl, dclink, 1, 'u_dc', [240 30 290 50]);
    for k = 1:4                                         % i_uvw, n, torques, theta
        add_line(mdl, port(machine, 'Outport', k), port(scopes, 'Inport', k), 'autorouting', 'smart');
    end
    to = put('built-in/Goto', mdl, 'to i_uvw', [800 30 850 50], 'GotoTag', 'i_uvw', 'ShowName', 'off');
    p = where(machine, 'Outport', 1);
    add_line(mdl, [p(1) + 15, p(2); p(1) + 15, 40; where(to, 'Inport', 1)]);
    tag_to_input(mdl, sensors, 1, 'i_uvw', [-30 400 20 420]);
    tag_to_input(mdl, sensors, 2, 'u_dc', [-30 440 20 460]);

    % control: the TRGO of the PWM starts it
    ref = put('built-in/Step', mdl, 'reference of the speed', row(230, 370, 50, 30), 'Time', 'param.ctrl.t_ref2', ...
        'Before', 'param.ctrl.n_ref', 'After', 'param.ctrl.n_ref2', 'SampleTime', 'param.time.ts', 'NamePlacement', 'alternate');
    add_line(mdl, port(ref, 'Outport', 1), port(control, 'Inport', 1), 'autorouting', 'smart');
    add_line(mdl, port(sensors, 'Outport', 1), port(control, 'Inport', 2), 'autorouting', 'smart');
    add_line(mdl, port(sensors, 'Outport', 2), port(control, 'Inport', 3), 'autorouting', 'smart');
    add_line(mdl, port(control, 'Outport', 1), port(pwm, 'Inport', 1), 'autorouting', 'smart');
    a = where(pwm, 'Outport', 1);
    b = where(control, 'Trigger', 1);
    trgo = add_line(mdl, [a; a(1) + 30, a(2); a(1) + 30, 300; b(1), 300; b]);
    set_param(trgo, 'Name', 'TRGO');
    tag_from_output(mdl, pwm, 2, 'gates', [780 395 830 415]);
    tag_from_output(mdl, control, 2, 'drive', [520 430 570 450]);
    tag_to_input(mdl, scopes, 5, 'u_dc', [800 205 850 225]);
    tag_to_input(mdl, scopes, 6, 'drive', [800 235 850 255]);
    label(mdl, [60 -40], sprintf(['inv_psm_sensorless: sensorless drive of a permanent magnet synchronous machine, direct ' ...
        'drive, 288 kW, 15 r/min, 120 poles.\nRun init_model.m first; after the simulation plotting_results.m.']));

    save_system(mdl);
    n = numel(find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Virtual', 'off'));
    fprintf('build_model: %s.slx written, %d nonvirtual blocks\n', mdl, n);
end

function model_settings(mdl)
    code = {'psm_drive_simulink.c', 'psm_drive.c', 'psm_inject.c', 'psm_listen.c', 'psm_machine.c', 'psm_obsv.c'};
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'param.time.tc', ...
        'StopTime', 'param.sim.t_end', 'EnableMultiTasking', 'off', ...
        'ReturnWorkspaceOutputs', 'off', 'SaveTime', 'off', 'SaveOutput', 'off', 'SignalLogging', 'off', ...
        'SimTargetLang', 'C', ...
        'Creator', 'pwr-control', 'ModifiedByFormat', 'pwr-control', ...           % not the name of the user of the computer
        'SimCustomHeaderCode', sprintf(['#include "bemf_obsv_ipm.h"\n' ...  % of the library: its folder is found on the path
        '#include "psm_drive_simulink.h"']), ...
        'SimUserIncludeDirs', 'ccode', ...
        'SimUserSources', strjoin([strcat('ccode/', code), {'bemf_obsv_ipm.c'}], newline));
end

% ======================================================================================================= subsystems
function source_and_dclink(sys)
%SOURCE_AND_DCLINK  DC source that can be missing for a time, resistance, inductance, diode, capacitor.
    off = put('built-in/Step', sys, 'source missing', row(30, 90, 30, 30), 'Time', 'param.source.dip_from', 'Before', '1', ...
        'After', '0', 'SampleTime', 'param.time.tc');
    back = put('built-in/Step', sys, 'source back', row(30, 140, 30, 30), 'Time', 'param.source.dip_to', 'Before', '0', ...
        'After', '1', 'SampleTime', 'param.time.tc');
    on = put('built-in/Sum', sys, 'source on', row(105, 90, 20, 20), 'IconShape', 'round', 'Inputs', '|++', ...
        'NamePlacement', 'alternate');
    value = put('built-in/Constant', sys, 'voltage of the source', row(30, 210, 120, 30), 'Value', 'param.source.u_dc');
    mul = put('built-in/Product', sys, 'source voltage', [240 180 270 220]);
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'to PS', row(350, 200, 20, 16), 'Unit', 'V');
    join(sys, {off, on});
    add_line(sys, port(back, 'Outport', 1), port(on, 'Inport', 2), 'autorouting', 'smart');
    add_line(sys, [where(on, 'Outport', 1); 210 90; 210 190; where(mul, 'Inport', 1)]);
    add_line(sys, port(value, 'Outport', 1), port(mul, 'Inport', 2), 'autorouting', 'smart');
    join(sys, {mul, conv});

    % a line given by points is connected to the port, or to the line, where it starts and ends
    plus = 90;                                          % height of the two wires of the DC link
    minus = 270;
    source = put(library_block('fl_lib', 'Controlled Voltage Source'), sys, 'source', [410 130 450 170], ...
        'Orientation', 'down');
    r = put(library_block('fl_lib', 'Resistor'), sys, 'R source', row(490, plus, 40, 20), 'R', 'param.source.R');
    l = put(library_block('fl_lib', 'Inductor'), sys, 'L source', row(570, plus, 40, 20), 'l', 'param.source.L');
    d = put(library_block('fl_lib', 'Diode'), sys, 'diode', row(650, plus, 40, 20), 'Ron', '1e-3');    % the default is 0.3 Ohm
    by = put(library_block('fl_lib', 'Resistor'), sys, 'beside the diode', row(650, plus - 50, 40, 20), 'R', ...
        'param.source.R_beside', 'NamePlacement', 'alternate');    % small: the current can go back to the source
    c = put(library_block('fl_lib', 'Capacitor'), sys, 'C dclink', [750 140 790 180], 'Orientation', 'down', ...
        'c', 'param.dclink.C');
    start_at(c, 'vc', 'param.dclink.u_0');
    v = put(library_block('fl_lib', 'Voltage Sensor'), sys, 'voltage of the dclink', [860 140 900 180], ...
        'BlockRotation', 90, 'BlockMirror', 'off');     % plus above, minus and output below, the output on the right
    ground = put(library_block('fl_lib', 'Electrical Reference'), sys, 'reference', [430 295 450 315]);
    % Partitioning is some forty times as fast as Backward Euler; halving the step changes the results more than this choice
    solver = put(library_block('nesl_utility', 'Solver Configuration'), sys, 'solver', row(300, minus, 40, 30), ...
        'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_PARTITIONING_ADVANCER', 'LocalSolverSampleTime', 'param.time.tc');
    meas = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, 'to Simulink', row(930, 215, 20, 16), 'Unit', 'V');
    out = put('built-in/Outport', sys, 'u_dc', row(990, 215, 30, 14));

    tie(r, 'n', l, 'p');
    tie(l, 'n', d, 'p');
    p = where(d, 'p');
    add_line(sys, [p(1) - 10, plus; p(1) - 10, plus - 50; where(by, 'p')]);
    p = where(d, 'n');
    tie(d, 'n', connection(sys, 'udc(+)', row(990, plus, 30, 14), 'Right'), 'port');
    add_line(sys, [where(by, 'n'); p(1) + 10, plus - 50; p(1) + 10, plus]);
    tie(solver, 'port', connection(sys, 'udc(-)', row(990, minus, 30, 14), 'Right'), 'port');
    add_line(sys, [where(source, 'p'); 430 plus; where(r, 'p')]);
    add_line(sys, [where(conv); 420 200; where(source, 'vT')]);
    up_or_down(c, 'p', plus);
    up_or_down(v, 'p', plus);
    up_or_down(source, 'n', minus);
    up_or_down(ground, 'V', minus);
    up_or_down(c, 'n', minus);
    up_or_down(v, 'n', minus);
    add_line(sys, [where(v, 'V'); 890 215; where(meas)]);
    join(sys, {meas, out});
end

function fill_inverter(sys)
    bridge = put(library_block('bridges_ssc_lib', 'Three-Phase Bridge Two-Level Ideal Switch'), sys, 'bridge', ...
        [200 40 500 240], 'Ron', 'param.inv.Ron', 'Vf', 'param.inv.Vf', 'Rd', 'param.inv.Rd');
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

function machine_and_load(sys)
    machine = put(library_block('pmsm_uvw_lib', 'pmsm uvw'), sys, 'machine', [260 190 420 1230], ...
        'number_poles', '2*param.motor.pp', 'Lmu', 'param.motor.Lmu', 'La', 'param.motor.La', 'Lb', 'param.motor.Lb', ...
        'Rs', 'param.motor.Rs', 'J', 'param.motor.J', 'b', '0', 'b_square', '0');
    start_at(machine, 'omega', 'param.motor.omega_0');
    start_at(machine, 'theta', 'param.motor.theta_0');
    load = put(library_block('propeller_lib', 'propeller'), sys, 'turbine', [560 15 700 165], ...
        'P_nom', 'param.load.P_nom', 'n_nom', 'param.load.n_nom', 'J', 'param.load.J', 'tau_brk', 'param.load.tau_brk', ...
        'tau_c', 'param.load.tau_c', 'w_brk', 'param.load.w_brk', 'n_wind', 'param.load.n_wind');
    start_at(load, 'omega_m', 'param.load.omega_0');
    for x = 'uvw'
        tie(connection(sys, x, row(60, height(machine, ['u' x '_p']), 30, 14), 'Left'), 'port', machine, ['u' x '_p']);
    end
    a = where(machine, 'uu_n');                             % star, not connected
    c = where(machine, 'uw_n');
    add_line(sys, [a; a(1) - 20, a(2); c(1) - 20, c(2); c]);
    add_line(sys, [where(machine, 'uv_n'); a(1) - 20, height(machine, 'uv_n')]);
    y = height(machine, 'psi_m');
    flux = put('built-in/Constant', sys, 'flux of the magnets', row(20, y, 120, 30), 'Value', 'param.motor.psi_m');
    conv = put(library_block('nesl_utility', 'Simulink-PS Converter'), sys, 'flux to PS', row(190, y, 20, 16), 'Unit', 'V*s');
    join(sys, {flux, conv});
    tie(conv, '', machine, 'psi_m');
    add_line(sys, [where(machine, 'S'); 490, height(machine, 'S'); 490, height(load, 'S'); where(load, 'S')]);
    measure(sys, {machine, 'iu_out', 'A'; machine, 'iv_out', 'A'; machine, 'iw_out', 'A'}, 'i_uvw', 560);
    measure(sys, {load, 'omega_m_out', 'rpm'}, 'n', 780);
    measure(sys, {machine, 'tau_out', 'N*m'; load, 'tau_load_out', 'N*m'}, 'torques', 780);
    measure(sys, {machine, 'theta_out', 'rad'}, 'theta', 560);
end

function fill_sensors(sys)
%FILL_SENSORS  Errors and noise of the current sensors, steps of the converter. The control takes the values at the TRGO.
    in = put('built-in/Inport', sys, 'i_uvw', row(40, 100, 30, 14));
    gain = put('built-in/Gain', sys, 'gain errors', row(120, 100, 30, 30), 'Gain', 'param.meas.i_gain');
    noise = put('built-in/RandomNumber', sys, 'noise and offsets', row(120, 40, 30, 30), 'Mean', 'param.meas.i_offset', ...
        'Variance', 'param.meas.i_noise^2*[1 1 1]', 'Seed', '[1 2 3]', 'SampleTime', 'param.time.ts');
    add = put('built-in/Sum', sys, 'sensors', row(200, 100, 20, 20), 'IconShape', 'round', 'Inputs', '++|');
    quant = put('built-in/Quantizer', sys, 'converter', row(270, 100, 30, 30), 'QuantizationInterval', 'param.meas.i_lsb');
    out = put('built-in/Outport', sys, 'i_uvw measured', row(350, 100, 30, 14));
    join(sys, {in, gain});
    add_line(sys, port(noise, 'Outport', 1), port(add, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(gain, 'Outport', 1), port(add, 'Inport', 2), 'autorouting', 'smart');
    join(sys, {add, quant, out});
    udc = put('built-in/Inport', sys, 'u_dc', row(40, 180, 30, 14));
    join(sys, {udc, put('built-in/Outport', sys, 'u_dc measured', row(350, 180, 30, 14))});
end

function fill_control(sys)
%FILL_CONTROL  The task of the control: it runs at each TRGO, its duty cycles are applied from the next TRGO.
    put('built-in/TriggerPort', sys, 'TRGO', [30 -20 50 0], 'TriggerType', 'rising');
    drive = c_function(sys, 'psm_drive', 'psm_drive_process_simulink', [560 40 800 640], '-1');
    y = @(k) 10 + 60*k;                                     % height of the input k of psm_drive
    zero = constant(sys, 'zero', '0', 'uint8', y(1));
    reset = put('built-in/UnitDelay', sys, 'first TRGO', row(330, y(1), 30, 30), 'InitialCondition', 'uint8(1)', ...
        'SampleTime', '-1');
    join(sys, {zero, reset});
    run = constant(sys, 'run', '1', 'uint8', y(2));
    ref = put('built-in/Inport', sys, 'n_ref', row(40, y(3), 30, 14));
    type3 = convert(sys, 'n_ref to single', 'single', 330, y(3));
    join(sys, {ref, type3});
    in = put('built-in/Inport', sys, 'i_uvw', row(40, y(5), 30, 14));
    type = convert(sys, 'currents to single', 'single', 330, y(5));
    split = put('built-in/Demux', sys, 'phases', row(440, y(5), 5, 180), 'Outputs', '3');
    join(sys, {in, type, split});
    udc = put('built-in/Inport', sys, 'u_dc', row(40, y(7), 30, 14));
    type2 = convert(sys, 'voltage to single', 'single', 330, y(7));
    join(sys, {udc, type2});
    data = constant(sys, 'data of the machine', 'param.motor.data', 'single', y(8));
    inverter = constant(sys, 'data of the inverter', 'param.inv.data', 'single', y(9));
    settings = constant(sys, 'settings', 'param.ctrl.settings_data', 'single', y(10));
    from = {reset, 1; run, 1; type3, 1; split, 1; split, 2; split, 3; type2, 1; data, 1; inverter, 1; settings, 1};
    for k = 1:size(from, 1)
        add_line(sys, port(from{k, 1}, 'Outport', from{k, 2}), port(drive, 'Inport', k), 'autorouting', 'smart');
    end
    bus = put('built-in/Outport', sys, 'drive', row(1200, 340, 30, 14));
    add_line(sys, port(drive, 'Outport', 1), port(bus, 'Inport', 1), 'autorouting', 'smart');
    pick = put('built-in/BusSelector', sys, 'duty cycles', row(880, 160, 5, 120), 'OutputSignals', 'duty_u,duty_v,duty_w,pwm_on');
    p = where(drive, 'Outport', 1);
    add_line(sys, [p(1) + 25, p(2); p(1) + 25, 160; where(pick, 'Inport', 1)]);
    pack = mux(sys, 'mux', row(1000, 160, 5, 120), 4);
    for k = 1:4
        add_line(sys, port(pick, 'Outport', k), port(pack, 'Inport', k));
    end
    later = put('built-in/UnitDelay', sys, 'applied from the next TRGO', row(1090, 160, 30, 30), 'InitialCondition', ...
        'single([0.5 0.5 0.5 0])', 'SampleTime', '-1');
    out = put('built-in/Outport', sys, 'duty', row(1200, 160, 30, 14));
    join(sys, {pack, later, out});
    set_param(out, 'Port', '1');
end

function fill_pwm(sys)
%FILL_PWM  Modulator of the library: carrier, dead time, gate voltages and the TRGO at both ends of the carrier.
    tc = 'param.time.tc';
    time = put('built-in/DigitalClock', sys, 'time', row(340, 10, 50, 30), 'SampleTime', tc);
    phase = put('built-in/Constant', sys, 'phase: half a step', row(200, 130, 190, 30), 'Value', ...
        'pi*param.time.fpwm*param.time.tc');                % the ends of the carrier fall between two steps: no jitter
    in = put('built-in/Inport', sys, 'duty', row(20, 275, 30, 14));
    later = put('built-in/UnitDelay', sys, 'loaded at the TRGO', row(80, 275, 30, 30), 'InitialCondition', ...
        'single([0.5 0.5 0.5 0])', 'SampleTime', tc);
    type = convert(sys, 'to double', 'double', 150, 275);
    split = put('built-in/Demux', sys, 'demux', row(230, 275, 5, 200), 'Outputs', '4');
    join(sys, {in, later, type, split});
    pack = put('built-in/BusCreator', sys, 'duty cycles', row(310, 250, 5, 150), 'Inputs', '3', 'DisplayOption', 'bar');
    for k = 1:3
        line = add_line(sys, port(split, 'Outport', k), port(pack, 'Inport', k));
        set_param(line, 'Name', ['m' char('t' + k)]);       % mu, mv, mw: the names that the modulator looks for
    end
    modulator = put(library_block('three_phase_pwm_modulator', 'Three phase two level PWM generator with global TRGO'), sys, ...
        'modulator', [420 -50 640 310], 'f', 'param.time.fpwm', 'm_up', 'param.inv.m_max', 'm_low', '1 - param.inv.m_max', ...
        'dead_time', 'param.time.dead_time', 'pos_cmd_gate', '15', 'neg_cmd_gate', '-10', 'polarity', '0', 'tc', tc, ...
        'double_sampling', '1');
    add_line(sys, port(time, 'Outport', 1), port(modulator, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(phase, 'Outport', 1), port(modulator, 'Inport', 2), 'autorouting', 'smart');
    add_line(sys, port(pack, 'Outport', 1), port(modulator, 'Inport', 3), 'autorouting', 'smart');
    trgo = put('built-in/Outport', sys, 'TRGO', row(1000, 40, 30, 14));
    add_line(sys, port(modulator, 'Outport', 1), port(trgo, 'Inport', 1), 'autorouting', 'smart');

    names = arrayfun(@(k) sprintf('gate_cmd_Q%d', k), 1:6, 'UniformOutput', false);
    pick = put('built-in/BusSelector', sys, 'gates of the bridge', row(700, 220, 5, 180), 'OutputSignals', strjoin(names, ','));
    add_line(sys, port(modulator, 'Outport', 2), port(pick, 'Inport', 1), 'autorouting', 'smart');
    gates = mux(sys, 'mux', row(780, 220, 5, 180), 6);
    for k = 1:6
        add_line(sys, port(pick, 'Outport', k), port(gates, 'Inport', k));
    end
    off = put('built-in/Constant', sys, 'all off', row(720, 480, 100, 30), 'Value', '-10*ones(6, 1)');
    select = put('built-in/Switch', sys, 'pwm_on', [850 155 880 545], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
    add_line(sys, port(gates, 'Outport', 1), port(select, 'Inport', 1), 'autorouting', 'smart');
    add_line(sys, port(split, 'Outport', 4), port(select, 'Inport', 2), 'autorouting', 'smart');
    add_line(sys, port(off, 'Outport', 1), port(select, 'Inport', 3), 'autorouting', 'smart');
    column = put('built-in/Reshape', sys, 'column', row(920, 350, 30, 30), 'OutputDimensionality', 'Column vector (2-D)');
    out = put('built-in/Outport', sys, 'gates', row(1000, 350, 30, 14));
    join(sys, {select, column, out});
end

function scopes_and_log(sys)
%SCOPES_AND_LOG  One vector with everything, at every sample of the control: to the workspace and, by columns, to the scopes.
    names = {'i_uvw', 'n', 'torques', 'theta', 'u_dc', 'drive'};
    place = [4 1 2 3 5];                                    % columns of param.sim.log_names: n, torques, theta, i_uvw, u_dc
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
    pick = put('built-in/BusSelector', sys, 'signals of the control', row(120, 660, 5, 25*n), 'OutputSignals', ...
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

    scope(sys, 'speed [rpm]: real, estimated, reference, state of psm_obsv alone', 60, {'n', 'n_hat', 'n_ref', 'n_adapt'});
    scope(sys, 'angle of the magnets [rad]: real, estimated', 150, {'theta', 'theta_hat'});
    scope(sys, 'currents [A]', 240, {'i_u', 'i_v', 'i_w'});
    scope(sys, 'torques [Nm]: machine, load', 330, {'tau_m', 'tau_load'});
    scope(sys, 'state', 420, {'state'});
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
    blk = put('built-in/Constant', sys, name, row(40, y, 200, 30), 'Value', [type '(' value ')'], 'OutDataTypeStr', type, ...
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
    d = 20;                                                 % distance of the converters
    if n > 1 && strcmp(from{1, 1}, from{2, 1})
        d = height(from{2, 1}, from{2, 2}) - y;             % that of the ports of the block: straight lines
    end
    out = put('built-in/Outport', sys, name, row(x + 120, y + d/2*(n - 1), 30, 14));
    if n > 1
        pack = mux(sys, [name ' mux'], row(x + 60, y + d/2*(n - 1), 5, d*n), n);
        join(sys, {pack, out});
    end
    for k = 1:n
        conv = put(library_block('nesl_utility', 'PS-Simulink Converter'), sys, sprintf('%s to Simulink %d', name, k), ...
            row(x, y + d*(k - 1), 20, 14), 'Unit', from{k, 3}, 'ShowName', 'off');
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
