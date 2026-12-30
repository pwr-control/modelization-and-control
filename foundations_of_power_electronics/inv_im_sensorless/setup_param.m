function param = setup_param(case_name, motor_name)
%SETUP_PARAM  Everything that inv_im_sensorless.slx needs, in the struct param.
%
%   param = setup_param                          start from rest, motor ABB M3BP IE3
%   param = setup_param(case_name, motor_name)
%
%   case_name    'rest'       start from rest
%                'identify'   the same, but first the drive measures the motor (11 s)
%                'wind'       the wind turns the fan backwards at 300 r/min
%                'coast'      the fan turns forwards at 900 r/min when the drive is switched on
%                'dip'        the mains fails for 1 s at rated speed
%                'slow_down'  the reference goes from 1475 to 750 r/min: no brake chopper, the DC link must not rise
%   motor_name   one of the six standard motors of 22 kW, 4 poles of the table MOTORS
%
%   Groups: param.sim, .time, .motor, .fan, .grid, .dclink, .inv, .meas, .ctrl.
%   The control reads only the nameplate (param.motor.plate), the data of the inverter (param.inv.data) and its settings
%   (param.ctrl.settings). The circuit of the motor in param.motor is for the simulated motor alone.
%   check/check_drive.py checks the numbers of this file against the C code and against check/motors.py.

    if nargin < 1, case_name = 'rest'; end
    if nargin < 2, motor_name = 'ABB M3BP IE3'; end
    rpm = pi/30;

    %% Time
    param.time.fpwm = 4e3;                              % [Hz] carrier
    param.time.ts = 1/param.time.fpwm/2;                % [s] control: samples at both ends of the carrier
    param.time.tc = 1e-6;                               % [s] step of the power stage; ts and the dead time are multiples of it
    param.time.dead_time = 3e-6;                        % [s]

    %% Motor
    % Circuits that give back the catalogue data (check/motors.py: sources and fit). One cage, no saturation, as in the block
    % im_uvw_2; the check in C has saturation and deep bars too.
    %         name                 V    A     r/min  cosphi  Rs      Rr      Lm [mH]  leakage [mH]  J [kg m^2]
    MOTORS = {'ABB M3BP IE2',      400, 41.0, 1475,  0.84,   0.2078, 0.0938, 48.224,  2.515,        0.195
              'ABB M3BP IE3',      400, 41.5, 1480,  0.82,   0.2018, 0.0759, 42.253,  2.309,        0.217
              'WEG W22 IE2',       400, 40.5, 1465,  0.85,   0.1692, 0.1409, 42.434,  1.668,        0.201
              'WEG W22 IE3',       415, 40.6, 1475,  0.81,   0.1496, 0.1102, 35.856,  1.533,        0.210
              'WEG W22 IE4',       400, 42.5, 1483,  0.79,   0.1010, 0.0690, 33.271,  1.717,        0.320
              'Cantoni 3SIE IE3',  400, 41.1, 1475,  0.83,   0.1174, 0.1032, 39.081,  1.564,        0.185};
    k = find(strcmp(MOTORS(:, 1), motor_name));
    assert(isscalar(k), 'setup_param: motor %s not in the table', motor_name);
    [u_nom, i_nom, n_nom, cosphi, Rs, Rr, Lm, Ll, J] = MOTORS{k, 2:end};
    param.motor.name = motor_name;
    param.motor.p_nom = 22e3;                           % [W]
    param.motor.f_nom = 50;                             % [Hz]
    param.motor.pp = 2;
    % the nameplate: the only thing that the control knows about the motor
    param.motor.plate = [param.motor.p_nom, u_nom, i_nom, param.motor.f_nom, n_nom, cosphi];
    param.motor.Rs = Rs;                                % [Ohm]
    param.motor.Rr = Rr;                                % [Ohm]
    param.motor.Lm = 1e-3*Lm;                           % [H]
    param.motor.Ls = 1e-3*(Lm + Ll);                    % [H] leakage the same in stator and rotor
    param.motor.Lr = 1e-3*(Lm + Ll);                    % [H]
    param.motor.J = J;                                  % [kg*m^2]
    % base values of the control, peak of a phase
    param.motor.omega_bez = 2*pi*param.motor.f_nom;     % [rad/s]
    param.motor.u_bez = u_nom*sqrt(2/3);                % [V]
    param.motor.i_bez = i_nom*sqrt(2);                  % [A]
    param.motor.psi_bez = param.motor.u_bez/param.motor.omega_bez;      % [V*s]

    %% Fan
    % Block propeller of the library. Inertia and friction of a real fan are not known: here values in the middle of the
    % catalogues, the check in C goes from 0.8 to 5 kg*m^2 and from 2 to 56 N*m.
    param.fan.P_nom = 22;                               % [kW] at n_nom, friction included
    param.fan.n_nom = 1500;                             % [r/min]
    param.fan.J = 2;                                    % [kg*m^2]
    param.fan.tau_brk = 7;                              % [N*m] breakaway torque
    param.fan.tau_c = 2;                                % [N*m]
    param.fan.n_wind = 0;                               % [r/min] speed that the wind alone gives to the fan

    %% Mains, rectifier and DC link
    param.grid.u_nom = 400;                             % [V]
    param.grid.f = 50;                                  % [Hz]
    param.grid.R = 20e-3;                               % [Ohm] mains and rectifier, two phases in series
    param.grid.L = 0.3e-3;                              % [H]
    param.grid.Vf = 1.6;                                % [V] two diodes in series, their resistance is in param.grid.R
    param.grid.dip_from = 1e3;                          % [s] the mains fails from here
    param.grid.dip_to = 1e3;                            % [s] to here
    param.dclink.C = 1e-3;                              % [F]
    param.dclink.u_0 = sqrt(2)*param.grid.u_nom;        % [V] charged when the simulation starts

    %% Inverter
    param.inv.udc_nom = 540;                            % [V]
    param.inv.Ron = 12e-3;                              % [Ohm] block three_phase_bridge_two_level_ideal_switch
    param.inv.Vf = 0.8;                                 % [V]
    param.inv.Rd = 12e-3;                               % [Ohm]
    param.inv.i_max = 80;                               % [A] peak, limit of the control
    param.inv.i_trip = 130;                             % [A] peak
    param.inv.i_zero = 1.5;                             % [A] below, the error of the dead time is proportional to the current
    param.inv.udc_max = 900;                            % [V]
    % voltage that the dead time takes from a phase [V]: the control gives it back
    param.inv.u_err = param.time.dead_time*param.time.fpwm*param.inv.udc_nom;
    % im_inverter_t: ts, i_max, i_trip, u_err, r_on, i_zero, udc_max
    param.inv.data = [param.time.ts, param.inv.i_max, param.inv.i_trip, param.inv.u_err, param.inv.Ron, param.inv.i_zero, ...
        param.inv.udc_max];

    %% Sensors
    param.meas.i_lsb = 100/2048;                        % [A] converter of 12 bit, 100 A end scale
    param.meas.i_noise = 0.3;                           % [A] rms
    param.meas.i_offset = [0.2 -0.1 -0.1];              % [A]
    param.meas.i_gain = [1.005 1 1];

    %% Control
    % im_settings_t of ccode/im_drive.h, the same values and the same order as im_settings_default(). Per unit of the motor
    % and seconds.
    s.ramp = 0.1;           % [1/s] ramp of the speed reference: 10 s to the rated speed
    s.psi_ref = 0.90;       % rotor flux
    s.i_max = 1.3;          % limit of the current
    s.i_listen = 0.8;       % constant current while the speed of the rotor is measured
    s.i_flux = 1.2;         % current along the flux to magnetize a rotor that turns
    s.t_flux = 1.0;         % [s] longest time for it
    s.i_brake = 1.2;        % constant current of the brake
    s.t_brake = 2.0;        % [s] with the rotor at rest
    s.k_brake = 40;         % [s] longer by this times the square of the speed
    s.n_brakes = 4;         % if the rotor still turns after so many brakes, the start goes on
    s.i_start = 1.0;        % imposed current
    s.a_start = 0.1;        % [1/s] acceleration of the imposed frequency
    s.w_switch = 0.1;       % speed at which the loop closes; lowest speed of the drive
    s.f_current = 200;      % [Hz] bandwidth of the current
    s.kp_w = 6;             % speed
    s.ki_w = 6;             % [1/s]
    s.kp_psi = 1;           % flux
    s.ki_psi = 5;           % [1/s]
    s.u_margin = 0.95;      % share of the available voltage that the control uses
    s.p_brake = 0.005;      % power that may go back to the DC link while the fan slows down
    s.g = 0.05;             % observer: correction of the flux
    s.f_pll = 20;           % [Hz]
    s.d_pll = 1;            % damping
    s.f_speed = 10;         % [Hz] filter of the speed
    s.w_max = 1.2;          % limit of the estimated speed
    s.quality = 0.5;        % smallest quality of the measured speed
    s.w_min = 0.03;         % below this speed the rotor is taken as still
    s.t_lost = 0.3;         % [s] flux or speed missing for this time: lost
    s.n_tries = 5;          % attempts before the fault
    s.udc_low = 0.65;       % of sqrt(2)*u_nom: below, the inverter goes off
    s.udc_back = 0.80;      % of sqrt(2)*u_nom: above, it starts again
    param.ctrl.settings = s;
    param.ctrl.settings_data = cell2mat(struct2cell(s)).';
    param.ctrl.identify = 0;                            % 1: measure the motor at the first start with the rotor at rest
    param.ctrl.n_ref = 1475;                            % [r/min]
    param.ctrl.t_ref2 = 1e3;                            % [s] from here the reference is n_ref2
    param.ctrl.n_ref2 = param.ctrl.n_ref;

    %% What happens
    param.sim.case = case_name;
    param.sim.t_end = 15;                               % [s]
    param.sim.n_0 = 0;                                  % [r/min] speed when the drive is switched on
    switch case_name
        case 'rest'
        case 'identify'
            param.ctrl.identify = 1;
            param.sim.t_end = 27;
        case 'wind'
            param.sim.n_0 = -300;
            param.fan.n_wind = -300;
            param.sim.t_end = 18;
        case 'coast'
            param.sim.n_0 = 900;
            param.sim.t_end = 8;
        case 'dip'
            param.sim.n_0 = 1400;
            param.grid.dip_from = 3;
            param.grid.dip_to = 4;
            param.sim.t_end = 10;
        case 'slow_down'
            param.sim.n_0 = 1400;
            param.ctrl.t_ref2 = 2.5;
            param.ctrl.n_ref2 = 750;
            param.sim.t_end = 10;
        otherwise
            error('setup_param: case %s not known', case_name);
    end
    param.motor.omega_0 = param.motor.pp*param.sim.n_0*rpm;     % [rad/s] electrical
    param.fan.omega_0 = param.sim.n_0*rpm;                      % [rad/s]

    % columns of log_ts, written by the block log_ts in scopes_and_log; the last 16 are in the order of param.sim.log_drive
    param.sim.log_drive = {'state', 'fault', 'identified', 'n_ref', 'n_hat', 'torque_hat', 'theta_hat', 'psi_ref', ...
        'psi_hat', 'i_d', 'i_q', 'u', 'rs', 'lsigma', 'rr', 'lm'};
    param.sim.log_names = [{'n', 'tau_m', 'tau_load', 'psi_alpha', 'psi_beta', 'i_u', 'i_v', 'i_w', 'u_dc'}, ...
        param.sim.log_drive];
end
