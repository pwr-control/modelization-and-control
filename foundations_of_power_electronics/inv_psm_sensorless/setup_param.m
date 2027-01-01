function param = setup_param(case_name, version, modules, start, observer)
%SETUP_PARAM  Everything that inv_psm_sensorless.slx needs, in the struct param.
%
%   param = setup_param                                       version 1, start from rest
%   param = setup_param(case_name, version)                   IGBT, start with the injection, observer psm_obsv
%   param = setup_param(case_name, version, modules, start, observer)
%
%   version      1   little saliency, Ld/Lq = 0.74
%                2   strong saliency, the same machine with Lq/Ld = 2.5
%   modules      'igbt'       the inverter of inv_psm, 4 kHz
%                'sic'        SiC MOSFET, modules SKM1700MB20R4S2I4 of the library, 10 kHz
%   start        'injection'  from rest the position of the rotor comes from an injected voltage
%                'imposed'    an imposed current (I-f) turns the rotor until the back-EMF is large enough
%   observer     'psm_obsv'       adaptive observer with the equations of G. Cignali (ccode/psm_obsv.h)
%                'bemf_obsv_ipm'  that of the library, with its own injection
%   case_name    'rest'       start from rest
%                'wind'       the wind turns the turbine backwards at 3 r/min
%                'coast'      the turbine already turns at 7.5 r/min and the wind gives the rated torque at 15 r/min: generator
%                'dip'        the DC source is missing for 1 s while the machine is a motor at the rated speed
%                'slow_down'  the speed reference goes from 15 to 7.5 r/min with the wind: generator
%                'stop'       the speed reference is zero and the wind gives the rated torque: with the injection the turbine stands
%                             still, with the imposed current it goes on at the lowest speed, 1.5 r/min
%                'resistance' generator at 15 r/min with the rated torque, the control believes half of the resistance; psm_obsv with
%                             high gains, those of a good start without injection: its speed state alone is then wrong by some percent
%
%   Groups: param.sim, .time, .motor, .load, .source, .dclink, .inv, .meas, .ctrl.
%   The control reads only the data of the machine (param.motor.data), those of the inverter (param.inv.data) and its settings
%   (param.ctrl.settings). check/check_drive.py checks the numbers of this file against the C code and against check/machines.py.

    if nargin < 1, case_name = 'rest'; end
    if nargin < 2, version = 1; end
    if nargin < 3, modules = 'igbt'; end
    if nargin < 4, start = 'injection'; end
    if nargin < 5, observer = 'psm_obsv'; end
    assert(any(version == [1 2]), 'setup_param: version 1 or 2');
    assert(any(strcmp(start, {'injection', 'imposed'})), 'setup_param: start injection or imposed');
    assert(any(strcmp(observer, {'psm_obsv', 'bemf_obsv_ipm'})), 'setup_param: observer psm_obsv or bemf_obsv_ipm');
    assert(strcmp(observer, 'psm_obsv') || strcmp(start, 'injection'), 'setup_param: bemf_obsv_ipm starts only with the injection');
    rpm = pi/30;

    %% Modules and carrier
    switch modules
        case 'igbt'
            % inv690V_250kW of inv_psm/private/inv_hw_param.m
            param.time.fpwm = 4e3;                      % [Hz] carrier
            param.time.dead_time = 3e-6;                % [s]
            param.time.tc = 1e-6;                       % [s] step of the power stage; ts and the dead time are multiples of it
            param.inv.Ron = 1.85e-3;                    % [Ohm] block three_phase_bridge_two_level_ideal_switch
            param.inv.Vf = 0.35;                        % [V]
            param.inv.Rd = 1.85e-3;                     % [Ohm]
            param.ctrl.f_inject = 500;                  % [Hz] injected voltage
        case 'sic'
            % Ron, Vf, Rd: datasheet of the module in the library (device_datasheets), chip at 150 C and terminals. The carrier is an
            % assumption. Dead time: at 200 A the datasheet has 1.1 us from the signal to the end of the turn-off, more with less
            % current.
            param.time.fpwm = 10e3;
            param.time.dead_time = 1.5e-6;
            param.time.tc = 0.5e-6;
            param.inv.Ron = 2.39e-3;
            param.inv.Vf = 2.29;
            param.inv.Rd = 2.24e-3;
            param.ctrl.f_inject = 1000;
        otherwise
            error('setup_param: modules %s not known', modules);
    end
    param.time.ts = 1/param.time.fpwm/2;                % [s] between two TRGO: both ends of the carrier

    %% Inverter
    % the rest of inv690V_250kW, the same with the two kinds of modules; the thresholds of the DC link are those of the control
    param.inv.L_out = 230e-6;                           % [H] output inductor
    param.inv.R_out = 157*0.05*param.inv.L_out;         % [Ohm]
    param.inv.m_max = 0.98;                             % largest duty cycle of the modulator
    param.inv.i_max = 800;                              % [A] peak, limit of the control
    param.inv.i_trip = 1200;                            % [A] peak
    param.inv.i_zero = 10;                              % [A] below, the error of the dead time is proportional to the current
    param.inv.udc_low = 700;                            % [V] below, the inverter goes off
    param.inv.udc_back = 850;                           % [V] above, it starts again
    param.inv.udc_max = 1300;                           % [V] above, fault
    param.inv.udc_hold = 900;                           % [V] when the source is missing the rotor holds the DC link here
    param.inv.udc_top = 1200;                           % [V] when nobody takes the power of the generator: no braking torque above
    param.inv.udc_span = 120;                           % [V] above udc_hold and below udc_top: here the current starts to fall

    %% Machine
    % One of the six three-phase systems of a direct-drive wind generator with interior magnets: 1100 kNm, 15 r/min, 120 poles.
    % Given: speed, torque, poles, current; the flux of the magnets follows from torque and current with i_d = 0. Ld, Lq and Rs are
    % chosen for a machine of this kind and 690 V: the same numbers as in the note psm_nonlinear_observer of
    % repositories-documentation, which explains the choice.
    param.sim.version = version;
    param.motor.name = sprintf('version %d, 288 kW, 15 r/min', version);
    param.motor.tau_nom = 1100e3/6;                     % [N*m]
    param.motor.n_nom = 15;                             % [r/min]
    param.motor.i_nom = 309;                            % [A] rms
    param.motor.pp = 60;
    param.motor.psi_m = param.motor.tau_nom/(1.5*param.motor.pp*param.motor.i_nom*sqrt(2));   % [V*s] 4.66
    LQ = [4.38e-3, 2.5*3.18e-3];                        % [H] version 1, version 2
    % the output inductor carries the current of the machine: in the model, and for the control, it is a part of it
    param.motor.Rs = 46.98e-3 + param.inv.R_out;        % [Ohm]
    param.motor.Ld = 3.18e-3 + param.inv.L_out;         % [H]
    param.motor.Lq = LQ(version) + param.inv.L_out;     % [H]
    param.motor.J = 25e3;                               % [kg*m^2] the share of one system in inv_psm
    m = param.motor;
    % inductances of the block pmsm_uvw: Ld = Lmu + 3/2*(La - Lb), Lq = Lmu + 3/2*(La + Lb)
    param.motor.Lmu = 0.1*m.Ld;                         % [H]
    param.motor.La = (m.Ld + m.Lq - 2*param.motor.Lmu)/3;
    param.motor.Lb = (m.Lq - m.Ld)/3;
    % base values of the control, peak of a phase: the same as in inv_psm
    param.motor.omega_bez = m.n_nom*rpm*m.pp;           % [rad/s] electrical
    param.motor.psi_bez = m.psi_m;                      % [V*s]
    param.motor.u_bez = m.psi_m*param.motor.omega_bez;  % [V] back-EMF at the rated speed
    param.motor.i_bez = m.i_nom*sqrt(2);                % [A]
    param.motor.tau_bez = 1.5*m.pp*m.psi_m*param.motor.i_bez;           % [N*m]

    %% Turbine
    % Block propeller of the library, the share of one system. Inertia and friction are assumptions.
    param.load.P_nom = param.motor.tau_nom*m.n_nom*rpm/1e3;             % [kW] at n_nom, friction included
    param.load.n_nom = m.n_nom;                         % [r/min]
    param.load.J = 500e3;                               % [kg*m^2]
    param.load.tau_brk = 2e3;                           % [N*m] breakaway torque
    param.load.tau_c = 1e3;                             % [N*m]
    param.load.w_brk = 0.01;                            % [rad/s]
    param.load.n_wind = 0;                              % [r/min] speed that the wind alone gives

    %% DC source, DC link, sensors
    param.source.u_dc = 1070;                           % [V]
    param.source.R = 5e-3;                              % [Ohm]
    param.source.L = 5e-6;                              % [H]
    param.source.R_beside = 1e-4;                       % [Ohm] beside the diode: small, the current goes both ways
    param.source.dip_from = 1e3;                        % [s] the source is missing from here
    param.source.dip_to = 1e3;                          % [s] to here
    param.dclink.C = 7.2e-3;                            % [F]
    param.dclink.u_0 = param.source.u_dc;               % [V] charged when the simulation starts
    param.inv.p_back = 1e6;                             % [W] that may go back to the source: more than the inverter can give
    param.meas.i_lsb = 1049.835/2048;                   % [A] converter of 12 bit
    param.meas.i_noise = 1.3;                           % [A] rms
    param.meas.i_offset = [1 -0.5 -0.5];                % [A]
    param.meas.i_gain = [1.005 1 1];

    %% Control
    % time from rest to n_nom with the base torque, machine and turbine
    param.motor.t_mech = (param.motor.J + param.load.J)*m.n_nom*rpm/param.motor.tau_bez;      % [s]
    U_INJECT = [0.8, 0.4];                              % [pu] injected voltage, version 1 and 2: a small saliency needs more
    param.ctrl.settings = settings(param.motor.t_mech, param.motor.omega_bez, double(strcmp(start, 'injection')), ...
        double(strcmp(observer, 'bemf_obsv_ipm')), U_INJECT(version), param.ctrl.f_inject);
    param.ctrl.rs_factor = 1;                           % resistance that the control believes over that of the machine
    param.ctrl.n_ref = m.n_nom;                         % [r/min]
    param.ctrl.t_ref2 = 1e3;                            % [s] from here the reference is n_ref2
    param.ctrl.n_ref2 = param.ctrl.n_ref;

    %% What happens
    param.sim.case = case_name;
    param.sim.modules = modules;
    param.sim.start = start;
    param.sim.observer = observer;
    param.sim.n_0 = 0;                                  % [r/min] speed when the drive is switched on
    switch case_name
        case 'rest'
            param.sim.t_end = 16 + 6*strcmp(start, 'imposed');                  % [s]
        case 'wind'
            param.sim.n_0 = -3;
            param.load.n_wind = -3;
            param.sim.t_end = 18 + 2*strcmp(start, 'imposed');
        case 'coast'
            param.sim.n_0 = 7.5;
            param.load.n_wind = 15*sqrt(2);
            param.sim.t_end = 12;
        case 'dip'
            param.sim.n_0 = 14.25;
            param.source.dip_from = 2;
            param.source.dip_to = 3;
            param.source.R_beside = 1e6;                % no way back: a diode rectifier
            param.inv.p_back = 0;
            param.sim.t_end = 6;
        case 'slow_down'
            param.sim.n_0 = 14.25;
            param.load.n_wind = 15;
            param.ctrl.t_ref2 = 2.5;
            param.ctrl.n_ref2 = 7.5;
            param.sim.t_end = 10;
        case 'stop'
            param.sim.n_0 = 3;
            param.load.n_wind = 15;
            param.ctrl.n_ref = 0;
            param.ctrl.n_ref2 = 0;
            param.sim.t_end = 8;
        case 'resistance'
            param.sim.n_0 = 15;
            param.load.n_wind = 15*sqrt(2);
            param.ctrl.rs_factor = 0.5;
            param.ctrl.settings.k_psi = 0.7;
            param.ctrl.settings.w_chi = 120;
            param.sim.t_end = 10;
        otherwise
            error('setup_param: case %s not known', case_name);
    end
    param.motor.omega_0 = m.pp*param.sim.n_0*rpm;       % [rad/s] electrical
    param.motor.theta_0 = 1;                            % [rad] the control does not know it
    param.load.omega_0 = param.sim.n_0*rpm;             % [rad/s]
    param.ctrl.settings_data = cell2mat(struct2cell(param.ctrl.settings)).';
    % what the control knows, psm_data_t: pole_pairs, n_nom, i_nom, rs, ld, lq, psi_m
    param.motor.data = [m.pp, m.n_nom, m.i_nom, param.ctrl.rs_factor*m.Rs, m.Ld, m.Lq, m.psi_m];
    % psm_inverter_t: ts, i_max, i_trip, t_dead, r_on, i_zero, m_max, udc_low, udc_back, udc_max, udc_hold, udc_top, udc_span, p_back
    v = param.inv;
    param.inv.data = [param.time.ts, v.i_max, v.i_trip, param.time.dead_time, v.Ron, v.i_zero, v.m_max, v.udc_low, v.udc_back, ...
        v.udc_max, v.udc_hold, v.udc_top, v.udc_span, v.p_back];

    % columns of log_ts, written by the block log_ts in scopes_and_log; the last ones are in the order of param.sim.log_drive
    param.sim.log_drive = {'state', 'fault', 'n_ref', 'n_hat', 'n_adapt', 'torque_hat', 'theta_hat', 'psi_hat', 'i_d_ref', 'i_q_ref', ...
        'i_d', 'i_q', 'u', 'u_lim', 'rs', 'psi_m'};
    param.sim.log_names = [{'n', 'tau_m', 'tau_load', 'theta', 'i_u', 'i_v', 'i_w', 'u_dc'}, param.sim.log_drive];
end

function s = settings(t_mech, omega_b, injection, observer, u_inject, f_inject)
    % psm_settings_t of ccode/psm_drive.h in its order; where nothing is chosen, the values of psm_settings_default(). Per unit of the
    % machine, seconds, bandwidths of the observers in rad/s. t_mech: time from rest to the rated speed with the rated torque [s],
    % omega_b: rated electrical speed [rad/s].
    % reference
    s.ramp = min(0.1, 0.4/t_mech);      % [pu/s] ramp of the speed reference
    s.i_max = 1.3;          % limit of the current, below that of the inverter
    s.i_weak = 1.0;         % largest current against the magnets when the voltage is not enough
    s.injection = injection;            % 1: start and low speed with the injection, 0: with the imposed current
    s.observer = observer;  % 0: psm_obsv, 1: bemf_obsv_ipm of the library
    % imposed current
    s.i_start = 1.0;        % its amplitude
    s.t_align = 1.5*sqrt(t_mech);       % [s] for the rotor to come to rest on the axis: 0.6 to 3 times this value
    s.a_start = 0.15/t_mech;            % [pu/s] acceleration of the imposed current
    s.k_theta = 0.9*sqrt(t_mech/(omega_b*s.i_start));   % [s] damping: the imposed current is set back by k_theta times the excess of speed
    s.w_release = 0.15;     % from this speed on the observer follows the back-EMF, no longer the imposed current
    s.w_hold = 0.2;         % speed of the imposed current until the loop closes
    s.w_low = 0.1;          % lowest speed in closed loop
    % injection
    s.u_inject = u_inject;  % amplitude of the voltage
    s.f_inject = f_inject;  % [Hz] its frequency; ten times the bandwidth that the current has meanwhile
    s.i_push = 0.5;         % current that turns the rotor a little, to tell north from south
    s.w_1 = 0.1;            % angle from the injection below this speed
    s.w_2 = 0.2;            % from the back-EMF above this one
    % regulators
    s.f_current = 200;      % [Hz] bandwidth of the current
    s.kp_w = 2*t_mech;      % speed
    s.ki_w = t_mech;        % [1/s]
    s.f_speed = 2.5;        % [Hz] filter of the speed
    s.ki_weak = 20;         % [1/s] field weakening
    s.u_margin = 0.95;      % share of the available voltage that the control uses
    % observer psm_obsv
    s.w_i = 628.3;          % [rad/s] bandwidth of the current
    s.w_chi = 30;           % [rad/s] of the auxiliary variable
    s.w_gamma = 60;         % [rad/s] of the speed
    s.k_psi = 0.2;          % correction of the flux; the loop is stable below 0.74 (note)
    s.w_emf = 10;           % [rad/s] alignment of the frame on the back-EMF, natural frequency
    s.w_follow = 10;        % [rad/s] on the imposed current
    s.w_saliency = 60;      % [rad/s] on the injection, for both observers
    % observer bemf_obsv_ipm
    s.fb_p = 0.2;           % feedback of the flux
    s.fb_comp = 1;          % 1: the angle that fb_p adds is given back, 0: it is not
    s.w_pll = omega_b;      % [rad/s] poles of its PLL: this value and four times as much
    % supervision
    s.quality = 0.9;        % smallest quality of the measured speed
    s.w_min = 0.04;         % below this speed the rotor is taken as still
    s.t_brake = 5*t_mech;   % [s] longest brake
    s.t_lost = 0.3;         % [s] speed or flux missing for this time: lost; found for this time: the loop closes
    s.n_tries = 5;          % attempts before the fault
end
