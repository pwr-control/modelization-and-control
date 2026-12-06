function emu = grid_emulator_param(application_voltage, f_nom, pwr_nom, ucc, ur, fault)
%GRID_EMULATOR_PARAM  Data of the three-phase grid emulator of single_phase_afe.slx (block
%   three_phase_voltage_source_with_frt_emulator of the library), of the transformer impedance behind it
%   and of its fault generator.
%
%   emu = grid_emulator_param(application_voltage, f_nom, pwr_nom, ucc, ur, fault)
%     application_voltage : [V] rms line-to-line (690, 480, 400)
%     f_nom               : [Hz]
%     pwr_nom             : [VA] rated power of the transformer that feeds the AFE (bases of the grid
%                           currents and of the transformer impedance)
%     ucc                 : [%] short-circuit voltage of the transformer (uk)
%     ur                  : [%] resistive part of ucc (load losses at rated current / pwr_nom)
%     fault               : struct of the fault test (see grid_fault_param), stored in emu.frt
%
%   Local replacement of grid_three_phase_emulator (object with the transformer model) + frt_settings +
%   grid_fault_generator + the SOF_50Hz entry of setup_global_filters: same numbers and the same field
%   names where the model reads them. Fields read by single_phase_afe.slx:
%     fgrid_nom, omega_grid_nom, us_nom, Vemu_ref_norm, up_xi_pu_ref, up_eta_pu_ref, un_xi_pu_ref,
%     un_eta_pu_ref, u2bez, L_eq, R_eq, sof_50Hz.A, sof_50Hz.B, sof_50Hz.C, frt.* (grid_fault_param)
%
%   Bases: u2bez = application_voltage*sqrt(2/3) is the peak phase-to-neutral voltage (563.4 V at 690 V),
%   the base of the grid voltages acquired by the PLL; i2bez the peak phase current at pwr_nom.
%
%   Transformer impedance: the emulator is an ideal source; the short-circuit impedance of the transformer,
%   referred to the low-voltage side, is in the model as three inductors with series resistance (blocks
%   Ltr_a, Ltr_b, Ltr_c of the subsystem grid, between grid_emulator and threephase_vi_measures):
%     Z_base = application_voltage^2/pwr_nom,  R_eq = ur/100*Z_base,  L_eq = sqrt(ucc^2 - ur^2)/100*Z_base/omega
%   so the grid measurements (PLL, power meter, logged ug_abc) are at the AFE side of the transformer.

    emu.name = sprintf('grid_%dV_%dkVA', application_voltage, round(pwr_nom/1e3));
    emu.application_voltage = application_voltage;
    emu.us_nom = application_voltage;                       % [V] rms line-to-line (legacy us_primary_nom)
    emu.fgrid_nom = f_nom;                                  % [Hz]
    emu.omega_grid_nom = 2*pi*f_nom;                        % [rad/s]
    emu.pwr_nom = pwr_nom;                                  % [VA]
    emu.is_nom = pwr_nom/sqrt(3)/application_voltage;       % [A] rms phase current at pwr_nom

    % bases of the grid quantities (secondary side of the legacy transformer object = the grid itself)
    emu.u2bez = application_voltage*sqrt(2/3);              % [V] peak phase-to-neutral
    emu.i2bez = emu.is_nom*sqrt(2);                         % [A] peak
    emu.ugrid_bez = emu.u2bez;
    emu.igrid_bez = emu.i2bez;

    % voltage reference of the emulator: 1 pu of u2bez, positive sequence on xi, no negative sequence
    emu.ugrid_factor = 1;
    emu.Vemu_ref = application_voltage/sqrt(3)*emu.ugrid_factor;    % [V] rms phase-to-neutral
    emu.Vemu_ref_norm = emu.Vemu_ref*sqrt(2)/emu.u2bez;             % [pu] = 1
    emu.up_xi_pu_ref = 1;
    emu.up_eta_pu_ref = 0;
    emu.un_xi_pu_ref = 0;
    emu.un_eta_pu_ref = 0;

    % short-circuit impedance of the transformer per phase (LV side), in the model between the emulator and
    % the grid measurements
    if ur >= ucc
        error('grid_emulator_param: ur (%g %%) must be smaller than ucc (%g %%)', ur, ucc);
    end
    emu.ucc = ucc;                                                              % [%]
    emu.ur = ur;                                                                % [%]
    emu.ux = sqrt(ucc^2 - ur^2);                                                % [%] reactive part
    emu.Z_base = application_voltage^2/pwr_nom;                                 % [Ohm] per phase (star)
    emu.R_eq = ur/100*emu.Z_base;                                               % [Ohm]
    emu.X_eq = emu.ux/100*emu.Z_base;                                           % [Ohm] at f_nom
    emu.L_eq = emu.X_eq/emu.omega_grid_nom;                                     % [H]
    emu.i_sc = application_voltage/sqrt(3)/(ucc/100*emu.Z_base);                % [A] rms, three-phase fault at the LV side

    % second-order filter 1/(tau*s + 1)^2 at 50 Hz on the amplitude ramps of the emulator (legacy
    % filters.afe.SOF_50Hz.ss_c): controllable canonical realization, continuous time
    tau = 1/(2*pi*50);
    emu.sof_50Hz.fcut = 50;                                 % [Hz]
    emu.sof_50Hz.tau = tau;                                 % [s]
    emu.sof_50Hz.A = [-2/tau, -1/tau^2; 1, 0];
    emu.sof_50Hz.B = [1; 0];
    emu.sof_50Hz.C = [0, 1/tau^2];
    emu.sof_50Hz.D = 0;

    % fault test of the emulator
    emu.frt = fault;

    fprintf('Grid emulator: %s, %.0f Hz, u2bez = %.1f V, i2bez = %.1f A\n', emu.name, f_nom, emu.u2bez, emu.i2bez);
    fprintf('Transformer impedance per phase: ucc = %.1f %%, ur = %.2f %% -> R_eq = %.2f mOhm, L_eq = %.1f uH (X/R = %.1f), short-circuit current %.1f kA\n', ...
        ucc, ur, emu.R_eq*1e3, emu.L_eq*1e6, emu.X_eq/emu.R_eq, emu.i_sc/1e3);
    fprintf('Fault test: %s, enable_frt_1 = %d, enable_frt_2 = %d, amplitudes [%.3f %.3f %.3f], phase shift %.3f rad, from %.3f s to %.3f s\n', ...
        fault.kind, fault.enable_frt_1, fault.enable_frt_2, fault.Amplitude_U, fault.Amplitude_V, fault.Amplitude_W, ...
        fault.Phase_shift, fault.start_time_LVRT, fault.end_time_LVRT);
    fprintf('---------------------------\n');
end
