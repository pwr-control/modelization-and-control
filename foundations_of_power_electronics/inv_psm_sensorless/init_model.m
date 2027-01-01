% inv_psm_sensorless: sensorless drive of a permanent magnet synchronous machine, 288 kW, 15 r/min, 120 poles.
%
% Parameters in the struct param (setup_param.m), then the model. Choose here what to simulate and with which version of the
% machine: the code of the control is the same.
%   case:     'rest', 'wind', 'coast', 'dip', 'slow_down', 'stop'
%   version:  1 little saliency (Ld/Lq = 0.74), start from rest with an imposed current
%             2 strong saliency (Ld/Lq = 0.42), start from rest with the injection of a voltage at 500 Hz
% After the simulation: plotting_results.m. All the cases in a row: run_cases.m.

clear;
addpath(genpath('C:\github\library'));
[model, options] = init_environment('inv_psm_sensorless');

param = setup_param('rest', 1);

open_system(model);
Simulink.importExternalCTypes(model, 'Names', {'psm_drive_output_t'});
