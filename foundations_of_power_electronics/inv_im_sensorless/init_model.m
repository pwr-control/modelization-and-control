% inv_im_sensorless: sensorless drive of a fan with a standard induction motor of 22 kW, 4 poles.
%
% Parameters in the struct param (setup_param.m), then the model. Choose here what to simulate and with which motor: the
% control does not change, it only reads another nameplate.
%   case:   'rest', 'identify', 'wind', 'coast', 'dip', 'slow_down'
%   motor:  'ABB M3BP IE2', 'ABB M3BP IE3', 'WEG W22 IE2', 'WEG W22 IE3', 'WEG W22 IE4', 'Cantoni 3SIE IE3'
% After the simulation: plotting_results.m. All the cases in a row: run_cases.m.

clear;
addpath(genpath('C:\github\library'));
[model, options] = init_environment('inv_im_sensorless');

param = setup_param('rest', 'ABB M3BP IE3');

open_system(model);
Simulink.importExternalCTypes(model, 'Names', {'im_drive_output_t', 'im_pwm_output_t'});
