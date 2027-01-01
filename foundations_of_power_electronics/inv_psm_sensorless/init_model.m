% inv_psm_sensorless: sensorless drive of a permanent magnet synchronous machine, 288 kW, 15 r/min, 120 poles.
%
% Parameters in the struct param (setup_param.m), then the model. Choose here what to simulate; the code of the control is always the
% same.
%   case:      'rest', 'wind', 'coast', 'dip', 'slow_down', 'stop', 'resistance'
%   version:   1 little saliency (Ld/Lq = 0.74), 2 strong saliency (Ld/Lq = 0.42)
%   modules:   'igbt' 4 kHz, 'sic' 10 kHz
%   start:     'injection' or 'imposed' (current)
%   observer:  'psm_obsv' (equations of G. Cignali) or 'bemf_obsv_ipm' (of the library)
% After the simulation: plotting_results.m. Several cases in a row: run_cases.m.

clear;
addpath(genpath('C:\github\library'));
[model, options] = init_environment('inv_psm_sensorless');
assert(~isempty(which('bemf_obsv_ipm.c')), 'bemf_obsv_ipm.c is not on the path: the library is older than this observer');

param = setup_param('rest', 1, 'igbt', 'injection', 'psm_obsv');

open_system(model);
Simulink.importExternalCTypes(model, 'Names', {'psm_drive_output_t'});
