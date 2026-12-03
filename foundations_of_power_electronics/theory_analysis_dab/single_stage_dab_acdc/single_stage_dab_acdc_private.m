function prv = single_stage_dab_acdc_private()
%SINGLE_STAGE_DAB_ACDC_PRIVATE  Handles to the functions of ./private, for the live scripts of this folder.
%
%   prv = single_stage_dab_acdc_private()   one function handle per file of ./private: prv.ssdab_pwm_param,
%                                          prv.ssdab_ctrl_param, prv.ssdab_design, prv.ssdab_modulation, ...
%
%   The Live Editor runs a live script (init_model.m) from a temporary copy outside this folder, so ./private
%   is out of scope there. A function of this folder does see ./private, and a function handle keeps the
%   scope in which it was made: the scripts call prv.<name>(...) and run the same in the Live Editor and from
%   the Command Window. Same pattern as ../three_phase_dab/dab3_private.m and
%   ../single_phase_dab/single_phase_dab_private.m.

    files = dir(fullfile(fileparts(mfilename('fullpath')), 'private', '*.m'));
    prv = struct();
    for k = 1:numel(files)
        [~, name] = fileparts(files(k).name);
        prv.(name) = eval(['@' name]);      % made in this file: the handle points to ./private/<name>.m
    end
end
