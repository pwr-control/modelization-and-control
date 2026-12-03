function pwm = ssdab_pwm_param(pwm)
%SSDAB_PWM_PARAM  Steps of the PWM block (MATLAB Function ssdab_pwm, sample time pwm.tc).
%
%   pwm = ssdab_pwm_param(pwm)
%     in:  pwm.fs [Hz] switching frequency, pwm.t_dead [s] dead time, pwm.tc [s] solver step
%     out: adds pwm.Ts [s], pwm.Np (solver steps per switching period), pwm.Nd (dead time in steps)
%
%   The struct is read by the block through its mask (parameter pp = param.pwm): numeric fields only.
%   x and y move the edges of the secondary bridge in steps of 1/Np of the period.

    pwm.Ts = 1/pwm.fs;
    pwm.Np = round(pwm.Ts/pwm.tc);
    pwm.Nd = round(pwm.t_dead/pwm.tc);
    if abs(pwm.Np*pwm.tc - pwm.Ts) > 1e-6*pwm.Ts
        error('ssdab_pwm_param:tc', 'Ts = %g s is not a whole number of solver steps (tc = %g s)', pwm.Ts, pwm.tc);
    end
    if mod(pwm.Np, 2) ~= 0
        error('ssdab_pwm_param:Np', 'Np = %d steps per period must be even (two half periods)', pwm.Np);
    end
    if abs(pwm.Nd*pwm.tc - pwm.t_dead) > 0.01*pwm.t_dead
        warning('ssdab_pwm_param:dead', 'dead time %.0f ns rounded to %d steps = %.0f ns', pwm.t_dead*1e9, ...
            pwm.Nd, pwm.Nd*pwm.tc*1e9);
    end
    fprintf(['PWM: fs = %.0f kHz, %d solver steps of %.1f ns per period, dead time %.0f ns = %d steps; ' ...
        'resolution of x and y 1/%d = %.2f deg of the period\n'], pwm.fs/1e3, pwm.Np, pwm.tc*1e9, ...
        pwm.Nd*pwm.tc*1e9, pwm.Nd, pwm.Np, 360/pwm.Np);
end
