function g = ssdab_pwm(m, pp)
%SSDAB_PWM  Gate signals of the single-stage DAB AC/DC converter, with dead time.
%
%   MATLAB Function block, discrete, sample time pp.tc (the step of the power-stage solver).
%   Input:     m = [x; y; pol; en] from ssdab_control (latched at the start of each switching period)
%   Parameter: pp = param.pwm (numeric struct): Np steps per switching period, Nd steps of dead time
%   Output:    g = gate signals [S1a; S1b; S2a; S2b; S3; S4; S5; S6] (1 = on)
%
%   Fig. 3 of the paper, period Ts = Np steps, k = 0 ... Np-1:
%   - ac side (half bridge of two bidirectional switches, each an anti-series MOSFET pair):
%       vac > 0 (pol = 1):  S1a on in the first half, S2a in the second half, S1b and S2b always on;
%       vac < 0 (pol = -1): S2b on in the first half, S1b in the second half, S1a and S2a always on.
%     The always-on devices carry the current through their channel (the body diode is in parallel).
%   - secondary full bridge: leg c (S5 upper, S6 lower) high on [x, 0.5 + x) Ts, leg d (S3 upper,
%     S4 lower) high on [1 - y, 1.5 - y) Ts, so vcd = +Vdc on [0.5 - y, 0.5 + x) Ts and -Vdc on
%     [1 - y, 1 + x) Ts. Leg d makes the leading edges of the pulses, leg c the trailing edges.
%   - en = 0 (start, zero crossing): the four secondary devices and the high-frequency primary devices
%     are off; the polarity devices stay on.
%   Dead time: a gate goes high when its ideal command has been high for more than Nd steps.
%
%   claude_analysis/ssdab_twin.py has a Python copy of this code (pwm_step): same gates.

persistent k lat cnt
if isempty(k)
    k   = 0;
    lat = [0; 0; 1; 0];
    cnt = zeros(8, 1);
end
Np = pp.Np;
if k == 0
    lat = m;                                    % x, y, pol, en of this switching period
end
x  = lat(1);
y  = lat(2);
on = lat(4) > 0.5;
half  = floor(Np/2);
first = k < half;
kc_on  = mod(floor(x*Np + 0.5), Np);            % leg c rises at x Ts
kd_on  = mod(floor((1 - y)*Np + 0.5), Np);      % leg d rises at (1 - y) Ts
c_high = in_window(k, kc_on, half, Np);
d_high = in_window(k, kd_on, half, Np);

gi = zeros(8, 1);
if lat(3) > 0
    gi(1) = double(first && on);                % S1a
    gi(2) = 1;                                  % S1b
    gi(3) = double(~first && on);               % S2a
    gi(4) = 1;                                  % S2b
else
    gi(1) = 1;
    gi(2) = double(~first && on);
    gi(3) = 1;
    gi(4) = double(first && on);
end
if on
    gi(5) = double(d_high);                     % S3: leg d upper
    gi(6) = double(~d_high);                    % S4
    gi(7) = double(c_high);                     % S5: leg c upper
    gi(8) = double(~c_high);                    % S6
end

g = zeros(8, 1);
for j = 1:8
    if gi(j) > 0.5
        cnt(j) = min(cnt(j) + 1, 1e9);
    else
        cnt(j) = 0;
    end
    g(j) = double(cnt(j) > pp.Nd);
end

k = k + 1;
if k >= Np
    k = 0;
end
end


function h = in_window(k, a, w, Np)
%IN_WINDOW  true when the step k (0 ... Np-1) is in the window [a, a + w) taken modulo Np.
e = a + w;
if e <= Np
    h = (k >= a) && (k < e);
else
    h = (k >= a) || (k < e - Np);
end
end
