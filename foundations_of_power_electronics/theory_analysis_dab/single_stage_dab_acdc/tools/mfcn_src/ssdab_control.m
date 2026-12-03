function [m, clog] = ssdab_control(vac, vdc, pc)
%SSDAB_CONTROL  Control of the single-stage DAB AC/DC converter of Sha, Zhang, Zhang, "A Single-Stage
%   Dual-Active-Bridge AC-DC Converter Employing Mode Transition Based on Real-Time Calculation",
%   IEEE TPEL 36(9), 2021, pp. 10081-10088.
%
%   MATLAB Function block, discrete, sample time pc.Tc (50 kHz). There is no current loop: the shape of
%   the grid current comes from the modulation (iref = A |sin|), the voltage loop sets only A.
%
%   Inputs (one control period old: a unit delay is in front of the block, as the ADC + computation delay):
%     vac   voltage across C1 + C2, i.e. the ac side of the half bridge [V]
%     vdc   output voltage (C3) [V]
%   Parameter (numeric struct, built by init_model.m as param.ctrl.mlf):
%     pc
%   Outputs:
%     m     [x; y; pol; en] to the PWM block (ssdab_pwm)
%     clog  [A; x; y; mode; iref; vdc_f; vamp; theta; w; pol; en] for the scopes and the logging
%
%   Steps (equation numbers of the paper):
%     1. PLL: SOGI quadrature generator + synchronous-frame PI -> angle theta, amplitude vamp of vac;
%     2. voltage loop: notch at 2 fg on vdc, PI with clamping anti-windup -> A in [0, A_max];
%     3. real-time modulation (ssdab_modulation): iref = A |sin(theta_m)| (3), radius C (6), angle phi on
%        the ZVS boundary of the primary (11) with Ip.zvs of (7), x and y from (4) (mode 1) or (5)
%        (mode 2), clamps (12); theta_m is theta advanced to the middle of the next control period;
%     4. polarity of the ac-side switches from the sign of vac (hysteresis), switching stopped while
%        |vac| < v_zc (near the zero crossing the secondary pulses become shorter than the dead time).
%   x, y are the two phase shifts per unit of the switching period Ts (positive pulse of the secondary
%   bridge from (0.5 - y) Ts to (0.5 + x) Ts, negative pulse half a period later).
%
%   claude_analysis/ssdab_twin.py has a Python copy of this code (ctrl_step, modulation): same numbers.

persistent x1 x2 th w ipll s1 s2 iv pol ncall
if isempty(x1)
    % states "before the first call" (t = 0): the call at t = k Tc uses the sample of t = (k-1) Tc
    th    = -2*pc.Tc*pc.w0;
    x1    = pc.V1*sin(th);
    x2    = -pc.V1*cos(th);
    w     = pc.w0;
    ipll  = 0;
    s2    = (pc.notch_b2 - pc.notch_a2)*pc.vdc0;          % notch at the dc steady state of vdc0
    s1    = (pc.notch_b1 - pc.notch_a1)*pc.vdc0 + s2;
    iv    = pc.A0;                                         % integrator at the A of the initial load
    pol   = 1;
    ncall = 0;
end
Tc = pc.Tc;

% --- 1. PLL: SOGI (forward Euler, then the quadrature state with the new x1) + PI on the phase error
th = th + Tc*w;
if th >= 2*pi
    th = th - 2*pi;
end
x1   = x1 + Tc*(pc.k_sogi*w*(vac - x1) - w*x2);
x2   = x2 + Tc*w*x1;
vamp = sqrt(x1*x1 + x2*x2);
err  = (x1*cos(th) + x2*sin(th))/max(vamp, 0.1*pc.V1);    % sin of the phase error, normalized
ipll = ipll + pc.ki_pll*Tc*err;
w    = pc.w0 + pc.kp_pll*err + ipll;

% --- 2. voltage loop: notch at 2 fg (direct form II transposed), PI with clamping anti-windup
vdc_f = pc.notch_b0*vdc + s1;
s1    = pc.notch_b1*vdc - pc.notch_a1*vdc_f + s2;
s2    = pc.notch_b2*vdc - pc.notch_a2*vdc_f;
e     = pc.vdc_ref - vdc_f;
Au    = pc.kp_v*e + iv;
A     = min(max(Au, 0), pc.A_max);
if ~((Au > pc.A_max && e > 0) || (Au < 0 && e < 0))
    iv = iv + pc.ki_v*Tc*e;
end

% --- 3. modulation: angle advanced to the middle of the control period in which x, y are used
thm  = th + w*pc.t_adv*Tc;
s    = abs(sin(thm));
vabs = vamp*s;
[x, y, md] = ssdab_modulation(A, s, vabs, vdc, pc);

% --- 4. polarity (hysteresis) and zero-crossing block
if vac > pc.v_hyst
    pol = 1;
elseif vac < -pc.v_hyst
    pol = -1;
end
t_now = ncall*Tc;
en = 0;
if t_now >= pc.t_enable && abs(vac) > pc.v_zc && A > 0
    en = 1;
end
ncall = ncall + 1;

m    = [x; y; pol; en];
clog = [A; x; y; md; A*s; vdc_f; vamp; th; w; pol; en];
end


function [x, y, md] = ssdab_modulation(A, s, vabs, vdc, pc)
%SSDAB_MODULATION  Real-time x, y of the paper. A: amplitude of iref; s = |sin(theta_m)|; vabs = |vac|;
%   pc: the parameters of the control block. Mode 1 (circle, (4)) when its x >= 0, else mode 2
%   (hyperbola, (5)). The local function of tools/mfcn_src/ssdab_control.m (MATLAB Function block) and
%   private/ssdab_modulation.m (design figures of the init) are the same code: tools/check_model.py checks it.
iref = A*s;                                   % (3)
Ip   = vabs*sqrt(pc.Ceq_ac/pc.Lk);            % (7): current needed for ZVS of the primary
nV   = pc.n*max(vdc, pc.vdc_min);             % secondary voltage seen from the primary
% mode 1: radius (6), angle (11) on the ZVS boundary, arcsin saturated
c1 = sqrt(max(0.125 - iref, 0));
if c1 > 1e-9
    a1  = (pc.Z*Ip - 0.25*vabs)/(sqrt(2)*c1*nV);
    a1  = min(max(a1, -1), 1);
    ph1 = asin(a1) - 0.75*pi;                 % in [-5 pi/4, -pi/4]: (12) holds
else
    ph1 = -0.75*pi;
end
x  = c1*cos(ph1) + 0.25;                      % (4)
y  = c1*sin(ph1) + 0.25;
md = 1;
if x < 0
    % mode 2: radius (6), angle (11), clamp (12)
    c2 = sqrt(max(iref, 0));
    if c2 > 1e-9
        ph2 = 2*atan((0.25*vabs - pc.Z*Ip)/(c2*nV)) - 0.5*pi;
    else
        ph2 = -0.25*pi;
    end
    ph2 = min(max(ph2, -0.25*pi), 0.25*pi);
    x  = c2/cos(ph2) - 0.25;                  % (5)
    y  = c2*tan(ph2) + 0.25;
    md = 2;
end
end
