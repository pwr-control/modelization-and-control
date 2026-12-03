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
