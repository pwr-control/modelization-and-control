#!/usr/bin/env python3
"""
test_mfcn.py - runs the code of the two MATLAB Function blocks (../tools/mfcn_src/ssdab_control.m and
ssdab_pwm.m) in Octave and compares it with the copies in the twin (ctrl_step, pwm_step) on the same
inputs: 6000 control calls (grid voltage with an amplitude, frequency and phase error and noise, output
voltage with a 100 Hz ripple and a 4 V step, enable after 2 ms) and 300 switching periods of the PWM
(both modes, a polarity change and an enable gap). Needs octave on the path.
"""
import os
import subprocess
import sys
import tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ssdab_twin as T
SRC = os.path.join(os.path.dirname(HERE), "tools", "mfcn_src")
os.chdir(tempfile.mkdtemp(prefix="ssdab_mfcn_"))
p = T.default_param(); p['t_enable'] = 2e-3
d = T.derived(p); P = T.pack(d); notch = d['notch']
Tc = d['Tc']; w0 = d['w0']; V1 = d['V1']
N = 6000
k = np.arange(N)
rng = np.random.default_rng(1)
vac = 1.03*V1*np.sin(1.004*w0*(k - 1)*Tc + 0.4) + 3*rng.standard_normal(N)
vac[0] = 0.0
vdc = 60 + 1.5*np.sin(2*np.pi*100*k*Tc) - 4*(k*Tc > 0.05) + 0.2*rng.standard_normal(N)
vdc[0] = d['vdc0']
# --- python
cst = np.zeros(T.N_CS); cst[T.CS_TH] = -2*Tc*w0; cst[T.CS_X1] = V1*np.sin(cst[T.CS_TH]); cst[T.CS_X2] = -V1*np.cos(cst[T.CS_TH])
cst[T.CS_W] = w0; cst[T.CS_POL] = 1.0
cst[T.CS_S2] = (notch[2] - notch[4])*d['vdc0']; cst[T.CS_S1] = (notch[1] - notch[3])*d['vdc0'] + cst[T.CS_S2]; cst[T.CS_IV] = d['A0']
cout = np.zeros(T.N_CO)
py = np.zeros((N, 11))
for i in range(N):
    T.ctrl_step(vac[i], vdc[i], P, notch, cst, cout)
    py[i] = [cout[T.CO_A], cout[T.CO_X], cout[T.CO_Y], cout[T.CO_MODE], cout[T.CO_IREF], cout[T.CO_VDCF], cout[T.CO_VAMP],
             cout[T.CO_TH], cout[T.CO_W], cout[T.CO_POL], cout[T.CO_EN]]
# --- PWM: m from the control outputs, one new m every Nc steps, run 300 switching periods
Np, Nd, Nc = d['Np'], d['Nd'], d['Nc']
nper = 300; nst = nper*Np
mseq = np.zeros((nst, 4))
i0 = 2000   # take control outputs from the middle of the run (enabled, both modes)
for s in range(nst):
    j = i0 + s//Nc
    mseq[s] = [py[j, 1], py[j, 2], py[j, 9], py[j, 10]]
# include a polarity change and an enable gap
mseq[nst//3:nst//3 + 3*Np, 3] = 0.0
mseq[nst//2:, 2] = -1.0
pst = np.zeros(12); g = np.zeros(8); pyg = np.zeros((nst, 8))
for s in range(nst):
    T.pwm_step(s, Np, Nd, mseq[s, 0], mseq[s, 1], mseq[s, 2], mseq[s, 3], pst, g)
    pyg[s] = g
np.savetxt('in_ctrl.txt', np.c_[vac, vdc], fmt='%.17g')
np.savetxt('in_pwm.txt', mseq, fmt='%.17g')
pc = dict(Tc=Tc, w0=w0, V1=V1, k_sogi=p['k_sogi'], kp_pll=d['kp_pll'], ki_pll=d['ki_pll'],
          notch_b0=notch[0], notch_b1=notch[1], notch_b2=notch[2], notch_a1=notch[3], notch_a2=notch[4],
          vdc0=d['vdc0'], vdc_ref=d['vdc_ref'], kp_v=d['kp_v'], ki_v=d['ki_v'], A_max=d['A_max'], A0=d['A0'],
          t_adv=d['t_adv_ctrl'], Ceq_ac=d['Ceq_ac'], Lk=d['Lk'], n=d['n'], Z=d['Z'], vdc_min=d['vdc_min'],
          v_hyst=d['v_hyst'], v_zc=d['v_zc'], t_enable=d['t_enable'])
with open('run_m.m', 'w') as f:
    f.write("addpath('%s');\n" % SRC)
    for kk, v in pc.items():
        f.write("pc.%s = %.17g;\n" % (kk, v))
    f.write("pp.Np = %d; pp.Nd = %d;\n" % (Np, Nd))
    f.write("u = load('in_ctrl.txt'); N = size(u, 1); out = zeros(N, 11);\n"
            "for i = 1:N\n  [m, clog] = ssdab_control(u(i,1), u(i,2), pc); out(i,:) = clog';\nend\n"
            "save('-ascii', '-double', 'out_ctrl.txt', 'out');\n"
            "ms = load('in_pwm.txt'); ns = size(ms, 1); G = zeros(ns, 8);\n"
            "for i = 1:ns\n  G(i,:) = ssdab_pwm(ms(i,:)', pp)';\nend\n"
            "save('-ascii', 'out_pwm.txt', 'G');\n")
r = subprocess.run(['octave', '--no-gui', '-q', 'run_m.m'], capture_output=True, text=True, timeout=1200)
print(r.stdout[-2000:], r.stderr[-2000:])
mo = np.loadtxt('out_ctrl.txt'); mg = np.loadtxt('out_pwm.txt')
names = ['A', 'x', 'y', 'mode', 'iref', 'vdc_f', 'vamp', 'theta', 'w', 'pol', 'en']
for j, nme in enumerate(names):
    dmax = np.max(np.abs(mo[:, j] - py[:, j])); print(f"control {nme:6s}: max |MATLAB - Python| = {dmax:.3e}")
print("mode 1 calls", np.sum(py[:, 3] == 1), "mode 2 calls", np.sum(py[:, 3] == 2), "en=1 calls", np.sum(py[:, 10] == 1))
print("PWM gates: steps", nst, "mismatches", int(np.sum(mg != pyg)), "gate high fractions", np.round(pyg.mean(axis=0), 3))
