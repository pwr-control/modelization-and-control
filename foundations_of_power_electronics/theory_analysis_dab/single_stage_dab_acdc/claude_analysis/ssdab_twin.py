#!/usr/bin/env python3
"""
ssdab_twin.py - switched simulation of the single-stage DAB AC/DC converter of
D. Sha, D. Zhang, J. Zhang, IEEE TPEL 36(9), 2021, pp. 10081-10088, with the same circuit, the same
numbers and the same control code as the Simulink model ../single_stage_dab_acdc.slx (init_model.m).

Circuit (Fig. 1 of the paper): grid -> L1 -> split capacitors C1, C2 and a half bridge of two
bidirectional switches (anti-series MOSFET pairs S1a-S1b, S2a-S2b) -> leakage inductance Lk ->
magnetizing inductance Lm and ideal transformer n:1 -> full bridge S3..S6 -> C3 and the load.
Each MOSFET is an ideal switch (Ron / Goff) with its body diode (piecewise linear) and a linear
output capacitance Coss in parallel, as in the Simscape model (Foundation Switch, Diode, Capacitor).

Numerical method: modified nodal analysis with backward Euler at the fixed step tc, the method of
the Simscape local solver; the states of the diodes are iterated in each step until they agree with
the solution. The control is a copy of the MATLAB Function blocks (../tools/mfcn_src):
  ssdab_control  (50 kHz): SOGI PLL, 100 Hz notch + PI voltage loop -> A, real-time x, y of
                 (3)-(6), (11), (4)/(5), (12), polarity and zero-crossing block
  ssdab_pwm      (tc):     gate signals of the eight MOSFETs with dead time
The measurements reach the control through a unit delay of one control period, as in the model, and
the control and the PWM also run at t = 0, as in Simulink. test_mfcn.py runs the .m files in Octave
on the same inputs: same numbers.

Parameter names of the twin -> init_model.m: R_load1 -> param.load.R_base, R_load2 -> R_step,
t_load_on / t_load_off -> t_on / t_off, t_adv_ctrl -> param.ctrl.t_adv, Ron_p ... Coss_s ->
param.dev.primary / secondary, the rest with the same name in param.hw, param.ctrl, param.pwm.
"""
import numpy as np
from numba import njit

# ----------------------------------------------------------------------------- parameters
def default_param():
    """Numbers of the paper (Table III) and the estimates used where the paper gives none."""
    p = dict(
        # timing
        tc=25e-9,              # solver step [s]
        fs=100e3,              # switching frequency [Hz]
        f_ctrl=50e3,           # control (sampling) frequency [Hz]
        t_dead=200e-9,         # dead time [s]
        # grid
        Vg_rms=220.0, fg=50.0,
        # input filter
        L1=100e-6, R1=50e-3,   # R1: estimate
        C1=10e-6, C2=10e-6, rC=10e-3,   # rC: ESR estimate
        # transformer (all referred to the primary)
        Lk=10e-6, Rk=40e-3,    # Rk: windings, estimate
        Lm=121e-6, n=2.8,
        # output
        C3=30.12e-3, rC3=5e-3,
        # primary MOSFETs C3M0030090K (datasheet rev. 07): 30 mOhm typ 25 degC; body diode 4.5 V at 17.5 A
        Ron_p=30e-3, Vf_p=3.0, Rd_p=86e-3, Coss_p=200e-12,
        # secondary MOSFETs IPT015N10N5: 1.5 mOhm max; body diode 0.85 V typ; Qoss(60 V) ~ 235 nC
        Ron_s=1.5e-3, Vf_s=0.7, Rd_s=2e-3, Coss_s=3.9e-9,
        rCoss=1e-3, Goff=1e-8,
        # load: R_load1 always, R_load2 between t_load_on and t_load_off (bench of init_model.m)
        R_load1=10.0, R_load2=5.625, t_load_on=0.15, t_load_off=1e3,
        vdc0=60.0,
        # control
        vdc_ref=60.0,
        fc_v=15.0,             # crossover of the voltage loop [Hz]
        pm_zero=4.0,           # PI zero at fc_v / pm_zero
        A_max=0.125,
        A0=None,               # initial integrator: None -> from the initial load
        f_notch=100.0, Q_notch=1.0,
        k_sogi=np.sqrt(2.0), f_pll=20.0, zeta_pll=0.7071,
        Ceq_ac=1.0e-9,         # ZVS margin of (7): Ip.zvs = |vac| sqrt(Ceq_ac/Lk); 1.0 nF fits Fig. 9
        zvs_dt=0.0,            # 1: in mode 1 the margin also covers the dead time, + n vdc t_dead / Lk (test of
                               # ../README.md, "ZVS of the primary": NOT in the model, which has the paper's margin)
        v_zc=10.0,             # |vac| below which the switching stops [V]
        v_hyst=0.5,            # polarity hysteresis [V]
        vdc_min=10.0,
        t_adv_ctrl=1.5,        # angle advance of the modulation, in control periods
        t_enable=0.0,
        # run
        t_end=0.3, dec=40,      # log every dec steps
        t_fine=(0.0, 0.0),      # ... and every step in this window [s]
        max_iter=12,
    )
    return p


def derived(p):
    """Gains and filter coefficients (the same formulas as the MATLAB init)."""
    d = dict(p)
    Tc = 1.0/p["f_ctrl"]
    V1 = np.sqrt(2.0)*p["Vg_rms"]
    w0 = 2*np.pi*p["fg"]
    nV = p["n"]*p["vdc_ref"]
    Z = 2*p["fs"]*p["Lk"]
    d["V1"], d["w0"], d["Tc"], d["Z"] = V1, w0, Tc, Z
    # plant of the voltage loop: io = n V1 A / (4 fs Lk) -> Vdc/A = k_io R/(1 + s R C3)
    d["k_io"] = p["n"]*V1/(4*p["fs"]*p["Lk"])
    wc = 2*np.pi*p["fc_v"]
    d["kp_v"] = wc*p["C3"]/d["k_io"]                 # |kp k_io/(s C3)| = 1 at wc
    d["ki_v"] = d["kp_v"]*wc/p["pm_zero"]
    # notch, bilinear with prewarping at f_notch
    wn = 2*np.pi*p["f_notch"]
    K = wn/np.tan(wn*Tc/2)
    D = K*K + wn/p["Q_notch"]*K + wn*wn
    b0 = (K*K + wn*wn)/D
    b1 = 2*(wn*wn - K*K)/D
    a2 = (K*K - wn/p["Q_notch"]*K + wn*wn)/D
    d["notch"] = np.array([b0, b1, b0, b1, a2])     # b0 b1 b2 a1 a2 (a1 = b1)
    # PLL: closed loop s^2 + kp s + ki, normalized phase error
    wn_pll = 2*np.pi*p["f_pll"]
    d["kp_pll"] = 2*p["zeta_pll"]*wn_pll
    d["ki_pll"] = wn_pll**2
    # initial A from the initial load (lossless)
    if p["A0"] is None:
        P0 = p["vdc0"]**2/p["R_load1"]
        d["A0"] = 4*p["fs"]*p["Lk"]*P0/(nV*V1)
    d["Np"] = int(round(1.0/(p["fs"]*p["tc"])))
    d["Nd"] = int(round(p["t_dead"]/p["tc"]))
    d["Nc"] = int(round(Tc/p["tc"]))
    return d


# parameter vector for the jitted code
NAMES = ["tc", "fs", "Tc", "V1", "w0", "L1", "R1", "C1", "C2", "rC", "Lk", "Rk", "Lm", "n", "C3", "rC3",
         "Ron_p", "Vf_p", "Rd_p", "Coss_p", "Ron_s", "Vf_s", "Rd_s", "Coss_s", "rCoss", "Goff",
         "R_load1", "R_load2", "t_load_on", "t_load_off", "vdc0",
         "vdc_ref", "kp_v", "ki_v", "A_max", "A0", "k_sogi", "kp_pll", "ki_pll", "Ceq_ac", "v_zc", "v_hyst",
         "vdc_min", "t_adv_ctrl", "t_enable", "Z", "zvs_dt", "t_dead"]
IX = {k: i for i, k in enumerate(NAMES)}


def pack(d):
    v = np.array([float(d[k]) for k in NAMES])
    return v


# ----------------------------------------------------------------------------- control (copy of tools/mfcn_src/ssdab_control.m)
# state vector of the control
CS_X1, CS_X2, CS_TH, CS_W, CS_IPLL, CS_S1, CS_S2, CS_IV, CS_POL, CS_N = range(10)
N_CS = 10
# outputs
CO_X, CO_Y, CO_POL, CO_EN, CO_A, CO_TH, CO_MODE, CO_VDCF, CO_VAMP, CO_IREF, CO_W = range(11)
N_CO = 11


@njit(cache=True)
def circle(iref, vabs, nV, Z, Ip):
    """Mode 1: radius (6), angle (11) on the ZVS boundary with the current Ip, arcsin saturated, x and y of (4)."""
    c1 = np.sqrt(max(0.125 - iref, 0.0))
    if c1 > 1e-9:
        a1 = (Z*Ip - 0.25*vabs)/(np.sqrt(2.0)*c1*nV)
        a1 = min(max(a1, -1.0), 1.0)
        ph1 = np.arcsin(a1) - 0.75*np.pi          # in [-5pi/4, -pi/4]: (12) holds
    else:
        ph1 = -0.75*np.pi
    return c1*np.cos(ph1) + 0.25, c1*np.sin(ph1) + 0.25


@njit(cache=True)
def modulation(A, s, vabs, vdc, Z, Lk, n, Ceq_ac, vdc_min, zvs_dt, t_dead):
    """Real-time x, y of the paper: (3) iref = A s, (6) radius C, (11) angle phi from the ZVS
    boundary (10) with Ip.zvs of (7), (4) / (5), clamps (12). Mode 1 if x of (4) >= 0.
    zvs_dt = 1 (not in the model): in mode 1 the ZVS current gets + n vdc t_dead / Lk, so that the current
    of the primary is still negative at the end of its dead time (../README.md, "ZVS of the primary"); the
    mode is still chosen with the margin of (7), and x can then become slightly negative near the boundary.
    Returns x, y, mode (1, 2)."""
    iref = A*s
    Ip = vabs*np.sqrt(Ceq_ac/Lk)
    nV = n*max(vdc, vdc_min)
    # mode 1: circle
    x1, y1 = circle(iref, vabs, nV, Z, Ip)
    if x1 >= 0.0:
        if zvs_dt > 0.0:
            x1, y1 = circle(iref, vabs, nV, Z, Ip + nV*t_dead/Lk)
        return x1, y1, 1
    # mode 2: hyperbola
    c2 = np.sqrt(max(iref, 0.0))
    if c2 > 1e-9:
        ph2 = 2.0*np.arctan((0.25*vabs - Z*Ip)/(c2*nV)) - 0.5*np.pi
    else:
        ph2 = -0.25*np.pi
    ph2 = min(max(ph2, -0.25*np.pi), 0.25*np.pi)
    x2 = c2/np.cos(ph2) - 0.25
    y2 = c2*np.tan(ph2) + 0.25
    return x2, y2, 2


@njit(cache=True)
def ctrl_step(vac, vdc, P, notch, st, out):
    """One call of the control at f_ctrl with the samples of the previous control period
    (copy of tools/mfcn_src/ssdab_control.m)."""
    Tc = P[2]
    w0 = P[4]
    # --- PLL: SOGI quadrature generator + synchronous frame PI
    th = st[CS_TH] + Tc*st[CS_W]
    if th >= 2*np.pi:
        th -= 2*np.pi
    w = st[CS_W]
    k = P[36]
    x1 = st[CS_X1] + Tc*(k*w*(vac - st[CS_X1]) - w*st[CS_X2])
    x2 = st[CS_X2] + Tc*w*x1
    vamp = np.sqrt(x1*x1 + x2*x2)
    err = (x1*np.cos(th) + x2*np.sin(th))/max(vamp, 0.1*P[3])
    st[CS_IPLL] += P[38]*Tc*err
    w = w0 + P[37]*err + st[CS_IPLL]
    st[CS_X1] = x1
    st[CS_X2] = x2
    st[CS_TH] = th
    st[CS_W] = w
    # --- voltage loop: notch at 2 fg, then PI with clamping anti-windup -> A
    yf = notch[0]*vdc + st[CS_S1]
    st[CS_S1] = notch[1]*vdc - notch[3]*yf + st[CS_S2]
    st[CS_S2] = notch[2]*vdc - notch[4]*yf
    e = P[31] - yf
    Au = P[32]*e + st[CS_IV]
    A = min(max(Au, 0.0), P[34])
    if not ((Au > P[34] and e > 0.0) or (Au < 0.0 and e < 0.0)):
        st[CS_IV] += P[33]*Tc*e
    # --- modulation: angle advanced to the middle of the period in which x, y are used
    thm = th + w*P[43]*Tc
    s = abs(np.sin(thm))
    vabs = vamp*s
    x, y, mode = modulation(A, s, vabs, vdc, P[45], P[10], P[13], P[39], P[42], P[46], P[47])
    # --- polarity of the bidirectional switches and zero-crossing block
    if vac > P[41]:
        st[CS_POL] = 1.0
    elif vac < -P[41]:
        st[CS_POL] = -1.0
    t_now = st[CS_N]*Tc
    en = 1.0 if (t_now >= P[44] and abs(vac) > P[40] and A > 0.0) else 0.0
    st[CS_N] += 1.0
    out[CO_X] = x
    out[CO_Y] = y
    out[CO_POL] = st[CS_POL]
    out[CO_EN] = en
    out[CO_A] = A
    out[CO_TH] = th
    out[CO_MODE] = mode
    out[CO_VDCF] = yf
    out[CO_VAMP] = vamp
    out[CO_IREF] = A*s
    out[CO_W] = w


# ----------------------------------------------------------------------------- PWM (copy of tools/mfcn_src/ssdab_pwm.m)
# gate order: S1a S1b S2a S2b S3 S4 S5 S6
@njit(cache=True)
def in_window(k, a, w, Np):
    """True if the step k (0..Np-1) is in the window [a, a + w) taken modulo Np."""
    e = a + w
    if e <= Np:
        return (k >= a) and (k < e)
    return (k >= a) or (k < e - Np)


@njit(cache=True)
def pwm_step(nstep, Np, Nd, x, y, pol, en, st, g):
    """Gate signals at step nstep. st = [x, y, pol, en latched, cnt(8)]. A gate is high once its
    ideal command has been high for more than Nd steps (dead time on the rising edges)."""
    k = nstep % Np
    if k == 0:
        st[0] = x
        st[1] = y
        st[2] = pol
        st[3] = en
    xl = st[0]
    yl = st[1]
    half = Np//2
    first = k < half
    # Fig. 3 of the paper: leg c (S5 upper) is high on [x, 0.5 + x) Ts and makes the trailing edges of
    # the secondary pulses; leg d (S3 upper) is high on [1 - y, 1.5 - y) Ts and makes the leading edges.
    # vcd = +Vdc on [0.5 - y, 0.5 + x) Ts, -Vdc on [1 - y, 1 + x) Ts, 0 elsewhere.
    kc_on = int(np.floor(xl*Np + 0.5)) % Np
    kd_on = int(np.floor((1.0 - yl)*Np + 0.5)) % Np
    c_high = in_window(k, kc_on, half, Np)
    d_high = in_window(k, kd_on, half, Np)
    ideal = np.zeros(8)
    on = st[3] > 0.5
    if st[2] > 0.0:
        ideal[0] = 1.0 if (first and on) else 0.0         # S1a: first half
        ideal[2] = 1.0 if ((not first) and on) else 0.0   # S2a: second half
        ideal[1] = 1.0                                    # S1b, S2b always on
        ideal[3] = 1.0
    else:
        ideal[3] = 1.0 if (first and on) else 0.0         # S2b: first half
        ideal[1] = 1.0 if ((not first) and on) else 0.0   # S1b: second half
        ideal[0] = 1.0
        ideal[2] = 1.0
    if on:
        ideal[4] = 1.0 if d_high else 0.0                 # S3: leg d upper
        ideal[5] = 0.0 if d_high else 1.0                 # S4
        ideal[6] = 1.0 if c_high else 0.0                 # S5: leg c upper
        ideal[7] = 0.0 if c_high else 1.0                 # S6
    for j in range(8):
        if ideal[j] > 0.5:
            st[4 + j] = min(st[4 + j] + 1.0, 1e9)
        else:
            st[4 + j] = 0.0
        g[j] = 1.0 if st[4 + j] > Nd else 0.0


# ----------------------------------------------------------------------------- circuit
# unknowns: node voltages P b m1 a m2 t1 c d DC, then the primary current ip of the ideal transformer
NP_, NB, NM1, NA, NM2, NT1, NC, ND, NDC, NIP = range(10)
NUNK = 10
# MOSFETs: drain, source (-1 = ground: N on the primary, DC- on the secondary)
DRAIN = np.array([NP_, NA, NA, -1, NDC, ND, NDC, NC])
SOURCE = np.array([NM1, NM1, NM2, NM2, ND, -1, NC, -1])


@njit(cache=True)
def stamp_g(G, i, j, g):
    if i >= 0:
        G[i, i] += g
    if j >= 0:
        G[j, j] += g
    if i >= 0 and j >= 0:
        G[i, j] -= g
        G[j, i] -= g


@njit(cache=True)
def stamp_i(b, i, j, cur):
    """Current source cur flowing from node i to node j through the source (leaves i, enters j)."""
    if i >= 0:
        b[i] -= cur
    if j >= 0:
        b[j] += cur


@njit(cache=True)
def vnode(v, i):
    return v[i] if i >= 0 else 0.0


@njit(cache=True)
def simulate(P, notch, Np, Nd, Nc, nsteps, dec, max_iter, vg_amp, wg, ph_g, n_ev_max, k_f0, k_f1):
    h = P[0]
    L1, R1, C1, C2, rC = P[5], P[6], P[7], P[8], P[9]
    Lk, Rk, Lm, n, C3, rC3 = P[10], P[11], P[12], P[13], P[14], P[15]
    Goff = P[25]
    Ron = np.array([P[16]]*4 + [P[20]]*4)
    Vf = np.array([P[17]]*4 + [P[21]]*4)
    Rd = np.array([P[18]]*4 + [P[22]]*4)
    Coss = np.array([P[19]]*4 + [P[23]]*4)
    rCoss = P[24]
    # companion conductances
    a1 = 1.0/(1.0 + h*R1/L1)
    G1 = a1*h/L1
    ak = 1.0/(1.0 + h*Rk/Lk)
    Gk = ak*h/Lk
    Gm = h/Lm
    GC1 = 1.0/(rC + h/C1)
    GC2 = 1.0/(rC + h/C2)
    GC3 = 1.0/(rC3 + h/C3)
    GCo = np.empty(8)
    for j in range(8):
        GCo[j] = 1.0/(rCoss + h/Coss[j])
    # states
    iL1 = 0.0
    vC1 = 0.0
    vC2 = 0.0
    iLk = 0.0
    iLm = 0.0
    vC3 = P[30]
    vco = np.zeros(8)
    vco[4] = P[30]   # all off at the start: the upper devices S3, S5 block Vdc, the legs sit at DC-
    vco[6] = P[30]
    dstate = np.zeros(8, dtype=np.bool_)
    v = np.zeros(NUNK)
    vprev = np.zeros(NUNK)
    vprev[NDC] = P[30]
    gates = np.zeros(8)
    gprev = np.zeros(8)
    pst = np.zeros(12)
    cst = np.zeros(N_CS)
    # states "before the first call" (t = 0), as in ssdab_control.m
    cst[CS_TH] = -2.0*P[2]*P[4]
    cst[CS_X1] = P[3]*np.sin(cst[CS_TH])
    cst[CS_X2] = -P[3]*np.cos(cst[CS_TH])
    cst[CS_W] = P[4]
    cst[CS_POL] = 1.0
    # notch state at the dc steady state of vdc0
    u0 = P[30]
    cst[CS_S2] = (notch[2] - notch[4])*u0
    cst[CS_S1] = (notch[1] - notch[3])*u0 + cst[CS_S2]
    cst[CS_IV] = P[35]
    cout = np.zeros(N_CO)
    cout[CO_POL] = 1.0
    samp_vac = 0.0          # unit delay of the measurements
    samp_vdc = P[30]
    # logs
    nlog = nsteps//dec + 1 + max(k_f1 - k_f0, 0)
    L = np.zeros((nlog, 16))
    nclog = nsteps//Nc + 2
    CL = np.zeros((nclog, 12))
    EV = np.zeros((n_ev_max, 5))   # t, device, vds before turn-on, device current, |vac|
    nev = 0
    il = 0
    icl = 0
    G = np.zeros((NUNK, NUNK))
    b = np.zeros(NUNK)
    iters_total = 0
    iters_max = 0
    # --- t = 0: Simulink runs the control and the PWM at t = 0 too (unit delay at its initial values)
    ctrl_step(samp_vac, samp_vdc, P, notch, cst, cout)
    pwm_step(0, Np, Nd, cout[CO_X], cout[CO_Y], cout[CO_POL], cout[CO_EN], pst, gates)
    for step in range(1, nsteps + 1):
        t = step*h
        # --- control at f_ctrl (inputs: samples of the previous control instant)
        if step % Nc == 0:
            ctrl_step(samp_vac, samp_vdc, P, notch, cst, cout)
            if icl < nclog:
                CL[icl, 0] = t
                CL[icl, 1] = cout[CO_X]
                CL[icl, 2] = cout[CO_Y]
                CL[icl, 3] = cout[CO_A]
                CL[icl, 4] = cout[CO_TH]
                CL[icl, 5] = cout[CO_MODE]
                CL[icl, 6] = cout[CO_POL]
                CL[icl, 7] = cout[CO_EN]
                CL[icl, 8] = cout[CO_VDCF]
                CL[icl, 9] = cout[CO_VAMP]
                CL[icl, 10] = cout[CO_IREF]
                CL[icl, 11] = cout[CO_W]
                icl += 1
        # --- PWM at tc
        for j in range(8):
            gprev[j] = gates[j]
        pwm_step(step, Np, Nd, cout[CO_X], cout[CO_Y], cout[CO_POL], cout[CO_EN], pst, gates)
        # --- turn-on events: voltage of the device just before
        for j in range(8):
            if gates[j] > 0.5 and gprev[j] < 0.5 and nev < n_ev_max:
                vds = vnode(vprev, DRAIN[j]) - vnode(vprev, SOURCE[j])
                EV[nev, 0] = t
                EV[nev, 1] = j
                EV[nev, 2] = vds
                EV[nev, 3] = iLk if j < 4 else n*vprev[NIP]
                EV[nev, 4] = abs(vprev[NP_])
                nev += 1
        # --- network at t
        vg = vg_amp*np.sin(wg*t + ph_g)
        gl = 1.0/P[26]
        if t >= P[28] and t < P[29]:
            gl += 1.0/P[27]
        for it in range(max_iter):
            G[:, :] = 0.0
            b[:] = 0.0
            # L1 branch from the grid into P
            G[NP_, NP_] += G1
            b[NP_] += a1*iL1 + G1*vg
            # C1 (P-b), C2 (b-N)
            stamp_g(G, NP_, NB, GC1)
            stamp_i(b, NB, NP_, GC1*vC1)
            stamp_g(G, NB, -1, GC2)
            stamp_i(b, -1, NB, GC2*vC2)
            # Lk (a-t1), Lm (t1-b)
            stamp_g(G, NA, NT1, Gk)
            stamp_i(b, NA, NT1, ak*iLk)
            stamp_g(G, NT1, NB, Gm)
            stamp_i(b, NT1, NB, iLm)
            # ideal transformer: ip from t1 to b in the primary, n ip out of the dotted secondary into c
            G[NT1, NIP] += 1.0
            G[NB, NIP] -= 1.0
            G[NC, NIP] -= n
            G[ND, NIP] += n
            G[NIP, NT1] += 1.0
            G[NIP, NB] -= 1.0
            G[NIP, NC] -= n
            G[NIP, ND] += n
            # C3 and load
            stamp_g(G, NDC, -1, GC3)
            stamp_i(b, -1, NDC, GC3*vC3)
            stamp_g(G, NDC, -1, gl)
            # MOSFETs
            for j in range(8):
                dr = DRAIN[j]
                so = SOURCE[j]
                stamp_g(G, dr, so, 1.0/Ron[j] if gates[j] > 0.5 else Goff)
                stamp_g(G, dr, so, GCo[j])
                stamp_i(b, so, dr, GCo[j]*vco[j])
                if dstate[j]:
                    gd = 1.0/Rd[j]
                    stamp_g(G, so, dr, gd)
                    stamp_i(b, dr, so, gd*Vf[j])       # i_AK = gd (vA - vK - Vf)
                else:
                    stamp_g(G, so, dr, Goff)
            v[:] = np.linalg.solve(G, b)
            changed = False
            for j in range(8):
                vak = vnode(v, SOURCE[j]) - vnode(v, DRAIN[j])
                if dstate[j]:
                    if vak < Vf[j]:
                        dstate[j] = False
                        changed = True
                else:
                    if vak > Vf[j]:
                        dstate[j] = True
                        changed = True
            iters_total += 1
            if not changed:
                if it + 1 > iters_max:
                    iters_max = it + 1
                break
        # --- state update
        iL1 = a1*iL1 + G1*(vg - v[NP_])
        iC1 = GC1*(v[NP_] - v[NB] - vC1)
        vC1 += h/C1*iC1
        iC2 = GC2*(v[NB] - vC2)
        vC2 += h/C2*iC2
        iLk = ak*iLk + Gk*(v[NA] - v[NT1])
        iLm = iLm + Gm*(v[NT1] - v[NB])
        iC3 = GC3*(v[NDC] - vC3)
        vC3 += h/C3*iC3
        for j in range(8):
            vds = vnode(v, DRAIN[j]) - vnode(v, SOURCE[j])
            ico = GCo[j]*(vds - vco[j])
            vco[j] += h/Coss[j]*ico
        for j in range(NUNK):
            vprev[j] = v[j]
        # --- samples for the control (taken at the control instants, used one period later)
        if step % Nc == 0:
            samp_vac = v[NP_]
            samp_vdc = v[NDC]
        # --- log
        if (step % dec == 0 or (step >= k_f0 and step < k_f1)) and il < nlog:
            L[il, 0] = t
            L[il, 1] = vg
            L[il, 2] = iL1
            L[il, 3] = v[NP_]            # vac at the bridge (C1 + C2)
            L[il, 4] = v[NA] - v[NB]     # vab
            L[il, 5] = iLk
            L[il, 6] = iLm
            L[il, 7] = v[NC] - v[ND]     # vcd
            L[il, 8] = n*v[NIP]          # is: secondary current out of the dotted terminal
            L[il, 9] = v[NDC]
            L[il, 10] = v[NDC]*gl        # load current
            L[il, 11] = iC1 - iC2        # current into node b from the capacitors (= -iLk... check)
            L[il, 12] = gates[0] + 2*gates[1] + 4*gates[2] + 8*gates[3]
            L[il, 13] = gates[4] + 2*gates[5] + 4*gates[6] + 8*gates[7]
            L[il, 14] = vC1
            L[il, 15] = vC2
            il += 1
    return L[:il], CL[:icl], EV[:nev], iters_total, iters_max


def run(p=None, **kw):
    if p is None:
        p = default_param()
    p = dict(p)
    p.update(kw)
    d = derived(p)
    P = pack(d)
    nsteps = int(round(p["t_end"]/p["tc"]))
    k_f0, k_f1 = int(round(p["t_fine"][0]/p["tc"])), int(round(p["t_fine"][1]/p["tc"]))
    L, CL, EV, itot, imax = simulate(P, d["notch"], d["Np"], d["Nd"], d["Nc"], nsteps, int(p["dec"]),
                                     int(p["max_iter"]), d["V1"], d["w0"], 0.0, 2_000_000, k_f0, k_f1)
    names = ["t", "vg", "iac", "vac", "vab", "iLk", "iLm", "vcd", "is", "vdc", "iload", "ib", "gp", "gs",
             "vC1", "vC2"]
    log = {k: L[:, i] for i, k in enumerate(names)}
    cnames = ["t", "x", "y", "A", "th", "mode", "pol", "en", "vdcf", "vamp", "iref", "w"]
    clog = {k: CL[:, i] for i, k in enumerate(cnames)}
    ev = dict(t=EV[:, 0], dev=EV[:, 1].astype(int), vds=EV[:, 2], i=EV[:, 3], vac=EV[:, 4])
    return dict(p=p, d=d, log=log, clog=clog, ev=ev, iters=(itot/nsteps, imax))


if __name__ == "__main__":
    import time
    t0 = time.time()
    r = run(t_end=0.002)
    print("compile+run", time.time() - t0)
    t0 = time.time()
    r = run(t_end=0.02, dec=8)
    print("run 20 ms", time.time() - t0, "iters", r["iters"])
