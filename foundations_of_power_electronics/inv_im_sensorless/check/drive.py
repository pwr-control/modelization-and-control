"""Compiles the C code of the control with the simulated motor (plant.c) and runs it."""
import ctypes as ct
import os
import pathlib
import subprocess
import tempfile

import numpy as np

import motors

HERE = pathlib.Path(__file__).resolve().parent
CODE = HERE.parent/'ccode'
LIBRARY = pathlib.Path(os.environ.get('PWR_LIBRARY', HERE.parents[2].parent/'library'))
CCALLER = LIBRARY/'library/user_defined_functions/ccaller'
# speed, flux [pu], angle error [deg], torques [Nm], currents [A] and [pu], ux, uy, ix, iy: voltage and current that the control
# knows at the sample [pu], th: angle of the rotor flux [rad]
COLS = 't n n_hat psi psi_hat dang te tl i id iq u state n_ref udc ia ux uy ix iy th'.split()
STATES = 'OFF LISTEN IDENT FLUX BRAKE IMPOSED CLOSED PAUSE FAULT'.split()
OFF, LISTEN, IDENT, FLUX, BRAKE, IMPOSED, CLOSED, PAUSE, FAULT = range(9)
PAR = 'rs lsigma rr lm lsat psi_k u_err'.split()
D = ct.c_double


class Motor(ct.Structure):
    _fields_ = [(k, D) for k in 'rs lls r1 l1 r2 l2 lm ksat nsat psi0 pp wire_a wire_b wire_c'.split()]


class Load(ct.Structure):
    _fields_ = [(k, D) for k in 'j t_nom w_nom t_brk t_c w_brk t_wind'.split()]


class Supply(ct.Structure):
    _fields_ = [(k, D) for k in 'udc ripple u_err i_zero r_on noise off_a off_b gain_a lsb dip_from dip_to dip_udc'.split()]


class Run(ct.Structure):
    _fields_ = [(k, D) for k in 'w0 psi0 t_end n_ref t_ref2 n_ref2 t_off t_on t_warm warm'.split()] + [
        (k, ct.c_int) for k in 'identify sub seed n_out use_par'.split()]


_lib = None


def library():
    """Shared library with control and motor, built once for each process."""
    global _lib
    if _lib is None:
        with tempfile.TemporaryDirectory() as tmp:
            so = pathlib.Path(tmp)/'drive.so'
            files = [HERE/'plant.c', CCALLER/'src/bemf_obsv.c'] + sorted(p for p in CODE.glob('*.c') if p.name != 'im_drive_simulink.c')
            subprocess.run(['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-shared', '-fPIC', '-I', CODE, '-I', CCALLER/'include',
                            '-o', so, *files, '-lm'], check=True)
            _lib = ct.CDLL(str(so))
        _lib.simulate.argtypes = [ct.POINTER(Motor), ct.POINTER(Load), ct.POINTER(Supply), ct.POINTER(D), ct.POINTER(D),
                                  ct.POINTER(Run), ct.POINTER(D), ct.c_int, ct.POINTER(D), ct.POINTER(D)]
    return _lib


def machine(q, heat=1.0, ksat=0.3, nsat=7.0, bars=True, wires=(0, 0, 0)):
    """Motor of motors.parameters() as Motor. heat: resistances at this temperature over those of the rated point.
    bars: two cages, which at a small slip are the one of the catalogue and have 2.6 times its resistance at 50 Hz (from the
    starting torque of the catalogues), 1.03 times at 5 Hz. wires: ohm in series with each phase."""
    rs, rr = q['rs']*heat, q['rr']*heat
    if bars:
        l0 = 0.4*q['ll']                                # leakage of the slots of the rotor, the rest goes to the stator
        r1, r2, l1, l2 = 5.79*rr, 1.209*rr, 0.174*l0, 1.454*l0
        ls = 1.6*q['ll']
    else:
        r1, r2, l1, l2, ls = 2*rr, 2*rr, 2*q['ll'], 2*q['ll'], q['ll']
    psi0 = q['ub']/(2*np.pi*q['plate'][3])*0.97
    return Motor(rs, ls, r1, l1, r2, l2, q['lm'], ksat, nsat, psi0, q.get('pp', motors.POLE_PAIRS), *wires)


def rewound(name, u, f):
    """The same motor wound for another voltage [V] and frequency [Hz]: same per unit circuit, same power."""
    q = motors.parameters(name)
    p, u0, i0, f0, n0, pf = q['plate']
    ub, ib = u*np.sqrt(2/3), i0*u0/u*np.sqrt(2)
    z, ll = (ub/ib)/q['zb'], (ub/ib)/q['zb']*f0/f
    return dict(q, rs=q['rs']*z, rr=q['rr']*z, lm=q['lm']*ll, ll=q['ll']*ll, plate=(p, u, i0*u0/u, f, n0*f/f0, pf), ub=ub, ib=ib,
                zb=ub/ib, lb=ub/ib/(2*np.pi*f))


def true_values(name, heat=1.0, bars=True, r_on=0.012):
    """What the control should find: inverse-gamma circuit in per unit, at the rated flux."""
    q = motors.parameters(name) if isinstance(name, str) else name
    lr = 0.4*q['ll'] if bars else q['ll']
    kr = q['lm']/(q['lm'] + lr)
    return dict(rs=(q['rs']*heat + r_on)/q['zb'], lsigma=(2*q['ll'] - lr + kr*lr)/q['lb'], rr=kr**2*q['rr']*heat/q['zb'],
                lm=kr*q['lm']/q['lb'])


def of_nameplate(plate, lsigma, share):
    """A motor with this nameplate (W, V, A, Hz, r/min, power factor), as motors.parameters() gives it: circuit of the rated point with
    the leakage inductance lsigma [pu] and the share of the losses that the winding of the stator has."""
    p, u, i, f, n, pf = plate
    pp, ub, ib = int(60*f//n), u*np.sqrt(2/3), i*np.sqrt(2)
    zb, lb = ub/ib, ub/ib/(2*np.pi*f)
    current = pf - 1j*np.sqrt(1 - pf**2)
    rs = share*(1 - p/(np.sqrt(3)*u*i*pf))*pf
    psi = (1 - rs*current)/1j - lsigma*current
    idq = current*np.conj(psi)/abs(psi)
    # inverse-gamma circuit, then the same leakage in stator and rotor
    lm, rr, ll = abs(psi)/idq.real, (1 - n*pp/(60*f))*abs(psi)/idq.imag, lsigma/2
    for _ in range(50):
        m = (lm + np.sqrt(lm**2 + 4*lm*ll))/2           # lm = m^2/(m + ll)
        k = m/(m + ll)
        ll = lsigma/(1 + k)
    return dict(rs=rs*zb, rr=rr/k**2*zb, lm=m*lb, ll=ll*lb, j=0.0, plate=plate, ub=ub, ib=ib, zb=zb, lb=lb, pp=pp)


def load(j_motor, j=2.0, t_brk=7.0, t_c=2.0, n_wind=0.0, rho=1.0, p_nom=22e3, n_nom=1500.0):
    """Fan of 22 kW at 1500 r/min, friction included: the laws of the block propeller of the library."""
    w_nom = n_nom*np.pi/30
    t_nom = p_nom/w_nom - t_c
    x = n_wind/n_nom
    return Load(j + j_motor, t_nom*rho, w_nom, t_brk, t_c, 0.1, t_nom*rho*x*abs(x) + t_c*np.tanh(n_wind*np.pi/30/0.01))


INVERTER = (125e-6, 80.0, 130.0, 6.0, 0.012, 1.5, 900.0)     # ts, i_max, i_trip, u_err, r_on, i_zero, udc_max


def run(name='ABB M3BP IE3', t_end=16.0, n0=0.0, psi0=0.0, n_ref=1475.0, change=None, identify=False, par=None, seed=1, n_out=8,
        heat=1.0, ksat=0.3, nsat=7.0, bars=True, fan=None, udc=540.0, ripple=0.02, u_err=6.0, r_on=0.012, noise=0.3,
        off=(0.2, -0.1), gain=1.005, dip=None, stop=None, warm=None, plate=None, inverter=INVERTER, sub=4,
        wires=(0, 0, 0)):
    """One run. Returns the signals (dict of arrays), the list of states [(t, state)] and a summary."""
    q = motors.parameters(name) if isinstance(name, str) else name
    lib = library()
    rows = int(round(t_end/inverter[0]))//n_out + 2
    out = np.zeros((rows, len(COLS)))
    info = (D*100)()
    p = (D*7)(*([par[k] for k in PAR] if par else (0,)*7))
    dip = dip or (1e9, 1e9, 0.0)
    n = lib.simulate(machine(q, heat, ksat, nsat, bars, wires), load(q['j'], **(fan or {})),
                     Supply(udc, ripple, u_err, 1.5, r_on, noise, off[0], off[1], gain, 100/2048, *dip),
                     (D*6)(*(plate or q['plate'])), (D*7)(*inverter),
                     Run(n0*np.pi/30*q.get('pp', motors.POLE_PAIRS), psi0, t_end, n_ref, *(change or (1e9, 0.0)), *(stop or (1e9, 1e9)),
                         *(warm or (1e9, 1.0)), int(identify), sub, seed, n_out, int(par is not None)), p, rows, out.ctypes.data_as(ct.POINTER(D)), info)
    used = n if n >= 0 else np.count_nonzero(out[:, 14])
    s = {c: out[:used, k] for k, c in enumerate(COLS)}
    steps = [(info[3 + 2*k], int(info[4 + 2*k])) for k in range(int(info[2]))]
    return s, steps, dict(fault=-n if n < 0 else 0, identified=int(info[0]), i_peak=info[1], par=dict(zip(PAR, p)), listen=tuple(info[84:88]), leakage=info[88])
