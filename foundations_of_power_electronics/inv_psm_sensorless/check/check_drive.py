#!/usr/bin/env python3
"""Check of the control in ccode without MATLAB: the C code is compiled with gcc and runs against the circuit of the model written in
C (plant.c): PWM and TRGO of the library block, dead time, bridge, machine, turbine, DC link, sensors with noise.

    python3 check_drive.py                            all the parts, about 20 minutes with 4 cores
    python3 check_drive.py observer starts            only these parts
    python3 check_drive.py cases --drives 1,2_sic     only these drives
    python3 check_drive.py random --runs 200          more runs with random values
    python3 check_drive.py random --kinds rest,wind   only these kinds of runs

The observer bemf_obsv_ipm is in the repository library: beside this one, or in the folder given by the environment variable LIBRARY.

Drives: 1, 2           version of the machine, IGBT, start with the injection, observer psm_obsv
        1_imposed      start with the imposed current
        1_sic, 2_sic   SiC MOSFET
        1_bemf, 2_bemf, 1_sic_bemf, 2_sic_bemf   the same with the observer bemf_obsv_ipm

Parts: files     numbers of setup_param.m against the C code and machines.py
       observer  psm_obsv.c against the test vectors of the note psm_nonlinear_observer, step by step
       cases     the cases of the model
       starts    starts from many speeds and positions of the rotor
       low       injection: zero speed with the rated torque, low speed, a reversal
       inject    frequency of the injected voltage
       saliency  injection with version 1: how close may Ld and Lq be?
       speed     steady error of the speed that the control uses and of the state w_hat of psm_obsv alone
       lost      the source disappears while the machine is a generator
       listen    speed of the rotor measured before the start
       data      the control believes wrong values of the machine
       idle      no torque: ripple of the current and of the estimated speed
       offset    hardly any current while the source is missing: dead time, offset of the current sensors and the angle
       warm      the machine becomes 100 K warmer while it runs, then low speed
       random    machine, load, wind, source, modules, sensors, commands drawn at random
       simulink  results/*.csv, written by run_cases.m, against the same runs here

It needs numpy and gcc.
"""
import argparse
import csv
import ctypes as ct
import os
import re
from multiprocessing import Pool
from types import SimpleNamespace

import numpy as np

import drive
import machines

FOLDER = drive.HERE.parent
DRIVES = {'1': dict(version=1), '2': dict(version=2), '1_imposed': dict(version=1, start='imposed'), '1_sic': dict(version=1, modules='sic'),
          '2_sic': dict(version=2, modules='sic')}
DRIVES |= {d + '_bemf': dict(DRIVES[d], observer='bemf_obsv_ipm') for d in ('1', '2', '1_sic', '2_sic')}
IGBT = ('1', '2', '1_bemf', '2_bemf')                               # those with the injection
failed = []


def chk(label, ok, text=''):
    print('  %-84s %s  %s' % (label, text, 'OK' if ok else 'FAIL'))
    if not ok:
        failed.append(label)


def first(steps, state):
    return next((t for t, k in steps if k == state), np.nan)


def never_lost(steps, r):
    return r['fault'] == 0 and steps[-1][1] == drive.CLOSED and drive.PAUSE not in [k for _, k in steps]


# the cases of setup_param.m; speeds in r/min
S2 = np.sqrt(2)
CASES = {'rest': dict(t_end=16.0),
         'wind': dict(t_end=18.0, n0=-3.0, n_wind=-3.0),
         'coast': dict(t_end=12.0, n0=7.5, n_wind=15*S2),
         'dip': dict(t_end=6.0, n0=14.25, dip=(2.0, 3.0), inverter=dict(p_back=0.0),
                     source=dict(back=0, r=machines.SOURCE['r'] + 1e-3, vf=0.6)),           # the diode of the model: 1 mohm, 0.6 V
         'slow_down': dict(t_end=10.0, n0=14.25, n_wind=15.0, change=(2.5, 7.5)),
         'stop': dict(t_end=8.0, n0=3.0, n_wind=15.0, n_ref=0.0),
         'resistance': dict(t_end=10.0, n0=15.0, n_wind=15*S2, data=dict(rs=0.5), set_=dict(k_psi=0.7, w_chi=120.0))}


def case(d, name):
    """arguments of drive.run(); the start with the imposed current takes longer"""
    a = {**DRIVES[d], **CASES[name]}
    if 'start' in DRIVES[d]:
        a['t_end'] += {'rest': 6.0, 'wind': 2.0}.get(name, 0.0)
    return a


# --------------------------------------------------------------------------------------------------------------- files
def matlab(case, version, modules='igbt', start='injection', observer='psm_obsv'):
    """The numbers of setup_param.m: its assignments are plain arithmetic, evaluated here without MATLAB"""
    text = re.sub(r'\.\.\.\s*\n\s*', ' ', (FOLDER/'setup_param.m').read_text())
    main, tail = text.split('function s = settings')
    param = SimpleNamespace(**{k: SimpleNamespace() for k in 'sim time motor load source dclink inv meas ctrl'.split()})
    s = SimpleNamespace()
    names = dict(param=param, s=s, rpm=np.pi/30, pi=np.pi, sqrt=np.sqrt, min=min, double=float, strcmp=lambda a, b: a == b, case_name=case,
                 version=version, modules=modules, start=start, observer=observer, m=param.motor, v=param.inv)
    change = {}

    def value(x):
        x = x.replace('^', '**')
        row = re.fullmatch(r'\[(.*)\]', x)
        return [eval(y, names) for y in re.split(r',\s*|\s+', row[1])] if row else eval(x, names)

    for what, name in (('modules', modules), ('case_name', case)):              # of each switch only the case that is chosen
        block = re.search(r'\n    switch %s\n(.*?)\n    end\n' % what, main, re.S)
        main = main.replace(block[1], re.search(r"case '%s'\n(.*?)(?=\n        (?:case|otherwise))" % name, block[1], re.S)[1])
    for line in main.splitlines():
        if q := re.match(r'\s*(LQ|U_INJECT) = (\[.*\]);', line):
            names[q[1]] = lambda k, x=value(q[2]): x[k - 1]
        elif q := re.match(r'\s*param\.ctrl\.settings = settings\((.*)\);', line):
            names.update(zip(re.match(r'\((.*)\)', tail)[1].split(', '), eval('(%s)' % q[1], names)))
        elif q := re.match(r'\s*param\.ctrl\.settings\.(\w+) = ([^;]+);', line):
            change[q[1]] = value(q[2])
        elif (q := re.match(r"\s*param\.(\w+)\.(\w+) = ((?:[^;'{]|'\w+')+);", line)) and 'settings' not in line:
            setattr(getattr(param, q[1]), q[2], value(q[3]))
    order = []
    for k, x in re.findall(r'^\s+s\.(\w+) = ([^;]+);', tail, re.M):
        setattr(s, k, change.get(k, value(x)))
        order.append(k)
    return param, s, order


def same(a, b):
    return np.allclose(np.array(a, float), np.array(b, float), rtol=1e-6, atol=1e-12)


def part_files():
    print('files')
    members = {k: [x for x, _ in drive.members('psm_' + k, file)] for k, file in (
        ('data', 'psm_machine.h'), ('inverter', 'psm_drive.h'), ('settings', 'psm_drive.h'))}
    wrapper = (drive.CODE/'psm_drive_simulink.c').read_text()
    for k, x in (('data', 'm'), ('inverter', 'i'), ('settings', 's')):
        chk('wrapper: names and order of psm_%s_t' % k, re.findall(r'\t%s\.(\w+) = ' % x, wrapper) == members[k], '%d values' % len(members[k]))
    log = re.search(r'log_drive = \{(.*?)\};', (FOLDER/'setup_param.m').read_text(), re.S)[1]
    out = re.findall(r'^\tfloat\t(\w+);', (drive.CODE/'psm_drive_simulink.h').read_text(), re.M)
    chk('log: signals of param.sim.log_drive are outputs of the wrapper', set(re.findall(r"'(\w+)'", log)) <= set(out))
    for d, x in DRIVES.items():
        p, s, order = matlab('rest', **x)
        c = drive.settings(**x)
        chk('%s, settings: names and order of psm_settings_t, values of psm_settings_default() and machines.py' % d,
            order == members['settings'] and same([getattr(s, k) for k in order], [getattr(c, k) for k in order]))
        m, i, b = machines.machine(x['version']), machines.inverter(x.get('modules', 'igbt')), machines.MODULES[x.get('modules', 'igbt')]
        chk('%s, inverter: names and order of psm_inverter_t, carrier and modules: setup_param.m = machines.py' % d,
            same(p.inv.data, [i[k] for k in members['inverter']])
            and same([p.time.fpwm, p.time.tc, p.inv.Ron, p.inv.Vf, p.inv.Rd], [b[k] for k in 'f tc ron vf rd'.split()]))
        chk('%s, machine: setup_param.m = machines.py' % d, same(p.motor.data, [m[k] for k in 'pp n_nom i_nom rs ld lq psi_m'.split()])
            and same([p.motor.J, p.motor.t_mech], [m['j'], machines.t_mech(x['version'])])
            and same([p.motor.Lmu + 1.5*(p.motor.La - p.motor.Lb), p.motor.Lmu + 1.5*(p.motor.La + p.motor.Lb)], [m['ld'], m['lq']]))
    t, q, x, b = machines.LOAD, machines.SOURCE, p.meas, machines.SENSORS
    chk('turbine, source, sensors: setup_param.m = machines.py',
        same([1e3*p.load.P_nom, p.load.n_nom, p.load.J, p.load.tau_brk, p.load.tau_c, p.load.w_brk],
             [t[k] for k in 'p_nom n_nom j t_brk t_c w_brk'.split()])
        and same([p.source.u_dc, p.source.R, p.source.L, p.dclink.C, p.dclink.u_0], [q[k] for k in 'u r l c u0'.split()])
        and same([x.i_lsb, x.i_noise, x.i_gain[0], *x.i_offset], [b['lsb'], b['noise'], b['gain'], *b['off']]))
    for d, k in [('1', k) for k in CASES] + [('1_imposed', 'rest'), ('1_imposed', 'wind')]:
        p, s, order = matlab(k, **DRIVES[d])
        a = case(d, k)
        dip, change = a.get('dip', (1e3, 1e3)), a.get('change', (1e3, a.get('n_ref', 15.0)))
        c = drive.settings(**DRIVES[d], **a.get('set_', {}))
        chk('%s, case %s: setup_param.m = CASES of this file' % (d, k), same(
            [p.sim.t_end, p.sim.n_0, p.load.n_wind, p.ctrl.n_ref, p.source.dip_from, p.source.dip_to, p.ctrl.t_ref2, p.ctrl.n_ref2, p.inv.p_back,
             p.source.R_beside < 1, p.motor.data[3]/p.motor.Rs],
            [a['t_end'], a.get('n0', 0.0), a.get('n_wind', 0.0), a.get('n_ref', 15.0), *dip, *change, a.get('inverter', i)['p_back'],
             a.get('source', q)['back'], a.get('data', {}).get('rs', 1.0)])
            and same([getattr(s, x) for x in order], [getattr(c, x) for x in order]))


# ------------------------------------------------------------------------------------------------------------ observer
class Vec(ct.Structure):
    _fields_ = [('x', ct.c_float), ('y', ct.c_float)]


class Par(ct.Structure):
    _fields_ = [(k, ct.c_float) for k in 'rs ld lq psi_m'.split()]


class Gains(ct.Structure):
    _fields_ = [(k, ct.c_float) for k in 'kp ki g k_psi ka kai kas kais'.split()]


class Observer(ct.Structure):
    _fields_ = [('par', Par), ('gain', Gains)] + [(k, ct.c_float) for k in 'ts omega_b h theta_0 omega_hat'.split()] + \
        [(k, Vec) for k in 'i_hat psi_hat chi'.split()] + [(k, ct.c_float) for k in 'x0 theta omega_0 omega'.split()] + \
        [('idq', Vec), ('delta', ct.c_float), ('psi', ct.c_float)]


def part_observer():
    print('observer: psm_obsv.c in single precision against the vectors of the note (Python, double precision), 200 steps for each block')
    lib = drive.library()
    f = ct.c_float
    lib.psm_gains_init.argtypes = [ct.POINTER(Gains), ct.POINTER(Par)] + [f]*7
    lib.psm_obsv_init.argtypes = [ct.POINTER(Observer), f, f]
    lib.psm_obsv_process.argtypes = [ct.POINTER(Observer), Vec, Vec, f, f]
    for name, w_as in (('version_1_low_saliency', 10.0), ('version_2_salient', 60.0)):
        file = drive.HERE/'vectors'/(name + '.csv')
        head = [x for x in file.read_text().splitlines() if x.startswith('#')]
        wb, ts = (float(re.search(k + r' = ([\d.e-]+)', head[2]).group(1)) for k in ('wb', 'T'))
        par, gain = ([float(x) for x in h.split('=')[-1].split(',')] for h in head[3:5])
        rows = np.loadtxt(file, delimiter=',', skiprows=6)
        p, g, o = Par(*par), Gains(), Observer()
        lib.psm_gains_init(ct.byref(g), ct.byref(p), wb, 200*np.pi, 30.0, 60.0, 0.2, 10.0, w_as)
        mine = [g.kp, g.ki, g.g, g.k_psi, g.ka, g.kas, g.kai, g.kais]
        chk('%s: gains' % name, np.allclose(mine, gain, rtol=1e-5))
        worst = np.zeros(9)
        for block in (1, 2):
            v = rows[rows[:, 0] == block][:, 2:]
            lib.psm_obsv_init(ct.byref(o), ts, wb)
            o.par, o.gain = p, g
            s = v[0, 6:]
            o.theta_0, o.omega_hat, o.x0 = s[0], s[1], s[8]
            o.i_hat, o.psi_hat, o.chi = Vec(*s[2:4]), Vec(*s[4:6]), Vec(*s[6:8])
            for a, b in zip(v[:-1], v[1:]):
                lib.psm_obsv_process(ct.byref(o), Vec(a[0], a[1]), Vec(a[2], a[3]), a[4], a[5])
                e = np.array([o.theta_0, o.omega_hat, o.i_hat.x, o.i_hat.y, o.psi_hat.x, o.psi_hat.y, o.chi.x, o.chi.y, o.x0]) - b[6:]
                e[0] = np.remainder(e[0] + np.pi, 2*np.pi) - np.pi
                worst = np.maximum(worst, np.abs(e))
        print('    largest difference: angle %.1e rad, speed %.1e, current %.1e, flux %.1e, chi %.1e pu, x0 %.1e rad/s' % (
            worst[0], worst[1], worst[2:4].max(), worst[4:6].max(), worst[6:8].max(), worst[8]))
        chk('%s: same states, block after block' % name, worst[:8].max() < 1e-4 and worst[8] < 1e-3)


# --------------------------------------------------------------------------------------------------------------- cases
def case_run(a):
    d, name = a
    s, steps, r = drive.run(**case(d, name))
    on = s['state'] == drive.CLOSED
    end = s['t'] > s['t'][-1] - 0.5
    return first(steps, drive.CLOSED), s['n'][-1], s['n_hat'][-1], s['te'][end].mean(), np.abs(s['dang'][on]).max(), \
        np.abs(s['dang'][end]).max(), r['i_peak'], r['udc_min'], r['udc_max'], r['fault'] == 0 and steps[-1][1] == drive.CLOSED, \
        [drive.STATES[k] for _, k in steps]


def part_cases(pool, drives):
    print('cases: those of setup_param.m; n in r/min, torque in kNm, error of the angle of the magnets in degrees. With the imposed current')
    print('  only the cases in which it matters')
    print('  %-10s %-10s | %6s | %16s | %6s | %15s | %6s | %9s | %s' % (
        'drive', 'case', 'closed', 'speed at the end', 'torque', 'angle error', 'peak', 'DC link', 'states'))
    print('  %-10s %-10s | %6s | %7s %8s | %6s | %7s %7s | %6s | %9s |' % (
        '', '', '[s]', 'real', 'estim.', 'at end', 'largest', 'at end', '[A]', '[V]'))
    jobs = [(d, k) for d in drives for k in CASES if 'start' not in DRIVES[d] or k in ('rest', 'wind', 'stop')]
    out = pool.map(case_run, jobs, chunksize=1)
    for (d, k), x in zip(jobs, out):
        print('  %-10s %-10s | %6.2f | %7.2f %8.2f | %6.0f | %7.1f %7.1f | %6.0f | %4.0f-%4.0f | %s' % (d, k, *x[:9], ' '.join(x[10])))
    chk('closed loop at the end, no fault', all(x[9] for x in out))
    chk('largest error of the angle [deg]', max(x[4] for x in out) < 10, '%.1f' % max(x[4] for x in out))
    chk('largest current [A], limit of the control 568', max(x[6] for x in out) < 600, '%.0f' % max(x[6] for x in out))


# -------------------------------------------------------------------------------------------------------------- starts
def duration(d, v):
    """enough to close the loop from the speed v [pu] and to see a second of it"""
    if 'start' in DRIVES[d]:
        return 1.6 if v > 0.15 else (13.0 if v >= -0.05 else 14.0 + 12*abs(v))
    return 1.6 if v > 0.25 else 4.0


def start(a):
    d, v, theta, seed = a
    s, steps, r = drive.run(**DRIVES[d], t_end=duration(d, v), n0=15*v, theta0=theta, seed=seed, n_out=16)
    closed = s['state'] == drive.CLOSED
    return r['fault'] == 0 and closed[-1] and abs(s['dang'][-1]) < 10, first(steps, drive.CLOSED), \
        np.abs(s['dang'][closed]).max() if closed.any() else np.nan, abs(s['dang'][-1]), r['i_peak'], r['udc_max'], r['tries']


def part_starts(pool, drives):
    speeds = (-0.6, -0.3, -0.1, -0.05, -0.03, 0.0, 0.03, 0.05, 0.1, 0.2, 0.5, 1.0, 1.2, 1.4)
    print('starts: from %d speeds, each with 4 or 8 positions of the rotor' % len(speeds))
    print('  %-10s %6s | %7s | %16s | %22s | %7s | %7s' % ('drive', 'speed', 'good', 'loop closed [s]', 'largest angle err. [deg]', 'peak', 'DC link'))
    print('  %-10s %6s | %7s | %7s %8s | %13s %10s | %7s | %7s' % ('', '[pu]', '', 'from', 'to', 'after closing', 'at the end', '[A]', '[V]'))
    jobs = {(d, v): [(d, v, k*2*np.pi/n + 0.1, k + 1) for k in range(n)] for d in drives for n in [4 if '_' in d else 8] for v in speeds}
    r = iter(pool.map(start, sum(jobs.values(), []), chunksize=2))
    all_ = []
    for (d, v), q in jobs.items():
        x = np.array([next(r) for _ in q], float)
        all_ += [x]
        print('  %-10s %6.2f | %3d/%3d | %7.2f %8.2f | %13.1f %10.1f | %7.0f | %7.0f' % (
            d, v, x[:, 0].sum(), len(x), x[:, 1].min(), x[:, 1].max(), x[:, 2].max(), x[:, 3].max(), x[:, 4].max(), x[:, 5].max()))
    x = np.concatenate(all_)
    chk('all arrive', x[:, 0].all(), '%d of %d' % (x[:, 0].sum(), len(x)))
    chk('at the first attempt', x[:, 6].max() == 0)
    chk('largest error of the angle after the closing of the loop [deg]', x[:, 2].max() < 20, '%.1f' % x[:, 2].max())


# ----------------------------------------------------------------------------------------------------------------- low
LOW = {'from 4.5 to -4.5 r/min': dict(n_ref=4.5, change=(5.0, -4.5), t_end=18.0),
       'zero, wind 15 r/min (rated torque)': dict(n_ref=0.0, n_wind=15.0), 'zero, wind -15 r/min': dict(n_ref=0.0, n_wind=-15.0),
       '0.75 r/min, wind -12 r/min': dict(n_ref=0.75, n_wind=-12.0), '0.75 r/min, wind 15 r/min': dict(n_ref=0.75, n_wind=15.0),
       '2.25 r/min, wind 15 r/min': dict(n_ref=2.25, n_wind=15.0), '2.25 r/min, wind -12 r/min': dict(n_ref=2.25, n_wind=-12.0)}


def low_run(a):
    d, name = a
    s, steps, r = drive.run(**DRIVES[d], **{'t_end': 12.0, **LOW[name]})
    on = s['state'] == drive.CLOSED
    end = s['t'] > s['t'][-1] - 1
    return never_lost(steps, r), s['n'][end].mean(), s['te'][end].mean(), \
        np.abs(s['dang'][on]).max(), np.abs(s['dang'][end]).max(), r['i_peak'], np.abs((s['n'] - s['n_hat'])[on]).max()


def part_low(pool, drives):
    print('low: with the injection near zero speed, from rest; the injection is on below 3.3 r/min')
    print('  %-10s %-36s | %8s %8s | %17s | %11s | %7s' % (
        'drive', 'reference and wind', 'speed', 'torque', 'angle error [deg]', 'speed error', 'peak'))
    print('  %-10s %-36s | %8s %8s | %8s %8s | %11s | %7s' % ('', '', '[r/min]', '[kNm]', 'largest', 'at end', '[r/min]', '[A]'))
    jobs = [(d, k) for d in drives if 'start' not in DRIVES[d] for k in LOW]
    if not jobs:
        return
    out = pool.map(low_run, jobs, chunksize=1)
    for (d, k), x in zip(jobs, out):
        print('  %-10s %-36s | %8.3f %8.0f | %8.1f %8.1f | %11.2f | %7.0f' % (d, k, *x[1:5], x[6], x[5]))
    goal = [LOW[k].get('change', (0, LOW[k]['n_ref']))[1] for _, k in jobs]
    chk('speed at the end, never lost', all(x[0] and abs(x[1] - n) < 0.15 for x, n in zip(out, goal)))
    chk('largest error of the angle [deg]', max(x[3] for x in out) < 10, '%.1f' % max(x[3] for x in out))


# -------------------------------------------------------------------------------------------------------------- inject
def inject_run(a):
    """start from rest: its first 5 s, where the injection gives the angle"""
    d, f, k = a
    s, steps, r = drive.run(**DRIVES[d], t_end=5.0, theta0=k*np.pi/4 + 0.1, seed=k + 1, n_out=1, set_=dict(f_inject=f))
    t = first(steps, drive.CLOSED)
    return never_lost(steps, r), t, np.abs(s['dang'][s['t'] > t + 0.1]).max()


def part_inject(pool, drives):
    print('inject: frequency of the injected voltage, 8 starts from rest for each; the model uses 500 Hz')
    print('  %-10s %14s | %5s | %15s | %25s' % ('drive', 'frequency [Hz]', 'good', 'loop closed [s]', 'largest angle error [deg]'))
    print('  %-10s %14s | %5s | %7s %7s | %12s %12s' % ('', '', '', 'from', 'to', 'median', 'of all'))
    jobs = [(d, f) for d in drives if 'start' not in DRIVES[d] for f in (500.0, 1000.0)]
    r = iter(pool.map(inject_run, [(*j, k) for j in jobs for k in range(8)], chunksize=1))
    worst = 0
    for d, f in jobs:
        x = np.array([next(r) for _ in range(8)], float)
        print('  %-10s %14.0f | %d / 8 | %7.2f %7.2f | %12.1f %12.1f' % (d, f, x[:, 0].sum(), x[:, 1].min(), x[:, 1].max(), np.median(x[:, 2]), x[:, 2].max()))
        worst = max(worst, x[:, 2].max(), 99*(x[:, 0].sum() < 8))
    chk('all arrive, largest error of the angle [deg]', worst < 10, '%.1f' % worst)


# ------------------------------------------------------------------------------------------------------------ saliency
def saliency_run(a):
    """start from rest, then 0.75 r/min with the rated torque of the wind"""
    d, (ld, lq), k = a
    s, steps, r = drive.run(**DRIVES[d], t_end=9.0, n_ref=0.75, n_wind=15.0, theta0=k*np.pi/4 + 0.1, seed=k + 1, n_out=16,
                            true=dict(ld=ld, lq=lq))
    on = s['state'] == drive.CLOSED
    end = s['t'] > 8.0
    good = r['fault'] == 0 and r['tries'] == 0 and on[-1] and np.abs(s['dang'][end]).max() < 30 and abs(s['n'][end].mean() - 0.75) < 0.3
    return good, np.abs(s['dang'][on]).max() if on.any() else 180.0


def part_saliency(pool, drives):
    print('saliency: version 1 with the injection, the real Ld and Lq are closer than the control believes (Ld/Lq = 0.74). Start from rest,')
    print('  then 0.75 r/min with the rated torque, 8 positions of the rotor')
    print('  %-10s %8s %8s %8s | %5s | %24s' % ('drive', 'real Ld', 'real Lq', 'Ld/Lq', 'good', 'largest angle error [deg]'))
    m = machines.machine(1)
    factors = ((1.0, 1.0), (1.0, 0.87), (1.1, 0.95), (1.1, 0.88), (1.1, 0.85), (1.1, 0.82))
    jobs = [(d, x) for d in drives if DRIVES[d]['version'] == 1 and 'start' not in DRIVES[d] for x in factors]
    if not jobs:
        return
    out = np.array(pool.map(saliency_run, [(*j, k) for j in jobs for k in range(8)], chunksize=1), float).reshape(-1, 8, 2)
    for (d, (ld, lq)), x in zip(jobs, out):
        ratio = ld*m['ld']/(lq*m['lq'])
        print('  %-10s %6.0f %% %6.0f %% %8.2f | %d / 8 | %24.1f' % (d, 100*ld, 100*lq, ratio, x[:, 0].sum(), x[:, 1].max()))
        if ratio < 0.9:
            chk('%s, Ld/Lq %.2f: all good' % (d, ratio), x[:, 0].all())


# --------------------------------------------------------------------------------------------------------------- speed
WRONG = {'right values': {}, 'rs +30 %': dict(rs=1.3), 'rs -30 %': dict(rs=0.7), 'ld +20 %': dict(ld=1.2), 'ld -20 %': dict(ld=0.8),
         'lq +20 %': dict(lq=1.2), 'lq -20 %': dict(lq=0.8), 'psi_m +10 %': dict(psi_m=1.1), 'psi_m -10 %': dict(psi_m=0.9)}


def speed_run(a):
    """at the speed n [r/min] with the torque te [pu, generator: negative]"""
    d, n, te, more = a
    w = (n/15)**2 - te                                          # torque of the wind
    s, steps, r = drive.run(**DRIVES[d], t_end=9.0, n0=n, n_ref=n, n_wind=15*np.sign(w)*np.sqrt(abs(w)), **more)
    end = s['t'] > 8.0
    steady = never_lost(steps, r) and np.ptp((s['n_hat'] - s['n'])[end]) < 0.1
    return steady, 100*(s['n_adapt'] - s['n'])[end].mean()/n, 100*(s['n_hat'] - s['n'])[end].mean()/n


def part_speed(pool, drives):
    print('speed: steady error in % of the real speed, rated torque: of the state w_hat of psm_obsv alone and, in brackets, of the speed'
          '\n  that the control uses, w_hat + x0. bemf_obsv_ipm has only one speed')
    points = ((15.0, 1.0), (15.0, -1.0), (3.75, 1.0), (3.75, -1.0))
    believed = {**{k: dict(data=x) for k, x in WRONG.items()}, 'rs -50 %': dict(data=dict(rs=0.5)), 'dead time 0': dict(inverter=dict(t_dead=0.0))}
    text = lambda x: '%6.2f (%6.3f)' % tuple(x[1:]) if x[0] else 'not stable'
    print('  %-10s %-14s | %s' % ('drive', 'believed', ' | '.join('%15s' % x for x in (
        '15 r/min, motor', '15, generator', '3.75, motor', '3.75, generator'))))
    jobs = [(d, k, *q) for d in drives if d in IGBT for k in believed for q in points]
    if not jobs:
        return
    out = np.array(pool.map(speed_run, [(d, *q, believed[k]) for d, k, *q in jobs], chunksize=1), float).reshape(-1, len(points), 3)
    for (d, k, *_), x in zip(jobs[::len(points)], out):
        print('  %-10s %-14s | %s' % (d, k, ' | '.join('%15s' % text(y) for y in x)))
    largest = np.abs(out[:, :, 2]).max()
    chk('speed that the control uses: largest error [%]', out[:, :, 0].all() and largest < 0.1, '%.3f' % largest)
    print('  other gains of the observer: version 1, generator at 15 r/min, the control believes half of the resistance')
    gains = (0.2, 0.4, 0.7, 1.0)
    print('  %14s | %s' % ('w_chi [rad/s]', ' | '.join('    k_psi = %.1f' % k for k in gains)))
    bands = (30.0, 60.0, 120.0)
    out = np.array(pool.map(speed_run, [('1', 15.0, -1.0, dict(data=dict(rs=0.5), set_=dict(k_psi=k, w_chi=w))) for w in bands for k in gains],
                            chunksize=1), float).reshape(len(bands), len(gains), 3)
    for w, x in zip(bands, out):
        print('  %14.0f | %s' % (w, ' | '.join('%15s' % text(y) for y in x)))
    seen = out[out[:, :, 0] > 0]
    largest = np.abs(seen[:, 2]).max()
    chk('speed that the control uses: largest error [%], where the loop is stable', largest < 0.05, '%.3f' % largest)


# ---------------------------------------------------------------------------------------------------------------- lost
def lost_run(a):
    d, n, torque = a
    _, steps, r = drive.run(**DRIVES[d], t_end=2.3, n0=n, n_ref=n, n_wind=np.sqrt(n*n + 225*torque), dip=(2.0, 2.3))
    return np.nan if r['fault'] else r['udc_max']


def part_lost(pool, drives):
    torques = (0.2, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
    print('lost: the source disappears while the machine is a generator: largest voltage of the DC link [V], without brake chopper')
    print('  %-10s %-10s | %s' % ('drive', 'torque', ' '.join('%5.1f' % x for x in torques)))
    jobs = [(d, n, x) for d in drives if 'start' not in DRIVES[d] for n in (15.0, 9.0, 4.5) for x in torques]
    if not jobs:
        return
    out = np.reshape(pool.map(lost_run, jobs, chunksize=1), (-1, len(torques)))
    for (d, n, _), x in zip(jobs[::len(torques)], out):
        print('  %-10s %4.1f r/min | %s' % (d, n, ' '.join('fault' if np.isnan(y) else '%5.0f' % y for y in x)))
    chk('no fault up to half of the rated torque', not np.isnan(out[:, :3]).any())


# -------------------------------------------------------------------------------------------------------------- listen
def listen_once(a):
    imposed, v, k = a
    g = np.random.default_rng([int(1e4 + 1e3*v), k])
    d = '1_imposed' if imposed else ('1', '2', '1_sic', '2_sic')[k % 4]
    s, steps, r = drive.run(**DRIVES[d], t_end=1.75, n0=15*v, theta0=g.uniform(-np.pi, np.pi), seed=k + 1, n_out=4, **circuit(g, d))
    j = np.flatnonzero(s['state'] == drive.LISTEN)[-1]
    x = r['listen']
    return s['n'][j]/15, x['omega'], x['quality'], x['w_seen'], x['psi'], steps[2][0] - steps[1][0]


def part_listen(pool, runs):
    print('listen: speed and flux of the rotor before the start with psm_obsv, %d runs for each speed, circuit as in the part random' % runs)
    speeds = np.array((-1.0, -0.5, -0.2, -0.1, -0.05, -0.02, 0.0, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 1.2))
    for imposed in (1, 0):
        print('  before the %s' % ('imposed current, version 1' if imposed else
                                  'injection, the two versions, IGBT and SiC: a slow rotor is left to the injection after 0.3 s'))
        print('  %6s | %16s | %22s | %15s | %8s | %14s | %s' % (
            'start', 'speed at the end', 'error of the speed', 'quality', 'turning', 'flux/true', 'time [s]'))
        r = np.array(pool.map(listen_once, [(imposed, v, k) for v in speeds for k in range(runs)], chunksize=8)).reshape(len(speeds), runs, -1)
        for v, x in zip(speeds, r):
            seen = x[:, 3] != 0
            e = (x[:, 1] - x[:, 0])[seen] if seen.any() else np.array([np.nan])
            psi = x[x[:, 4] > 0, 4]
            print('  %6.2f | %7.3f %8.3f | %10.4f %11.4f | %7.2f %7.2f | %4d/%3d | %s | %.2f' % (
                v, x[:, 0].min(), x[:, 0].max(), e.min(), e.max(), x[:, 2].min(), np.median(x[:, 2]), seen.sum(), runs,
                '%6.3f %7.3f' % (psi.min(), psi.max()) if psi.size else '%14s' % '', x[:, 5].max()))
        low = 0.05 if imposed else 0.5
        fast = r[np.abs(speeds) >= low]
        chk('from %.2f pu on: seen, with the right speed (the mean of the time: the rotor slows down)' % low,
            np.all(fast[:, :, 3] != 0) and np.abs(fast[:, :, 1] - fast[:, :, 0]).max() < 0.05)
        slow = r[np.abs(speeds) <= (0.0 if imposed else 0.1)]
        chk('a rotor at rest is never taken as turning' if imposed else 'up to 0.1 pu: left to the injection in time, in between either way',
            np.all(slow[:, :, 3] == 0) and (imposed or slow[:, :, 5].max() < 0.3))


# ---------------------------------------------------------------------------------------------------------------- data
def believed(a):
    d, change, n, n_wind = a
    if n == 0 and 'start' in DRIVES[d]:
        return False, 0, 0
    s, steps, r = drive.run(**DRIVES[d], t_end=6.0, n0=max(n, 3.0), n_ref=n, n_wind=n_wind, data=change)
    end = s['t'] > 5.0
    return never_lost(steps, r), s['dang'][end].mean(), (s['n_hat'] - s['n'])[end].mean()


def part_data(pool, drives):
    print('data: the control believes values of the machine that are wrong; error of the angle in degrees after 6 s, without wind and with'
          '\n  the wind that gives the rated torque to the generator; in brackets the error of the speed in r/min')
    points = ((15.0, 0.0), (15.0, 15*S2), (4.5, 0.0), (4.5, 15*np.sqrt(0.09 + 1.0)), (0.0, 15.0))
    print('  %-10s %-14s | %s' % ('drive', 'believed', ' | '.join(
        '%16s' % x for x in ('15 r/min, motor', '15, generator', '4.5, no load', '4.5, generator', '0, rated torque'))))
    m = machines.machine(1)
    rows = [(d, k, x) for d in drives if d in IGBT for k, x in WRONG.items()] + \
        [(d, 'ld = lq', dict(ld=m['lq']/m['ld'])) for d in drives if d == '1_imposed']
    if not rows:
        return
    out = np.array(pool.map(believed, [(d, x, *q) for d, _, x in rows for q in points], chunksize=1), float).reshape(-1, len(points), 3)
    for (d, k, _), x in zip(rows, out):
        print('  %-10s %-14s | %s' % (d, k, ' | '.join('%7.1f (%6.3f)' % tuple(y[1:]) if y[0] else '%16s' % '-' for y in x)))
    used = out.copy()
    for (d, *_), x in zip(rows, used):
        if 'start' in DRIVES[d]:                                # the imposed current does not hold zero speed
            x[4] = 1, 0, 0
    chk('closed loop all the time', used[:, :, 0].all())
    chk('largest error of the angle [deg]', np.abs(used[:, :, 1]).max() < 20, '%.1f' % np.abs(used[:, :, 1]).max())


# ---------------------------------------------------------------------------------------------------------------- idle
def idle_run(a):
    d, n = a
    s, steps, r = drive.run(**DRIVES[d], t_end=6.0, n0=n, n_ref=n, n_wind=n, n_out=4)
    end = s['t'] > 4.5
    return never_lost(steps, r), np.abs(s['dang'][end]).max(), s['i'][end].max(), np.ptp(s['n_hat'][end])/2


def part_idle(pool, drives):
    print('idle: no torque, speeds without injection: what the noise of the sensors and the dead time do, largest values in 1.5 s')
    print('  %-10s %7s | %5s | %17s | %11s | %25s' % ('drive', 'speed', 'good', 'angle error [deg]', 'current [A]', 'ripple of n_hat [r/min]'))
    jobs = [(d, n) for d in drives for n in (15.0, 7.5, 4.5)]
    out = pool.map(idle_run, jobs, chunksize=1)
    for j, x in zip(jobs, out):
        print('  %-10s %7.1f | %5s | %17.1f | %11.1f | %25.3f' % (*j, 'yes' if x[0] else 'no', *x[1:]))
    chk('holds the speed, angle error [deg]', all(x[0] and x[1] < 5 for x in out), '%.1f' % max(x[1] for x in out))


# -------------------------------------------------------------------------------------------------------------- offset
OFFSET = {'as in the model': {}, 'no offset': dict(bridge=dict(off=(0.0, 0.0, 0.0))),
          'no dead time': dict(bridge=dict(dead=0.0), inverter=dict(t_dead=0.0)),
          'fb_p 0.4': dict(set_=dict(fb_p=0.4)), 'fb_p 0.6': dict(set_=dict(fb_p=0.6)),
          'fb_p 0.4, PLL/4': dict(set_=dict(fb_p=0.4, w_pll=machines.machine(1)['n_nom']*machines.RPM*machines.machine(1)['pp']/4))}


def offset_run(a):
    d, name = a
    run, change = case(d, 'dip'), OFFSET[name]
    s, steps, r = drive.run(**{**run, **change, 'inverter': {**run['inverter'], **change.get('inverter', {})}}, n_out=2)
    missing = (s['t'] > 2.1) & (s['t'] < 3.0)
    return never_lost(steps, r), np.abs(s['dang'][s['t'] > first(steps, drive.CLOSED) + 0.1]).max(), s['i'][missing].max()


def part_offset(pool, drives):
    print('offset: the source is missing for 1 s (case dip) and there is hardly any current. Largest error of the angle in degrees: as in')
    print('  the model, without offset of the current sensors, without dead time, with more feedback fb_p of the flux of bemf_obsv_ipm and with')
    print('  the poles of its PLL four times lower')
    names = [[k for k in OFFSET if 'bemf' in d or 'fb_p' not in k] for d in drives]
    jobs = [(d, k) for d, ks in zip(drives, names) for k in ks]
    out = dict(zip(jobs, pool.map(offset_run, jobs, chunksize=1)))
    print('  %-10s | %s | %20s' % ('drive', ' | '.join('%15s' % k for k in OFFSET), 'current, missing [A]'))
    for d in drives:
        print('  %-10s | %s | %20.1f' % (d, ' | '.join('%15s' % ('%.1f' % out[d, k][1] if (d, k) in out else '') for k in OFFSET),
                                         out[d, 'as in the model'][2]))
    chk('holds the speed, angle error [deg]', all(x[0] and x[1] < 12 for x in out.values()), '%.1f' % max(x[1] for x in out.values()))


# ---------------------------------------------------------------------------------------------------------------- warm
def warm_run(a):
    d, n_low, n_wind = a
    s, steps, r = drive.run(**DRIVES[d], t_end=14.0, n0=7.5, n_ref=7.5, n_wind=n_wind, warm=(2.0, 1.39, 0.9), change=(3.0, n_low))
    end = s['t'] > 13.0
    return never_lost(steps, r), s['n'][end].mean(), (s['n_hat'] - s['n'])[end].mean(), s['dang'][end].mean(), \
        np.abs(s['dang'][s['t'] > 2.0]).max()


def part_warm(pool, drives):
    print('warm: resistance 1.39 times larger and flux 10 % smaller (+100 K) from one sample to the next at 7.5 r/min, then a low speed')
    print('  %-10s %7s %7s | %5s | %9s %12s | %13s %9s' % ('drive', 'speed', 'wind', 'good', 'real', 'error', 'angle at end', 'largest'))
    jobs = [(d, n, w) for d in drives for n in (3.0, 1.5) for w in (0.0, 12.0)]
    out = pool.map(warm_run, jobs, chunksize=1)
    for j, x in zip(jobs, out):
        print('  %-10s %7.1f %7.1f | %5s | %9.3f %12.3f | %13.1f %9.1f' % (*j, 'yes' if x[0] else 'no', *x[1:]))
    chk('holds the speed', all(x[0] and abs(x[1] - j[1]) < 0.3 for j, x in zip(jobs, out)))
    chk('largest error of the angle [deg]', max(x[4] for x in out) < 25, '%.1f' % max(x[4] for x in out))


# -------------------------------------------------------------------------------------------------------------- random
KINDS = {'rest': 'start from rest', 'wind': 'turned backwards by the wind, 0.05 to 0.5 pu', 'coast': 'turning forwards, 0.05 to 1.3 pu, wind',
         'dip': 'source missing for 10 ms to 3 s, torque > -0.7 pu', 'restart': 'stop and new start after 10 ms to 4 s'}


def circuit(g, d):
    """inverter, sensors, source and machine different from what the control believes"""
    sic = DRIVES[d].get('modules') == 'sic'
    true = dict(rs=g.uniform(0.9, 1.4), ld=g.uniform(0.85, 1.1), lq=g.uniform(0.8, 1.1), psi_m=g.uniform(0.9, 1.02))
    m = machines.machine(DRIVES[d]['version'])
    if 'start' not in DRIVES[d]:                                # the injection needs a saliency
        true['lq'] = max(true['lq'], true['ld']*m['ld']/m['lq']/0.9)
    return dict(true=true, bridge=dict(ron=g.uniform(1e-3, 3e-3), vf=g.uniform(1.5, 3.0) if sic else g.uniform(0.2, 1.0),
                                       noise=g.uniform(0.5, 2.0), gain=g.uniform(0.99, 1.01), off=tuple(g.uniform(-1.5, 1.5, 3))),
                inverter=dict(t_dead=(1.5e-6 if sic else 3e-6)*g.uniform(0.6, 1.1)), source=dict(u=(u := g.uniform(1020, 1100)), u0=u))


def random_case(kind, d, k):
    g = np.random.default_rng([list(KINDS).index(kind) + 1, list(DRIVES).index(d) + 1, k])
    a = dict(**DRIVES[d], seed=k + 1, theta0=g.uniform(-np.pi, np.pi), **circuit(g, d))
    brk = g.uniform(1e3, 20e3)
    a['load'] = dict(j=10**g.uniform(5.4, 6.0), t_brk=brk, t_c=min(brk, g.uniform(0.5e3, 5e3)))
    a['n_ref'] = 15*g.uniform(0.3, 1.0)
    if kind == 'rest':
        a['t_end'] = (12 if 'start' in DRIVES[d] else 5) + 12*a['n_ref']/15
    elif kind == 'wind':
        a['n0'] = a['n_wind'] = -15*g.uniform(0.05, 0.5)
        a['n_ref'] = 15*g.uniform(0.25, 0.5)
        a['t_end'] = 24.0
    elif kind == 'coast':
        a['n0'] = 15*g.uniform(0.05, 1.3)
        a['n_wind'] = 15*g.uniform(0.0, S2)
        a['n_ref'] = 15*g.uniform(0.5, 1.0)
        a['t_end'] = 16.0
    else:
        a['n0'] = 15*g.uniform(0.3, 1.0)
        a['n_wind'] = 15*g.uniform(0.0, S2)*g.integers(2)
        a['n_ref'] = max(a['n0'], a['n_ref'])
        a['t_end'] = 20.0
        if kind == 'dip':                                       # generator: the DC link takes only a part of the rated power
            a['dip'] = (2.0, 2.0 + 10**g.uniform(-2, 0.5))
            a['n_ref'] = a['n0']
            a['n_wind'] = np.sqrt(a['n0']**2 + 225*g.uniform(0.0, 0.7))*g.integers(2)
            if g.integers(2) and not a['n_wind']:               # a diode rectifier
                a['source']['back'] = 0
                a['inverter']['p_back'] = 0.0
        else:
            a['stop'] = (2.0, 2.0 + 10**g.uniform(-2, 0.6))
    return a


def random_run(x):
    kind, d, k = x
    a = random_case(kind, d, k)
    s, steps, r = drive.run(**a)
    states = [drive.STATES[c] for _, c in steps]
    end = s['t'] > s['t'][-1] - 0.5
    e = np.abs(s['dang'][end]).max()
    arrived = r['fault'] == 0 and states[-1] == 'CLOSED' and e < 30 and np.abs((s['n'] - s['n_hat'])[end]).max() < 0.5
    return arrived, arrived and states.count('PAUSE') <= (kind == 'dip'), r['i_peak'], e if arrived else 0.0, \
        abs((s['n'] - s['n_hat'])[end].mean()) if arrived else 0.0, r['udc_max'], k, r['fault'], ' '.join(states)


def part_random(pool, drives, runs, kinds):
    print('random: %d runs of each kind for each drive. True values over those that the control believes: resistance 0.9 to 1.4,' % runs)
    print('  Ld 0.85 to 1.1, Lq 0.8 to 1.1 (with the injection Ld/Lq not above 0.9), flux 0.9 to 1.02; dead time that the control believes')
    print('  0.6 to 1.1 of the real one; inertia 0.5 to 2 times, breakaway torque 1 to 20 kNm, DC source 1020 to 1100 V, drop of the')
    print('  modules, noise 0.5 to 2 A rms, offsets to 1.5 A and gain of the sensors, position of the rotor')
    print('  %-10s %-48s | %8s %9s %8s %8s %8s %8s' % ('drive', 'run', 'arrived', 'at the', 'largest', 'angle', 'speed', 'DC link'))
    print('  %-10s %-48s | %8s %9s %8s %8s %8s %8s' % ('', '', '', 'first try', 'cur. [A]', '[deg]', '[r/min]', '[V]'))
    for kind in kinds:
        which = [d for d in drives if 'start' not in DRIVES[d] or kind in ('rest', 'wind', 'restart')]
        out = pool.map(random_run, [(kind, d, k) for d in which for k in range(runs)], chunksize=2)
        for q, d in enumerate(which):
            r = out[q*runs:(q + 1)*runs]
            n, once = sum(x[0] for x in r), sum(x[1] for x in r)
            print('  %-10s %-48s | %4d/%3d %5d/%3d %8.0f %8.1f %8.3f %8.0f' % (d, KINDS[kind], n, runs, once, runs, max(x[2] for x in r),
                                                                            max(x[3] for x in r), max(x[4] for x in r), max(x[5] for x in r)))
            for x in r:
                if not x[1]:
                    print('      k = %d: fault %d, %s' % x[6:9])
            chk('%s, %s: all arrive' % (kind, d), n == runs)


# ------------------------------------------------------------------------------------------------------------- simulink
def closed_at(t, state):
    k = np.flatnonzero(state == drive.CLOSED)
    return t[k[0]] if k.size else np.nan


def part_simulink(pool, drives):
    files = [(d, k, FOLDER/'results'/('version_%s_%s.csv' % (d, k))) for d in drives for k in CASES]
    files = [x for x in files if x[2].exists()]
    print('simulink: results/*.csv, from the blocks of Simscape and of the library, against the same runs of this check: same PWM, dead')
    print('  time and control, other noise. Speeds are compared up to the closing of the loop and, each with its own time, from there on')
    if not files:
        print('  no results/*.csv: run run_cases.m')
        return
    print('  %-10s %-10s | %-15s | %-15s | %-16s | %-15s | %-15s | %-17s' % ('drive', 'case', 'loop closed [s]', 'speed diff. max', 'speed at the end',
                                                                          'angle error end', 'peak current', 'DC link Sim. [V]'))
    print('  %-10s %-10s | %7s %7s | %7s %7s | %7s %8s | %7s %7s | %7s %7s |' % ('', '', 'Sim.', 'here', 'before', 'after', 'Sim.', 'here', 'Sim.',
                                                                              'here', 'Sim.', 'here'))
    here = pool.map(simulated, [(d, k) for d, k, _ in files], chunksize=1)
    for (d, k, file), s in zip(files, here):
        with open(file, newline='') as f:
            rows = list(csv.reader(f))
        x = dict(zip(rows[0], np.array(rows[1:], float).T))
        cx, cs = closed_at(x['t'], x['state']), closed_at(s['t'], s['state'])
        t = np.arange(0, min(cx, cs), 0.02)
        before = np.abs(np.interp(t, x['t'], x['n']) - np.interp(t, s['t'], s['n'])).max()
        t = np.arange(0, min(x['t'][-1] - cx, s['t'][-1] - cs), 0.02)
        after = np.abs(np.interp(t + cx, x['t'], x['n']) - np.interp(t + cs, s['t'], s['n'])).max()
        print('  %-10s %-10s | %7.2f %7.2f | %7.3f %7.3f | %7.2f %8.2f | %7.1f %7.1f | %7.0f %7.0f | %6.0f to %4.0f' % (
            d, k, cx, cs, before, after, x['n'][-1], s['n'][-1], x['angle_error'][-1], s['dang'][-1], x['i'].max(), s['i'].max(),
            x['u_dc'].min(), x['u_dc'].max()))
        chk('%s, %s: closed loop at the end, same speed, angle error, current, DC link' % (d, k),
            x['state'][-1] == drive.CLOSED and abs(cx - cs) < 1.0 and before < 0.5 and after < 0.5 and abs(x['angle_error'][-1]) < 5
            and abs(x['i'].max() - s['i'].max()) < 40 and x['u_dc'].max() < machines.INVERTER['udc_max'])


def simulated(a):
    d, name = a
    return drive.run(**case(d, name))[0]


if __name__ == '__main__':
    parts = 'files observer cases starts low inject saliency speed lost listen data idle offset warm random simulink'.split()
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('parts', nargs='*', default=parts, metavar='part', help=', '.join(parts))
    p.add_argument('--drives', default=','.join(DRIVES))
    p.add_argument('--runs', type=int, default=12)
    p.add_argument('--kinds', default=','.join(KINDS))
    a = p.parse_args()
    drives = a.drives.split(',')
    drive.library()
    with Pool(min(4, os.cpu_count() or 1)) as pool:
        more = {'files': (), 'observer': (), 'listen': (pool, a.runs), 'random': (pool, drives, a.runs, a.kinds.split(','))}
        for part in parts:
            if part in a.parts:
                globals()['part_' + part](*more.get(part, (pool, drives)))
    print('ALL CHECKS PASSED' if not failed else '%d CHECK(S) FAILED: %s' % (len(failed), '; '.join(failed)))
    raise SystemExit(len(failed) > 0)
