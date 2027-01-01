#!/usr/bin/env python3
"""Check of the control in ccode without MATLAB: the C code is compiled with gcc and runs against the circuit of the model written in
C (plant.c): PWM and TRGO of the library block, dead time, bridge, machine, turbine, DC link, sensors with noise.

    python3 check_drive.py                            all the parts, 4 to 5 minutes with 4 cores
    python3 check_drive.py observer starts            only these parts
    python3 check_drive.py random --runs 200          more runs with random values
    python3 check_drive.py random --kinds rest,wind   only these kinds of runs

Parts: files     numbers of setup_param.m against the C code and machines.py
       observer  psm_obsv.c against the test vectors of the note psm_nonlinear_observer, step by step
       cases     the cases of the model, the two versions of the machine
       starts    starts from many speeds and positions of the rotor
       low       version 2 at zero speed with the rated torque, at low speed, through a reversal
       lost      the source disappears while the machine is a generator
       listen    speed of the rotor measured before the start
       data      the control believes wrong values of the machine
       warm      the machine becomes 100 K warmer while it runs, then low speed
       random    machine, load, wind, source, sensors, commands drawn at random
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
NAMES = {1: 'version 1', 2: 'version 2'}
failed = []


def chk(label, ok, text=''):
    print('  %-84s %s  %s' % (label, text, 'OK' if ok else 'FAIL'))
    if not ok:
        failed.append(label)


def first(steps, state):
    return next((t for t, k in steps if k == state), np.nan)


# the cases of setup_param.m; speeds in r/min
S2 = np.sqrt(2)
CASES = {'rest': dict(t_end=22.0),
         'wind': dict(t_end=20.0, n0=-3.0, n_wind=-3.0),
         'coast': dict(t_end=12.0, n0=7.5, n_wind=15*S2),
         'dip': dict(t_end=6.0, n0=14.25, dip=(2.0, 3.0), source=dict(back=0), inverter=dict(p_back=0.0)),
         'slow_down': dict(t_end=10.0, n0=14.25, n_wind=15.0, change=(2.5, 7.5)),
         'stop': dict(t_end=8.0, n0=3.0, n_wind=15.0, n_ref=0.0)}


# --------------------------------------------------------------------------------------------------------------- files
def matlab(version, case):
    """The numbers of setup_param.m: its assignments are plain arithmetic, evaluated here without MATLAB"""
    text = re.sub(r'\.\.\.\s*\n\s*', ' ', (FOLDER/'setup_param.m').read_text())
    main, tail = text.split('function s = settings')
    param = SimpleNamespace(**{k: SimpleNamespace() for k in 'sim time motor load source dclink inv meas ctrl'.split()})
    s = SimpleNamespace()
    names = dict(param=param, s=s, case_name=case, rpm=np.pi/30, pi=np.pi, sqrt=np.sqrt, min=min, version=version, m=param.motor, v=param.inv)

    def value(x):
        x = x.replace('^', '**')
        row = re.fullmatch(r'\[(.*)\]', x)
        return [eval(y, names) for y in re.split(r',\s*|\s+', row[1])] if row else eval(x, names)

    head, rest = main.split("    switch case_name\n")
    chosen = re.search(r"case '%s'\n(.*?)(?=\n        (?:case|otherwise))" % case, rest, re.S)[1]
    for line in (head + chosen + rest[rest.index('\n    end\n'):]).splitlines():
        if q := re.match(r'\s*LQ = \[(.*)\];', line):
            names['LQ'] = lambda k, x=[eval(y) for y in q[1].split(',')]: x[k - 1]
        elif (q := re.match(r"\s*param\.(\w+)\.(\w+) = ([^;'{]+);", line)) and 'settings' not in line:
            setattr(getattr(param, q[1]), q[2], value(q[3]))
    names.update(t_mech=param.motor.t_mech, omega_b=param.motor.omega_bez, injection=version - 1)
    order = []
    for k, x in re.findall(r'^\s+s\.(\w+) = ([^;]+);', tail, re.M):
        setattr(s, k, value(x))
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
    for v in NAMES:
        p, s, order = matlab(v, 'rest')
        c = drive.settings(v)
        chk('%s, settings: names and order of psm_settings_t, values of psm_settings_default()' % NAMES[v],
            order == members['settings'] and same([getattr(s, k) for k in order], [getattr(c, k) for k in order]))
        m = machines.machine(v)
        chk('%s, machine: setup_param.m = machines.py' % NAMES[v], same(p.motor.data, [m[k] for k in 'pp n_nom i_nom rs ld lq psi_m'.split()])
            and same([p.motor.J, p.motor.t_mech], [m['j'], machines.t_mech(v)])
            and same([p.motor.Lmu + 1.5*(p.motor.La - p.motor.Lb), p.motor.Lmu + 1.5*(p.motor.La + p.motor.Lb)], [m['ld'], m['lq']]))
    i = {**machines.INVERTER, 'ts': 125e-6, 't_dead': 3e-6}
    chk('inverter: names and order of psm_inverter_t, setup_param.m = machines.py', same(p.inv.data, [i[k] for k in members['inverter']]))
    t, q, x, b = machines.LOAD, machines.SOURCE, p.meas, machines.BRIDGE
    chk('turbine, source, sensors, bridge: setup_param.m = machines.py',
        same([1e3*p.load.P_nom, p.load.n_nom, p.load.J, p.load.tau_brk, p.load.tau_c, p.load.w_brk],
             [t[k] for k in 'p_nom n_nom j t_brk t_c w_brk'.split()])
        and same([p.source.u_dc, p.source.R, p.source.L, p.dclink.C, p.dclink.u_0], [q[k] for k in 'u r l c u0'.split()])
        and same([x.i_lsb, x.i_noise, x.i_gain[0], *x.i_offset], [b['lsb'], b['noise'], b['gain'], *b['off']])
        and same([p.inv.Ron, p.inv.Vf, p.inv.Rd], [b['ron'], b['vf'], b['rd']]))
    for k, a in CASES.items():
        p, _, _ = matlab(1, k)
        dip, change = a.get('dip', (1e3, 1e3)), a.get('change', (1e3, a.get('n_ref', 15.0)))
        chk('case %s: setup_param.m = CASES of this file' % k, same(
            [p.sim.t_end, p.sim.n_0, p.load.n_wind, p.ctrl.n_ref, p.source.dip_from, p.source.dip_to, p.ctrl.t_ref2, p.ctrl.n_ref2, p.inv.p_back,
             p.source.R_beside < 1],
            [a['t_end'], a.get('n0', 0.0), a.get('n_wind', 0.0), a.get('n_ref', 15.0), *dip, *change, a.get('inverter', i)['p_back'],
             a.get('source', q)['back']]))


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
    version, name = a
    s, steps, r = drive.run(version, **CASES[name])
    closed = [t for t, k in steps if k == drive.CLOSED]
    on = (s['state'] == drive.CLOSED) & (s['t'] > closed[0] + 0.1)
    end = s['t'] > s['t'][-1] - 0.5
    return closed[0], s['n'][-1], s['n_hat'][-1], s['te'][end].mean(), np.abs(s['dang'][on]).max(), np.abs(s['dang'][end]).max(), r['i_peak'], \
        r['udc_min'], r['udc_max'], r['fault'] == 0 and steps[-1][1] == drive.CLOSED, [drive.STATES[k] for _, k in steps]


def part_cases(pool):
    print('cases: those of setup_param.m; n in r/min, torque in kNm, error of the angle of the magnets in degrees')
    print('  %-9s %-9s | %6s | %16s | %6s | %15s | %6s | %9s | %s' % (
        '', 'case', 'closed', 'speed at the end', 'torque', 'angle error', 'peak', 'DC link', 'states'))
    print('  %-9s %-9s | %6s | %7s %8s | %6s | %7s %7s | %6s | %9s |' % (
        '', '', '[s]', 'real', 'estim.', 'at end', 'largest', 'at end', '[A]', '[V]'))
    jobs = [(v, k) for v in NAMES for k in CASES]
    out = pool.map(case_run, jobs, chunksize=1)
    for (v, k), x in zip(jobs, out):
        print('  %-9s %-9s | %6.2f | %7.2f %8.2f | %6.0f | %7.1f %7.1f | %6.0f | %4.0f-%4.0f | %s' % (NAMES[v], k, *x[:9], ' '.join(x[10])))
    chk('closed loop at the end, no fault', all(x[9] for x in out))
    chk('largest error of the angle [deg]', max(x[4] for x in out) < 10, '%.1f' % max(x[4] for x in out))
    chk('largest current [A], limit of the control 568', max(x[6] for x in out) < 600, '%.0f' % max(x[6] for x in out))


# -------------------------------------------------------------------------------------------------------------- starts
def duration(version, v):
    """enough to close the loop from the speed v [pu] and to see a second of it"""
    if version == 1:
        return 1.6 if v > 0.15 else (13.0 if v >= -0.05 else 14.0 + 12*abs(v))
    return 1.6 if v > 0.25 else 4.0


def start(a):
    version, v, theta, seed, kw = a
    s, steps, r = drive.run(version, t_end=duration(version, v), n0=15*v, theta0=theta, seed=seed, n_out=16, **kw)
    closed = s['state'] == drive.CLOSED
    return r['fault'] == 0 and closed[-1] and abs(s['dang'][-1]) < 10, first(steps, drive.CLOSED), \
        np.abs(s['dang'][closed]).max() if closed.any() else np.nan, abs(s['dang'][-1]), r['i_peak'], r['udc_max'], r['tries']


def part_starts(pool, positions=8):
    print('starts: from every speed with %d positions of the rotor' % positions)
    print('  %-9s %6s | %7s | %16s | %22s | %7s | %7s' % ('', 'speed', 'good', 'loop closed [s]', 'largest angle err. [deg]', 'peak', 'DC link'))
    print('  %-9s %6s | %7s | %7s %8s | %13s %10s | %7s | %7s' % ('', '[pu]', '', 'from', 'to', 'after closing', 'at the end', '[A]', '[V]'))
    speeds = (-0.6, -0.3, -0.1, -0.05, -0.03, 0.0, 0.03, 0.05, 0.1, 0.2, 0.5, 1.0, 1.2)
    jobs = [(v, n, k*2*np.pi/positions + 0.1, k + 1, {}) for v in NAMES for n in speeds for k in range(positions)]
    r = np.array(pool.map(start, jobs, chunksize=2), float).reshape(2, len(speeds), positions, -1)
    for v, y in zip(NAMES, r):
        for n, x in zip(speeds, y):
            print('  %-9s %6.2f | %3d/%3d | %7.2f %8.2f | %13.1f %10.1f | %7.0f | %7.0f' % (
                NAMES[v], n, x[:, 0].sum(), positions, x[:, 1].min(), x[:, 1].max(), x[:, 2].max(), x[:, 3].max(), x[:, 4].max(), x[:, 5].max()))
    x = r.reshape(-1, r.shape[-1])
    chk('all arrive', x[:, 0].all(), '%d of %d' % (x[:, 0].sum(), len(x)))
    chk('at the first attempt', x[:, 6].max() == 0)
    chk('largest error of the angle after the closing of the loop [deg]', x[:, 2].max() < 20, '%.1f' % x[:, 2].max())


# ----------------------------------------------------------------------------------------------------------------- low
LOW = {'from 4.5 to -4.5 r/min': dict(n_ref=4.5, change=(5.0, -4.5), t_end=12.0),
       'zero, wind 15 r/min (rated torque)': dict(n_ref=0.0, n_wind=15.0), 'zero, wind -15 r/min': dict(n_ref=0.0, n_wind=-15.0),
       '0.75 r/min, wind -12 r/min': dict(n_ref=0.75, n_wind=-12.0), '0.75 r/min, wind 15 r/min': dict(n_ref=0.75, n_wind=15.0),
       '2.25 r/min, wind 15 r/min': dict(n_ref=2.25, n_wind=15.0), '2.25 r/min, wind -12 r/min': dict(n_ref=2.25, n_wind=-12.0)}


def low_run(name):
    s, steps, r = drive.run(2, **{'t_end': 12.0, **LOW[name]})
    on = (s['state'] == drive.CLOSED) & (s['t'] > first(steps, drive.CLOSED) + 0.1)
    end = s['t'] > s['t'][-1] - 1
    return r['fault'] == 0 and drive.PAUSE not in [k for _, k in steps], s['n'][end].mean(), s['te'][end].mean(), \
        np.abs(s['dang'][on]).max(), np.abs(s['dang'][end]).max(), r['i_peak'], np.abs((s['n'] - s['n_hat'])[on]).max()


def part_low(pool):
    print('low: version 2 near zero speed, from rest; the injection is on below 3.3 r/min')
    print('  %-36s | %8s %8s | %17s | %11s | %7s' % ('reference and wind', 'speed', 'torque', 'angle error [deg]', 'speed error', 'peak'))
    print('  %-36s | %8s %8s | %8s %8s | %11s | %7s' % ('', '[r/min]', '[kNm]', 'largest', 'at end', '[r/min]', '[A]'))
    out = pool.map(low_run, LOW, chunksize=1)
    for k, x in zip(LOW, out):
        print('  %-36s | %8.3f %8.0f | %8.1f %8.1f | %11.2f | %7.0f' % (k, *x[1:5], x[6], x[5]))
    chk('speed at the end, never lost', all(x[0] and abs(x[1] - q.get('change', (0, q['n_ref']))[1]) < 0.15 for x, q in zip(out, LOW.values())))
    chk('largest error of the angle [deg]', max(x[3] for x in out) < 10, '%.1f' % max(x[3] for x in out))


# ---------------------------------------------------------------------------------------------------------------- lost
def lost_run(a):
    version, n, torque = a
    _, steps, r = drive.run(version, t_end=2.3, n0=n, n_ref=n, n_wind=np.sqrt(n*n + 225*torque), dip=(2.0, 2.3))
    return np.nan if r['fault'] else r['udc_max']


def part_lost(pool):
    torques = (0.2, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
    print('lost: the source disappears while the machine is a generator: largest voltage of the DC link [V], without brake chopper')
    print('  %-9s %-9s | %s' % ('', 'torque', ' '.join('%5.1f' % x for x in torques)))
    jobs = [(v, n, x) for v in NAMES for n in (15.0, 9.0, 4.5) for x in torques]
    out = np.reshape(pool.map(lost_run, jobs, chunksize=1), (-1, len(torques)))
    for (v, n, _), x in zip(jobs[::len(torques)], out):
        print('  %-9s %4.1f r/min | %s' % (NAMES[v], n, ' '.join('fault' if np.isnan(y) else '%5.0f' % y for y in x)))
    chk('no fault up to half of the rated torque', not np.isnan(out[:, :3]).any())


# -------------------------------------------------------------------------------------------------------------- listen
def listen_once(a):
    v, k = a
    g = np.random.default_rng([int(1e4 + 1e3*v), k])
    version = 1 + k % 2
    s, steps, r = drive.run(version, t_end=1.75, n0=15*v, theta0=g.uniform(-np.pi, np.pi), seed=k + 1, n_out=4, **circuit(g))
    j = np.flatnonzero(s['state'] == drive.LISTEN)[-1]
    x = r['listen']
    return s['n'][j]/15, x['omega'], x['quality'], x['w_seen'], x['psi'], steps[2][0] - steps[1][0]


def part_listen(pool, runs):
    print('listen: speed and flux of the rotor before the start, %d runs for each speed, circuit as in the part random' % runs)
    print('  %6s | %16s | %22s | %15s | %8s | %14s | %s' % ('start', 'speed at the end', 'error of the speed', 'quality', 'turning', 'flux/true', 'time [s]'))
    speeds = (-1.0, -0.5, -0.2, -0.1, -0.05, -0.02, 0.0, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 1.2)
    r = np.array(pool.map(listen_once, [(v, k) for v in speeds for k in range(runs)], chunksize=8)).reshape(len(speeds), runs, -1)
    for v, x in zip(speeds, r):
        seen = x[:, 3] != 0
        e = (x[:, 1] - x[:, 0])[seen] if seen.any() else np.array([np.nan])
        psi = x[x[:, 4] > 0, 4]
        print('  %6.2f | %7.3f %8.3f | %10.4f %11.4f | %7.2f %7.2f | %4d/%3d | %s | %.2f' % (
            v, x[:, 0].min(), x[:, 0].max(), e.min(), e.max(), x[:, 2].min(), np.median(x[:, 2]), seen.sum(), runs,
            '%6.3f %7.3f' % (psi.min(), psi.max()) if psi.size else '%14s' % '', x[:, 5].max()))
    fast = np.abs(np.array(speeds)) >= 0.05
    chk('from 0.05 pu on: seen, with the right speed (the mean of the time: the rotor slows down)', np.all(r[fast][:, :, 3] != 0)
        and np.abs(r[fast][:, :, 1] - r[fast][:, :, 0]).max() < 0.05)
    chk('a rotor at rest is never taken as turning', np.all(r[list(speeds).index(0.0)][:, 3] == 0))


# ---------------------------------------------------------------------------------------------------------------- data
WRONG = {'right values': {}, 'rs +30 %': dict(rs=1.3), 'rs -30 %': dict(rs=0.7), 'ld +20 %': dict(ld=1.2), 'ld -20 %': dict(ld=0.8),
         'lq +20 %': dict(lq=1.2), 'lq -20 %': dict(lq=0.8), 'psi_m +10 %': dict(psi_m=1.1), 'psi_m -10 %': dict(psi_m=0.9)}


def believed(a):
    version, change, speed, n_wind = a
    s, steps, r = drive.run(version, t_end=6.0, n0=15*speed, n_ref=15*speed, n_wind=15*n_wind, data=change)
    closed = s['state'] == drive.CLOSED
    end = s['t'] > 5.0
    return r['fault'] == 0 and len(steps) == 3 and closed[-1], s['dang'][end].mean(), (s['n_hat'] - s['n'])[end].mean()/15, s['te'][end].mean()/183.3


def part_data(pool):
    print('data: the control believes values of the machine that are wrong; error of the angle in degrees after 6 s, without and with'
          '\n  the wind that gives the rated torque to the generator. In brackets the error of the speed in % of the rated one')
    points = ((1.0, 0.0), (1.0, S2), (0.3, 0.0), (0.3, np.sqrt(0.09 + 1.0)))
    print('  %-9s %-14s | %s' % ('', 'believed', ' | '.join(
        '%18s' % x for x in ('15 r/min, motor', '15 r/min, gener.', '4.5 r/min, no load', '4.5 r/min, gener.'))))
    special = {1: {'ld = lq': dict(ld=machines.machine(1)['lq']/machines.machine(1)['ld'])}, 2: {}}
    jobs = [(v, k, *q) for v in NAMES for k in {**WRONG, **special[v]} for q in points]
    out = np.array(pool.map(believed, [(v, {**WRONG, **special[v]}[k], *q) for v, k, *q in jobs], chunksize=1), float).reshape(-1, len(points), 4)
    for (v, k, *_), x in zip(jobs[::len(points)], out):
        print('  %-9s %-14s | %s' % (NAMES[v], k, ' | '.join('%8.1f (%6.2f) ' % (y[1], 100*y[2]) if y[0] else '%18s' % 'lost' for y in x)))
    chk('closed loop all the time', out[:, :, 0].all())
    chk('largest error of the angle [deg]', np.abs(out[:, :, 1]).max() < 20, '%.1f' % np.abs(out[:, :, 1]).max())


# ---------------------------------------------------------------------------------------------------------------- warm
def warm_run(a):
    version, n_low, n_wind = a
    s, steps, r = drive.run(version, t_end=14.0, n0=7.5, n_ref=7.5, n_wind=n_wind, warm=(2.0, 1.39, 0.9), change=(3.0, n_low))
    end = s['t'] > 13.0
    return r['fault'] == 0 and len(steps) == 3, s['n'][end].mean(), (s['n_hat'] - s['n'])[end].mean(), s['dang'][end].mean(), \
        np.abs(s['dang'][s['t'] > 2.0]).max()


def part_warm(pool):
    print('warm: resistance 1.39 times larger and flux 10 % smaller (+100 K) from one sample to the next at 7.5 r/min, then a low speed')
    print('  %-9s %7s %7s | %5s | %9s %12s | %13s %9s' % ('', 'speed', 'wind', 'good', 'real', 'error', 'angle at end', 'largest'))
    jobs = [(v, n, w) for v in NAMES for n in (3.0, 1.5) for w in (0.0, 12.0)]
    out = pool.map(warm_run, jobs, chunksize=1)
    for (v, n, w), x in zip(jobs, out):
        print('  %-9s %7.1f %7.1f | %5s | %9.3f %12.3f | %13.1f %9.1f' % (NAMES[v], n, w, 'yes' if x[0] else 'no', *x[1:]))
    chk('holds the speed', all(x[0] and abs(x[1] - j[1]) < 0.3 for j, x in zip(jobs, out)))
    chk('largest error of the angle [deg]', max(x[4] for x in out) < 25, '%.1f' % max(x[4] for x in out))


# -------------------------------------------------------------------------------------------------------------- random
KINDS = {'rest': 'start from rest', 'wind': 'turned backwards by the wind, 0.05 to 0.5 pu', 'coast': 'turning forwards, 0.05 to 1.3 pu, wind',
         'dip': 'source missing for 10 ms to 3 s, torque > -0.7 pu', 'restart': 'stop and new start after 10 ms to 4 s'}


def circuit(g):
    """inverter, sensors, source and machine different from what the control believes"""
    return dict(true=dict(rs=g.uniform(0.9, 1.4), ld=g.uniform(0.85, 1.1), lq=g.uniform(0.8, 1.1), psi_m=g.uniform(0.9, 1.02)),
                bridge=dict(ron=g.uniform(1e-3, 3e-3), vf=g.uniform(0.2, 1.0), noise=g.uniform(0.5, 2.0), gain=g.uniform(0.99, 1.01),
                            off=tuple(g.uniform(-1.5, 1.5, 3))),
                source=dict(u=(u := g.uniform(1020, 1100)), u0=u))


def random_case(kind, version, k):
    g = np.random.default_rng([list(KINDS).index(kind) + 1, version, k])
    a = dict(version=version, seed=k + 1, theta0=g.uniform(-np.pi, np.pi), **circuit(g))
    brk = g.uniform(1e3, 20e3)
    a['load'] = dict(j=10**g.uniform(5.4, 6.0), t_brk=brk, t_c=min(brk, g.uniform(0.5e3, 5e3)))
    a['n_ref'] = 15*g.uniform(0.3, 1.0)
    if kind == 'rest':
        a['t_end'] = 12 + 12*a['n_ref']/15 if version == 1 else 5 + 12*a['n_ref']/15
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
                a['inverter'] = dict(p_back=0.0)
        else:
            a['stop'] = (2.0, 2.0 + 10**g.uniform(-2, 0.6))
    return a


def random_run(x):
    kind, version, k = x
    a = random_case(kind, version, k)
    s, steps, r = drive.run(**a)
    states = [drive.STATES[c] for _, c in steps]
    end = s['t'] > s['t'][-1] - 0.5
    e = np.abs(s['dang'][end]).max()
    arrived = r['fault'] == 0 and states[-1] == 'CLOSED' and e < 30 and np.abs((s['n'] - s['n_hat'])[end]).max() < 0.5
    return arrived, arrived and states.count('PAUSE') <= (kind == 'dip'), r['i_peak'], e if arrived else 0.0, \
        abs((s['n'] - s['n_hat'])[end].mean()) if arrived else 0.0, r['udc_max'], k, r['fault'], ' '.join(states)


def part_random(pool, runs, kinds):
    print('random: %d runs of each kind for each version. True values over those that the control believes: resistance 0.9 to 1.4,' % runs)
    print('  Ld 0.85 to 1.1, Lq 0.8 to 1.1, flux 0.9 to 1.02; inertia 0.5 to 2 times, breakaway torque 1 to 20 kNm, DC source 1020 to')
    print('  1100 V, drop of the diodes, noise 0.5 to 2 A rms, offsets to 1.5 A and gain of the sensors, position of the rotor')
    print('  %-9s %-48s | %8s %9s %8s %8s %8s %8s' % ('', 'run', 'arrived', 'at the', 'largest', 'angle', 'speed', 'DC link'))
    print('  %-9s %-48s | %8s %9s %8s %8s %8s %8s' % ('', '', '', 'first try', 'cur. [A]', '[deg]', '[r/min]', '[V]'))
    for kind in kinds:
        out = pool.map(random_run, [(kind, v, k) for v in NAMES for k in range(runs)], chunksize=2)
        for v in NAMES:
            r = out[(v - 1)*runs:v*runs]
            n, once = sum(x[0] for x in r), sum(x[1] for x in r)
            print('  %-9s %-48s | %4d/%3d %5d/%3d %8.0f %8.1f %8.3f %8.0f' % (NAMES[v], KINDS[kind], n, runs, once, runs, max(x[2] for x in r),
                                                                            max(x[3] for x in r), max(x[4] for x in r), max(x[5] for x in r)))
            for x in r:
                if not x[1]:
                    print('      k = %d: fault %d, %s' % x[6:9])
            chk('%s, %s: all arrive' % (kind, NAMES[v]), n == runs)


# ------------------------------------------------------------------------------------------------------------- simulink
def closed_at(t, state):
    k = np.flatnonzero(state == drive.CLOSED)
    return t[k[0]] if k.size else np.nan


def part_simulink(pool):
    files = [(v, k, FOLDER/'results'/('version_%d_%s.csv' % (v, k))) for v in NAMES for k in CASES]
    files = [x for x in files if x[2].exists()]
    print('simulink: results/*.csv, from the blocks of Simscape and of the library, against the same runs of this check: same PWM, dead')
    print('  time and control, other noise. Speeds are compared up to the closing of the loop and, each with its own time, from there on')
    if not files:
        print('  no results/*.csv: run run_cases.m')
        return
    print('  %-9s %-9s | %-15s | %-15s | %-16s | %-15s | %-15s | %-17s' % ('', 'case', 'loop closed [s]', 'speed diff. max', 'speed at the end',
                                                                          'angle error end', 'peak current', 'DC link Sim. [V]'))
    print('  %-9s %-9s | %7s %7s | %7s %7s | %7s %8s | %7s %7s | %7s %7s |' % ('', '', 'Sim.', 'here', 'before', 'after', 'Sim.', 'here', 'Sim.',
                                                                              'here', 'Sim.', 'here'))
    here = pool.map(simulated, [(v, k) for v, k, _ in files], chunksize=1)
    for (v, k, file), s in zip(files, here):
        with open(file, newline='') as f:
            rows = list(csv.reader(f))
        x = dict(zip(rows[0], np.array(rows[1:], float).T))
        cx, cs = closed_at(x['t'], x['state']), closed_at(s['t'], s['state'])
        t = np.arange(0, min(cx, cs), 0.02)
        before = np.abs(np.interp(t, x['t'], x['n']) - np.interp(t, s['t'], s['n'])).max()
        t = np.arange(0, min(x['t'][-1] - cx, s['t'][-1] - cs), 0.02)
        after = np.abs(np.interp(t + cx, x['t'], x['n']) - np.interp(t + cs, s['t'], s['n'])).max()
        print('  %-9s %-9s | %7.2f %7.2f | %7.3f %7.3f | %7.2f %8.2f | %7.1f %7.1f | %7.0f %7.0f | %6.0f to %4.0f' % (
            NAMES[v], k, cx, cs, before, after, x['n'][-1], s['n'][-1], x['angle_error'][-1], s['dang'][-1], x['i'].max(), s['i'].max(),
            x['u_dc'].min(), x['u_dc'].max()))
        chk('%s, %s: closed loop at the end, same speed, angle error, current, DC link' % (NAMES[v], k),
            x['state'][-1] == drive.CLOSED and abs(cx - cs) < 1.0 and before < 0.5 and after < 0.5 and abs(x['angle_error'][-1]) < 5
            and abs(x['i'].max() - s['i'].max()) < 40 and x['u_dc'].max() < machines.INVERTER['udc_max'])


def simulated(a):
    version, name = a
    return drive.run(version, **CASES[name])[0]


if __name__ == '__main__':
    parts = 'files observer cases starts low lost listen data warm random simulink'.split()
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('parts', nargs='*', default=parts, metavar='part', help=', '.join(parts))
    p.add_argument('--runs', type=int, default=20)
    p.add_argument('--kinds', default=','.join(KINDS))
    a = p.parse_args()
    drive.library()
    with Pool(min(4, os.cpu_count() or 1)) as pool:
        for part in parts:
            if part in a.parts:
                {'files': part_files, 'observer': part_observer, 'cases': lambda: part_cases(pool),
                 'starts': lambda: part_starts(pool), 'low': lambda: part_low(pool), 'lost': lambda: part_lost(pool),
                 'listen': lambda: part_listen(pool, a.runs), 'data': lambda: part_data(pool), 'warm': lambda: part_warm(pool),
                 'random': lambda: part_random(pool, a.runs, a.kinds.split(',')), 'simulink': lambda: part_simulink(pool)}[part]()
    print('ALL CHECKS PASSED' if not failed else '%d CHECK(S) FAILED: %s' % (len(failed), '; '.join(failed)))
    raise SystemExit(len(failed) > 0)
