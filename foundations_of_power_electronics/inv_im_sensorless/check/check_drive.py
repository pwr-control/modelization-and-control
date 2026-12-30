#!/usr/bin/env python3
"""Check of the control in ccode without MATLAB: the C code is compiled with gcc and runs against a simulated motor (plant.c)
that has what a real one has and the block im_uvw_2 has not: iron that saturates, bars with skin effect, resistances that
change with the temperature.

    python3 check_drive.py                          all the parts, about 3 minutes with 4 cores
    python3 check_drive.py motors ident             only these parts
    python3 check_drive.py random --runs 200        more runs with random values
    python3 check_drive.py random --kinds rest,dip  only these kinds of runs

Parts: files     numbers of setup_param.m against the C code and motors.py
       pwm       mean voltage and dead time of im_pwm_simulink.c
       motors    the six motors of motors.py, start with the nameplate only; the same motors wound for 460 V, 60 Hz
       sizes     motors of 4 to 30 kW with 2 to 8 poles, same settings of the control
       connection  star instead of delta, delta instead of star, a wire missing: the drive must stop at once with the fault 13
       ident     the same six motors, parameters measured by the drive
       warm      the motor becomes 100 K warmer after the start, then low speed: the resistance of the stator is measured
                 at the start only
       listen    speed of the rotor before the start, for speeds from -600 to 1700 r/min
       random    motor, temperature, saturation, fan, wind, mains, sensors drawn at random
       simulink  results/*.csv, written by run_cases.m, against the same runs here

It needs numpy, scipy, gcc and the repository `library` (next to modelization-and-control, or PWR_LIBRARY=folder).
"""
import argparse
import csv
import ctypes as ct
import os
import re
from multiprocessing import Pool

import numpy as np

import drive
import motors

FOLDER = drive.HERE.parent
NAMES = list(motors.CATALOGUE)
failed = []


def chk(label, ok, text):
    print('  %-78s %s  %s' % (label, text, 'OK' if ok else 'FAIL'))
    if not ok:
        failed.append(label)


# ---------------------------------------------------------------------------------------------------------------- files
def part_files():
    print('files')
    m = (FOLDER/'setup_param.m').read_text()
    c = (drive.CODE/'im_drive.c').read_text()
    h = (drive.CODE/'im_drive.h').read_text()
    w = (drive.CODE/'im_drive_simulink.c').read_text()
    body = c[c.index('void im_settings_default'):]
    default = {k: float(v) for k, v in re.findall(r's->(\w+) = ([\d.]+)f?;', body[:body.index('\n}')])}
    matlab = {k: float(v) for k, v in re.findall(r'^\s+s\.(\w+) = ([\d.]+);', m, re.M)}
    block = h[h.index('struct im_settings_s'):h.index('} im_settings_t')]
    struct = [x.strip() for line in re.findall(r'^\t(?:float|int)\s+([\w, ]+);', block, re.M) for x in line.split(',')]
    chk('settings: names and order of im_settings_t, setup_param.m, wrapper', struct == list(matlab) == re.findall(r'\bs\.(\w+) = ', w)
        and set(struct) == set(default), '%d values' % len(struct))
    chk('settings: values of setup_param.m = im_settings_default()', all(matlab[k] == default[k] for k in struct), '')

    rows = re.findall(r"^\s*(?:MOTORS = \{)?'([^']+)',\s+([\d., ]+?)(?:\};)?$", m, re.M)
    table = {n: [float(x) for x in v.split(',')] for n, v in rows}
    worst = 0.0
    for n in NAMES:
        q = motors.parameters(n)
        mine = [q['plate'][1], q['plate'][2], q['plate'][4], q['plate'][5], q['rs'], q['rr'], 1e3*q['lm'], 1e3*q['ll'], q['j']]
        worst = max(worst, max(abs(a/b - 1) for a, b in zip(table[n], mine)))
    chk('motors: table of setup_param.m = motors.py', list(table) == NAMES and worst < 1e-3, 'largest difference %.1e' % worst)
    names = re.search(r"log_drive = \{(.*?)\};", m, re.S).group(1)
    out = re.findall(r'^\tfloat\t(\w+);', (drive.CODE/'im_drive_simulink.h').read_text(), re.M)
    chk('log: signals of param.sim.log_drive are outputs of the wrapper', set(re.findall(r"'(\w+)'", names)) <= set(out), '')


# ------------------------------------------------------------------------------------------------------------------ pwm
class Gates(ct.Structure):
    _fields_ = [('q%d' % k, ct.c_float) for k in range(1, 7)]


def part_pwm():
    print('pwm')
    lib = drive.library()
    f = lib.im_pwm_process_simulink
    f.restype = Gates
    f.argtypes = [ct.c_ubyte] + [ct.c_float]*6
    duty = (0.5013, 0.0371, 0.9222)
    for n, dead, periods in ((125, 3, 80), (250, 6, 40)):       # 1 and 0.5 us
        g = np.array([[getattr(q, 'q%d' % k) for k in range(1, 7)] for q in
                      (f(int(k == 0), *duty, 1.0, n, dead) for k in range(2*n*periods))])
        upper, lower = g[:, 0::2], g[:, 1::2]
        chk('%d steps in half a period: never both switches of a leg on' % n, not np.any(upper*lower), '')
        both_off = (1 - upper)*(1 - lower)
        chk('dead time: twice in each period of the carrier', np.all(both_off.sum(0)[[0, 1, 2]] <= dead*(2*periods + 1))
            and np.all(both_off.sum(0) >= dead*(2*periods - 1)), '%d steps' % dead)
        # with the current out of the leg the voltage is high while the upper switch is on, with the current into it while the
        # lower one is off: the mean of the two is the duty cycle
        mean = 0.5*(upper.mean(0) + 1 - lower.mean(0))
        chk('mean of the duty cycle, although a step is %.1f %%' % (100/n), np.max(np.abs(mean - duty)) < 2e-4,
            'error %.1e' % np.max(np.abs(mean - duty)))


# --------------------------------------------------------------------------------------------------------------- motors
def start(a):
    name, bars, identify = a
    s, steps, r = drive.run(name, t_end=30.0 if identify else 17.0, identify=identify, bars=bars)
    t = drive.true_values(name, bars=bars)
    p = r['par']
    return dict(name=name, bars=bars, state=drive.STATES[steps[-1][1]], n=s['n'][-1], n_hat=s['n_hat'][-1], angle=s['dang'][-1],
                psi=s['psi'][-1], i=s['i'][-1], peak=r['i_peak'], done=r['identified'], u_err=p['u_err']*motors.parameters(name)['ub'],
                ratio={k: p[k]/t[k] for k in ('rs', 'lsigma', 'rr', 'lm')})


def table(pool, identify):
    print('  %-18s %-8s %9s %9s %7s %7s %7s %6s | %5s %6s %5s %5s %6s' % (
        'motor', 'rotor', 'speed', 'estimated', 'angle', 'flux', 'I/Imax', 'peak', 'rs', 'lsigma', 'rr', 'lm', 'u_err'))
    print('  %-18s %-8s %9s %9s %7s %7s %7s %6s | %30s %6s' % ('', '', '[r/min]', '[r/min]', '[deg]', '[pu]', '[pu]', '[A]',
                                                               'value of the drive / true value', '[V]'))
    out = pool.map(start, [(n, b, identify) for n in NAMES for b in (False, True)], chunksize=1)
    for x in out:
        q = motors.parameters(x['name'])
        print('  %-18s %-8s %9.1f %9.1f %7.1f %7.2f %7.2f %6.1f | %5.2f %6.2f %5.2f %5.2f %6.2f' % (
            x['name'], 'bars' if x['bars'] else 'one cage', x['n'], x['n_hat'], x['angle'], x['psi'], x['i']/q['ib'], x['peak'],
            x['ratio']['rs'], x['ratio']['lsigma'], x['ratio']['rr'], x['ratio']['lm'], x['u_err']))
    chk('all arrive', all(x['state'] == 'CLOSED' and abs(x['n'] - 1475) < 10 for x in out), '')
    chk('largest error of the estimated speed [r/min]', max(abs(x['n'] - x['n_hat']) for x in out) < 10,
        '%.1f' % max(abs(x['n'] - x['n_hat']) for x in out))
    chk('largest error of the angle of the flux [deg]', max(abs(x['angle']) for x in out) < 10,
        '%.1f' % max(abs(x['angle']) for x in out))
    chk('largest current [A], limit of the control 80', max(x['peak'] for x in out) < 90, '%.1f' % max(x['peak'] for x in out))
    return out


def sixty(a):
    """Nameplate 460 V, 60 Hz; fan of 22 kW at 1800 r/min."""
    name, n0 = a
    q = drive.rewound(name, 460.0, 60.0)
    s, steps, r = drive.run(q, t_end=20.0, n0=n0, n_ref=1775.0, udc=621.0, fan=dict(rho=(1500/1800)**3))
    return steps[-1][1] == drive.CLOSED, s['n'][-1], s['n_hat'][-1], s['dang'][-1], r['i_peak']/q['ib']


def part_motors(pool):
    print('motors: start from rest with the nameplate only, true error of the inverter 6 V')
    table(pool, False)
    r = np.array(pool.map(sixty, [(n, n0) for n in NAMES for n0 in (0.0, 1000.0)], chunksize=1), float)
    chk('the same motors wound for 460 V, 60 Hz, from rest and from 1000 r/min: 1775 r/min', np.all(r[:, 0])
        and np.all(np.abs(r[:, 1] - 1775) < 12) and np.all(np.abs(r[:, 3]) < 10),
        '%.0f to %.0f, angle error up to %.1f deg, peak current up to %.2f pu' % (r[:, 1].min(), r[:, 1].max(), np.abs(r[:, 3]).max(),
                                                                               r[:, 4].max()))


# usual nameplates, not of a catalogue: W, V, A, Hz, r/min, power factor; inertia of the fan [kg m2]
SIZES = {'4 kW, 4 poles': ((4e3, 400.0, 8.2, 50.0, 1450.0, 0.80), 0.2), '7.5 kW, 4 poles': ((7.5e3, 400.0, 14.6, 50.0, 1465.0, 0.82), 0.5),
         '11 kW, 2 poles': ((11e3, 400.0, 19.7, 50.0, 2940.0, 0.88), 0.3), '15 kW, 4 poles': ((15e3, 400.0, 28.6, 50.0, 1470.0, 0.82), 1.2),
         '15 kW, 8 poles': ((15e3, 400.0, 32.0, 50.0, 730.0, 0.76), 6.0), '22 kW, 2 poles': ((22e3, 400.0, 38.8, 50.0, 2950.0, 0.88), 0.7),
         '22 kW, 6 poles': ((22e3, 400.0, 43.4, 50.0, 980.0, 0.79), 4.0), '30 kW, 4 poles': ((30e3, 400.0, 55.0, 50.0, 1480.0, 0.84), 3.0)}


def size(a):
    """Start at rest, against the wind (20 % of the speed), of a fan that turns (60 %), with measurement; reference 98.3 %."""
    name, lsigma, share, x, identify = a
    plate, j = SIZES[name]
    q = drive.of_nameplate(plate, lsigma, share)
    n1 = 60*plate[3]/q['pp']
    t = plate[0]/(n1*np.pi/30)
    s, steps, r = drive.run(q, t_end=32.0 if identify else 20.0, n0=x*n1, n_ref=0.983*n1, identify=identify,
                            fan=dict(j=j, t_brk=0.05*t, t_c=0.015*t, n_wind=x*n1, p_nom=plate[0], n_nom=n1))
    late = s['t'] > s['t'][-1] - 1
    return (steps[-1][1] == drive.CLOSED and abs(s['n'][-1]/n1 - 0.983) < 0.01, 100*(s['n_hat'][-1] - s['n'][-1])/n1,
            np.abs(s['dang'][late]).max(), r['i_peak']/q['ib'])


def part_sizes(pool):
    print('sizes: other motors, true leakage 0.16 and 0.26 pu, 60 and 40 % of the losses in the stator; each at rest, against the wind,'
          '\n  with the fan already turning, and with the measurement of the motor')
    jobs = [(n, *m, x, i) for n in SIZES for m in ((0.16, 0.6), (0.26, 0.4)) for x, i in ((0.0, False), (-0.2, False), (0.6, False), (0.0, True))]
    r = np.array(pool.map(size, jobs, chunksize=1), float).reshape(len(SIZES), -1, 4)
    print('  %-16s | %7s | %16s %12s %9s' % ('motor', 'arrived', 'speed error [%]', 'angle [deg]', 'peak [pu]'))
    for n, x in zip(SIZES, r):
        print('  %-16s | %3d/%3d | %7.2f to %5.2f %12.1f %9.2f' % (n, x[:, 0].sum(), len(x), x[:, 1].min(), x[:, 1].max(), x[:, 2].max(), x[:, 3].max()))
    x = r.reshape(-1, 4)
    chk('all arrive', x[:, 0].all(), '%d of %d' % (x[:, 0].sum(), len(x)))
    chk('largest errors of speed [%] and angle [deg]', np.abs(x[:, 1]).max() < 1 and x[:, 2].max() < 10, '%.2f, %.1f' % (np.abs(x[:, 1]).max(), x[:, 2].max()))


def connected(a):
    name, kind, before, heat, u_err, bars = a
    right = motors.parameters(name)
    q = drive.rewound(name, WRONG[kind], 50.0) if kind in WRONG else right
    s, st, r = drive.run(q, t_end=25.0 if before < 0 else 1.0, plate=right['plate'], heat=heat, u_err=u_err, bars=bars, n0=before,
                         fan=dict(n_wind=before), wires=[100*(kind == 'wire %d missing' % k) for k in (1, 2, 3)])
    return r['fault'], st[-1][0], r['leakage'], r['leakage']/drive.true_values(right, heat, bars)['lsigma']


WRONG = {'delta instead of star': 400/np.sqrt(3), 'star instead of delta': 400*np.sqrt(3)}


def part_connection(pool):
    print('connection: the motor is not connected as the nameplate says; rotor at rest, turned backwards by the wind and braked first, or'
          '\n  already turning forwards: then the leakage inductance is not measured, only a missing wire is seen')
    print('  %-22s | %18s | %-20s | %s' % ('', 'before the start', 'leakage inductance', 'stop with the fault 13'))
    kinds = ['as on the nameplate', *WRONG, 'wire 1 missing', 'wire 2 missing', 'wire 3 missing']
    rows = [(k, n) for k in kinds for n in (0, -300, 900) if n <= 0 or k not in WRONG]
    jobs = [(name, *x, h, u, b) for x in rows for name in NAMES for h, u in ((0.8, 4.0), (1.4, 8.5)) for b in (False, True)]
    r = np.array(pool.map(connected, jobs, chunksize=4), float).reshape(len(rows), -1, 4)
    good = {}
    for (k, n), x in zip(rows, r):
        stop = x[x[:, 0] == 13]
        good.setdefault(k == kinds[0], []).extend((x[:, 0] == (0 if k == kinds[0] else 13)))
        print('  %-22s | %12d r/min | %6.3f to %6.3f pu | %2d of %d%s' % (k, n, x[:, 2].min(), x[:, 2].max(), len(stop), len(x),
              ', after %.2f to %.2f s' % (stop[:, 1].min(), stop[:, 1].max()) if len(stop) else ''))
    print('  the right motors, leakage inductance measured over the true one: %.2f to %.2f at rest, %.2f to %.2f after the brake'
          % tuple(f(r[k, :, 3]) for k in (0, 1) for f in (np.min, np.max)))
    chk('never if the motor is connected as it must be', all(good[True]), '%d of %d' % (sum(good[True]), len(good[True])))
    chk('always if it is not', all(good[False]), '%d of %d' % (sum(good[False]), len(good[False])))


def part_ident(pool):
    print('ident: the drive measures the motor, then starts')
    out = table(pool, True)
    for bars, limits in ((False, dict(rs=(0.97, 1.03), lsigma=(0.95, 1.05), rr=(0.95, 1.05), lm=(0.8, 1.2))),
                         (True, dict(rs=(0.97, 1.03), lsigma=(0.95, 1.10), rr=(0.95, 1.30), lm=(0.8, 1.2)))):
        for k, (low, high) in limits.items():
            v = [x['ratio'][k] for x in out if x['bars'] == bars]
            chk('%s: %s over the true value' % ('rotor with bars' if bars else 'one cage', k), min(v) > low and max(v) < high,
                '%.2f to %.2f' % (min(v), max(v)))
    chk('all accepted', all(x['done'] == 1 for x in out), '')


# ----------------------------------------------------------------------------------------------------------------- warm
def warm_run(a):
    name, bars, known, n_low = a
    kw = dict(heat=0.75, bars=bars)
    par = drive.run(name, t_end=13.0, identify=True, **kw)[2]['par'] if known else None
    s, steps, _ = drive.run(name, t_end=26.0, n_ref=600.0, change=(9.0, n_low), warm=(8.5, 1.39), par=par, **kw)
    end = s['t'] > 25.0
    return len(steps) == 4 and steps[-1][1] == drive.CLOSED, s['n'][end].mean(), (s['n_hat'] - s['n'])[end].mean(), \
        s['dang'][end].mean(), np.abs(s['dang'][s['t'] > 5.0]).max()


def part_warm(pool):
    print('warm: start with the motor at 20 degC, 600 r/min; resistances 1.39 times larger (120 degC) from one sample to the next,')
    print('  then a low speed. Six motors, one cage or bars')
    print('  %-10s %9s | %8s %14s %16s %16s' % ('parameters', 'speed', 'runs', 'speed error', 'angle error', 'largest angle'))
    print('  %-10s %9s | %8s %14s %16s %16s' % ('', '[r/min]', 'good', '[r/min]', 'at the end [deg]', 'error [deg]'))
    for known in (False, True):
        for n_low in (300.0, 150.0):
            r = np.array(pool.map(warm_run, [(n, b, known, n_low) for n in NAMES for b in (False, True)], chunksize=1), float)
            label = 'measured' if known else 'nameplate'
            print('  %-10s %9.0f | %4d/%3d %6.1f to %4.1f %7.1f to %5.1f %16.1f' % (
                label, n_low, r[:, 0].sum(), len(r), r[:, 2].min(), r[:, 2].max(), r[:, 3].min(), r[:, 3].max(), r[:, 4].max()))
            chk('%s, %.0f r/min: holds the speed' % (label, n_low), np.all(r[:, 0]) and np.all(np.abs(r[:, 1] - n_low) < 5)
                and r[:, 4].max() < 15, '')


# --------------------------------------------------------------------------------------------------------------- listen
def listen_once(a):
    n0, k = a
    g = np.random.default_rng([1000 + n0, k])
    fan = dict(j=g.uniform(0.8, 5.0), t_brk=30.0 if n0 == 0 else 2.0, t_c=2.0, n_wind=n0 if n0 < 0 else 0.0)
    s, _, r = drive.run(NAMES[g.integers(6)], heat=g.uniform(0.65, 1.35), ksat=g.uniform(0.15, 0.45), bars=bool(g.integers(2)),
                        u_err=g.uniform(4, 8.5), r_on=g.uniform(0.008, 0.016), noise=g.uniform(0.2, 0.6),
                        off=tuple(g.uniform(-0.4, 0.4, 2)), gain=g.uniform(0.99, 1.01), seed=k + 1, n0=n0,
                        psi0=g.uniform(0, 0.15) if k % 2 else 0.0, fan=fan, t_end=0.32, udc=g.uniform(485, 590),
                        ripple=g.uniform(0, 0.04), n_out=1)
    j = np.flatnonzero(s['state'] == drive.LISTEN)[-1]
    return s['n'][j], 1500*r['listen'][0], r['listen'][1], 1500*r['listen'][3]


def part_listen(pool, runs):
    print('listen: speed measured with a constant current before the start, %d runs for each speed' % runs)
    print('  %7s | %-22s | %-30s | %-22s | %8s' % ('start', 'speed at the end', 'error of the measured speed', 'quality', 'turning'))
    print('  %7s | %-22s | %-30s | %-22s | %8s' % ('[r/min]', '[r/min]', '[r/min]: median, 5 and 95 %', 'smallest, median', 'runs'))
    speeds = (-600, -300, -150, -75, -30, 0, 30, 75, 150, 300, 600, 1000, 1475, 1700)
    r = np.array(pool.map(listen_once, [(n, k) for n in speeds for k in range(runs)], chunksize=20)).reshape(len(speeds), runs, 4)
    wrong = missed = false = 0
    for n0, x in zip(speeds, r):
        e = x[:, 1] - x[:, 0]
        seen = x[:, 3] != 0
        print('  %7d | %9.0f to %9.0f | %8.1f %9.1f %9.1f | %8.2f %12.2f | %8d' % (
            n0, x[:, 0].min(), x[:, 0].max(), np.median(e), *np.percentile(e, [5, 95]), x[:, 2].min(), np.median(x[:, 2]), seen.sum()))
        if abs(n0) >= 150:
            missed += np.sum(~seen)
            wrong += np.sum(x[seen, 3]*n0 < 0)
        if n0 == 0:
            false = seen.sum()
    chk('from 150 r/min on: rotor not seen, or seen with the wrong direction', missed + wrong == 0, '%d and %d' % (missed, wrong))
    chk('rotor at rest taken as turning (then the drive only brakes longer)', false <= 0.03*runs, '%d of %d' % (false, runs))


# --------------------------------------------------------------------------------------------------------------- random
KINDS = {'rest': 'start from rest', 'wind': 'fan turned backwards by the wind, 50 to 400 r/min',
         'coast': 'fan that turns forwards, 60 to 1475 r/min', 'dip': 'mains missing for 10 ms to 3 s at rated speed',
         'restart': 'stop and new start after 10 ms to 4 s'}


def case(kind, k, known):
    g = np.random.default_rng([list(KINDS).index(kind) + 1, k])
    a = dict(name=NAMES[g.integers(6)], heat=g.uniform(0.7, 1.35), ksat=g.uniform(0.15, 0.45), nsat=g.uniform(5, 9),
             bars=bool(g.integers(2)), udc=g.uniform(485, 590), ripple=g.uniform(0, 0.04), u_err=g.uniform(4, 8.5),
             r_on=g.uniform(0.008, 0.016), noise=g.uniform(0.1, 0.5), off=tuple(g.uniform(-0.4, 0.4, 2)),
             gain=g.uniform(0.99, 1.01), seed=k + 1, t_end=22.0)
    fan = dict(j=g.uniform(0.8, 5.0), t_brk=g.uniform(2, 56))
    fan['t_c'] = min(fan['t_brk'], g.uniform(1, 4))
    if kind == 'wind':
        a['n0'] = fan['n_wind'] = -g.uniform(50, 400)
    elif kind == 'coast':
        a['n0'] = g.uniform(60, 1475)
        a['psi0'] = g.uniform(0, 0.2)*g.integers(2)
    elif kind == 'dip':
        a.update(dip=(14.0, 14.0 + 10**g.uniform(-2, 0.5), 200.0), t_end=30.0)
    elif kind == 'restart':
        a.update(stop=(14.0, 14.0 + 10**g.uniform(-2, 0.6)), t_end=30.0)
    a['fan'] = fan
    cold = g.uniform(0.65, 1.0)
    missing = 0
    if known:                                   # measured before, with the motor at another temperature
        b = dict(a, t_end=13.5, identify=True, heat=cold, n0=0.0, psi0=0.0, dip=None, stop=None, fan=dict(fan, n_wind=0.0))
        r = drive.run(**b)[2]
        a['par'] = r['par'] if r['identified'] == 1 else None
        missing = int(r['identified'] != 1)
    return a, missing


def random_run(x):
    kind, k, known = x
    a, missing = case(kind, k, known)
    s, steps, r = drive.run(**a)
    states = [drive.STATES[c] for _, c in steps]
    arrived = states[-1] == 'CLOSED' and abs(s['n'][-1] - s['n_hat'][-1]) < 30 and s['n'][-1] > 1250
    first = states.count('PAUSE') <= (kind == 'dip')
    return arrived, arrived and first, r['i_peak'], np.abs(s['dang'][-200:]).max() if arrived else 0.0, \
        abs(s['n'][-1] - s['n_hat'][-1]) if arrived else 0.0, missing, k


def part_random(pool, runs, kinds):
    print('random: %d runs of each kind. Six motors, resistances 0.7 to 1.35 times those of the catalogue, saturation, one cage or'
          % runs)
    print('  bars, DC link 485 to 590 V, true error of the inverter 4 to 8.5 V (6 V in the control), noise, offset and gain of the')
    print('  sensors, inertia of the fan 0.8 to 5 kg m2, breakaway torque 2 to 56 Nm')
    print('  %-10s %-52s | %8s %9s %8s %8s %8s' % ('parameters', 'run', 'arrived', 'at the', 'largest', 'angle of', 'speed'))
    print('  %-10s %-52s | %8s %9s %8s %8s %8s' % ('', '', '', 'first try', 'cur. [A]', 'flux [d]', '[r/min]'))
    for known in (False, True):
        for kind in kinds:
            r = pool.map(random_run, [(kind, k, known) for k in range(runs)], chunksize=4)
            n, first = sum(x[0] for x in r), sum(x[1] for x in r)
            print('  %-10s %-52s | %4d/%3d %5d/%3d %8.0f %8.1f %8.1f%s' % (
                'measured' if known else 'nameplate', KINDS[kind], n, runs, first, runs, max(x[2] for x in r), max(x[3] for x in r),
                max(x[4] for x in r), '   (%d not measured: nameplate)' % sum(x[5] for x in r) if any(x[5] for x in r) else ''))
            chk('%s, %s: all arrive' % (kind, 'measured' if known else 'nameplate'), n == runs,
                '' if n == runs else 'not: k = ' + ', '.join(str(x[6]) for x in r if not x[0]))


# ------------------------------------------------------------------------------------------------------------- simulink
SIMULINK = {'rest': dict(t_end=15.0), 'identify': dict(t_end=27.0, identify=True),
            'wind': dict(t_end=18.0, n0=-300.0, fan=dict(j=2.0, t_brk=7.0, t_c=2.0, n_wind=-300.0)), 'coast': dict(t_end=8.0, n0=900.0),
            'dip': None, 'slow_down': dict(t_end=10.0, n0=1400.0, change=(2.5, 750.0))}


def times(t, state, before=None):
    """times at which the state CLOSED starts, or the state `before` ends"""
    name = np.array(drive.STATES)[state.astype(int)]
    if before:
        return t[1:][(name[:-1] == before) & (name[1:] != before)]
    return t[np.r_[name[0] == 'CLOSED', (name[1:] == 'CLOSED') & (name[:-1] != 'CLOSED')]]


def part_simulink():
    folder = FOLDER/'results'
    files = [k for k in SIMULINK if (folder/(k + '.csv')).exists()]
    print('simulink: results/*.csv, with switched inverter, rectifier and the blocks of the library, against the simulation of this')
    print('  check, which has a mean inverter on a stiff DC link of 540 V: same motor (ABB M3BP IE3, one cage, no saturation).')
    print('  The speeds are compared up to the end of the first brake, after which the noise can decide for a second one, and')
    print('  from the closing of the loop on. The case `dip` has no counterpart here.')
    if not files:
        print('  no results/*.csv: run run_cases.m')
        return
    print('  %-10s | %-19s | %-15s | %-16s | %-15s | %-7s | %s' % ('', 'difference of speed', 'loop closed at', 'speed at the end',
                                                              'at the end', 'largest', 'DC link'))
    print('  %-10s | %9s %9s | %7s %7s | %7s %8s | %7s %7s | %7s | %7s' % ('case', 'mean', 'largest', 'Sim.', 'here', 'Sim.', 'here',
                                                                      'n - est.', 'angle', 'cur.', '[V]'))
    for name in files:
        with open(folder/(name + '.csv'), newline='') as f:
            rows = list(csv.reader(f))
        x = dict(zip(rows[0], np.array(rows[1:], float).T))
        cx = times(x['t'], x['state'])
        text, same = '%9s %9s | %7.2f %7s | %7.1f %8s' % ('', '', cx[-1], '', x['n'][-1], ''), True
        if SIMULINK[name]:
            s, _, _ = drive.run('ABB M3BP IE3', bars=False, ksat=0.0, u_err=6.48,
                                inverter=(125e-6, 80.0, 130.0, 6.48, 0.012, 1.5, 900.0), **SIMULINK[name])
            cs = times(s['t'], s['state'])
            end = min([cx[0], cs[0]] + [y[0] for y in (times(z['t'], z['state'], 'BRAKE') for z in (x, s)) if y.size])
            t = np.arange(0, end, 0.02)
            d = np.abs(np.interp(t, x['t'], x['n']) - np.interp(t, s['t'], s['n']))
            t = np.arange(0, min(x['t'][-1] - cx[0], s['t'][-1] - cs[0]), 0.02)
            d = np.r_[d, np.abs(np.interp(t + cx[0], x['t'], x['n']) - np.interp(t + cs[0], s['t'], s['n']))]
            text = '%9.1f %9.1f | %7.2f %7.2f | %7.1f %8.1f' % (d.mean(), d.max(), cx[-1], cs[-1], x['n'][-1], s['n'][-1])
            same = d.mean() < 15 and abs(x['n'][-1] - s['n'][-1]) < 10
        print('  %-10s | %s | %7.1f %7.1f | %7.1f | %3.0f-%3.0f' % (name, text, x['n'][-1] - x['n_hat'][-1], x['angle_error'][-1],
                                                                x['i'].max(), x['u_dc'].min(), x['u_dc'].max()))
        chk('%s: closed loop at the end, errors, current, DC link%s'
            % (name, ', same speed' if SIMULINK[name] else ''),
            same and drive.STATES[int(x['state'][-1])] == 'CLOSED' and abs(x['n'][-1] - x['n_hat'][-1]) < 10
            and abs(x['angle_error'][-1]) < 10 and x['i'].max() < 90 and x['u_dc'].max() < 800, '')


if __name__ == '__main__':
    parts = 'files pwm motors sizes connection ident warm listen random simulink'.split()
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('parts', nargs='*', default=parts, metavar='part', help=', '.join(parts))
    p.add_argument('--runs', type=int, default=60)
    p.add_argument('--kinds', default=','.join(KINDS))
    a = p.parse_args()
    drive.library()
    with Pool(min(4, os.cpu_count() or 1)) as pool:
        for part in parts:
            if part not in a.parts:
                continue
            {'files': part_files, 'pwm': part_pwm, 'motors': lambda: part_motors(pool),
             'sizes': lambda: part_sizes(pool), 'connection': lambda: part_connection(pool), 'ident': lambda: part_ident(pool),
             'warm': lambda: part_warm(pool), 'listen': lambda: part_listen(pool, a.runs), 'random': lambda: part_random(pool, a.runs, a.kinds.split(',')),
             'simulink': part_simulink}[part]()
    print('ALL CHECKS PASSED' if not failed else '%d CHECK(S) FAILED: %s' % (len(failed), '; '.join(failed)))
    raise SystemExit(len(failed) > 0)
