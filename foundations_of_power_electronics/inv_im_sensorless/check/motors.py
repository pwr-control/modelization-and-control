#!/usr/bin/env python3
"""Standard induction motors of 22 kW, 4 poles: catalogue data and equivalent circuits that give them back.

The catalogues give rated speed, efficiency and power factor at 100, 75 and 50 % of the load; two of them the no-load current
too. The circuit (stator resistance, leakage, magnetizing reactance, resistance of the rotor, iron and friction losses) is
fitted to these numbers. The leakage is the value that the data can tell least: a weak target of 1.1 ohm is added, measured
with the rated current in the locked-rotor tests of two ABB motors.

    python3 motors.py            prints the table
"""
import numpy as np
from scipy.optimize import brentq, least_squares

LOADS = (1.0, 0.75, 0.5)
#            name              V    r/min  A     efficiency [%]      power factor        I0 [A] Is/In  Ts/Tn Tm/Tn J [kg m2]
CATALOGUE = {
    'ABB M3BP IE2':          (400, 1475, 41.0, (92.3, 93.3, 93.2), (0.84, 0.81, 0.71), 13.9, 7.3, 2.6, 3.0, 0.195),
    'ABB M3BP IE3':          (400, 1480, 41.5, (93.3, 94.1, 94.1), (0.82, 0.78, 0.69), 16.6, 8.2, 2.8, 3.1, 0.217),
    'WEG W22 IE2':           (400, 1465, 40.5, (92.3, 92.5, 92.2), (0.85, 0.80, 0.70), None, 6.8, 2.6, 2.9, 0.201),
    'WEG W22 IE3':           (415, 1475, 40.6, (93.0, 92.8, 91.9), (0.81, 0.74, 0.62), None, 7.3, 3.4, 3.4, 0.210),
    'WEG W22 IE4':           (400, 1483, 42.5, (94.5, 94.3, 93.3), (0.79, 0.73, 0.61), None, 8.7, 3.0, 3.3, 0.320),
    'Cantoni 3SIE IE3':      (400, 1475, 41.1, (93.0, 92.8, 91.4), (0.83, 0.79, 0.67), None, 8.5, 3.2, 3.6, 0.185),
}
SOURCES = {
    'ABB M3BP IE2': 'https://www.baldor.com/api/products/MM18224-PPN/drawings/MM18224-PPN_TECH',
    'ABB M3BP IE3': 'https://www.baldor.com/api/products/EMM18224-PPN/drawings/EMM18224-PPN_TECH',
    'WEG W22 IE2': 'https://static.weg.net/medias/downloadcenter/he7/h40/WEG-WMO-w22-ie2-european-market-50106242-brochure-english-web.pdf',
    'WEG W22 IE3': 'https://static.weg.net/medias/downloadcenter/h00/h9e/MKT-WMO-W22-Technical-Catalogue-Aus-R1-0523-web.pdf',
    'WEG W22 IE4': 'https://static.weg.net/medias/downloadcenter/h33/h4a/WEG-w22-three-phase-induction-motors-european-market-50025712-brochure-english-web.pdf',
    'Cantoni 3SIE IE3': 'https://cantonigroup.com/celma/en/pdf/144/3SIE180L4',
}
P_N, F_N, POLE_PAIRS = 22e3, 50.0, 2
FRICTION = 0.006*P_N                                    # W, bearings and own fan of the motor


def circuit(p, s, v):
    """Currents of the stator and of the rotor and power through the air gap, at the slip s."""
    r1, r2, x, xm, rfe = p
    z2 = r2/s + 0.5j*x
    zm = 1j*xm*rfe/(rfe + 1j*xm)
    zp = z2*zm/(z2 + zm)
    i = v/(r1 + 0.5j*x + zp)
    i2 = i*zp/z2
    return i, i2, 3*abs(i2)**2*r2/s


def point(p, p_out, v):
    """Slip, current, power factor, efficiency with the power p_out at the shaft."""
    s = brentq(lambda s: (circuit(p, s, v)[2] - FRICTION)*(1 - s) - p_out, 1e-5, 0.08)
    i = circuit(p, s, v)[0]
    return s, abs(i), i.real/abs(i), p_out/(3*v*i.real)


def fit(name, use_i0=True):
    u, n, i_n, eta, pf, i0 = CATALOGUE[name][:6]
    v = u/np.sqrt(3)

    def residual(q):
        p, r = np.exp(q), []
        for load, e, c in zip(LOADS, eta, pf):
            try:
                s, i, cos, ef = point(p, load*P_N, v)
            except ValueError:
                return np.full(12, 10.0)
            i_cat = load*P_N/(np.sqrt(3)*u*c*e/100)
            r += [(i/i_cat - 1)/0.01, (cos - c)/0.01, (ef - e/100)/0.003]
            if load == 1.0:
                r.append((s - (1 - n/1500))/0.001)
        r.append(np.log(p[2]/1.1)/0.25)
        r.append((abs(circuit(p, 1e-6, v)[0])/i0 - 1)/0.02 if i0 and use_i0 else 0.0)
        return np.array(r)
    return np.exp(least_squares(residual, np.log([0.12, 0.07, 1.1, 14.0, 400.0]), max_nfev=400).x)


def parameters(name):
    """Values for the simulation: ohm and henry of a phase in star connection, with nameplate and base values."""
    u, n, i_n, eta, pf, i0, _, _, _, j = CATALOGUE[name]
    r1, r2, x, xm, _ = fit(name)
    w = 2*np.pi*F_N
    ub, ib = u*np.sqrt(2/3), i_n*np.sqrt(2)
    lm, ll = xm/w, 0.5*x/w
    lr = lm + ll
    kr = lm/lr
    zb = ub/ib
    return dict(rs=r1, rr=r2, lm=lm, ll=ll, j=j, plate=(P_N, u, i_n, F_N, n, pf[0]), ub=ub, ib=ib, zb=zb, lb=zb/w,
                i0=abs(circuit((r1, r2, x, xm, 1e9), 1e-6, u/np.sqrt(3))[0])/i_n,
                pu=dict(rs=r1/zb, lsigma=(lm + ll - lm**2/lr)*w/zb, rr=kr**2*r2/zb, lm=lm**2/lr*w/zb), tr=lr/r2)


if __name__ == '__main__':
    print('%-18s %6s %6s %6s %7s | per unit, inverse-gamma: %6s %7s %7s %6s %7s %9s' % (
        'motor', 'Rs', 'Rr', 'Xs+Xr', 'Xm', 'Rs', 'Lsigma', 'RR', 'LM', 'Tr [s]', 'I0/In'))
    for name in CATALOGUE:
        r1, r2, x, xm, _ = fit(name)
        q = parameters(name)
        i0 = CATALOGUE[name][5]
        without = fit(name, use_i0=False)
        u = CATALOGUE[name][0]
        guess = abs(circuit(without, 1e-6, u/np.sqrt(3))[0])/CATALOGUE[name][2]
        print('%-18s %6.3f %6.3f %6.2f %7.2f |  %30.4f %7.3f %7.4f %6.2f %7.2f %6.2f%s' % (
            name, r1, r2, x, xm, q['pu']['rs'], q['pu']['lsigma'], q['pu']['rr'], q['pu']['lm'], q['tr'], guess,
            '  (catalogue %.2f)' % (i0/CATALOGUE[name][2]) if i0 else ''))
