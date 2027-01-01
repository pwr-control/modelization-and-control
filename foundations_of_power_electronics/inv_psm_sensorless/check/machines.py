"""Data of the two machines of inv_psm_sensorless, of what they turn, of the source and of the inverter, the same as in setup_param.m.

Direct drive, 288 kW, 15 r/min, 120 poles, interior magnets: one of the six three-phase systems of a wind generator. Given: speed,
torque 1100/6 kNm, poles, current 309 A rms; the flux of the magnets follows from torque and current with i_d = 0. Inductances and
resistance are chosen for a machine of this kind and 690 V: the same as in the note psm_nonlinear_observer (repository
repositories-documentation).
    version 1   little saliency
    version 2   the same machine with Lq/Ld = 2.5
Inverter of inv_psm, 250 kW: 370 A rms, DC link 1070 V, with its output inductor, which the control sees as a part of the machine.
    igbt    its modules, 4 kHz
    sic     modules SKM1700MB20R4S2I4 of the library (SiC MOSFET, 2000 V), 10 kHz
Turbine: inertia and friction are assumptions.
"""
import numpy as np

RPM = np.pi/30
LD, LQ, RS = 3.18e-3, {1: 4.38e-3, 2: 2.5*3.18e-3}, 46.98e-3    # H, H, ohm
L_OUT, R_OUT = 230e-6, 157*0.05*230e-6                          # H, ohm: output inductor


def machine(version, inductor=True):
    pp, n, t, i = 60, 15.0, 1100e3/6, 309.0
    return dict(pp=pp, n_nom=n, i_nom=i, rs=RS + inductor*R_OUT, ld=LD + inductor*L_OUT, lq=LQ[version] + inductor*L_OUT,
                psi_m=t/(1.5*pp*i*np.sqrt(2)), j=25e3)


LOAD = dict(p_nom=1100e3/6*15*RPM, n_nom=15.0, j=500e3, t_brk=2e3, t_c=1e3, w_brk=0.01)
SOURCE = dict(u=1070.0, r=5e-3, l=5e-6, vf=0.0, c=7.2e-3, u0=1070.0, back=1)
INVERTER = dict(i_max=800.0, i_trip=1200.0, i_zero=10.0, m_max=0.98, udc_low=700.0, udc_back=850.0, udc_max=1300.0, udc_hold=900.0,
                udc_top=1200.0, udc_span=120.0, p_back=1e6)
# carrier [Hz], step of the circuit [s], dead time [s], resistance of the switches, diodes [V], [ohm]; frequency of the injection [Hz]
MODULES = {'igbt': dict(f=4e3, tc=1e-6, dead=3e-6, ron=1.85e-3, vf=0.35, rd=1.85e-3, f_inject=500.0),
           'sic': dict(f=10e3, tc=0.5e-6, dead=1.5e-6, ron=2.39e-3, vf=2.29, rd=2.24e-3, f_inject=1000.0)}
SENSORS = dict(noise=1.3, off=(1.0, -0.5, -0.5), gain=1.005, lsb=1049.835/2048)
U_INJECT = {1: 0.8, 2: 0.4}                                     # pu: amplitude of the injected voltage for the two versions


def inverter(modules):
    """What the control knows about the inverter."""
    b = MODULES[modules]
    return {**INVERTER, 'ts': 0.5/b['f'], 't_dead': b['dead'], 'r_on': b['ron']}


def base(m):
    """Base values of the control: V, A, rad/s, Nm, W, ohm, H."""
    w = m['n_nom']*RPM*m['pp']
    u, i = m['psi_m']*w, m['i_nom']*np.sqrt(2)
    return dict(u=u, i=i, w=w, t=1.5*m['pp']*m['psi_m']*i, p=1.5*u*i, z=u/i, l=u/i/w)


def t_mech(version=1):
    """Time from rest to the rated speed with the base torque [s], machine and turbine."""
    m = machine(version)
    return (m['j'] + LOAD['j'])*m['n_nom']*RPM/base(m)['t']


if __name__ == '__main__':
    for k in (1, 2):
        for name, m in (('machine', machine(k, False)), ('with the inductor', machine(k))):
            b = base(m)
            print('version %d, %-17s rs %.1f mohm, ld %.3f mH, lq %.3f mH, ld/lq %.2f; pu: rs %.4f, ld %.3f, lq %.3f' % (
                k, name, 1e3*m['rs'], 1e3*m['ld'], 1e3*m['lq'], m['ld']/m['lq'], m['rs']/b['z'], m['ld']/b['l'], m['lq']/b['l']))
    print('base %.1f V, %.1f A, %.2f rad/s, %.1f kNm, %.1f kW, psi_m %.3f Vs; t_mech %.2f s' % (
        b['u'], b['i'], b['w'], b['t']/1e3, b['p']/1e3, m['psi_m'], t_mech()))
