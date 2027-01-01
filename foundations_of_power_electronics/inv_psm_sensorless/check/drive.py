"""Compiles the C code of the control with the simulated circuit (plant.c) and runs it."""
import ctypes as ct
import os
import pathlib
import re
import subprocess
import tempfile

import numpy as np

import machines

HERE = pathlib.Path(__file__).resolve().parent
CODE = HERE.parent/'ccode'
# the C code of the library, for its observer bemf_obsv_ipm: environment variable LIBRARY, or the repository library beside this one
CCALLER = [pathlib.Path(p)/'library/user_defined_functions/ccaller' for p in [os.environ.get('LIBRARY', HERE)] +
           [p/'library' for p in HERE.parents]]
CCALLER = next((p for p in CCALLER if (p/'src/bemf_obsv_ipm.c').exists()), None)
FILES = ['-I', CODE, '-I', CCALLER/'include', CCALLER/'src/bemf_obsv_ipm.c'] if CCALLER else []
# speeds [r/min], dang: error of the angle [deg], torques [kNm], currents [A] and, as the control sees them, [pu], udc [V];
# n_hat: speed that the control uses, with psm_obsv w_hat + x0 through a filter, n_adapt: w_hat alone
COLS = 't n n_hat dang te tl i id iq id_hat iq_hat u state n_ref udc psi_hat u_lim te_hat iu theta id_ref n_adapt'.split()
STATES = 'OFF LISTEN BRAKE ALIGN IMPOSED INJECT CLOSED PAUSE FAULT'.split()
OFF, LISTEN, BRAKE, ALIGN, IMPOSED, INJECT, CLOSED, PAUSE, FAULT = range(9)
D = ct.c_double


def struct(doubles, ints=''):
    fields = [(k, D) for k in doubles.split()] + [(k, ct.c_int) for k in ints.split()]
    return type('Struct', (ct.Structure,), {'_fields_': fields})


Machine = struct('pp rs ld lq psi_m')
Load = struct('j t_nom w_nom t_brk t_c w_brk t_wind')
Source = struct('u r l vf c u0 dip_from dip_to', 'back')
Bridge = struct('f tc phase dead m_up m_low ron vf rd noise off_u off_v off_w gain_u lsb')
Run = struct('w0 theta0 t_end n_ref t_ref2 n_ref2 t_off t_on t_warm warm_r warm_psi', 'seed n_out')


def members(name, file='psm_drive.h'):
    """Names and types of a struct, in the order of the file."""
    text = (CODE/file).read_text()
    block = text[text.index('struct %s_s' % name):text.index('} %s_t;' % name)]
    found = re.findall(r'^\t(float|int)\s+([\w, ]+);', block, re.M)
    return [(x.strip(), ct.c_float if kind == 'float' else ct.c_int) for kind, line in found for x in line.split(',')]


class Settings(ct.Structure):
    _fields_ = members('psm_settings')


INVERTER = [k for k, _ in members('psm_inverter')]
_lib = None


def library():
    """Shared library with control and circuit, built once for each process."""
    global _lib
    if _lib is None:
        if not CCALLER:
            raise SystemExit('bemf_obsv_ipm.c not found: the environment variable LIBRARY must be the folder of the repository library')
        with tempfile.TemporaryDirectory() as tmp:
            so = pathlib.Path(tmp)/'drive.so'
            files = [*FILES, HERE/'plant.c'] + sorted(p for p in CODE.glob('*.c') if p.name != 'psm_drive_simulink.c')
            subprocess.run(['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-shared', '-fPIC', '-o', so, *files, '-lm'], check=True)
            _lib = ct.CDLL(str(so))
        d = ct.POINTER(D)
        _lib.simulate.argtypes = [ct.POINTER(Machine), ct.POINTER(Load), ct.POINTER(Source), ct.POINTER(Bridge), d, d, ct.POINTER(Settings),
                                  ct.POINTER(Run), ct.c_int, d, d, ct.c_void_p]
    return _lib


def settings(version=1, modules='igbt', start='injection', observer='psm_obsv', **change):
    """Settings of the control. start: 'injection' or 'imposed' (current); observer: 'psm_obsv' or 'bemf_obsv_ipm', that of the library."""
    s = Settings()
    w = machines.base(machines.machine(version))['w']
    library().psm_settings_default(ct.byref(s), ct.c_float(machines.t_mech(version)), ct.c_float(w))
    chosen = dict(injection=int(start == 'injection'), observer=int(observer == 'bemf_obsv_ipm'), u_inject=machines.U_INJECT[version],
                  f_inject=machines.MODULES[modules]['f_inject'])
    for k, v in {**chosen, **change}.items():
        if k not in dict(Settings._fields_):
            raise KeyError(k)
        setattr(s, k, v)
    return s


def run(version=1, modules='igbt', start='injection', observer='psm_obsv', t_end=10.0, n0=0.0, theta0=1.0, n_ref=None, change=None, stop=None, warm=None,
        dip=None, n_wind=0.0, seed=1, n_out=8, true=None, data=None, set_=None, load=None, bridge=None, inverter=None, source=None,
        trace=None):
    """One run of a machine of machines.py. Returns the signals (dict of arrays), the list of states [(t, state)] and a summary.
    n0: speed at the start [r/min], n_wind: speed at which the wind alone holds the turbine. true: factors on the values of the
    machine, data: factors on the values that the control believes. The other dicts replace values of machines.py and settings of the
    control. trace: an empty list, filled with the bytes that check_arm.py gives to the microcontroller."""
    m = machines.machine(version)
    lib = library()
    real = {k: m[k]*(true or {}).get(k, 1.0) for k in 'pp rs ld lq psi_m'.split()}
    q = {**machines.LOAD, **(load or {})}
    w_nom = q['n_nom']*machines.RPM
    t_nom = q['p_nom']/w_nom - q['t_c']
    w = n_wind/q['n_nom']
    turbine = Load(m['j'] + q['j'], t_nom, w_nom, q['t_brk'], q['t_c'], q['w_brk'],
                   t_nom*w*abs(w) + q['t_c']*np.tanh(n_wind*machines.RPM/(q['w_brk']/10)))
    v = {**machines.SOURCE, **(source or {})}
    b = {**machines.MODULES[modules], **machines.SENSORS, **(bridge or {})}
    iv = {**machines.inverter(modules), **(inverter or {})}
    f, tc, ts = b['f'], b['tc'], 0.5/b['f']
    believed = [m[k]*(data or {}).get(k, 1.0) for k in 'pp n_nom i_nom rs ld lq psi_m'.split()]
    rows = int(round(t_end/ts))//n_out + 2
    out = np.zeros((rows, len(COLS)))
    info = (D*100)()
    n_ref = m['n_nom'] if n_ref is None else n_ref
    set_ = settings(version, modules, start, observer, **(set_ or {}))
    told = np.array(believed + [iv[k] for k in INVERTER])
    samples = ct.create_string_buffer(lib.trace_size()*(int(t_end/ts)//400 + 1)) if trace is not None else None
    n = lib.simulate(Machine(**real), turbine, Source(**v, dip_from=(dip or (1e9, 1e9))[0], dip_to=(dip or (1e9, 1e9))[1]),
                     Bridge(f, tc, np.pi*f*tc, b['dead'], 0.98, 0.02, b['ron'], b['vf'], b['rd'], b['noise'], *b['off'], b['gain'], b['lsb']),
                     (D*7)(*told[:7]), (D*len(INVERTER))(*told[7:]), set_,
                     Run(n0*machines.RPM*m['pp'], theta0, t_end, n_ref, *(change or (1e9, 0.0)), *(stop or (1e9, 1e9)), *(warm or (1e9, 1.0, 1.0)),
                         seed, n_out),
                     rows, out.ctypes.data_as(ct.POINTER(D)), info, samples)
    if samples is not None:
        trace += [told.astype(np.float32).tobytes(), bytes(set_), np.int32(info[97]).tobytes(), samples.raw]
    used = n if n >= 0 else np.count_nonzero(out[:, COLS.index('udc')])
    s = {c: out[:used, k] for k, c in enumerate(COLS)}
    steps = [(info[6 + 2*k], int(info[7 + 2*k])) for k in range(int(info[5]))]
    return s, steps, dict(fault=-n if n < 0 else 0, i_peak=info[0], udc_min=info[1], udc_max=info[2], angle=info[3], psi_m=info[4], rs=info[90],
                          listen=dict(omega=info[91], quality=info[92], w_seen=info[93], psi=info[94]), tries=int(info[95]))


def show(s, steps, r, every=0.5):
    print('   '.join('%.3f %s' % (t, STATES[k]) for t, k in steps))
    print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    print('       t       n   n_hat    dang      te      tl       i      id      iq   u/lim  state     udc   psi_h')
    t = 0.0
    for k in range(len(s['t'])):
        if s['t'][k] >= t:
            t += every
            print('%8.3f%8.3f%8.3f%8.2f%8.1f%8.1f%8.1f%8.1f%8.1f%8.3f%7s%8.1f%8.3f' % (
                *(s[c][k] for c in 't n n_hat dang te tl i id iq'.split()), s['u'][k]/max(s['u_lim'][k], 1e-9), STATES[int(s['state'][k])][:6],
                s['udc'][k], s['psi_hat'][k]))
