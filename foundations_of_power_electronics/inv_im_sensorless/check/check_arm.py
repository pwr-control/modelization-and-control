#!/usr/bin/env python3
"""The C code of the control on a Cortex-M33, the core of many microcontrollers for motor control: does it do the same as on
the PC, how large is it, how many instructions does a sample take?

    python3 check_arm.py > check_arm_output.txt          about 50 s with 4 cores

The runs of check_drive.py, control and simulated motor together (plant.c), are compiled for a Cortex-M33 with single precision
unit too and run in QEMU, which counts the instructions of im_drive_process(). The results are not equal to the last digit,
because this processor rounds only once in a multiplication with addition.

QEMU does not know how many cycles an instruction takes: the time has to be measured on the microcontroller.

It needs what check_drive.py needs and arm-none-eabi-gcc, qemu-system-arm.
"""
import os
import pathlib
import subprocess
import tempfile
from multiprocessing.pool import ThreadPool

import numpy as np

import drive
from check_drive import chk, failed

CASES = {'start from rest': dict(t_end=6.0), 'fan that turns at 900 r/min': dict(t_end=3.0, n0=900.0),
         'measurement of the motor': dict(t_end=11.2, identify=True)}
CONTROL = [drive.CODE/f for f in ('im_drive.c', 'im_motor.c', 'im_listen.c', 'im_ident.c', 'im_obsv.c')]
OBSERVER = drive.CCALLER/'src/bemf_obsv.c'
INCLUDE = ['-I', drive.CODE, '-I', drive.CCALLER/'include']
ARM = '-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -O2 -std=gnu11 -ffunction-sections'.split()
QEMU = 'qemu-system-arm -M mps2-an505 -display none -serial none -monitor none -icount shift=6 -chardev stdio,id=out ' \
    '-semihosting-config enable=on,chardev=out -kernel'.split()
CLOCK, TS = 250e6, 125e-6


def run(*command, **more):
    r = subprocess.run([str(c) for c in command], capture_output=True, text=True, **more)
    if r.returncode:
        raise SystemExit('%s: %s\n%s' % (command[0], r.stdout[-500:], r.stderr[-2000:]))
    return r


class Catch:
    """In place of the library of drive.py: keeps the arguments of simulate() instead of running it."""
    def simulate(self, motor, load, supply, plate, inverter, what, *_):
        self.data = b''.join(bytes(x) for x in (motor, load, supply, what, plate, inverter))
        return 0


def arguments(a):
    keep, drive._lib = drive.library(), Catch()
    try:
        drive.run(**a)
        return drive._lib.data
    finally:
        drive._lib = keep


def on_arm(job):
    """One run in QEMU: rows, changes of the state, instructions, size of IM_DRIVE."""
    k, data, objects, tmp = job
    (tmp/('case_%d.bin' % k)).write_bytes(data)
    elf = tmp/('case_%d.elf' % k)
    run('arm-none-eabi-gcc', *ARM, '-D_Thread_local=', '-DCASE="%s"' % (tmp/('case_%d.bin' % k)), *INCLUDE, '-nostartfiles', '-specs=nosys.specs',
        '-Wl,--gc-sections,--wrap=im_drive_process', '-T', drive.HERE/'arm/an505.ld', '-o', elf, drive.HERE/'arm/cortex_m33.c', *objects, '-lm')
    found = dict(row=[], change=[], count=[], size=[])
    for line in run(*QEMU, elf, timeout=300).stdout.splitlines():
        name, *v = line.split()
        found[name].append([int(x) for x in v])
    return {name: np.array(v) for name, v in found.items()}


def main():
    cases = {k: dict(name='ABB M3BP IE3', n_out=80, sub=1, **a) for k, a in CASES.items()}
    with tempfile.TemporaryDirectory() as tmp:
        tmp = pathlib.Path(tmp)
        print('compiled for the Cortex-M33 with -O2')
        warnings = ''
        objects = [tmp/(f.stem + '.o') for f in CONTROL + [OBSERVER]]
        for f, o in zip(CONTROL + [OBSERVER], objects):
            strict = [] if f == OBSERVER else '-Wall -Wextra -Wdouble-promotion -Wfloat-conversion'.split()
            warnings += run('arm-none-eabi-gcc', *ARM, *strict, *INCLUDE, '-c', f, '-o', o).stderr
        chk('no warnings, nothing in double precision', not warnings, '')
        code = sum(int(x.split()[0]) for x in run('arm-none-eabi-size', *objects).stdout.splitlines()[1:])
        symbols = [{x.split()[-1] for x in run('arm-none-eabi-nm', w, *objects).stdout.splitlines() if x.strip() and not x.endswith(':')}
                   for w in ('--undefined-only', '--defined-only')]
        jobs = [(k, arguments(a), objects, tmp) for k, a in enumerate(cases.values())]
        with ThreadPool(min(4, os.cpu_count() or 1)) as pool:
            arm = pool.map(on_arm, jobs, chunksize=1)
    print('  code of the control with bemf_obsv %.1f kB, IM_DRIVE %d bytes; functions of the C library: %s'
          % (code/1e3, arm[0]['size'][0, 0], ', '.join(sorted(symbols[0] - symbols[1]))))

    most = 0
    for (name, a), x in zip(cases.items(), arm):
        s, steps, _ = drive.run(**a)
        r = x['row']
        print('%s: %s' % (name, ', '.join('%s %.3f' % (drive.STATES[k], t/1e6) for t, k in x['change'])))
        same = [(round(t*1e6), k) for t, k in steps] == [tuple(v) for v in x['change']] and len(r) == len(s['t'])
        chk('states at the same samples as on the PC', same, '')
        if same:
            d = [np.abs(r[:, c]/1e3 - s[k]).max() for c, k in ((2, 'n'), (3, 'n_hat'))]
            chk('largest difference: speed, estimated speed', max(d) < 1.0, '%.3f, %.3f r/min' % tuple(d))
        for q, n, mean, largest in x['count']:
            if n > 1:
                print('  %-8s %6d samples: %5d instructions on average, %5d at most' % (drive.STATES[q], n, mean, largest))
                most = max(most, largest)
    chk('at 2 cycles for each instruction and %.0f MHz: time of a sample, share of the %.0f us' % (CLOCK/1e6, TS*1e6), 0 < 2*most/CLOCK < 0.3*TS,
        '%.0f us, %.0f %%' % (2e6*most/CLOCK, 200*most/CLOCK/TS))
    print('ALL CHECKS PASSED' if not failed else '%d CHECK(S) FAILED' % len(failed))


if __name__ == '__main__':
    main()
    raise SystemExit(len(failed) > 0)
