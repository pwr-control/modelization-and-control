#!/usr/bin/env python3
"""The C code of the control on a Cortex-M33, the core of many microcontrollers for motor control: does it do the same as on the PC,
how large is it, how many instructions does a sample take?

    python3 check_arm.py > check_arm_output.txt

Some runs of check_drive.py are made on the PC; the inputs of psm_drive_process() at each sample then go to the same code compiled for
a Cortex-M33 with single precision unit, which runs in QEMU. QEMU counts the instructions. The results are not equal to the last
digit, because this processor rounds only once in a multiplication with addition; every 400 samples the control on the
microcontroller goes on from the memory that it had on the PC (see arm/cortex_m33.c).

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
import machines
from check_drive import chk, failed

CASES = {'version 1, start from rest': dict(version=1, t_end=6.0),
         'version 1, imposed current, start from rest': dict(version=1, start='imposed', t_end=10.0),
         'version 1, imposed current, turned backwards': dict(version=1, start='imposed', t_end=5.0, n0=-3.0, n_wind=-3.0),
         'version 2, SiC, start from rest': dict(version=2, modules='sic', t_end=3.0),
         'version 1, bemf_obsv_ipm, start from rest': dict(version=1, observer='bemf_obsv_ipm', t_end=4.0)}
CONTROL = sorted(f for f in drive.CODE.glob('*.c') if f.name != 'psm_drive_simulink.c')
ARM = '-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -O2 -std=gnu11 -ffunction-sections'.split()
STRICT = '-Wall -Wextra -Wdouble-promotion -Wfloat-conversion'.split()
QEMU = 'qemu-system-arm -M mps2-an505 -display none -serial none -monitor none -icount shift=6 -chardev stdio,id=out ' \
    '-semihosting-config enable=on,chardev=out -kernel'.split()
CLOCK, TS = 250e6, {k: machines.inverter(k)['ts'] for k in machines.MODULES}


def run(*command, **more):
    r = subprocess.run([str(c) for c in command], capture_output=True, text=True, **more)
    if r.returncode:
        raise SystemExit('%s: %s\n%s' % (command[0], r.stdout[-500:], r.stderr[-2000:]))
    return r


def on_arm(job):
    """One run on the PC, then the same samples in QEMU."""
    k, case, objects, include, tmp = job
    trace = []
    _, steps, _ = drive.run(**case, trace=trace)
    file, elf = tmp/('case_%d.bin' % k), tmp/('case_%d.elf' % k)
    file.write_bytes(b''.join(trace))
    run('arm-none-eabi-gcc', *ARM, '-DDATA="%s"' % file, *include, '-nostartfiles', '-specs=nosys.specs', '-Wl,--gc-sections', '-T',
        drive.HERE/'arm/an505.ld', '-o', elf, drive.HERE/'arm/cortex_m33.c', *objects, '-lm')
    found = dict(other=[], duty=[], count=[], size=[])
    for line in run(*QEMU, elf, timeout=300).stdout.splitlines():
        name, *v = line.split()
        found[name].append([int(x) for x in v])
    return steps, {name: np.array(v) for name, v in found.items()}


def main():
    drive.library()
    with tempfile.TemporaryDirectory() as tmp:
        tmp = pathlib.Path(tmp)
        print('compiled for the Cortex-M33 with -O2')
        include = ['-I', drive.CODE, '-isystem', drive.CCALLER/'include']
        bemf = drive.CCALLER/'src/bemf_obsv_ipm.c'
        objects = [tmp/(f.stem + '.o') for f in [*CONTROL, bemf]]
        warnings = ''.join(run('arm-none-eabi-gcc', *ARM, *(STRICT if f != bemf else []), *include, '-c', f, '-o', o).stderr
                           for f, o in zip([*CONTROL, bemf], objects))
        chk('control: no warnings, nothing in double precision', not warnings)
        code = [int(x.split()[0]) for x in run('arm-none-eabi-size', *objects).stdout.splitlines()[1:]]
        symbols = [{x.split()[-1] for x in run('arm-none-eabi-nm', w, *objects[:-1]).stdout.splitlines() if x.strip() and not x.endswith(':')}
                   for w in ('--undefined-only', '--defined-only')]
        with ThreadPool(min(4, os.cpu_count() or 1)) as pool:
            arm = pool.map(on_arm, [(k, a, objects, include, tmp) for k, a in enumerate(CASES.values())], chunksize=1)
    print('  code of the control %.1f kB, of bemf_obsv_ipm.c %.1f kB; PSM_DRIVE %d bytes, of which BEMF_OBSV_IPM %d'
          % (sum(code[:-1])/1e3, code[-1]/1e3, *arm[0][1]['size'][0]))
    print('  functions that the control takes from outside: %s' % ', '.join(sorted(symbols[0] - symbols[1])))

    most = 0
    for name, (steps, x) in zip(CASES, arm):
        print('%s: %s' % (name, ', '.join('%s %.3f' % (drive.STATES[k], t) for t, k in steps)))
        chk('the same states at all the samples', x['other'][0, 0] == 0)
        chk('largest difference of a duty cycle', x['duty'][0, 0] < 5e6, '%.1e' % (1e-9*x['duty'][0, 0]))
        for q, n, mean, largest in x['count']:
            if n > 1:
                print('  %-8s %6d samples: %5d instructions on average, %5d at most' % (drive.STATES[q], n, mean, largest))
                most = max(most, largest)
    for k, ts in TS.items():
        chk('%s: at 2 cycles for each instruction and %.0f MHz: time of a sample, share of the %.0f us' % (k, CLOCK/1e6, ts*1e6),
            0 < 2*most/CLOCK < 0.5*ts, '%.0f us, %.0f %%' % (2e6*most/CLOCK, 200*most/CLOCK/ts))
    print('ALL CHECKS PASSED' if not failed else '%d CHECK(S) FAILED' % len(failed))


if __name__ == '__main__':
    main()
    raise SystemExit(len(failed) > 0)
