#!/usr/bin/env python3
"""
ssdab_runs.py - the runs of the twin behind the results of ../README.md (section "Simulation results").

  1. bench of init_model.m: 360 W from t = 0, 1 kW from 0.15 s, 0.3 s at tc = 25 ns;
  2. steady state at 1 kW and at 360 W with the ZVS margin of Fig. 7 (Ceq_ac 4.1 nF), with 100 ns of
     dead time, and with the dead-time margin in mode 1 (zvs_dt = 1, twin only: README, "ZVS of the primary");
  3. solver step 50 / 25 / 10 ns at 1 kW (numerical loss of Backward Euler).
Each window is two grid periods. Output: ssdab_runs_output.txt and results/*.npz (figures: ssdab_figures.py).
Run time about 3 minutes (numba).
"""
import os
import time
import numpy as np
from ssdab_twin import run
from ssdab_zvs import zvs_stats

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
LOG = []


def out(*a):
    s = " ".join(str(x) for x in a)
    print(s)
    LOG.append(s)


def metrics(r, t0, t1):
    L = r["log"]
    t = L["t"]
    dt = r["p"]["tc"]*r["p"]["dec"]                 # regular samples only (not the fine window)
    reg = np.abs(t/dt - np.round(t/dt)) < 1e-6
    m = (t >= t0 - 1e-12) & (t < t1 - 1e-12) & reg
    vg, ig = L["vg"][m], L["iac"][m]
    Pin = np.mean(vg*ig)
    Pout = np.mean(L["vdc"][m]*L["iload"][m])
    pf = Pin/(np.sqrt(np.mean(vg**2))*np.sqrt(np.mean(ig**2)))
    nper = int(round((t1 - t0)*r["p"]["fg"]))
    I = np.abs(np.fft.rfft(ig))/len(ig)*2
    h = I[nper*np.arange(1, 41)]
    thd = np.sqrt(np.sum(h[1:]**2))/h[0]
    vdc = L["vdc"][m]
    V = np.abs(np.fft.rfft(vdc))/len(vdc)*2
    return dict(Pin=Pin, Pout=Pout, eta=Pout/Pin, pf=pf, thd=thd, h3=h[2]/h[0], h5=h[4]/h[0], I1=h[0],
                vdc=vdc.mean(), vpp=vdc.max() - vdc.min(), v100=2*V[2*nper], iLk_pk=np.abs(L["iLk"][m]).max())


def show(lbl, M):
    out(f"  {lbl:34s} Pin {M['Pin']:7.1f} W  Pout {M['Pout']:7.1f} W  eta {M['eta']:.4f}  PF {M['pf']:.4f}  "
        f"THD {100*M['thd']:4.1f} % (h3 {100*M['h3']:4.1f} %, h5 {100*M['h5']:4.1f} %)  I1 {M['I1']:.2f} A  "
        f"Vdc {M['vdc']:.2f} V  pk-pk {M['vpp']:.2f} V (100 Hz {M['v100']:.2f} V pk-pk)  |iLk| max {M['iLk_pk']:.1f} A")


def mode_range(r, t0, t1):
    C = r["clog"]
    m = (C["t"] >= t0) & (C["t"] < t1) & (C["en"] > 0.5)
    th = C["th"][m] % np.pi
    thf = np.minimum(th, np.pi - th)*180/np.pi
    md = C["mode"][m]
    if (md == 1).any():
        out(f"    mode 1 from {thf[md == 1].min():.1f} deg after the zero crossing to the same angle before the next one")
    else:
        out("    mode 2 over the whole period")


def zvs(r, t0, t1):
    zs = zvs_stats(r, t0, t1=t1, verbose=False)
    txt = []
    for g, z in zs.items():
        rng = (f" ({z['th_hard'].min():.2f}-{z['th_hard'].max():.2f} pi)" if z["hard"].any() else "")
        txt.append(f"{g} {100*z['hard'].mean():.1f} %{rng}")
    out("    hard turn-ons (vds > 0.5 Vblock): " + "; ".join(txt))


def main():
    os.makedirs(RES, exist_ok=True)
    t00 = time.time()
    Tg = 0.02
    # ---------------------------------------------------------------- 1. bench
    out("1. Bench of init_model.m: 360 W from 0, 1 kW from 0.15 s, tc 25 ns, dead time 200 ns, Ceq_ac 1.0 nF")
    r = run(t_end=0.3, dec=40, t_fine=(0.29, 0.30))
    out(f"   run {time.time() - t00:.0f} s, diode iterations per step {r['iters'][0]:.3f} (max {r['iters'][1]})")
    for lbl, (a, b) in (("360 W, 0.11-0.15 s", (0.15 - 2*Tg, 0.15)), ("1 kW, 0.26-0.30 s", (0.30 - 2*Tg, 0.30))):
        show(lbl, metrics(r, a, b))
        zvs(r, a, b)
        mode_range(r, a, b)
    L, C = r["log"], r["clog"]
    dt = r["p"]["tc"]*r["p"]["dec"]
    reg = np.abs(L["t"]/dt - np.round(L["t"]/dt)) < 1e-6
    t, vdc = L["t"][reg], L["vdc"][reg]
    m = (t >= 0.15) & (t < 0.30)
    # 100 Hz averaged output voltage: mean over a sliding half grid period
    k = int(round(0.01/(t[1] - t[0])))
    vavg = np.convolve(vdc, np.ones(k)/k, mode="same")
    ma = (t >= 0.15) & (t < 0.29)
    imin = np.argmin(vavg[ma])
    out(f"  step: vdc min {vdc[m].min():.2f} V at {t[m][np.argmin(vdc[m])]:.4f} s; half-period average min "
        f"{vavg[ma][imin]:.2f} V at {t[ma][imin]:.4f} s")
    for tt in (0.149, 0.16, 0.17, 0.18, 0.20, 0.25, 0.29):
        j = np.searchsorted(C["t"], tt)
        out(f"    t {tt:.3f} s: A {C['A'][j]:.4f}, vdc after the notch {C['vdcf'][j]:.2f} V")
    np.savez_compressed(os.path.join(RES, "bench.npz"), **{"L_" + k: v for k, v in L.items()},
                        **{"C_" + k: v for k, v in C.items()}, **{"E_" + k: v for k, v in r["ev"].items()})
    # ---------------------------------------------------------------- 2. sensitivity
    out("\n2. Steady state, windows 0.06-0.10 s (start at the load, A0 from it)")
    cases = [("base (Ceq_ac 1.0 nF, dead time 200 ns)", {}), ("Ceq_ac 4.1 nF (Fig. 7 margin)", dict(Ceq_ac=4.1e-9)),
             ("dead time 100 ns", dict(t_dead=100e-9)), ("dead-time margin in mode 1", dict(zvs_dt=1.0))]
    for R, pw in ((3.6, "1 kW"), (10.0, "360 W")):
        out(f" {pw}:")
        for lbl, kw in cases:
            fine = (0.095, 0.1) if not kw else (0.0, 0.0)
            r = run(t_end=0.1, R_load1=R, dec=40, t_fine=fine, **kw)
            show(lbl, metrics(r, 0.06, 0.10))
            zvs(r, 0.06, 0.10)
            mode_range(r, 0.06, 0.10)
            if not kw:
                L = r["log"]
                np.savez_compressed(os.path.join(RES, f"steady_{pw.replace(' ', '')}.npz"),
                                    **{"L_" + k: v for k, v in L.items()},
                                    **{"C_" + k: v for k, v in r["clog"].items()},
                                    **{"E_" + k: v for k, v in r["ev"].items()})
            elif "zvs_dt" in kw:
                np.savez_compressed(os.path.join(RES, f"steady_{pw.replace(' ', '')}_dt.npz"),
                                    **{"C_" + k: v for k, v in r["clog"].items()},
                                    **{"E_" + k: v for k, v in r["ev"].items()})
    # ---------------------------------------------------------------- 3. solver step
    out("\n3. Solver step at 1 kW (windows 0.06-0.10 s)")
    rows = []
    for tc in (50e-9, 25e-9, 10e-9):
        r = run(t_end=0.1, R_load1=3.6, tc=tc, dec=max(1, int(round(1e-6/tc))))
        M = metrics(r, 0.06, 0.10)
        show(f"tc {tc*1e9:.0f} ns", M)
        rows.append((tc, M["eta"]))
    tcs, etas = np.array(rows).T
    k = np.polyfit(tcs*1e9, etas, 1)
    out(f"  efficiency vs tc (straight line): {1000*k[0]:+.2f} points per 10 ns of tc, {k[1]:.4f} at tc -> 0; "
        f"numerical loss {100*(k[1] - etas[1]):.2f} points at 25 ns, {100*(k[1] - etas[0]):.2f} at 50 ns")
    out(f"\ntotal run time {time.time() - t00:.0f} s")
    with open(os.path.join(HERE, "ssdab_runs_output.txt"), "w") as fh:
        fh.write("\n".join(LOG) + "\n")


if __name__ == "__main__":
    main()
