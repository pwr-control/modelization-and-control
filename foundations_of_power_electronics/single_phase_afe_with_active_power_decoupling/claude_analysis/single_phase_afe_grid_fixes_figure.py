"""Figure of the grid-side changes of single_phase_afe (December 2026): before / after.

Before: the model of dev f4a96a8 (PLL angle = angle of u_a, filter capacitor across the grid
terminals, ideal grid). After: PLL angle + 30 deg (angle of u_ab), LCL filter, transformer
impedance of 1 MVA / ucc 5 % between the grid emulator and the measurements.

Usage (Python 3 with numpy, scipy, matplotlib):

    python single_phase_afe_grid_fixes_figure.py sim_results_base.mat sim_results_fix.mat

The two files are runs of 1.25 s saved with save(..., '-v7') and hold time_tc_sim, ug_abc_sim,
ig_abc_sim and inverter_current_output_sim. Directions (checked on these runs): the grid emulator
measures i_a positive from the grid into the AFE, the bridge current is positive from the bridge
towards the grid. The current source on the DC link injects 275 kW, so the AFE works as an
inverter: the figure draws -i_a, the current from the AFE into the grid, and the powers are the
ones delivered to the grid (P > 0; Q > 0 when the current lags u_ab).
Output: figures/single_phase_afe_grid_fixes.pdf (gray levels, vector graphics) and a printout of
the numbers drawn in the figure.
"""
import os
import sys

import numpy as np
import scipy.io as sio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

F_GRID = 50.0
N_PERIODS = 10          # steady-state window at the end of the run (as plotting_results)
VARS = ["time_tc_sim", "ug_abc_sim", "ig_abc_sim", "inverter_current_output_sim"]


def load_run(path):
    d = sio.loadmat(path, variable_names=VARS, squeeze_me=True)
    t = np.asarray(d["time_tc_sim"], dtype=float)
    ug = np.asarray(d["ug_abc_sim"], dtype=float)
    ig = np.asarray(d["ig_abc_sim"], dtype=float)
    run = {
        "t": t,
        "u_ab": ug[:, 0] - ug[:, 1],
        "i_g": -ig[:, 0],                       # current from the AFE into the grid (phase a)
        "i_br": np.asarray(d["inverter_current_output_sim"], dtype=float),   # from the bridge to the grid
    }
    dt = np.median(np.diff(t[-1000:]))
    n = int(round(N_PERIODS / F_GRID / dt))
    run["dt"] = dt
    run["win"] = slice(len(t) - n, len(t))
    return run


def phasor(x, dt, f):
    """Complex peak amplitude of the component at f (window = whole number of periods)."""
    n = len(x)
    k = np.arange(n)
    return 2.0 / n * np.sum(x * np.exp(-2j * np.pi * f * k * dt))


def spectrum(x, dt):
    n = len(x)
    a = 2.0 / n * np.abs(np.fft.rfft(x))
    a[0] /= 2.0
    f = np.fft.rfftfreq(n, dt)
    return f, a


def analyse(run):
    w = run["win"]
    dt = run["dt"]
    u = phasor(run["u_ab"][w], dt, F_GRID)
    i = phasor(run["i_g"][w], dt, F_GRID)
    ib = phasor(run["i_br"][w], dt, F_GRID)
    s = 0.5 * u * np.conj(i)                    # delivered to the grid
    f, a = spectrum(run["i_g"][w], dt)
    k10 = (f >= 9.6e3) & (f <= 10.4e3)          # unipolar PWM: lines at 10 kHz +- odd multiples of 50 Hz
    res = {
        "P": s.real, "Q": s.imag,
        "phi_ig": np.degrees(np.angle(i / u)),      # > 0: current ahead of u_ab
        "phi_ibr": np.degrees(np.angle(ib / u)),
        "ig_rms": np.sqrt(np.mean(run["i_g"][w] ** 2)),
        "a10k": a[k10].max(),
        "f": f, "a": a,
        "t_peak": None,
    }
    # time of the positive peak of the fundamental of the grid current, inside the last period
    t_w = run["t"][w]
    ph = np.angle(i)
    t0 = t_w[0]
    tp = t0 + ((-ph) / (2 * np.pi * F_GRID)) % (1 / F_GRID)
    while tp < run["t"][-1] - 1 / F_GRID:
        tp += 1 / F_GRID
    res["t_peak"] = tp
    return res


def main(base_file, fix_file, out_dir):
    plt.rcParams.update({
        "font.size": 8, "axes.linewidth": 0.6, "lines.linewidth": 0.8,
        "xtick.direction": "in", "ytick.direction": "in", "axes.grid": True,
        "grid.color": "0.85", "grid.linewidth": 0.4, "legend.frameon": False,
        "pdf.fonttype": 42,
    })
    runs = [("before (dev f4a96a8)", load_run(base_file)), ("after (this model)", load_run(fix_file))]
    fig, ax = plt.subplots(3, 2, figsize=(17 / 2.54, 15 / 2.54), constrained_layout=True)
    for col, (name, run) in enumerate(runs):
        r = analyse(run)
        print("%-22s delivered to the grid: P %.1f kW, Q %+.1f kvar; grid current %+.1f deg from u_ab, "
              "bridge current %+.1f deg, grid current %.0f A rms, largest line 9.6-10.4 kHz %.2f A"
              % (name, r["P"] / 1e3, r["Q"] / 1e3, r["phi_ig"], r["phi_ibr"], r["ig_rms"], r["a10k"]))
        t = run["t"]
        # row 1: two periods of u_ab and of the grid current
        m = t >= t[-1] - 2 / F_GRID
        a1 = ax[0, col]
        a1.plot((t[m] - t[m][0]) * 1e3, run["i_g"][m], color="0.0", lw=0.8, label="grid current (AFE to grid)")
        a1.set_ylim(-1150, 800)
        a1.set_ylabel("current [A]")
        a1r = a1.twinx()
        a1r.plot((t[m] - t[m][0]) * 1e3, run["u_ab"][m], color="0.55", lw=0.9, ls="--", label="$u_{ab}$")
        a1r.set_ylim(-1725, 1200)
        a1r.grid(False)
        if col == 1:
            a1r.set_ylabel("$u_{ab}$ [V]")
        lead = "ahead of" if r["phi_ig"] > 0 else "behind"
        a1.set_title("%s\ngrid current %.1f deg %s $u_{ab}$, cos phi %.3f, Q %.0f kvar"
                     % (name, abs(r["phi_ig"]), lead, abs(np.cos(np.radians(r["phi_ig"]))), r["Q"] / 1e3),
                     fontsize=8)
        h1, l1 = a1.get_legend_handles_labels()
        h2, l2 = a1r.get_legend_handles_labels()
        a1.legend(h1 + h2, l1 + l2, loc="lower center", fontsize=7, ncol=2)
        a1.set_xlim(0, 2e3 / F_GRID)
        a1.set_xlabel("time in the last two periods [ms]")
        # row 2: 1.5 ms around the peak of the current
        tp = r["t_peak"]
        m = (t >= tp - 0.75e-3) & (t <= tp + 0.75e-3)
        a2 = ax[1, col]
        a2.plot((t[m] - tp) * 1e3, run["i_br"][m], color="0.6", lw=0.7, label="bridge current")
        a2.plot((t[m] - tp) * 1e3, run["i_g"][m], color="0.0", lw=0.9, label="grid current")
        a2.set_xlim(-0.75, 0.75)
        a2.set_ylim(400, 760)
        a2.set_ylabel("current [A]")
        a2.set_xlabel("time around the current peak [ms]")
        a2.legend(loc="lower center", fontsize=7, ncol=2)
        # row 3: spectrum of the grid current
        a3 = ax[2, col]
        f, a = r["f"], r["a"]
        k = (f > 0) & (f <= 12e3)
        a3.semilogy(f[k] / 1e3, np.maximum(a[k], 1e-4), color="0.0", lw=0.5)
        a3.set_xlim(0, 12)
        a3.set_ylim(1e-3, 1e3)
        a3.set_xlabel("frequency [kHz]")
        a3.set_ylabel("grid current, peak [A]")
        a3.text(0.98, 0.92, "largest line near 10 kHz: %.2f A" % r["a10k"], transform=a3.transAxes, ha="right",
                va="top", fontsize=7)
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "single_phase_afe_grid_fixes.pdf")
    fig.savefig(out)
    print("written", out)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    here = os.path.dirname(os.path.abspath(__file__))
    main(sys.argv[1], sys.argv[2], os.path.join(here, "figures"))
