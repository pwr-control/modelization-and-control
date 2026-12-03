#!/usr/bin/env python3
"""
ssdab_figures.py - figures of ../README.md from the runs of ssdab_runs.py (results/*.npz):
  figures/bench.(png|pdf)      load step 360 W -> 1 kW: grid current, output voltage, A
  figures/line_period.(png|pdf) one grid period at 1 kW and at 360 W: grid current, x and y, mode
  figures/switching.(png|pdf)  switching periods at the peak of the grid voltage and in mode 2 (1 kW)
  figures/primary_edge.(png|pdf) edge of the primary at the start of mode 1 (hard turn-on) and at the peak (ZVS)
  figures/zvs.(png|pdf)        drain-source voltage at turn-on against the grid angle (1 kW with the margin of
                               the paper and with the dead-time margin in mode 1, 360 W)
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
FIG = os.path.join(HERE, "figures")
S1, S2, S3 = "#257de0", "#f47230", "#00b894"      # categorical slots 1-3
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
N = 2.8
plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 1.2, "axes.titlesize": 9,
    "axes.titlecolor": INK, "text.color": INK, "figure.dpi": 100, "savefig.dpi": 160})


def load(name):
    z = np.load(os.path.join(RES, name))
    L = {k[2:]: z[k] for k in z.files if k.startswith("L_")}
    C = {k[2:]: z[k] for k in z.files if k.startswith("C_")}
    E = {k[2:]: z[k] for k in z.files if k.startswith("E_")}
    return L, C, E


def save(fig, name):
    fig.savefig(os.path.join(FIG, name + ".png"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG, name + ".pdf"), bbox_inches="tight")
    plt.close(fig)


def regular(L, tc=25e-9, dec=40):
    dt = tc*dec
    return np.abs(L["t"]/dt - np.round(L["t"]/dt)) < 1e-6


def fig_bench():
    L, C, _ = load("bench.npz")
    r = regular(L)
    t = L["t"][r]
    m = t >= 0.10
    k = int(round(0.01/(t[1] - t[0])))
    vavg = np.convolve(L["vdc"][r], np.ones(k)/k, mode="same")
    fig, ax = plt.subplots(3, 1, figsize=(6.4, 5.6), sharex=True, gridspec_kw=dict(hspace=0.25))
    ax[0].plot(t[m], L["iac"][r][m], color=S1, lw=0.6)
    ax[0].set_ylabel("grid current [A]")
    ax[0].set_title("Load step 360 W to 1 kW at 0.15 s (twin of the model)", loc="left")
    ax[1].plot(t[m], L["vdc"][r][m], color=S1, lw=0.8, label="$v_{dc}$")
    mm = m & (t < 0.295)
    ax[1].plot(t[mm], vavg[mm], color=S2, lw=1.5, label="average over 10 ms")
    ax[1].set_ylabel("output voltage [V]")
    ax[1].legend(loc="lower right", ncol=2)
    mc = C["t"] >= 0.10
    ax[2].plot(C["t"][mc], C["A"][mc], color=S1)
    ax[2].set_ylabel("A (PI output)")
    ax[2].set_xlabel("time [s]")
    save(fig, "bench")


def fig_line_period():
    L, C, _ = load("bench.npz")
    r = regular(L)
    fig, ax = plt.subplots(3, 1, figsize=(6.4, 6.0), sharex=True, gridspec_kw=dict(hspace=0.25))
    for (a, b), col, lbl in (((0.28, 0.30), S1, "1 kW"), ((0.13, 0.15), S2, "360 W")):
        m = r & (L["t"] >= a) & (L["t"] < b)
        ang = (2*np.pi*50*L["t"][m]) % (2*np.pi)*180/np.pi
        o = np.argsort(ang)
        ax[0].plot(ang[o], L["iac"][m][o], color=col, label=lbl)
        mc = (C["t"] >= a) & (C["t"] < b)
        angc = (C["th"][mc] % (2*np.pi))*180/np.pi
        o = np.argsort(angc)
        ax[2].plot(angc[o], C["mode"][mc][o] + (0.04 if lbl == "360 W" else 0), color=col, label=lbl, lw=1.5)
        if lbl == "1 kW":
            ax[1].plot(angc[o], C["x"][mc][o], color=S1, label="x")
            ax[1].plot(angc[o], C["y"][mc][o], color=S2, label="y")
    ax[0].set_ylabel("grid current [A]")
    ax[0].legend(loc="upper right")
    ax[0].set_title("One grid period: current, phase shifts at 1 kW, mode (twin of the model)", loc="left")
    ax[1].set_ylabel("x, y at 1 kW [pu of $T_s$]")
    ax[1].legend(loc="upper right", ncol=2)
    ax[2].set_ylabel("mode")
    ax[2].set_yticks([1, 2], ["1 (circle)", "2 (hyperbola)"])
    ax[2].legend(loc="center right")
    ax[2].set_xlabel("grid angle [deg]")
    ax[2].set_xlim(0, 360)
    ax[2].set_xticks(range(0, 361, 45))
    save(fig, "line_period")


def fig_switching():
    L, C, _ = load("bench.npz")
    t = L["t"]
    fine = ~regular(L) | ((t >= 0.29) & (t < 0.30))
    Ts = 1e-5
    fig, ax = plt.subplots(2, 2, figsize=(7.6, 4.8), sharex="col", gridspec_kw=dict(hspace=0.25, wspace=0.28))
    # the fine window 0.29-0.30 s is the negative half period of the grid: angles 180-360 deg
    for j, (t0, ttl) in enumerate(((0.295, "270 deg (peak), mode 1"), (0.2985, "333 deg, mode 2"))):
        m = fine & (t >= t0) & (t < t0 + 3*Ts)
        tt = (t[m] - t0)*1e6
        ax[0, j].plot(tt, L["vab"][m], color=S1, label="$v_{ab}$")
        ax[0, j].plot(tt, N*L["vcd"][m], color=S2, label="$n\\,v_{cd}$")
        ax[1, j].plot(tt, L["iLk"][m], color=S1, label="$i_{Lk}$")
        ax[1, j].plot(tt, L["iLm"][m], color=S2, label="$i_{Lm}$")
        ax[0, j].set_title(f"1 kW, grid angle {ttl}, $v_{{ac}}$ = {L['vac'][m][0]:.0f} V", loc="left")
        ax[1, j].set_xlabel("time [$\\mu$s]")
    ax[0, 0].set_ylabel("voltage [V]")
    ax[1, 0].set_ylabel("current [A]")
    ax[0, 1].legend(loc="center left", bbox_to_anchor=(1.0, 0.5))
    ax[1, 1].legend(loc="center left", bbox_to_anchor=(1.0, 0.5))
    save(fig, "switching")


def fig_primary_edge():
    L, C, _ = load("bench.npz")
    t = L["t"]
    fine = ~regular(L) | ((t >= 0.29) & (t < 0.30))
    Ts = 1e-5
    fig, ax = plt.subplots(2, 1, figsize=(6.4, 4.6), sharex=True, gridspec_kw=dict(hspace=0.2))
    for th, col in ((235, S1), (270, S2)):
        t0 = np.floor((0.29 + (th - 180)/360*0.02)/Ts + 1e-9)*Ts          # start of a switching period
        m = fine & (t >= t0 - 0.3e-6) & (t < t0 + 0.8e-6)
        tt = (t[m] - t0)*1e6
        lbl = f"grid angle {th} deg" + (" (start of mode 1)" if th == 235 else " (peak)")
        ax[0].plot(tt, L["vab"][m], color=col, label=lbl)
        ax[1].plot(tt, L["iLk"][m], color=col, label=lbl)
    for a in ax:
        a.axvspan(0, 0.2, color=GRID, alpha=0.8, lw=0)
        a.axhline(0, color=INK2, lw=0.6)
    ax[1].text(0.1, 0.95, "dead time", transform=ax[1].get_xaxis_transform(), ha="center", va="top", color=INK2)
    ax[0].set_ylabel("$v_{ab}$ [V]")
    ax[1].set_ylabel("$i_{Lk}$ [A]")
    ax[1].set_xlabel("time from the turn-off of the primary switch [$\\mu$s]")
    ax[0].legend(loc="center right")
    ax[0].set_title("Edge of the primary at 1 kW: the current reverses inside the dead time at 235 deg", loc="left")
    save(fig, "primary_edge")


def mode1_start(C, t0=0.06):
    m = (C["t"] >= t0) & (C["en"] > 0.5) & (C["mode"] == 1)
    if not m.any():
        return None
    th = C["th"][m] % np.pi
    return (np.minimum(th, np.pi - th)*180/np.pi).min()


def fig_zvs():
    fig, ax = plt.subplots(1, 3, figsize=(9.6, 3.4), sharey=True, gridspec_kw=dict(wspace=0.08))
    for j, (name, ttl) in enumerate((("steady_1kW.npz", "1 kW, margin of the paper"),
                                     ("steady_1kW_dt.npz", "1 kW, dead-time margin in mode 1"),
                                     ("steady_360W.npz", "360 W, margin of the paper"))):
        _, C, E = load(name)
        a1 = mode1_start(C)
        if a1 is not None:
            ax[j].axvspan(a1, 90, color=GRID, alpha=0.6, lw=0)
            ax[j].text((a1 + 90)/2, 1.17, "mode 1", ha="center", va="top", color=INK2)
        m = E["t"] >= 0.06
        dev, vds, vac = E["dev"][m], E["vds"][m], E["vac"][m]
        th = (2*np.pi*50*E["t"][m]) % np.pi
        thf = np.minimum(th, np.pi - th)*180/np.pi
        for js, col, lbl in (((0, 1, 2, 3), S1, "primary (S1, S2)"), ((4, 5), S2, "S3, S4"),
                             ((6, 7), S3, "S5, S6")):
            mm = np.isin(dev, js)
            if js[0] == 0:
                mm &= vac > 20
                rel = vds[mm]/vac[mm]
            else:
                rel = vds[mm]/60.0
            ax[j].plot(thf[mm], rel, ".", ms=2.5, color=col, label=lbl, alpha=0.7, rasterized=True)
        ax[j].set_title(ttl, loc="left")
        ax[j].set_xlabel("grid angle from the zero crossing [deg]")
        ax[j].set_xlim(0, 90)
    ax[0].set_ylabel("$v_{ds}$ at turn-on / blocked voltage")
    h, lb = ax[0].get_legend_handles_labels()
    fig.legend(h, lb, loc="upper center", ncol=3, markerscale=3, bbox_to_anchor=(0.5, 1.06))
    save(fig, "zvs")


if __name__ == "__main__":
    os.makedirs(FIG, exist_ok=True)
    fig_bench()
    fig_line_period()
    fig_switching()
    fig_primary_edge()
    fig_zvs()
    print("figures written to", FIG)
