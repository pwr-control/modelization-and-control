import numpy as np
NAMES = ["S1a", "S1b", "S2a", "S2b", "S3", "S4", "S5", "S6"]
def zvs_stats(r, t0, vdc=60.0, verbose=True, t1=1e9):
    ev = r["ev"]; m = (ev["t"] >= t0) & (ev["t"] < t1)
    dev = ev["dev"][m]; vds = ev["vds"][m]; vac = ev["vac"][m]
    th = (2*np.pi*r["p"]["fg"]*ev["t"][m]) % np.pi
    out = {}
    for grp, js in (("primary HF", None), ("S3/S4", (4, 5)), ("S5/S6", (6, 7))):
        if js is None:
            # the HF devices of the primary are the ones that turn on about every period: all four, but
            # the polarity devices turn on once per half cycle: keep events with |vac| > 20 V
            mj = (dev < 4) & (vac > 20.0)
            vb = vac[mj]
        else:
            mj = np.isin(dev, js); vb = np.full(mj.sum(), vdc)
        rel = vds[mj]/vb
        hard = rel > 0.5
        thf = np.minimum(th[mj], np.pi - th[mj])/np.pi
        out[grp] = dict(n=mj.sum(), hard=hard.mean(), th_hard=thf[hard], rel=rel, thf=thf)
        if verbose:
            rng = f"{thf[hard].min():.3f}-{thf[hard].max():.3f} pi" if hard.any() else "-"
            print(f"   {grp:10s}: {mj.sum():5d} turn-ons, {100*hard.mean():5.1f} % with vds > 0.5 Vblock (angles {rng}), "
                  f"energy share sum(rel^2)/n {np.mean(np.clip(rel,0,None)**2):.3f}")
    return out
