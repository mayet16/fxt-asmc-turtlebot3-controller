"""S5 (offline): FxT-ASMC vs. the paper's classical C-ASMC (Eq. 33-35) on the Burger model.

Fair comparison: C-ASMC is first run with the paper's gains (Table 1), then retuned with
the same grid search and score as FxT-ASMC (burger_sim.py). Both use the same
outer loop (kx, ky, kphi = 1, 50, 10) and the same nominal plant (tau = 0.13, 0.05).

    python3 offline/casmc_compare.py        # figures in results/burger_sim/
"""
import itertools
import os

import numpy as np

from burger_sim import (OUT, STARTS, CASMCParams, KinematicGains, inner_params, metrics, plot_runs,
                        report, score, simulate)

KIN = KinematicGains(1.0, 50.0, 10.0)
FXT = inner_params(5.0, 1.0, 0.5)


def casmc(lam, beta, alpha1=0.01, alpha2=1.0):
    return CASMCParams(lam=(lam, lam), beta=(beta, beta), alpha1=alpha1, alpha2=alpha2)


def disturbance(seed=7):
    rng = np.random.default_rng(seed)
    return lambda t: np.array([0.03 + 0.01 * rng.uniform(-1, 1) if t >= 10 else 0.0,
                               0.3 + 0.1 * rng.uniform(-1, 1) if t >= 20 else 0.0])


def window_rms(L, t0, t1):
    m = (L["t"] >= t0) & (L["t"] < t1)
    return 1000 * np.sqrt(np.mean(np.hypot(L["ep"][m, 0], L["ep"][m, 1]) ** 2))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)

    print("C-ASMC with the paper's gains (lambda=60, beta=20, alpha1=0.01, alpha2=1), tuned outer loop:")
    report("paper C-ASMC gains", [metrics(simulate(KIN, casmc(60, 20), q0)) for q0 in STARTS])

    print("\nC-ASMC retuned with the FxT-ASMC grid and score:")
    results = []
    for lam, beta, a1 in itertools.product((1, 2, 5, 10, 20, 30, 60), (0.5, 1, 2, 5, 10, 20), (0.01, 0.1)):
        ms = [metrics(simulate(KIN, casmc(lam, beta, a1), q0)) for q0 in STARTS]
        results.append((score(ms), lam, beta, a1, ms))
    results.sort(key=lambda r: r[0])
    for s, lam, beta, a1, _ in results[:5]:
        print(f"  score {s:7.2f}  lambda={lam} beta={beta} alpha1={a1}")
    _, lam, beta, a1, ms = results[0]
    report(f"chosen C-ASMC lambda={lam}, beta={beta}, alpha1={a1}", ms)
    fxt_ms = [metrics(simulate(KIN, FXT, q0)) for q0 in STARTS]
    print(f"  FxT-ASMC score for reference: {score(fxt_ms):.2f}")
    report("FxT-ASMC (tuned)", fxt_ms)

    print("\nWith disturbances (v from 10 s, ω from 20 s), start", STARTS[0])
    Lf = simulate(KIN, FXT, STARTS[0], disturb=disturbance())
    Lc = simulate(KIN, casmc(lam, beta, a1), STARTS[0], disturb=disturbance())
    Lp = simulate(KIN, casmc(60, 20), STARTS[0], disturb=disturbance())
    for name, L in (("FxT-ASMC", Lf), ("C-ASMC tuned", Lc), ("C-ASMC paper gains", Lp)):
        print(f"  {name:20s} RMS pos 12-20 s {window_rms(L, 12, 20):6.2f} mm | 22-40 s {window_rms(L, 22, 40):6.2f} mm"
              f" | mean |Δu_v| {np.abs(np.diff(L['u'][:, 0])).mean():.4f} | mean |Δu_ω| {np.abs(np.diff(L['u'][:, 1])).mean():.4f}")
    plot_runs([(Lf, "FxT-ASMC", "b"), (Lc, f"C-ASMC λ={lam} β={beta}", "r")],
              "casmc_disturbance", "FxT-ASMC vs. C-ASMC, disturbances (v: 10 s, ω: 20 s)")
    print(f"\nFigures in {OUT}")
