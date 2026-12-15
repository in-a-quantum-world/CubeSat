"""Writes the tuning results as tables and figures, one folder per method, into ../results.

Run from this folder after run_tune3c.py:
    python export_results.py                  all four
    python export_results.py grid             one of: grid, bayes, random, monte_carlo

Reads tune3_final.json, tune3_robust.npz and mc3_*.npz, which run_tune3c.py writes here.
The grid and the random search are evaluated again, because the saved files do not hold the
number of cubes that fell or the gains of each random run. That takes about 5 minutes.

Every cost in these files is the 16-cube cost: the weighted sum of the four test ratios,
averaged over the same 16 randomised cubes for every set of gains. It has no unit, and the
hand-tuned gains score 1.46.
"""
import csv, json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import svarog_tune3 as s

OUT = os.path.join("..", "results")
KEYS = s.KEYS                                   # Kp, Kd, Kw, kb
BLUE, ORANGE, GREY, INK, SUB = "#257de0", "#f47230", "#8a8a8a", "#191919", "#555555"
plt.rcParams.update({"font.size": 12, "axes.edgecolor": "#bdbdbd", "axes.labelcolor": SUB, "xtick.color": SUB,
                     "ytick.color": SUB, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#e9e9e9", "grid.linewidth": 0.8, "axes.titlesize": 13, "axes.titleweight": "bold",
                     "axes.titlecolor": INK, "axes.titlelocation": "left", "legend.fontsize": 11})
num = lambda v: f"{v:.6g}"


def table(folder, name, header, rows):
    os.makedirs(os.path.join(OUT, folder), exist_ok=True)
    path = os.path.join(OUT, folder, name)
    with open(path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n"); w.writerow(header); w.writerows(rows)
    print("wrote", path, f"({len(rows)} rows)")


def figure(fig, folder, name):
    os.makedirs(os.path.join(OUT, folder), exist_ok=True)
    path = os.path.join(OUT, folder, name)
    fig.tight_layout(); fig.savefig(path, dpi=160); plt.close(fig); print("wrote", path)


def gains_of(U):
    g = s.unit_to_g(U); return [[g[k][i] for k in KEYS] for i in range(len(np.atleast_2d(U)))]


# ---------------------------------------------------------------------------- grid search
def grid():
    saved = np.load("tune3_robust.npz")
    n = (12, 12, 9, 9)
    U = np.stack(np.meshgrid(*[np.linspace(0, 1, m) for m in n], indexing="ij"), -1).reshape(-1, 4)
    J, _, ok = s.cost_robust(s.unit_to_g(U), detail=True)
    assert np.allclose(U, saved["Ug"]) and np.allclose(J, saved["Jg"]), "grid does not match tune3_robust.npz"
    fell = s.K_ROB - ok.sum(1)                                  # how many of the 16 cubes fell in any of the four tests
    G = gains_of(U); i = int(np.argmin(J))
    table("grid_search", "grid_search_all.csv", KEYS + ["cost", "cubes_fell"],
          [[num(v) for v in G[k]] + [num(J[k]), int(fell[k])] for k in range(len(J))])
    table("grid_search", "grid_search_best.csv", ["quantity", "value"],
          [["simulations", len(J)], ["points per gain (Kp, Kd, Kw, kb)", "12, 12, 9, 9"],
           ["best cost", num(J[i])]] + [[f"{k} at the best point", num(v)] for k, v in zip(KEYS, G[i])] +
          [["grid points where all 16 cubes stayed up", int((fell == 0).sum())],
           ["grid points where at least one cube fell", int((fell > 0).sum())]])

    # Kp-Kd slice through the best point
    J4 = J.reshape(n); F4 = fell.reshape(n); iw, ib = np.unravel_index(i, n)[2:]
    S = J4[:, :, iw, ib].T; F = F4[:, :, iw, ib].T                # rows: Kd, columns: Kp
    kp = np.exp(s.LO[0] + np.arange(12)/11*(s.HI[0]-s.LO[0])); kd = np.exp(s.LO[1] + np.arange(12)/11*(s.HI[1]-s.LO[1]))
    fig, a = plt.subplots(figsize=(8.6, 4.6)); a.grid(False)
    im = a.imshow(np.ma.masked_where(F > 0, S), origin="lower", cmap="Blues_r", vmin=0.75, vmax=1.6, aspect="auto", extent=(-0.5, 11.5, -0.5, 11.5))
    for r in range(12):
        for c in range(12):
            if F[r, c] > 0: a.add_patch(Rectangle((c-0.5, r-0.5), 1, 1, facecolor="#efefef", edgecolor="#c9c9c9", hatch="///", lw=0))
            else: a.text(c, r, f"{S[r, c]:.2f}", ha="center", va="center", fontsize=9, color="white" if S[r, c] < 1.15 else INK)
    a.set_xticks(range(12)); a.set_xticklabels([f"{v:.1f}" for v in kp], fontsize=10)
    a.set_yticks(range(12)); a.set_yticklabels([f"{v:.2f}" for v in kd], fontsize=10)
    a.set_xlabel("Kp (N m/rad)"); a.set_ylabel("Kd (N m s/rad)")
    ip, idd = np.unravel_index(i, n)[:2]; a.plot(ip, idd, "o", ms=19, mfc="none", mec=ORANGE, mew=3)
    a.set_title(f"Grid search: cost at Kw {G[i][2]:.1e}, kb {G[i][3]:.1e}. Circle: best point ({J[i]:.3f}). Hatched: a cube fell.", fontsize=10.5)
    cb = fig.colorbar(im, ax=a, pad=0.02); cb.set_label("cost, mean over 16 cubes", color=SUB); cb.outline.set_visible(False)
    figure(fig, "grid_search", "grid_search_slice.png")


# ---------------------------------------------------------------------------- Bayesian optimisation
def bayes():
    R = np.load("tune3_robust.npz"); F = json.load(open("tune3_final.json"))
    U, J = R["Ub"], R["Jb"]; G = gains_of(U); best = np.minimum.accumulate(J)
    table("bayesian_optimisation", "bayes_evaluations_seed0.csv", ["evaluation", "stage"] + KEYS + ["cost", "best_so_far"],
          [[k+1, "start point" if k < 12 else "search"] + [num(v) for v in G[k]] + [num(J[k]), num(best[k])] for k in range(len(J))])
    runs = R["bo_runs"]
    table("bayesian_optimisation", "bayes_best_so_far_by_seed.csv", ["evaluation"] + [f"seed_{i}" for i in range(len(runs))],
          [[k+1] + [num(r[k]) for r in runs] for k in range(runs.shape[1])])
    i = int(np.argmin(J))
    table("bayesian_optimisation", "bayes_best.csv", ["quantity", "value"],
          [["simulations per run", len(J)], ["start points (Sobol)", 12]] +
          [[f"{k} at the best point of seed 0", num(v)] for k, v in zip(KEYS, G[i])] +
          [[f"best cost, seed {k}", num(v)] for k, v in enumerate(F["search"]["robust"]["bo_finals"])])

    fig, a = plt.subplots(figsize=(8.6, 4.6)); ev = np.arange(1, 81)
    med = np.median(R["rand_runs"], 0); lo, hi = np.percentile(R["rand_runs"], [10, 90], 0)
    a.fill_between(ev, np.minimum(lo, 2.2), np.minimum(hi, 2.2), color=ORANGE, alpha=0.14, lw=0)
    a.plot(ev, np.minimum(med, 2.2), color=ORANGE, lw=2.2, label="Random search: median of 50 runs, band 10 to 90 %")
    for k, run in enumerate(runs):
        a.plot(ev, np.minimum(run, 2.2), color=BLUE, lw=2.2 if k == 0 else 1.1, alpha=1 if k == 0 else 0.55, label="Bayesian optimisation: 5 runs" if k == 0 else None)
    gb = float(R["Jg"].min()); a.axhline(gb, color=INK, lw=1.4, ls=(0, (5, 3)), label=f"Grid search: best of 11,664 simulations ({gb:.3f})")
    a.axvspan(1, 12, color="#f3f3f3", lw=0); a.text(6.5, 1.12, "12 start\npoints", ha="center", va="center", fontsize=10, color=SUB)
    a.set_ylim(0.7, 2.2); a.set_xlim(1, 80); a.set_xlabel("number of simulations"); a.set_ylabel("best cost found so far")
    a.legend(frameon=False, loc="upper right", bbox_to_anchor=(1.0, 0.93))
    figure(fig, "bayesian_optimisation", "search_convergence.png")


# ---------------------------------------------------------------------------- random search
def random():
    saved = np.load("tune3_robust.npz"); runs = 50
    U = np.random.default_rng(0).random((80*runs, 4))            # the same draws as run_tune3c.py
    J = s.cost_robust(s.unit_to_g(U)).reshape(runs, 80); U = U.reshape(runs, 80, 4)
    final = J.min(1); assert np.allclose(final, saved["rand_runs"][:, -1]), "random search does not match tune3_robust.npz"
    pick = J.argmin(1); G = [gains_of(U[r, pick[r]][None])[0] for r in range(runs)]
    med = float(np.median(final)); typical = int(np.argmin(np.abs(final - med)))
    table("random_search", "random_search_runs.csv", ["run", "best_cost"] + KEYS,
          [[r, num(final[r])] + [num(v) for v in G[r]] for r in range(runs)])
    table("random_search", "random_search_summary.csv", ["quantity", "value"],
          [["runs", runs], ["simulations per run", 80], ["median of the best costs", num(med)], ["lowest best cost", num(final.min())],
           ["highest best cost", num(final.max())], ["run closest to the median", typical], ["best cost of that run", num(final[typical])]] +
          [[f"{k} of that run", num(v)] for k, v in zip(KEYS, G[typical])])


# ---------------------------------------------------------------------------- Monte Carlo
def monte_carlo():
    F = json.load(open("tune3_final.json")); mc = F["mc"]
    cols = [("hand", "hand_tuned"), ("grid_robust", "grid_search"), ("bayes_robust", "bayesian_optimisation")]
    rows = [("cubes", "N", 1), ("fell when released from 1 deg (%)", "fell_recover_1deg", None), ("fell after an 8 deg/s knock (%)", "fell_knock_8dps", None),
            ("fell in the chirp test (%)", "fell_shake", None), ("fell while holding for 20 s (%)", "fell_hold_20s", None),
            ("settling time after 1 deg, median (s)", "settle_med", 1), ("settling time after 1 deg, 95th percentile (s)", "settle_p95", 1),
            ("rms tilt in the chirp test, median (deg)", "shake_rms_med", 1), ("rms tilt in the chirp test, 95th percentile (deg)", "shake_rms_p95", 1),
            ("power while holding, median (W)", "hold_power_med", 1), ("power while holding, 95th percentile (W)", "hold_power_p95", 1),
            ("wheel speed while holding, median (rpm)", "hold_rpm_med", 1), ("16-cube cost", "cost_robust", 1), ("cost on the nominal cube", "cost_nominal", 1)]
    table("monte_carlo", "monte_carlo_summary.csv", ["result"] + [c for _, c in cols],
          [[lab] + [num(mc[k][key] if scale else 100*mc[k][key]/mc[k]["N"]) for k, _ in cols] for lab, key, scale in rows])

    fields = ["Vbus", "M", "L", "e_mm", "lag", "an", "rec_fell", "knock_fell", "shake_fell", "hold_fell", "settle", "shake_rms", "hold_power", "hold_rpm"]
    head = ["bus_voltage_V", "mass_kg", "pivot_to_com_m", "com_offset_mm", "lag_samples", "angle_noise_deg", "fell_recover_1deg", "fell_knock_8dps",
            "fell_chirp", "fell_hold_20s", "settle_s", "chirp_rms_deg", "hold_power_W", "hold_wheel_rpm"]
    data = {}
    for key, name in cols:
        o = np.load(f"mc3_{key}.npz"); data[name] = o
        table("monte_carlo", f"monte_carlo_cubes_{name}.csv", ["cube"] + head,
              [[i] + [int(o[f][i]) if o[f].dtype.kind in "bi" else ("" if np.isnan(o[f][i]) else num(o[f][i])) for f in fields] for i in range(len(o["Vbus"]))])

    H, B = data["hand_tuned"], data["bayesian_optimisation"]
    edges = np.linspace(9.0, 12.6, 7); mid = (edges[:-1]+edges[1:])/2; band = lambda o, a, b: (o["Vbus"] >= a) & (o["Vbus"] < b)
    table("monte_carlo", "falls_by_voltage_tuned.csv", ["voltage_from_V", "voltage_to_V", "cubes", "fell_recover_1deg_percent", "fell_knock_8dps_percent"],
          [[num(a), num(b), int(band(B, a, b).sum()), num(100*B["rec_fell"][band(B, a, b)].mean()), num(100*B["knock_fell"][band(B, a, b)].mean())] for a, b in zip(edges[:-1], edges[1:])])

    fig, ax = plt.subplots(1, 2, figsize=(11.6, 4.4)); a = ax[0]
    tests = [("rec_fell", "recover\nfrom 1 deg"), ("knock_fell", "knock of\n8 deg/s"), ("shake_fell", "chirp\ntest"), ("hold_fell", "hold\n20 s")]
    x = np.arange(4); w = 0.36
    for o, col, lab, dx in ((H, GREY, "Hand-tuned gains", -w/2-0.01), (B, BLUE, "Tuned gains", w/2+0.01)):
        v = [100*o[k].mean() for k, _ in tests]; a.bar(x+dx, v, w, color=col, label=lab)
        for xi, vi in zip(x+dx, v): a.text(xi, vi+0.12, f"{vi:.1f}" if vi >= 0.1 else ("0" if vi == 0 else f"{vi:.2f}"), ha="center", va="bottom", fontsize=11, color=INK)
    a.set_xticks(x); a.set_xticklabels([l for _, l in tests]); a.set_ylabel("cubes that fell (% of 2,000)"); a.set_ylim(0, 6.6); a.grid(axis="x", visible=False)
    a.legend(frameon=False, loc="upper right"); a.set_title("Falls by test")
    a = ax[1]
    for key, col, lab, mk, above in (("knock_fell", ORANGE, "knock of 8 deg/s", "s", True), ("rec_fell", BLUE, "recover from 1 deg", "o", False)):
        r = [100*B[key][band(B, lo, hi)].mean() for lo, hi in zip(edges[:-1], edges[1:])]
        a.plot(mid, r, color=col, lw=2.2, marker=mk, ms=8, mec="white", mew=1.5, label=lab)
        for xi, vi in zip(mid, r):                               # knock labels above the point, recovery labels below
            if vi >= 1.2: a.text(xi, vi + (0.8 if above else -0.8), f"{vi:.0f}" if vi >= 3 else f"{vi:.1f}", ha="center", va="bottom" if above else "top", fontsize=11, color=INK)
    a.set_xticks(edges); a.set_xticklabels([f"{e:.1f}" for e in edges]); a.set_xlabel("battery voltage (V)"); a.set_ylabel("cubes that fell (% of each voltage band)")
    a.set_ylim(0, 19); a.legend(frameon=False, loc="upper right"); a.set_title("Tuned gains: falls against battery voltage")
    figure(fig, "monte_carlo", "monte_carlo.png")


if __name__ == "__main__":
    steps = dict(grid=grid, bayes=bayes, random=random, monte_carlo=monte_carlo)
    for name in (sys.argv[1:] or list(steps)):
        steps[name]()
