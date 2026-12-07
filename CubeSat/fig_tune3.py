import numpy as np, json, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import svarog_tune3 as s

F = json.load(open("tune3_final.json")); sets = F["sets"]; mc = F["mc"]
BLUE, ORANGE, GREY, INK, SUB = "#257de0", "#f47230", "#8a8a8a", "#191919", "#666666"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": "#cfcfcf", "axes.labelcolor": SUB,
                     "xtick.color": SUB, "ytick.color": SUB, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#ececec", "grid.linewidth": 0.8, "axes.titlesize": 11,
                     "axes.titleweight": "bold", "axes.titlecolor": INK, "axes.titlelocation": "left"})
fig, ax = plt.subplots(2, 2, figsize=(13, 8.6)); fig.patch.set_facecolor("white")

# 1. search efficiency on the robust cost
R = np.load("tune3_robust.npz"); a = ax[0, 0]; ev = np.arange(1, 81)
med = np.median(R["rand_runs"], 0); lo, hi = np.percentile(R["rand_runs"], [10, 90], 0)
a.fill_between(ev, np.minimum(lo, 2), np.minimum(hi, 2), color=ORANGE, alpha=0.15, lw=0)
a.plot(ev, np.minimum(med, 2), color=ORANGE, lw=2, label="Random search (median, 10 to 90 % band)")
for i, run in enumerate(R["bo_runs"]):
    a.plot(ev, np.minimum(run, 2), color=BLUE, lw=1.6 if i == 0 else 1.0, alpha=1 if i == 0 else 0.55, label="Bayesian optimisation (5 runs)" if i == 0 else None)
gb = float(R["Jg"].min()); a.axhline(gb, color=INK, lw=1.2, ls=(0, (4, 3)))
a.text(2, 0.725, f"dashed line: grid search best after {len(R['Jg']):,} evaluations ({gb:.3f})", ha="left", va="center", color=INK, fontsize=9)
a.set_ylim(0.7, 2.0); a.set_xlim(1, 80); a.set_xlabel("evaluations of the cost"); a.set_ylabel("best cost found so far (hand design = 1.46)")
a.set_title("Search: 4 of 5 Bayesian runs match the grid within 80 evaluations"); a.legend(frameon=False, loc="upper right", fontsize=9)

# 2. the chirp test on the nominal cube
a = ax[0, 1]; t = np.arange(len(s.INJ))*s.DT; pick = "bayes_robust"
for name, col, lab, lw in (("hand", GREY, "Hand design (damping-ratio tune)", 1.2), (pick, BLUE, "Chosen gains", 1.6)):
    th, ww, pw, ok, te = s.sim(s.NOM, {k: np.array([v]) for k, v in sets[name].items()}, 12.0, inj=s.INJ)
    a.plot(t, np.rad2deg(th[:, 0]), color=col, lw=lw, label=f"{lab}: rms {np.rad2deg(th[:, 0]).std():.3f} deg")
a.set_xlabel("time (s); the injected sine sweeps from 0.5 Hz at 0 s to 5 Hz at 12 s"); a.set_ylabel("tilt (deg)")
a.set_title("Chirp test: tilt while a 0.008 N m sine is added at the motor"); a.legend(frameon=False, loc="upper right", fontsize=9)

# 3. Monte Carlo falls
a = ax[1, 0]; order = ["hand", "grid_nominal", "bayes_nominal", "grid_robust", "bayes_robust"]
names = ["Hand\ndesign", "Grid\n(1 cube)", "Bayes\n(1 cube)", "Grid\n(16 cubes)", "Bayes\n(16 cubes)"]
tests = [("fell_recover_1deg", "recover from 1 deg", BLUE), ("fell_knock_8dps", "knock of 8 deg/s", ORANGE), ("fell_shake", "chirp test", "#00b894"), ("fell_hold_20s", "hold 20 s", "#6a4ce2")]
x = np.arange(len(order)); w = 0.19
for j, (key, lab, col) in enumerate(tests):
    v = [100*mc[n][key]/mc[n]["N"] for n in order]
    bars = a.bar(x + (j-1.5)*(w+0.02), v, w, color=col, label=lab)
    for xi, vi in zip(x + (j-1.5)*(w+0.02), v): a.text(xi, vi + 0.15, f"{vi:.1f}", ha="center", va="bottom", fontsize=8, color=INK)
a.set_xticks(x); a.set_xticklabels(names); a.set_ylabel("cubes that fell (% of 2,000)"); a.grid(axis="x", visible=False)
a.set_ylim(0, 7.4); a.set_title("Monte Carlo: falls across 2,000 randomised cubes"); a.legend(frameon=False, ncol=4, fontsize=9, loc="upper left", columnspacing=1.2, handlelength=1.2)

# 4. Monte Carlo: shake rms and hold power, median to 95th percentile (two small panels, one axis each)
a = ax[1, 1]; a.axis("off"); gs = a.get_subplotspec().subgridspec(1, 2, wspace=0.45)
for k, (med_k, p95_k, lab, unit) in enumerate((("shake_rms_med", "shake_rms_p95", "Tilt in the chirp test", "rms tilt (deg)"), ("hold_power_med", "hold_power_p95", "Power while holding", "power (W)"))):
    b = fig.add_subplot(gs[k]); y = np.arange(len(order))[::-1]
    for yi, n in zip(y, order):
        col = GREY if n == "hand" else (ORANGE if n.startswith("grid") else BLUE)
        b.plot([mc[n][med_k], mc[n][p95_k]], [yi, yi], color=col, lw=2, solid_capstyle="round"); b.plot(mc[n][med_k], yi, "o", color=col, ms=8, mec="white", mew=1.5)
        b.text(mc[n][p95_k], yi + 0.22, f"{mc[n][med_k]:.3f} to {mc[n][p95_k]:.3f}", ha="right", fontsize=8, color=INK)
    b.set_yticks(y); b.set_yticklabels([nm.replace("\n", " ") for nm in names] if k == 0 else []); b.set_xlabel(unit)
    b.set_xlim(left=0); b.set_ylim(-0.6, len(order)-0.3); b.grid(axis="y", visible=False); b.set_title(lab, fontsize=10)
fig.text(0.985, 0.012, "Monte Carlo spread: dot = median cube, line runs to the 95th percentile", ha="right", fontsize=9, color=SUB)
fig.suptitle("Svarog controls: gains tuned against a chirp test, recovery, offset handling and power", x=0.01, ha="left", fontsize=13, fontweight="bold", color=INK)
fig.tight_layout(rect=(0, 0.02, 1, 0.96)); fig.savefig("tune3_summary.png", dpi=160); print("saved")
