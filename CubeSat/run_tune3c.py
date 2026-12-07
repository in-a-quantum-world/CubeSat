import numpy as np, time, json, warnings
warnings.filterwarnings("ignore")
import svarog_tune3 as s
sets = dict(hand=dict(s.BASE)); res = {}
def best(U, J):
    i = int(np.argmin(J)); return {k: float(v[i]) for k, v in s.unit_to_g(U).items()}, float(J[i])
fmt = lambda g: {k: float(f'{v:.4g}') for k, v in g.items()}
for tag, fn in (("nominal", s.cost), ("robust", s.cost_robust)):
    t = time.time(); Ug, Jg = s.grid_search((12, 12, 9, 9), fn=fn); tg = time.time()-t
    g, j = best(Ug, Jg); sets[f"grid_{tag}"] = g
    print(f"[{tag}] GRID   {len(Jg)} evaluations, {tg:.0f} s, best {j:.4f}  fell: {(Jg >= 4).mean():.2f}", fmt(g), flush=True)
    runs = []; finals = []
    for sd in range(5):
        t = time.time(); Ub, Jb = s.bayes_opt(12, 68, seed=sd, fn=fn); runs.append(np.minimum.accumulate(Jb)); finals.append(float(Jb.min()))
        if sd == 0: U0, J0, tb = Ub, Jb, time.time()-t
    g, j = best(U0, J0); sets[f"bayes_{tag}"] = g
    print(f"[{tag}] BAYES  80 evaluations, {tb:.0f} s, best by seed {np.round(finals, 4)}", fmt(g), flush=True)
    R = 200 if tag == "nominal" else 50
    Jr = fn(s.unit_to_g(np.random.default_rng(0).random((80*R, 4)))).reshape(R, 80); rr = np.minimum.accumulate(Jr, 1)
    print(f"[{tag}] RANDOM 80 evaluations x {R}: median best {np.median(rr[:, -1]):.4f}", flush=True)
    np.savez(f"tune3_{tag}.npz", Ug=Ug, Jg=Jg, Ub=U0, Jb=J0, bo_runs=np.array(runs), rand_runs=rr)
    res[tag] = dict(grid_best=float(Jg.min()), grid_n=len(Jg), grid_s=tg, bo_finals=finals, bo_s=tb, rand_median=float(np.median(rr[:, -1])), fell_frac=float((Jg >= 4).mean()))
mc = {}
for name, g in sets.items():
    G1 = {k: np.array([v]) for k, v in g.items()}
    Jn, r = s.cost(G1, detail=True); Jrob = s.cost_robust(G1)
    o = s.monte_carlo(g, N=2000, seed=7); mc[name] = s.mc_summary(o)
    mc[name].update(cost_nominal=float(Jn[0]), cost_robust=float(Jrob[0]), shake_rms_nom=float(r["eA"][0]), rec_rms_nom=float(r["eB"][0]),
                    offset_wheel_nom=float(r["eC"][0]), shake_W_nom=float(r["pA"][0]), hold_W_nom=float(r["pD"][0]))
    np.savez(f"mc3_{name}.npz", **o)
    print(f"MC {name:13s}", json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in mc[name].items()}), flush=True)
json.dump(dict(sets=sets, mc=mc, search=res, ref=s.REF, weights=s.W), open("tune3_final.json", "w"), indent=1)
print("DONE", flush=True)
