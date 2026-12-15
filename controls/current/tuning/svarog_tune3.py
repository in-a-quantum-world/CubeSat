"""Svarog controls, tuning v3 
Tunes the four controller gains directly (Kp, Kd, Kw, kb) against a cost built from
what the cube has to do, not against a damping ratio:
  A. chirp test: a 0.008 N m sine added to the motor command,
     sweeping 0.5 -> 5 Hz in 12 s                              rms tilt while shaken
  B. recover from a 1 deg tilt (a step in the error)           rms tilt
  C. sit on a 1 mm centre-of-mass offset                       wheel speed used up
  D. hold upright under sensor noise                           power draw
Three searches over the same cost: full grid, random, Bayesian (GP + expected improvement).
Then Monte Carlo over randomised cubes for the chosen gain sets.

Plant: Structures V5.1 numbers (confirmed with Bruce), motor back-EMF, 200 Hz loop,
15 ms measurement lag, Gaussian sensor noise. The simulator is vectorised: every
candidate (or every Monte Carlo cube) is a column, so thousands run in one pass.
"""
import numpy as np, time, json, sys

G = 9.81
NOM = dict(M=0.794, L=0.1528, I=0.0206, Iw=5.0e-5, Kv=168.0, R=9.0, Vbus=11.1, Imax=1.5,
           an=0.05, gn=0.05)          # an, gn: angle (deg) and gyro (deg/s) noise, rms
F_CTRL = 200.0; DT = 1/F_CTRL; LAG = 3
BASE = dict(Kp=5.825, Kd=0.4944, Kw=5e-4, kb=3e-5)      # hand design: wn 15, zeta 0.8

def chirp(T=12.0, A=1.0, f0=0.5, f1=3.0):
    """Linear chirp of unit amplitude A: a sine whose frequency sweeps f0 -> f1 Hz over T seconds."""
    t = np.arange(int(round(T/DT)))*DT
    return A*np.sin(2*np.pi*(f0*t + (f1-f0)*t**2/(2*T)))

def sim(pl, g, T, th0=0.0, om0=0.0, ref=None, e_off=0.0, lag=LAG, seed=0, noise=True, per_col_noise=False, dist=None, inj=None):
    """pl: plant dict (scalars or arrays of length N). g: gains dict (arrays of length N).
    Returns th (n,N) rad, ww (n,N) rad/s, P (n,N) W, alive (N,), t_end (N,)."""
    N = max(np.size(v) for v in list(pl.values()) + list(g.values()) + [e_off, th0, om0])
    b = lambda x: np.broadcast_to(np.asarray(x, float), (N,)).copy()
    M, L, I, Iw, R, Vb, Imax = (b(pl[k]) for k in ("M", "L", "I", "Iw", "R", "Vbus", "Imax"))
    Kt = 60.0/(2*np.pi*b(pl["Kv"])); MgL = M*G*L; Mge = M*G*b(e_off)
    Kp, Kd, Kw, kb = (b(g[k]) for k in ("Kp", "Kd", "Kw", "kb"))
    n = int(round(T/DT)); rng = np.random.default_rng(seed)
    shape = (n, N) if per_col_noise else (n, 1)
    na = np.deg2rad(b(pl["an"]))*rng.standard_normal(shape) if noise else np.zeros((n, 1))
    ng = np.deg2rad(b(pl["gn"]))*rng.standard_normal(shape) if noise else np.zeros((n, 1))
    ref = np.zeros(n) if ref is None else ref
    rdot = np.gradient(ref, DT)                      # target rate, known to whoever generates the target
    dist = np.zeros(n) if dist is None else dist     # external torque on the cube, N m
    inj = np.zeros(n) if inj is None else inj        # test signal added to the motor torque command, N m
    th = b(np.deg2rad(th0)); om = b(np.deg2rad(om0)); ww = np.zeros(N); bal = np.zeros(N)
    alive = np.ones(N, bool); t_end = np.full(N, T)
    lagv = np.broadcast_to(np.asarray(lag, int), (N,)); D = int(lagv.max()); cols = np.arange(N)
    buf_th = [th.copy()]*(D+1); buf_om = [om.copy()]*(D+1)      # buf[-1] is now, buf[-1-d] is d samples ago
    TH = np.zeros((n, N)); WW = np.zeros((n, N)); PW = np.zeros((n, N))
    sub = 2; h = DT/sub
    for k in range(n):
        buf_th = buf_th[1:] + [th.copy()]; buf_om = buf_om[1:] + [om.copy()]
        if D == 0 or (lagv == D).all(): th_d, om_d = buf_th[0], buf_om[0]
        else: th_d = np.stack(buf_th)[D - lagv, cols]; om_d = np.stack(buf_om)[D - lagv, cols]
        th_m = th_d + na[k]; om_m = om_d + ng[k]
        bal = bal - kb*ww*DT
        r = ref[k] + bal
        tau_cmd = Kp*(th_m - r) + Kd*(om_m - rdot[k]) + Kw*ww + MgL*np.sin(ref[k]) + inj[k]   # error, error rate, wheel speed, gravity at the target, test signal
        i_cmd = np.clip(tau_cmd/Kt, -Imax, Imax)
        V = np.clip(i_cmd*R + Kt*ww, -Vb, Vb)
        i_sum = 0.0
        for _ in range(sub):
            def f(th_, om_, ww_):
                i_ = np.clip((V - Kt*ww_)/R, -Imax, Imax); tau = Kt*i_
                return om_, (MgL*np.sin(th_) + Mge*np.cos(th_) - tau + dist[k])/I, tau/Iw, i_
            a1 = f(th, om, ww); a2 = f(th+h/2*a1[0], om+h/2*a1[1], ww+h/2*a1[2])
            a3 = f(th+h/2*a2[0], om+h/2*a2[1], ww+h/2*a2[2]); a4 = f(th+h*a3[0], om+h*a3[1], ww+h*a3[2])
            th_n = th + h/6*(a1[0]+2*a2[0]+2*a3[0]+a4[0]); om_n = om + h/6*(a1[1]+2*a2[1]+2*a3[1]+a4[1])
            ww_n = ww + h/6*(a1[2]+2*a2[2]+2*a3[2]+a4[2])
            th = np.where(alive, th_n, th); om = np.where(alive, om_n, 0.0); ww = np.where(alive, ww_n, ww)
            i_sum = i_sum + a1[3]/sub
        newly = alive & (np.abs(th) > np.deg2rad(15))
        t_end[newly] = k*DT; alive &= ~newly
        TH[k] = th; WW[k] = ww; PW[k] = np.where(alive, np.abs(V*i_sum), 0.0)
    return TH, WW, PW, alive, t_end

# ---------------------------------------------------------------------------- cost
INJ = 0.008*chirp(12.0, 1.0, 0.5, 5.0)        # chirp test: 0.008 N m added to the motor command, 0.5 -> 5 Hz in 12 s
W = dict(chirp=0.4, rec=0.2, off=0.2, power=0.2)

def raw_terms(g, pl=NOM, seed=0, lag=LAG):
    """The four raw quantities for every candidate column."""
    thA, wA, pA, okA, tA = sim(pl, g, 12.0, inj=INJ, seed=seed, lag=lag)
    eA = np.rad2deg(np.sqrt(np.mean(thA**2, axis=0)))                 # rms tilt while shaken by the chirp, deg
    thB, wB, pB, okB, tB = sim(pl, g, 3.0, th0=1.0, seed=seed+1, lag=lag)
    eB = np.rad2deg(np.sqrt(np.mean(thB**2, axis=0)))                 # rms tilt over a 1 deg recovery, deg
    thC, wC, pC, okC, tC = sim(pl, g, 8.0, e_off=0.001, seed=seed+2, lag=lag)
    w0 = np.asarray(pl["Vbus"])/(60.0/(2*np.pi*np.asarray(pl["Kv"])))
    eC = np.mean(np.abs(wC), axis=0)/w0                                # share of wheel speed used up by a 1 mm offset
    thD, wD, pD, okD, tD = sim(pl, g, 3.0, seed=seed+3, lag=lag)
    P = np.mean(pA, axis=0) + 10*np.mean(pD, axis=0)                   # hold power weighted up: the cube mostly holds
    ok = okA & okB & okC & okD
    surv = (tA/12 + tB/3 + tC/8 + tD/3)/4
    return dict(eA=eA, eB=eB, eC=eC, P=P, ok=ok, surv=surv, pA=np.mean(pA, axis=0), pD=np.mean(pD, axis=0))

_b = {k: np.array([v]) for k, v in BASE.items()}
REF = {k: float(v[0]) for k, v in raw_terms(_b).items() if k in ("eA", "eB", "eC", "P")}

def cost(g, pl=NOM, seed=0, detail=False, lag=LAG):
    """1.0 = the hand design (wn 15, zeta 0.8). Lower is better. A fall costs 5 to 10."""
    r = raw_terms(g, pl, seed, lag)
    J = W["chirp"]*r["eA"]/REF["eA"] + W["rec"]*r["eB"]/REF["eB"] + W["off"]*r["eC"]/REF["eC"] + W["power"]*r["P"]/REF["P"]
    J = np.where(r["ok"], J, 10.0 - 5.0*r["surv"])
    return (J, r) if detail else J

def sample_plants(N, seed):
    """Randomised cubes: mass, geometry, wheel, motor constant, winding resistance (heat), bus voltage
    (battery state), sensor noise, measurement lag (10 to 20 ms)."""
    rng = np.random.default_rng(seed)
    M = NOM["M"]*rng.uniform(0.90, 1.15, N); L = NOM["L"]*rng.uniform(0.90, 1.10, N)
    Ic = (NOM["I"] - NOM["M"]*NOM["L"]**2)*rng.uniform(0.8, 1.2, N)
    pl = dict(M=M, L=L, I=Ic + M*L**2, Iw=NOM["Iw"]*rng.uniform(0.8, 1.2, N), Kv=NOM["Kv"]*rng.uniform(0.95, 1.05, N),
              R=NOM["R"]*rng.uniform(0.9, 1.25, N), Vbus=rng.uniform(9.0, 12.6, N), Imax=np.full(N, NOM["Imax"]),
              an=NOM["an"]*rng.uniform(0.5, 2.0, N), gn=NOM["gn"]*rng.uniform(0.5, 4.0, N))
    return pl, rng.uniform(-0.001, 0.001, N), rng.integers(2, 5, N)

K_ROB = 16
_plR, _eR, _lagR = sample_plants(K_ROB, seed=100)
for _k in _plR: _plR[_k][0] = NOM[_k]            # plant 0 is the nominal cube
_lagR[0] = LAG

def cost_robust(g, chunk=600, detail=False):
    """Mean cost over K_ROB randomised cubes (same cubes for every candidate). 1.0 on the nominal cube = hand design."""
    C = len(next(iter(g.values()))); out = np.zeros((C, K_ROB)); ok = np.zeros((C, K_ROB), bool)
    for a in range(0, C, chunk):
        b = min(C, a+chunk); c = b-a
        gg = {k: np.repeat(v[a:b], K_ROB) for k, v in g.items()}
        pl = {k: np.tile(v, c) for k, v in _plR.items()}
        J, r = cost(gg, pl, detail=True, lag=np.tile(_lagR, c))
        out[a:b] = J.reshape(c, K_ROB); ok[a:b] = r["ok"].reshape(c, K_ROB)
    return (out.mean(1), out, ok) if detail else out.mean(1)

# ---------------------------------------------------------------------------- search space (log-uniform)
BOUNDS = dict(Kp=(1.5, 25.0), Kd=(0.05, 2.0), Kw=(5e-5, 3e-3), kb=(1e-6, 5e-4))
KEYS = list(BOUNDS)
LO = np.log([BOUNDS[k][0] for k in KEYS]); HI = np.log([BOUNDS[k][1] for k in KEYS])
def unit_to_g(U):            # U in [0,1]^4, shape (N,4) -> gains dict
    X = np.exp(LO + np.atleast_2d(U)*(HI-LO)); return {k: X[:, j] for j, k in enumerate(KEYS)}
def g_to_unit(g): return (np.log([g[k] for k in KEYS]) - LO)/(HI-LO)

def grid_search(n_per=(12, 12, 9, 9), fn=None):
    axes = [np.linspace(0, 1, m) for m in n_per]
    U = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 4)
    J = (fn or cost)(unit_to_g(U)); return U, J

def bayes_opt(n_init=12, n_iter=68, seed=0, verbose=False, fn=None):
    """Gaussian-process surrogate (Matern 5/2) on log-cost, expected-improvement acquisition."""
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import Matern, WhiteKernel, ConstantKernel
    from scipy.stats import norm, qmc
    import warnings; warnings.filterwarnings("ignore")
    fn = fn or cost; rng = np.random.default_rng(seed)
    U = qmc.Sobol(4, seed=seed).random(n_init); y = np.log(fn(unit_to_g(U)))
    for it in range(n_iter):
        kern = ConstantKernel(1.0)*Matern(length_scale=np.full(4, 0.3), length_scale_bounds=(0.03, 3.0), nu=2.5) + WhiteKernel(1e-4, (1e-8, 1e-1))
        gp = GaussianProcessRegressor(kern, normalize_y=True, n_restarts_optimizer=2, random_state=it).fit(U, y)
        C = np.vstack([rng.random((4000, 4)), np.clip(U[np.argmin(y)] + 0.05*rng.standard_normal((1000, 4)), 0, 1)])
        mu, sd = gp.predict(C, return_std=True); best = y.min()
        z = (best - mu)/np.maximum(sd, 1e-9); ei = (best - mu)*norm.cdf(z) + sd*norm.pdf(z)
        u = C[np.argmax(ei)]; yn = np.log(fn(unit_to_g(u[None])))[0]
        U = np.vstack([U, u]); y = np.append(y, yn)
        if verbose and it % 10 == 9: print(f"  BO iter {it+1:3d}: best cost {np.exp(y.min()):.4f}")
    return U, np.exp(y)

# ---------------------------------------------------------------------------- Monte Carlo
def monte_carlo(g1, N=1000, seed=7):
    """Randomised cubes, one gain set. Returns per-cube results for four tests."""
    pl, e, lag = sample_plants(N, seed)
    g = {k: np.full(N, v) for k, v in g1.items()}
    out = dict(Vbus=pl["Vbus"], e_mm=e*1000, lag=lag, M=pl["M"], L=pl["L"], an=pl["an"])
    th, ww, pw, ok, te = sim(pl, g, 6.0, th0=1.0, e_off=e, seed=seed+1, per_col_noise=True, lag=lag)
    out["rec_fell"] = ~ok
    inband = np.abs(th - th[-200:].mean(0)) < np.deg2rad(0.1)          # settle relative to each cube's own balance point
    last_out = np.where(inband.all(0), 0, th.shape[0] - np.argmax(~inband[::-1], axis=0))
    out["settle"] = np.where(ok, last_out*DT, np.nan); out["rec_rpm_end"] = np.abs(ww[-1])*9.549
    th, ww, pw, ok, te = sim(pl, g, 6.0, om0=8.0, e_off=e, seed=seed+2, per_col_noise=True, lag=lag); out["knock_fell"] = ~ok
    th, ww, pw, ok, te = sim(pl, g, 12.0, inj=INJ, e_off=e, seed=seed+3, per_col_noise=True, lag=lag)
    out["shake_fell"] = ~ok; out["shake_rms"] = np.where(ok, np.rad2deg((th - th.mean(0)).std(0)), np.nan)
    out["shake_power"] = np.where(ok, pw.mean(0), np.nan)
    th, ww, pw, ok, te = sim(pl, g, 20.0, e_off=e, seed=seed+4, per_col_noise=True, lag=lag)
    out["hold_fell"] = ~ok; out["hold_power"] = np.where(ok, pw[-1000:].mean(0), np.nan)
    out["hold_rpm"] = np.where(ok, np.abs(ww[-1000:]).mean(0)*9.549, np.nan)
    out["hold_jitter"] = np.where(ok, np.rad2deg(th[-1000:].std(0)), np.nan)
    return out

def mc_summary(o):
    N = len(o["Vbus"]); pc = lambda x, q: float(np.nanpercentile(x, q))
    return dict(N=N, fell_recover_1deg=int(o["rec_fell"].sum()), fell_knock_8dps=int(o["knock_fell"].sum()),
                fell_shake=int(o["shake_fell"].sum()), fell_hold_20s=int(o["hold_fell"].sum()),
                settle_med=pc(o["settle"], 50), settle_p95=pc(o["settle"], 95),
                shake_rms_med=pc(o["shake_rms"], 50), shake_rms_p95=pc(o["shake_rms"], 95),
                hold_power_med=pc(o["hold_power"], 50), hold_power_p95=pc(o["hold_power"], 95),
                hold_rpm_med=pc(o["hold_rpm"], 50), hold_jitter_med=pc(o["hold_jitter"], 50))

if __name__ == "__main__":
    print("reference terms (hand design = cost 1.0):", {k: round(v, 4) for k, v in REF.items()})
