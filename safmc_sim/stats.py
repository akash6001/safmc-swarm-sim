"""Small statistics helpers shared by metrics, compare and validation.

Everything here is for *seeded* simulation results: two configurations run on
the same seeds see the same arenas and the same noise, so the right comparison
is paired (difference per seed), not two independent samples.
"""
from __future__ import annotations

import math

import numpy as np
from scipy import stats as st


def _clean(x):
    a = np.asarray([v for v in x if v is not None], float)
    return a[np.isfinite(a)]


def mean_ci(x, conf=0.95):
    """Mean and half-width of a t confidence interval. Returns (mean, half, n)."""
    a = _clean(x)
    n = len(a)
    if n == 0:
        return float("nan"), float("nan"), 0
    if n == 1:
        return float(a[0]), float("nan"), 1
    half = float(st.t.ppf(0.5 + conf / 2, n - 1) * a.std(ddof=1) / math.sqrt(n))
    return float(a.mean()), half, n


def bootstrap_ci(x, fn=np.mean, conf=0.95, n_boot=2000, seed=0):
    a = _clean(x)
    if len(a) < 2:
        return float("nan"), float("nan")
    rng = np.random.default_rng(seed)
    b = np.array([fn(a[rng.integers(0, len(a), len(a))]) for _ in range(n_boot)])
    lo, hi = np.percentile(b, [50 * (1 - conf), 100 - 50 * (1 - conf)])
    return float(lo), float(hi)


def describe(x):
    a = _clean(x)
    m, h, n = mean_ci(a)
    if n == 0:
        return {"n": 0}
    return {"n": n, "mean": round(m, 4), "ci95": None if math.isnan(h) else round(h, 4),
            "median": round(float(np.median(a)), 4), "min": round(float(a.min()), 4),
            "max": round(float(a.max()), 4), "sd": round(float(a.std(ddof=1)), 4) if n > 1 else None}


def paired(a_by_seed: dict, b_by_seed: dict, higher_is_better=True):
    """Paired comparison B - A over the seeds both have.

    Returns mean difference, its 95% t interval, Wilcoxon signed-rank p value,
    wins/ties/losses for B, and the number of seeds that would be needed to
    detect the observed difference at 80% power (two-sided, alpha 0.05)."""
    seeds = sorted(set(a_by_seed) & set(b_by_seed))
    pairs = [(a_by_seed[s], b_by_seed[s]) for s in seeds
             if a_by_seed[s] is not None and b_by_seed[s] is not None
             and np.isfinite(a_by_seed[s]) and np.isfinite(b_by_seed[s])]
    if not pairs:
        return {"n": 0}
    a = np.array([p[0] for p in pairs], float)
    b = np.array([p[1] for p in pairs], float)
    d = b - a
    m, h, n = mean_ci(d)
    sign = 1 if higher_is_better else -1
    wins = int((sign * d > 1e-12).sum())
    losses = int((sign * d < -1e-12).sum())
    out = {"n": n, "a_mean": round(float(a.mean()), 4), "b_mean": round(float(b.mean()), 4),
           "diff_mean": round(m, 4), "diff_ci95": None if math.isnan(h) else round(h, 4),
           "b_wins": wins, "ties": n - wins - losses, "b_losses": losses}
    if n >= 2 and np.any(np.abs(d) > 1e-12):
        try:
            out["wilcoxon_p"] = round(float(st.wilcoxon(d, zero_method="zsplit").pvalue), 4)
        except ValueError:
            out["wilcoxon_p"] = None
        sd = d.std(ddof=1)
        if abs(m) > 1e-12 and sd > 0:
            out["seeds_for_80pct_power"] = int(math.ceil(((1.96 + 0.84) * sd / abs(m)) ** 2))
    else:
        out["wilcoxon_p"] = None
    if out.get("diff_ci95") is not None:
        lo, hi = m - h, m + h
        better = (lo > 0) if higher_is_better else (hi < 0)
        worse = (hi < 0) if higher_is_better else (lo > 0)
        out["verdict"] = "B better" if better else "B worse" if worse else "no clear difference"
    return out


def mann_whitney(a, b):
    a, b = _clean(a), _clean(b)
    if len(a) < 2 or len(b) < 2:
        return None
    return float(st.mannwhitneyu(a, b, alternative="two-sided").pvalue)
