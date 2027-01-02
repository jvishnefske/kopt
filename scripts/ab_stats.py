"""The A/B statistics shared by ab_test.py and ab_kicad.py: a two-sided Mann-Whitney U test per metric."""


def compare(base, cand, metric):
    from scipy.stats import mannwhitneyu
    xa = [r[metric] for r in base if r.get(metric) is not None]
    xb = [r[metric] for r in cand if r.get(metric) is not None]
    out = {"metric": metric, "n_base": len(xa), "n_cand": len(xb),
           "median_base": median(xa), "median_cand": median(xb)}
    if not xa or not xb or (min(xa + xb) == max(xa + xb)):
        out.update(p=1.0, r=0.0)
        return out
    res = mannwhitneyu(xb, xa, alternative="two-sided")
    out.update(p=float(res.pvalue), r=2.0 * float(res.statistic) / (len(xb) * len(xa)) - 1.0)
    return out


def median(xs):
    if not xs:
        return None
    s = sorted(xs)
    m = len(s) // 2
    return s[m] if len(s) % 2 else 0.5 * (s[m - 1] + s[m])
