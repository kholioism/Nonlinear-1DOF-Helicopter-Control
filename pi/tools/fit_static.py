"""Static thrust calibration from MANUAL-mode logs.

Procedure: select 'manual', Start, raise u in small steps (e.g. 0.02) and let the arm settle
~3 s at each step. Steady state of the model:  L Fmax u^2 = Mg sin(theta)
  (theta = 0 arm hanging down, 90 deg horizontal)  ->  sin(theta) = c u^2,  c = L Fmax / Mg
The fit also returns an offset so you can see whether u = 0 really means zero thrust
(if not, adjust esc.us_min).   Usage: python tools/fit_static.py logs/<run>.csv
"""
import csv
import math
import sys


def steady_points(path, min_len_s=1.5, w_tol=0.8):
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "RUNNING"]
    pts, seg = [], []
    for r in rows:
        t, u, th, w = float(r["t"]), float(r["u"]), float(r["theta"]), float(r["omega"])
        if seg and (abs(u - seg[0][1]) > 1e-4 or abs(w) > w_tol):
            if seg[-1][0] - seg[0][0] >= min_len_s:
                tail = seg[len(seg) // 2:]
                pts.append((seg[0][1], sum(p[2] for p in tail) / len(tail)))
            seg = []
        if abs(w) <= w_tol:
            seg.append((t, u, th))
    return pts


def main():
    pts = [p for f in sys.argv[1:] for p in steady_points(f)]
    if len(pts) < 3:
        raise SystemExit(f"need >= 3 steady points, found {len(pts)}")
    xs = [u * u for u, _ in pts]
    ys = [math.sin(math.radians(th)) for _, th in pts]
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    c = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    off = my - c * mx
    print(f"{n} steady points (u, theta_deg):")
    for u, th in pts:
        print(f"  u={u:.3f}  theta={th:7.2f}")
    print(f"\nsin(theta) = {c:.4f} u^2 + {off:+.4f}")
    print(f"c = L*Fmax/Mg = {c:.4f}   ->  with L, Mg from the model: Fmax = c*Mg/L")
    print("offset far from 0 -> esc.us_min is wrong (motor makes thrust at u=0 or dead zone)")


if __name__ == "__main__":
    main()
