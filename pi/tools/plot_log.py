"""Plot one or more run logs:  python tools/plot_log.py logs/<run>.csv [more.csv ...] [-o out.png]"""
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load(path):
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if r["state"] == "RUNNING"]
    cols = {k: [] for k in ("t", "theta", "r", "u", "s", "omega", "x3")}
    for r in rows:
        for k in cols:
            try:
                cols[k].append(float(r[k]))
            except ValueError:
                cols[k].append(float("nan"))
    t0 = cols["t"][0] if cols["t"] else 0
    cols["t"] = [t - t0 for t in cols["t"]]
    return cols


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for i, p in enumerate(a.logs):
        d = load(p)
        name = os.path.basename(p).replace(".csv", "")
        ax[0].plot(d["t"], d["theta"], label=f"theta {name}")
        if i == 0:
            ax[0].plot(d["t"], d["r"], "k--", lw=1, label="reference")
        ax[1].plot(d["t"], d["u"], label=name)
        ax[1].plot(d["t"], d["x3"], ":", lw=1, label=f"x3 est {name}")
        ax[2].plot(d["t"], d["s"], label=name)
    ax[0].set_ylabel("angle (deg)")
    ax[1].set_ylabel("u, x3 (-)")
    ax[2].set_ylabel("s (SMC)")
    ax[2].set_xlabel("time since start (s)")
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(fontsize=7, loc="best")
    fig.tight_layout()
    out = a.out or a.logs[0].replace(".csv", ".png")
    fig.savefig(out, dpi=110)
    print(out)


if __name__ == "__main__":
    main()
