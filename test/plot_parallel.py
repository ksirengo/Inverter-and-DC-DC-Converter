"""
Plot the three-board firmware simulation (test/out/parallel/parallel_<mode>.csv,
written by `python test/run_tests.py --csv` or `make -C test csv`).

    python test/plot_parallel.py      -> test/out/parallel/parallel.png
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

D = Path(__file__).resolve().parent / "out" / "parallel"
MODES = [("conventional", "Conventional droop"), ("sdroop", "s-droop (fixed k)"),
         ("sdroop_online", "s-droop (online k)")]
COL = ["#1f77b4", "#d62728", "#2ca02c"]


def main():
    fig, ax = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
    for c, (name, label) in enumerate(MODES):
        d = np.genfromtxt(D / f"parallel_{name}.csv", delimiter=",", names=True)
        t = d["t"]
        for u in range(3):
            on = d[f"state{u+1}"] == 1
            ax[0, c].plot(t[on], d[f"P{u+1}"][on], color=COL[u], label=f"board {u+1}")
            ax[1, c].plot(t[on], d[f"Q{u+1}"][on], color=COL[u])
            ax[2, c].plot(t[on], d[f"f{u+1}"][on], color=COL[u])
            ax[3, c].plot(t[on], 1e3 * d[f"k{u+1}"][on], color=COL[u])
        ax[0, c].set_title(label)
        ax[3, c].set_xlabel("Time [s]")
        for a in ax[:, c]:
            a.grid(alpha=0.3)
            for ts, txt in ((0.8, "B2 on"), (1.0, "B3 on"), (2.0, ""), (3.0, "")):
                a.axvline(ts, color="0.6", ls=":", lw=0.8)
    ax[0, 0].set_ylabel("P (on-board estimate) [W]")
    ax[1, 0].set_ylabel("Q [var]")
    ax[2, 0].set_ylabel("f command [Hz]")
    ax[3, 0].set_ylabel("k [Hz/kW]")
    ax[0, 0].legend(loc="upper left")
    for row in range(4):
        lo = min(a.get_ylim()[0] for a in ax[row])
        hi = max(a.get_ylim()[1] for a in ax[row])
        for a in ax[row]:
            a.set_ylim(lo, hi)
    fig.suptitle("Firmware (app_inverter.c) on three simulated F280049C + DRV8323RS boards: "
                 "B1 black start 0 s, B2/B3 synchronized start 0.8/1.0 s, load steps 2 s and 3 s")
    fig.tight_layout()
    fig.savefig(D / "parallel.png", dpi=150)
    print(f"wrote {D / 'parallel.png'}")


if __name__ == "__main__":
    main()
