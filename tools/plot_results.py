"""Plot SynapSense detector results for the report.

Inputs (made by test_host/export_timeline):
    ./export_timeline > timeline.csv
    ./export_timeline scenarios > scenarios.csv
Run:
    python plot_results.py timeline.csv scenarios.csv
Outputs: fig_timeline.png, fig_scenarios.png
"""
import csv
import sys

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# Palette (validated reference palette, light mode)
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE, GRAY = "#257de0", "#f47230", "#9c9c9c"
ALERT = "#ec4647"           # status: critical (always paired with a text label)
BAND = "#257de0"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9.5, "text.color": INK,
    "axes.edgecolor": GRID, "axes.labelcolor": INK2, "axes.titlecolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlelocation": "left",
})

# Thresholds (must match DetectorConfig in lib/DSP/detector.h)
MIN_ACC_RMS, MIN_FREQ, MAX_FREQ, MIN_PER, ONSET = 0.25, 2.0, 7.5, 0.60, 3


def load_timeline(path):
    rows, segs = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("#seg"):
                _, name, a, b = line.strip().split(",")
                segs.append((name, float(a), float(b)))
    with open(path) as f:
        for r in csv.DictReader(l for l in f if not l.startswith("#")):
            rows.append(r)
    return rows, segs


def timeline(path, out="fig_timeline.png"):
    rows, segs = load_timeline(path)
    t = [float(r["t"]) for r in rows]
    col = lambda k: [float(r[k]) for r in rows]

    fig, ax = plt.subplots(4, 1, figsize=(11, 8.2), sharex=True,
                           gridspec_kw={"height_ratios": [1, 1, 1, 1.1], "hspace": 0.38})
    fig.suptitle("Seizure detection on a simulated sequence of daily activities",
                 x=0.06, y=0.985, ha="left", fontsize=13, fontweight="bold")
    fig.text(0.06, 0.945, "Real detector code (lib/DSP) on synthetic 52 Hz IMU data. "
             "Only the convulsion raises an alert.", fontsize=9.5, color=INK2)

    # Activity bands, labelled once on the top panel (panel D keeps red for the SEIZURE state only)
    for k, a in enumerate(ax):
        for name, s, e in segs:
            if name != "rest":
                pink = name == "convulsion" and k < 3
                a.axvspan(s, e, color="#fdeceb" if pink else "#f3f3f3", zorder=0, lw=0)
    for name, s, e in segs:
        if name != "rest":
            ax[0].text((s + e) / 2, 1.02, name.capitalize(), transform=ax[0].get_xaxis_transform(),
                       ha="center", va="bottom", fontsize=9, color=INK if name == "convulsion" else INK2,
                       fontweight="bold" if name == "convulsion" else "normal")

    # (a) energy
    ax[0].plot(t, col("a_rms"), color=BLUE, lw=2)
    ax[0].axhline(MIN_ACC_RMS, color=INK2, lw=1, ls="--")
    ax[0].text(t[-1], MIN_ACC_RMS, " threshold 0.25 g", va="bottom", ha="right", fontsize=8.5, color=INK2)
    ax[0].set_ylabel("Accel energy\n(RMS, g)")
    ax[0].set_title("A. Movement energy", pad=18)

    # (b) frequency: accel vs gyro
    ax[1].axhspan(MIN_FREQ, MAX_FREQ, color=BAND, alpha=0.08, lw=0)
    # Frequency is meaningless when the wrist is still: hide it there
    still = [float(r["a_rms"]) < 0.02 for r in rows]
    mask = lambda v: [float("nan") if s else x for x, s in zip(v, still)]
    ax[1].plot(t, mask(col("a_freq")), color=BLUE, lw=4.5, label="Accelerometer")
    ax[1].plot(t, mask(col("w_freq")), color=ORANGE, lw=2, label="Gyroscope")
    ax[1].text(t[0] + 1, MAX_FREQ - 0.3, "seizure band 2-7.5 Hz", va="top", fontsize=8.5, color=INK2)
    ax[1].set_ylim(0, 10)
    ax[1].set_ylabel("Dominant\nfrequency (Hz)")
    ax[1].set_title("B. Rhythm frequency (both sensors must be in band; hidden while still)")
    ax[1].legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), frameon=False, ncol=2, fontsize=8.5)

    # (c) periodicity
    ax[2].plot(t, col("a_per"), color=BLUE, lw=2)
    ax[2].axhline(MIN_PER, color=INK2, lw=1, ls="--")
    ax[2].text(t[-1], MIN_PER, " threshold 0.6", va="bottom", ha="right", fontsize=8.5, color=INK2)
    ax[2].set_ylim(0, 1.05)
    ax[2].set_ylabel("Periodicity\n(0-1)")
    ax[2].set_title("C. How rhythmic the motion is")

    # (d) detector score + state
    score = col("score")
    ax[3].step(t, score, where="post", color=INK, lw=2)
    ax[3].axhline(ONSET, color=ALERT, lw=1.2, ls="--")
    ax[3].text(t[0] + 1, ONSET + 0.25, "alert threshold (score 3 ~ 5 s of shaking)", fontsize=8.5, color=INK2)
    sz = [r["state"] == "SEIZURE" for r in rows]
    ax[3].fill_between(t, 0, 6, where=sz, step="post", color=ALERT, alpha=0.12, lw=0)
    onset = next((float(r["t"]) for r in rows if r["onset"] == "1"), None)
    shake = next((s for n, s, e in segs if n == "convulsion"), None)
    if onset is not None:
        ax[3].annotate(f"SEIZURE DETECTED\n{onset - shake:.0f} s after shaking began",
                       xy=(onset, ONSET), xytext=(onset - 52, 4.2), fontsize=9, color=INK, fontweight="bold",
                       arrowprops=dict(arrowstyle="-", color=INK2, lw=1))
    ax[3].set_ylim(0, 6)
    ax[3].set_ylabel("Detector\nscore")
    ax[3].set_xlabel("Time (s)")
    ax[3].set_title("D. Detector decision (shaded = SEIZURE state, LED red)")

    for a in ax:
        a.set_xlim(t[0], t[-1])
    fig.savefig(out, dpi=200, bbox_inches="tight", facecolor="white")
    print("saved", out)


def scenarios(path, out="fig_scenarios.png"):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    names = [r["scenario"] for r in rows][::-1]
    peaks = [int(r["peak_score"]) for r in rows][::-1]
    alerts = [int(r["alerts"]) for r in rows][::-1]
    lat = [float(r["latency_s"]) for r in rows][::-1]
    seizure = [n.startswith(("Convulsion", "Violent")) for n in names]

    fig, ax = plt.subplots(figsize=(9, 5.2))
    colors = [BLUE if s else GRAY for s in seizure]
    ax.barh(names, [max(p, 0.08) for p in peaks], color=colors, height=0.6, zorder=2)
    ax.axvline(ONSET, color=ALERT, lw=1.2, ls="--", zorder=3)
    ax.text(ONSET, len(names) - 0.35, " alert threshold", color=INK2, fontsize=8.5, va="bottom")
    for i, (p, a, l, s) in enumerate(zip(peaks, alerts, lat, seizure)):
        if s:
            label = f"{p}   alert after {l:.0f} s" if a else f"{p}   MISSED"
        else:
            label = f"{p}   no alert" if a == 0 else f"{p}   FALSE ALARM"
        ax.text(max(p, 0.08) + 0.15, i, label, va="center", fontsize=9, color=INK)
    ax.set_xlim(0, 8)
    ax.set_xlabel("Highest detector score reached")
    ax.grid(axis="y", visible=False)
    ax.set_title("Seizure scenarios alert; everyday activities stay below the threshold",
                 fontsize=12, pad=12)
    ax.legend(handles=[Line2D([], [], color=BLUE, lw=8, label="Simulated convulsion (should alert)"),
                       Line2D([], [], color=GRAY, lw=8, label="Everyday activity / brief jolt (should not)")],
              loc="lower right", frameon=False, fontsize=8.5)
    fig.text(0.01, -0.02, "Simulated IMU data through the real detector code. "
             "A 1 s jolt rises but stays below 3; normal activities never leave 0.", fontsize=8.5, color=INK2)
    fig.savefig(out, dpi=200, bbox_inches="tight", facecolor="white")
    print("saved", out)


if __name__ == "__main__":
    tl = sys.argv[1] if len(sys.argv) > 1 else "timeline.csv"
    sc = sys.argv[2] if len(sys.argv) > 2 else "scenarios.csv"
    timeline(tl)
    scenarios(sc)
