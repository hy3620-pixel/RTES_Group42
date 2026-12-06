"""Record and plot SynapSense features for threshold tuning.

Setup:   pip install pyserial pandas matplotlib

Record:  python features.py log --port /dev/tty.usbmodem1101 --label walking --seconds 120
         (Windows port looks like COM5; find it with `pio device list`)
         Appends labelled rows to features.csv. Repeat for each activity:
         rest, typing, walking, running, brushing, clapping, shaking

Plot:    python features.py plot
         Saves features.png: one box plot per feature, grouped by activity.
"""
import argparse
import csv
import os
import time

COLS = ["seq", "a_rms", "a_freq", "a_per", "a_band", "a_p2p",
        "w_rms", "w_freq", "w_per", "w_band", "w_p2p", "quality", "cand", "score", "state", "proc_us", "failed"]


def log(port, label, seconds, out):
    import serial
    new = not os.path.exists(out)
    n = 0
    with serial.Serial(port, 115200, timeout=1) as ser, open(out, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["label"] + COLS)
        end = time.time() + seconds
        print(f"Recording '{label}' for {seconds} s...")
        while time.time() < end:
            line = ser.readline().decode(errors="ignore").strip()
            if not line or line.startswith("#") or line.startswith("seq"):
                if line.startswith("#"):
                    print(line)
                continue
            parts = line.split(",")
            if len(parts) != len(COLS):
                continue
            if int(parts[COLS.index("quality")]) & 0b10110:   # skip clipped, restarted, bad-range windows
                continue
            w.writerow([label] + parts)
            n += 1
            print(f"  {n:3d}  a_rms={parts[1]}  a_freq={parts[2]}  w_freq={parts[7]}  state={parts[COLS.index("state")]}")
    print(f"Saved {n} windows to {out}")


def plot(src, out):
    import pandas as pd
    import matplotlib.pyplot as plt
    df = pd.read_csv(src)
    feats = ["a_rms", "a_freq", "a_per", "a_band", "w_rms", "w_freq", "w_per", "w_band"]
    labels = list(df["label"].unique())
    fig, axes = plt.subplots(2, 4, figsize=(16, 7))
    for ax, feat in zip(axes.flat, feats):
        ax.boxplot([df[df.label == l][feat] for l in labels], tick_labels=labels)
        ax.set_title(feat)
        ax.tick_params(axis="x", rotation=45)
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print(f"Saved {out}")
    print(df.groupby("label")[feats].median().round(3).to_string())


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("log")
    a.add_argument("--port", required=True)
    a.add_argument("--label", required=True)
    a.add_argument("--seconds", type=int, default=120)
    a.add_argument("--out", default="features.csv")
    b = sub.add_parser("plot")
    b.add_argument("--src", default="features.csv")
    b.add_argument("--out", default="features.png")
    args = p.parse_args()
    if args.cmd == "log":
        log(args.port, args.label, args.seconds, args.out)
    else:
        plot(args.src, args.out)
