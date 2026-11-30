"""
Plot the step response logged from BLDC_Hub_Motor_PID.ino and print basic metrics.

Usage:
    pip install pandas matplotlib
    python plot_step_response.py log.csv

The CSV is the Serial Monitor output: time_ms,setpoint_mps,actual_mps,pid_output
"""
import sys

import matplotlib.pyplot as plt
import pandas as pd


def step_metrics(df):
    """Rise time (10-90 %), overshoot and steady-state error for each non-zero step."""
    results = []
    changes = df.index[df["setpoint_mps"].diff().fillna(0) != 0]
    bounds = list(changes) + [df.index[-1] + 1]
    for start, end in zip(bounds[:-1], bounds[1:]):
        seg = df.loc[start:end - 1]
        sp_new = seg["setpoint_mps"].iloc[0]
        sp_old = df.loc[start - 1, "setpoint_mps"] if start > 0 else 0.0
        delta = sp_new - sp_old
        if sp_new == 0 or delta == 0:
            continue
        t = (seg["time_ms"] - seg["time_ms"].iloc[0]) / 1000.0
        y = (seg["actual_mps"] - sp_old) / delta  # normalised 0 -> 1
        try:
            t10 = t[y >= 0.1].iloc[0]
            t90 = t[y >= 0.9].iloc[0]
            rise = t90 - t10
        except IndexError:
            rise = float("nan")
        overshoot = max(0.0, (y.max() - 1.0) * 100)
        tail = seg["actual_mps"].iloc[int(len(seg) * 0.7):]
        ss_err = abs(sp_new - tail.mean())
        results.append((sp_old, sp_new, rise, overshoot, ss_err))
    return results


def main(path):
    df = pd.read_csv(path).dropna().reset_index(drop=True)
    t = df["time_ms"] / 1000.0

    for sp_old, sp_new, rise, os_, ss in step_metrics(df):
        print(f"Step {sp_old:+.1f} -> {sp_new:+.1f} m/s | rise {rise:.2f} s | "
              f"overshoot {os_:.1f} % | steady-state error {ss:.3f} m/s")

    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.plot(t, df["setpoint_mps"], label="Setpoint", linestyle="--", linewidth=2)
    ax.plot(t, df["actual_mps"], label="Measured speed", linewidth=2)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Wheel speed (m/s)")
    ax.set_title("BLDC hub motor - PID speed control step response")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig("step_response.png", dpi=200)
    print("Saved step_response.png")
    plt.show()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "log.csv")
