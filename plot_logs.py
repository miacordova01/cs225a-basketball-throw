#!/usr/bin/env python3
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def latest_log(log_dir: Path, pattern: str) -> Path:
    matches = sorted(log_dir.glob(pattern))
    if not matches:
        raise FileNotFoundError(f"no files matching {pattern} in {log_dir}")
    return matches[-1]


def plot_controller(df: pd.DataFrame) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)

    axes[0].plot(df["t"], df["state"], label="state")
    axes[0].plot(df["t"], df["q_err_norm"], label="q error norm")
    axes[0].plot(df["t"], df["dq_norm"], label="dq norm")
    axes[0].set_ylabel("state / norm")
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(df["t"], df["ee_speed"], label="ee speed")
    axes[1].plot(df["t"], df["launch_angle_deg"], label="launch angle")
    axes[1].set_ylabel("speed / angle")
    axes[1].legend()
    axes[1].grid(True)

    torque_cols = [c for c in df.columns if c.startswith("tau_")]
    for col in torque_cols:
        axes[2].plot(df["t"], df[col], label=col)
    axes[2].set_ylabel("torque")
    axes[2].set_xlabel("time [s]")
    axes[2].legend(ncol=4, fontsize=8)
    axes[2].grid(True)

    fig.suptitle("Controller Debug")
    fig.tight_layout()


def plot_simviz(df: pd.DataFrame) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)

    axes[0].plot(df["t"], df["ball_gripped"], label="ball gripped")
    axes[0].plot(df["t"], df["ball_release_cmd"], label="release cmd")
    axes[0].plot(df["t"], df["controller_state"], label="controller state")
    axes[0].set_ylabel("flags / state")
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(df["t"], df["ee_x"], label="ee x")
    axes[1].plot(df["t"], df["ee_z"], label="ee z")
    axes[1].plot(df["t"], df["ball_x"], label="ball x")
    axes[1].plot(df["t"], df["ball_z"], label="ball z")
    axes[1].set_ylabel("position [m]")
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(df["t"], df["ee_vx"], label="ee vx")
    axes[2].plot(df["t"], df["ee_vz"], label="ee vz")
    axes[2].plot(df["t"], df["ball_vx"], label="ball vx")
    axes[2].plot(df["t"], df["ball_vz"], label="ball vz")
    axes[2].set_ylabel("velocity [m/s]")
    axes[2].set_xlabel("time [s]")
    axes[2].legend()
    axes[2].grid(True)

    fig.suptitle("Simulation Debug")
    fig.tight_layout()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log-dir", default=Path(__file__).resolve().parent / "logs", type=Path)
    parser.add_argument("--controller-log", type=Path)
    parser.add_argument("--simviz-log", type=Path)
    args = parser.parse_args()

    controller_log = args.controller_log or latest_log(args.log_dir, "controller_log_*.csv")
    simviz_log = args.simviz_log or latest_log(args.log_dir, "simviz_log_*.csv")

    controller_df = pd.read_csv(controller_log)
    simviz_df = pd.read_csv(simviz_log)

    simviz_df["controller_state"] = pd.to_numeric(simviz_df["controller_state"], errors="coerce").fillna(-1)

    print(f"controller log: {controller_log}")
    print(f"simviz log: {simviz_log}")

    plot_controller(controller_df)
    plot_simviz(simviz_df)
    plt.show()


if __name__ == "__main__":
    main()
