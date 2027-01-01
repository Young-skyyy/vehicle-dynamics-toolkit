import math
from pathlib import Path


def plot(rows: list[dict], output: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    time = [r["t"] for r in rows]
    axes[0, 0].plot(time, [r["vx"] * 3.6 for r in rows], label="Physical speed")
    axes[0, 0].plot(
        time,
        [r["can_speed_kmh"] if r["can_speed_kmh"] != "" else math.nan for r in rows],
        "--",
        label="CAN decoded",
    )
    axes[0, 0].set(ylabel="Speed (km/h)", xlabel="Time (s)")
    axes[0, 0].legend()
    axes[0, 1].plot(time, [r["throttle"] for r in rows], label="Throttle")
    axes[0, 1].plot(time, [r["brake"] for r in rows], label="Brake")
    axes[0, 1].set(ylabel="Normalized command", xlabel="Time (s)")
    axes[0, 1].legend()
    axes[1, 0].plot([r["position_x"] for r in rows], [r["position_y"] for r in rows])
    axes[1, 0].set(xlabel="World x (m)", ylabel="World y (m)")
    axes[1, 0].set_aspect("equal", adjustable="datalim")
    axes[1, 1].plot(time, [r["yaw_rate"] for r in rows])
    axes[1, 1].set(xlabel="Time (s)", ylabel="Yaw rate (rad/s)")
    for ax in (axes[0, 0], axes[0, 1], axes[1, 1]):
        for point in (8, 12, 15):
            ax.axvline(point, color="grey", linewidth=0.6, alpha=0.5)
    for ax in axes.flat:
        ax.grid(alpha=0.2)
    fig.suptitle(
        "Reference vehicle: launch / turn / coast / brake\n"
        "CAN gap at 9 s | Diagnostic fault at 10 s | DTC cleared at 14 s\n"
        "Simulation evidence; not measured vehicle data",
        fontsize=12,
    )
    fig.savefig(output, dpi=150)
    plt.close(fig)
