"""Draw a completed comparison. Import Matplotlib only on demand."""

import numpy as np

from ..control.closed_loop import BEND_START_M


def plot(path, traces, args):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.lines import Line2D

    zh = any(f.name == "Microsoft YaHei" for f in font_manager.fontManager.ttflist)

    def tr(cn, en):
        return cn if zh else en

    if zh:
        plt.rcParams.update(
            {"font.family": "Microsoft YaHei", "axes.unicode_minus": False}
        )
    ink, muted = "#142E40", "#4B6374"
    colors = ["#007E78", "#D3542B", "#5158BD", "#B58C17"]
    fig = plt.figure(figsize=(13, 9), facecolor="white")
    fig.canvas.manager.set_window_title("VDT | Steering comparison")
    grid = fig.add_gridspec(
        3,
        len(traces),
        left=0.08,
        right=0.969,
        top=0.817,
        bottom=0.084,
        hspace=0.57,
        wspace=0.20,
        height_ratios=[1, 1, 0.94],
    )
    fig.text(
        0.08,
        0.942,
        tr("变道跟踪与转向响应", "Lane tracking and steering response"),
        fontsize=20,
        color=ink,
        weight="bold",
    )
    mode = (
        tr("受限转向", "Limited steering")
        if args.mode == "limited"
        else tr("理想转向", "Ideal steering")
    )
    fig.text(
        0.08,
        0.902,
        f"{mode}    /    {args.speed:g} m/s    /    {args.length:g} m × 3.5 m    /    Stanley k = {args.gain:g} /s",
        color=muted,
        fontsize=11,
    )
    labels = [tr("参考路径", "Reference"), *traces]
    handles = [Line2D([], [], color=ink, ls="--", lw=1.6)] + [
        Line2D([], [], color=colors[i % len(colors)], lw=2.4)
        for i in range(len(traces))
    ]
    fig.legend(
        handles,
        labels,
        loc="upper right",
        bbox_to_anchor=(0.975, 0.979),
        ncol=2,
        frameon=False,
        labelcolor=ink,
        fontsize=10,
    )
    track = fig.add_subplot(grid[0, :])
    error = fig.add_subplot(grid[1, :])
    track.plot(*path.points.T, "--", lw=1.7, color=ink, zorder=5)
    track.set_title(tr("后轴轨迹", "Rear axle path"), loc="left", pad=9)
    error.set_title(
        tr("横向误差 · 左偏为正", "Cross-track error · positive left"),
        loc="left",
        pad=9,
    )
    track.set_ylabel(tr("横向位置 (m)", "Lateral (m)"))
    error.set_ylabel(tr("误差 (cm)", "Error (cm)"))
    track.set_xlabel(tr("纵向位置 (m)", "Longitudinal (m)"))
    error.set_xlabel(tr("时间 (s)", "Time (s)"))
    track.set_xlim(0, BEND_START_M + args.length + 17)
    track.axvspan(BEND_START_M, BEND_START_M + args.length, color="#EFF4F8")
    error.axhspan(-5, 5, color="#E6F4EE")
    error.axhline(0, color=muted, lw=0.8)
    axes = []
    for i, (name, points) in enumerate(traces.items()):
        color = colors[i % len(colors)]
        t, x, y, e, req, act = np.array(
            [
                (
                    p.sample.time_s,
                    p.sample.rear_x_m,
                    p.rear_y_m,
                    100 * p.sample.lateral_error_m,
                    p.command_rad,
                    p.sample.front_steer_rad,
                )
                for p in points
            ]
        ).T
        track.plot(x, y, color=color, lw=2.1)
        error.plot(t, e, color=color, lw=1.9)
        error.set_xlim(0, t[-1])
        ax = fig.add_subplot(grid[2, i], sharey=axes[0] if axes else None)
        axes.append(ax)
        ax.set_title(name, loc="left", color=color, pad=9)
        ax.plot(t, np.degrees(req), color=ink, lw=1.2, ls="--")
        ax.plot(t, np.degrees(act), color=color, lw=1.8)
        ax.set_xlabel(tr("时间 (s)", "Time (s)"))
        ax.set_xlim(0, t[-1])
        if not i:
            ax.set_ylabel(tr("前轮转角 (°)", "Steer (°)"))
        else:
            ax.tick_params(labelleft=False)
    fig.text(
        0.08,
        0.010,
        tr(
            "底图虚线为请求转角，实线为实际转角。误差图绿色区域为 ±5 cm。",
            "Bottom panels show requested (dashed) and applied (solid) angles. Green band: ±5 cm.",
        ),
        color=muted,
        fontsize=10,
    )
    for ax in [track, error, *axes]:
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#DCE6EC", lw=0.8)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6, labelsize=9, colors=muted)
        ax.xaxis.label.set_color(muted)
        ax.yaxis.label.set_color(muted)
    if args.save:
        fig.savefig(args.save, dpi=150)
        plt.close(fig)
    else:
        plt.show()
