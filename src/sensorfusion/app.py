"""Live parallel visualization of all filters.

Layout: the top row shows each filter's current orientation as a 3D board; the
three lower panels plot roll, pitch and yaw over a rolling window with one line
per filter, so divergence between algorithms is immediately visible. The panel
titles show each filter's live per-update cost in microseconds.
"""

from __future__ import annotations

import numpy as np

from . import quaternion as quat
from .engine import FusionEngine
from .filters.base import AttitudeFilter
from .sources.base import Source

# A flat "board" outline in the body frame; rotated by R(q) each frame.
_BOX = np.array(
    [
        [-1.0, -0.7, -0.1], [1.0, -0.7, -0.1], [1.0, 0.7, -0.1], [-1.0, 0.7, -0.1],
        [-1.0, -0.7, 0.1], [1.0, -0.7, 0.1], [1.0, 0.7, 0.1], [-1.0, 0.7, 0.1],
    ]
)
_FACES = [
    [0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4],
    [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4],
]
_ANGLE_NAMES = ("roll", "pitch", "yaw")
_COLORS = ("#e6194B", "#3cb44b", "#4363d8", "#f58231", "#911eb4")


def _board_faces(q: np.ndarray) -> list[np.ndarray]:
    R = quat.to_rotation_matrix(q)
    pts = _BOX @ R.T  # rotate body box into world frame
    return [pts[f] for f in _FACES]


def run_live(
    source: Source,
    filters: dict[str, AttitudeFilter],
    *,
    window_s: float = 12.0,
    interval_ms: int = 33,
) -> None:
    """Open the live comparison window and stream until closed."""
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    names = list(filters.keys())
    colors = {n: _COLORS[i % len(_COLORS)] for i, n in enumerate(names)}

    engine = FusionEngine(source, filters)
    engine.start()

    fig = plt.figure(figsize=(4 * len(names), 8))
    fig.suptitle("IMU sensor fusion — three algorithms in parallel", fontsize=13)
    gs = GridSpec(4, len(names), figure=fig, height_ratios=[2.2, 1, 1, 1], hspace=0.45)

    # Top: one 3D board per filter.
    board_axes, board_polys = {}, {}
    for i, name in enumerate(names):
        ax = fig.add_subplot(gs[0, i], projection="3d")
        ax.set_xlim(-1.2, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_zlim(-1.2, 1.2)
        ax.set_box_aspect((1, 1, 1)); ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
        poly = Poly3DCollection(
            _board_faces(quat.IDENTITY), facecolor=colors[name],
            edgecolor="k", alpha=0.75, linewidths=0.5,
        )
        ax.add_collection3d(poly)
        board_axes[name], board_polys[name] = ax, poly

    # Bottom: roll/pitch/yaw time series, all filters overlaid.
    angle_axes, lines = [], {n: [] for n in names}
    for r in range(3):
        ax = fig.add_subplot(gs[r + 1, :])
        ax.set_ylabel(f"{_ANGLE_NAMES[r]} (deg)")
        ax.set_ylim(-185, 185); ax.grid(True, alpha=0.3)
        if r < 2:
            ax.set_xticklabels([])
        for name in names:
            (ln,) = ax.plot([], [], color=colors[name], lw=1.4, label=name)
            lines[name].append(ln)
        angle_axes.append(ax)
    angle_axes[-1].set_xlabel("time (s)")
    angle_axes[0].legend(loc="upper right", ncol=len(names), fontsize=8)

    def update(_frame):
        snap = engine.snapshot()
        artists = []
        t_now = engine.last_sample_t
        for name in names:
            data = snap[name]
            board_polys[name].set_verts(_board_faces(data["q"]))
            us = data["update_us"]
            board_axes[name].set_title(f"{name}\n{us:6.1f} µs/update", fontsize=10)
            artists.append(board_polys[name])
            t, e = data["t"], data["euler"]
            for r in range(3):
                if len(t):
                    lines[name][r].set_data(t, e[:, r])
                artists.append(lines[name][r])
        if t_now > 0:
            for ax in angle_axes:
                ax.set_xlim(max(0, t_now - window_s), max(window_s, t_now))
        return artists

    from matplotlib.animation import FuncAnimation

    anim = FuncAnimation(fig, update, interval=interval_ms, blit=False, cache_frame_data=False)
    fig._anim = anim  # keep a reference so it isn't garbage-collected
    try:
        plt.show()
    finally:
        engine.stop()
