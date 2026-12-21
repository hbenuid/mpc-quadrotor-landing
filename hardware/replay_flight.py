"""Animated top-down replay of a flight log, as motion capture recorded it.

Draws the drone and the landing pad from above, the approach-cone cross-section
at the drone's current height while landing, and a gauge of the drone's height
above the pad, all coloured by flight mode. Writes a GIF, or numbered PNG
frames for compositing next to a video.

Usage:
    uv run replay-flight <log-dir> --start 4 --end 15 --out replay.gif
    uv run replay-flight <log-dir> --start 4 --end 15 --frames-dir frames/ --fps 10
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.colors import to_rgba  # noqa: E402

from mpc_landing.guidance import (  # noqa: E402
    APPROACH_CONE_BASE_RADIUS_M,
    APPROACH_CONE_HALF_ANGLE_DEG,
)
from plot_flight import _MODE_STYLE, load_csv, load_jsonl, resolve_log_dir  # noqa: E402

_MODE_LABEL = {"M": "manual", "T": "tracking", "L*": "landing: hold", "L": "landing: descend"}
_PAD_COLOR = "C4"
_GAUGE_MAX_M = 1.0
_GAP_S = 0.2  # no samples for longer than this: the control loop was not running


def _mode_color(mode: str) -> str:
    return _MODE_STYLE.get(mode, ("k", ""))[0]


def _segments(h: np.ndarray, v: np.ndarray, lo: int, j: int) -> np.ndarray:
    """Line segments joining consecutive samples lo..j, shape (j - lo, 2, 2)."""
    pts = np.column_stack([h[lo : j + 1], v[lo : j + 1]])
    if len(pts) < 2:
        return np.empty((0, 2, 2))
    return np.stack([pts[:-1], pts[1:]], axis=1)


def render(
    log_dir: Path,
    start: float,
    end: float,
    fps: float,
    size_px: tuple[int, int],
    out_gif: Path | None,
    frames_dir: Path | None,
) -> int:
    data = load_csv(log_dir)
    touchdowns = [e["t"] for e in load_jsonl(log_dir / "events.jsonl") if e["kind"] == "touchdown"]
    t = data["t"]
    px, pz = data["px"], data["pz"]
    pad_x, pad_z = data["pad_x"], data["pad_z"]
    height = data["py"] - data["pad_y"]
    mode = data["mode"]

    in_window = (t >= start) & (t <= end)
    touchdowns = [td for td in touchdowns if start <= td <= end]
    # Between a touchdown and the next take-off nothing is logged; don't draw across it.
    joins = np.append(np.diff(t) <= _GAP_S, False)  # joins[i]: sample i connects to i + 1
    if not in_window.any():
        sys.exit(f"error: no samples between t={start} and t={end} s")
    # The log stops at touchdown; frames past its end hold the last sample.
    end = min(end, t[-1] + 2.0)
    frame_times = np.arange(max(start, t[0]), end, 1.0 / fps)

    # Square top-down view (z lateral → right, x forward → up) around the window.
    xs = np.concatenate([px[in_window], pad_x[in_window]])
    zs = np.concatenate([pz[in_window], pad_z[in_window]])
    cx, cz = np.nanmean([np.nanmin(xs), np.nanmax(xs)]), np.nanmean([np.nanmin(zs), np.nanmax(zs)])
    half = 0.5 * max(np.nanmax(xs) - np.nanmin(xs), np.nanmax(zs) - np.nanmin(zs)) + 0.35

    w, h = size_px
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    ax = fig.add_axes((0.15, 0.10, 0.64, 0.78))
    gauge = fig.add_axes((0.86, 0.10, 0.05, 0.78))
    ax.set_xlim(cz - half, cz + half)
    ax.set_ylim(cx - half, cx + half)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.tick_params(labelsize=7)
    ax.set_xlabel("z (m)", fontsize=8, labelpad=1)
    ax.set_ylabel("x (m)", fontsize=8, labelpad=1)
    title = ax.set_title("", fontsize=9, loc="left")

    pad_trail = LineCollection([], linewidths=2.5, colors=[to_rgba(_PAD_COLOR, 0.35)])
    ax.add_collection(pad_trail)
    drone_trail = LineCollection([], linewidths=1.8)
    ax.add_collection(drone_trail)
    cone = plt.Circle((0, 0), 0.0, fill=False, linestyle="--", linewidth=1.2)
    ax.add_patch(cone)
    pad_dot, = ax.plot([], [], "o", color=_PAD_COLOR, markersize=9, alpha=0.8)
    drone_dot, = ax.plot([], [], "X", color="k", markersize=8)
    stars, = ax.plot([], [], "*", color="k", markersize=13, linestyle="none")

    gauge.set_xlim(0, 1)
    gauge.set_ylim(0, _GAUGE_MAX_M)
    gauge.set_xticks([])
    gauge.tick_params(labelsize=7)
    gauge.set_title("height\nabove\npad (m)", fontsize=7)
    bar = gauge.bar([0.5], [0.0], width=1.0)[0]

    def draw(ft: float):
        j = min(int(np.searchsorted(t, ft, side="right")) - 1, len(t) - 1)
        lo = int(np.searchsorted(t, start, side="left"))
        m = mode[j]
        color = _mode_color(m)

        keep = joins[lo:j]
        pad_trail.set_segments(_segments(pad_z, pad_x, lo, j)[keep])
        drone_trail.set_segments(_segments(pz, px, lo, j)[keep])
        drone_trail.set_color([to_rgba(_mode_color(mm)) for mm in mode[lo + 1 : j + 1][keep]])

        drone_dot.set_data([pz[j]], [px[j]])
        drone_dot.set_color(color)
        pad_dot.set_data([pad_z[j]], [pad_x[j]])

        hj = float(height[j]) if np.isfinite(height[j]) else 0.0
        if m in ("L", "L*") and np.isfinite(pad_x[j]):
            cone.set_center((pad_z[j], pad_x[j]))
            cone.set_radius(
                APPROACH_CONE_BASE_RADIUS_M
                + max(hj, 0.0) * np.tan(np.radians(APPROACH_CONE_HALF_ANGLE_DEG))
            )
            cone.set_edgecolor(color)
            cone.set_visible(True)
        else:
            cone.set_visible(False)

        landed = [int(np.searchsorted(t, td, side="right")) - 1 for td in touchdowns if td <= ft]
        stars.set_data(pz[landed], px[landed])
        motors_off = bool(landed) and ft - t[j] > _GAP_S

        bar.set_height(float(np.clip(hj, 0.0, _GAUGE_MAX_M)))
        bar.set_color(color)
        label = "on the pad, motors off" if motors_off else _MODE_LABEL.get(m, m)
        title.set_text(f"t = {ft:4.1f} s   {label}")
        title.set_color("k" if motors_off else color if m != "M" else "0.3")
        if motors_off:
            cone.set_visible(False)
            bar.set_height(0.0)
        return pad_trail, drone_trail, cone, pad_dot, drone_dot, stars, bar, title

    if frames_dir is not None:
        frames_dir.mkdir(parents=True, exist_ok=True)
        for i, ft in enumerate(frame_times):
            draw(ft)
            fig.savefig(frames_dir / f"{i:04d}.png", dpi=100)
    if out_gif is not None:
        anim = FuncAnimation(fig, draw, frames=frame_times, blit=False)
        anim.save(out_gif, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return len(frame_times)


def main() -> None:
    ap = argparse.ArgumentParser(description="Animated top-down replay of a flight log.")
    ap.add_argument("log_dir", nargs="?", help="a teleop_* directory (default: most recent)")
    ap.add_argument("--start", type=float, default=0.0, help="window start, log seconds")
    ap.add_argument("--end", type=float, default=float("inf"), help="window end, log seconds")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--size", default="400x360", help="frame size in pixels, WxH")
    ap.add_argument("--out", help="write an animated GIF here")
    ap.add_argument("--frames-dir", help="write numbered PNG frames here")
    args = ap.parse_args()
    if not args.out and not args.frames_dir:
        ap.error("give --out and/or --frames-dir")

    w, h = (int(v) for v in args.size.lower().split("x"))
    n = render(
        resolve_log_dir(args.log_dir),
        args.start,
        args.end,
        args.fps,
        (w, h),
        Path(args.out) if args.out else None,
        Path(args.frames_dir) if args.frames_dir else None,
    )
    print(f"Rendered {n} frames")


if __name__ == "__main__":
    main()
