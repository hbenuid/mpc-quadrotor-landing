"""Landing statistics across a set of flight logs.

Splits every ``teleop_*`` log under a directory into takeoff→landing cycles
and reports, for each cycle that entered autonomous landing (mode ``L`` or
``L*``):

- whether it ended in a touchdown (motors auto-cut on the pad),
- the landing pad's horizontal speed,
- the horizontal offset between the drone and the pad centre at touchdown,
- the time from the landing command to touchdown.

It closes with a summary per pad condition (static vs. moving) and the MPC
solve-time distribution over every logged control tick.

Usage:
    uv run landing-stats                            # every flight under logs/
    uv run landing-stats data/flights/2026-04-30_transition-2s    # bundled flights, current code
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from plot_flight import LOGS_DIR, load_csv, load_jsonl

LANDING_MODES = {"L", "L*"}
MOVING_PAD_SPEED = 0.1  # m/s: median pad speed above this counts as "moving"


@dataclass
class Cycle:
    flight: str
    index: int
    pad_speed: float  # median horizontal pad speed while landing (m/s)
    touchdown: bool
    offset_cm: float | None  # horizontal drone-to-pad offset at touchdown
    pad_speed_at_touchdown: float | None
    time_to_touchdown_s: float | None  # landing command → touchdown

    @property
    def condition(self) -> str:
        return "moving" if self.pad_speed > MOVING_PAD_SPEED else "static"


def _horizontal(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.hypot(a, b)


def cycles_for_flight(log_dir: Path) -> list[Cycle]:
    data = load_csv(log_dir)
    events = load_jsonl(log_dir / "events.jsonl")
    t = data["t"]
    mode = data["mode"]

    starts = [ev["t"] for ev in events if ev["kind"] == "takeoff_start"] or [t[0]]
    bounds = list(zip(starts, starts[1:] + [math.inf]))

    out: list[Cycle] = []
    for i, (t_lo, t_hi) in enumerate(bounds):
        in_cycle = (t >= t_lo) & (t < t_hi)
        landing = in_cycle & np.isin(mode, list(LANDING_MODES))
        if not landing.any():
            continue

        pad_speed = _horizontal(data["pad_vx"], data["pad_vz"])
        median_speed = float(np.nanmedian(pad_speed[landing]))

        cmd = next(
            (
                ev["t"]
                for ev in events
                if ev["kind"] == "mode_change"
                and ev.get("to_mode") in LANDING_MODES
                and ev.get("from_mode") not in LANDING_MODES
                and t_lo <= ev["t"] < t_hi
            ),
            None,
        )
        td = next(
            (
                ev["t"]
                for ev in events
                if ev["kind"] == "touchdown" and t_lo <= ev["t"] < t_hi
            ),
            None,
        )

        offset_cm = speed_td = ttd = None
        if td is not None:
            # The touchdown tick itself is not logged: use the last row before it.
            before = np.nonzero(in_cycle & (t <= td))[0]
            if before.size:
                j = before[-1]
                offset_cm = 100.0 * float(
                    _horizontal(
                        data["px"][j] - data["pad_x"][j],
                        data["pz"][j] - data["pad_z"][j],
                    )
                )
                speed_td = float(pad_speed[j])
            if cmd is not None:
                ttd = td - cmd

        out.append(
            Cycle(
                flight=log_dir.name,
                index=i + 1,
                pad_speed=median_speed,
                touchdown=td is not None,
                offset_cm=offset_cm,
                pad_speed_at_touchdown=speed_td,
                time_to_touchdown_s=ttd,
            )
        )
    return out


def _fmt(v: float | None, spec: str) -> str:
    return "—" if v is None or (isinstance(v, float) and math.isnan(v)) else format(v, spec)


def main() -> None:
    ap = argparse.ArgumentParser(description="Landing statistics across flight logs.")
    ap.add_argument(
        "root",
        nargs="?",
        default=str(LOGS_DIR),
        help="directory holding teleop_* log directories (default: logs/)",
    )
    args = ap.parse_args()

    root = Path(args.root).expanduser().resolve()
    flights = sorted(root.glob("teleop_*"))
    if not flights:
        sys.exit(f"error: no teleop_* directories under {root}")

    cycles: list[Cycle] = []
    solve_ms: list[np.ndarray] = []
    statuses: list[np.ndarray] = []
    for log_dir in flights:
        cycles.extend(cycles_for_flight(log_dir))
        data = load_csv(log_dir)
        solve_ms.append(data["solve_time_ms"])
        statuses.append(data["mpc_status"])

    print(f"{len(flights)} flight logs under {root}\n")
    header = f"{'flight':<24} {'cycle':>5} {'pad':>7} {'pad v':>7} {'landed':>7} {'offset':>8} {'cmd→td':>7}"
    print(header)
    print("-" * len(header))
    for c in cycles:
        print(
            f"{c.flight:<24} {c.index:>5} {c.condition:>7} "
            f"{c.pad_speed:>5.2f}/s {'yes' if c.touchdown else 'no':>7} "
            f"{_fmt(c.offset_cm, '.1f'):>5} cm {_fmt(c.time_to_touchdown_s, '.1f'):>5} s"
        )

    print()
    for condition in ("static", "moving"):
        group = [c for c in cycles if c.condition == condition]
        if not group:
            continue
        landed = [c for c in group if c.touchdown]
        offsets = np.array([c.offset_cm for c in landed if c.offset_cm is not None])
        times = np.array(
            [c.time_to_touchdown_s for c in landed if c.time_to_touchdown_s is not None]
        )
        speeds = np.array(
            [c.pad_speed_at_touchdown for c in landed if c.pad_speed_at_touchdown is not None]
        )
        print(f"{condition} pad: {len(landed)}/{len(group)} landing attempts touched down")
        if offsets.size:
            print(
                f"  offset from pad centre at touchdown: "
                f"median {np.median(offsets):.1f} cm, max {offsets.max():.1f} cm"
            )
        if speeds.size:
            print(f"  pad speed at touchdown: mean {speeds.mean():.2f} m/s")
        if times.size:
            print(
                f"  landing command → touchdown: "
                f"median {np.median(times):.1f} s, max {times.max():.1f} s"
            )

    all_ms = np.concatenate(solve_ms)
    all_ms = all_ms[~np.isnan(all_ms)]
    all_status = np.concatenate(statuses)
    optimal = np.isin(all_status, ["optimal", "optimal_inaccurate"]).mean()
    p50, p95, p99 = np.percentile(all_ms, [50, 95, 99])
    print(
        f"\nMPC solve time over {all_ms.size} control ticks: "
        f"p50 {p50:.1f} ms, p95 {p95:.1f} ms, p99 {p99:.1f} ms"
    )
    print(f"Solver returned optimal/optimal_inaccurate on {100 * optimal:.2f}% of ticks")


if __name__ == "__main__":
    main()
