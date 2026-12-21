"""Smoke tests for the flight-log tools, run against a bundled flight."""

import sys
from pathlib import Path

import pytest

import landing_stats
import plot_flight

FLIGHT = (
    Path(__file__).resolve().parent.parent
    / "data/flights/2026-04-30_transition-2s/teleop_20260430_174248"
)


def test_landing_stats_reads_a_moving_pad_touchdown():
    (cycle,) = landing_stats.cycles_for_flight(FLIGHT)
    assert cycle.touchdown
    assert cycle.condition == "moving"
    assert cycle.offset_cm == pytest.approx(2.8, abs=0.1)
    assert cycle.pad_speed_at_touchdown == pytest.approx(0.40, abs=0.02)


def test_plot_flight_writes_every_figure(tmp_path, monkeypatch):
    monkeypatch.setattr(
        sys, "argv", ["plot-flight", str(FLIGHT), "--format", "png", "--out-dir", str(tmp_path)]
    )
    plot_flight.main()
    written = sorted(p.name for p in tmp_path.iterdir())
    assert written == [
        "01_position_tracking.png",
        "02_commands.png",
        "03_disturbance_estimate.png",
        "04_tracking_error.png",
        "05_trajectory_overview.png",
        "summary.txt",
    ]


def test_replay_flight_writes_frames_and_a_gif(tmp_path):
    import replay_flight

    frames = tmp_path / "frames"
    n = replay_flight.render(
        FLIGHT, start=13.0, end=16.0, fps=4, size_px=(200, 180),
        out_gif=tmp_path / "replay.gif", frames_dir=frames,
    )
    # The log ends at touchdown (15.1 s); later frames hold the last sample.
    assert n == len(list(frames.glob("*.png"))) == 12
    assert (tmp_path / "replay.gif").stat().st_size > 0
