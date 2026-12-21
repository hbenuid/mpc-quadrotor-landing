# Flight logs

The last test session, April 30 2026, split by code version:

- [`2026-04-30_transition-2s`](2026-04-30_transition-2s): 19 sessions (17:29–17:53) with the
  code in this repository. 15 of 15 landing attempts on the moving pad touched down.
- [`2026-04-30_transition-1s`](2026-04-30_transition-1s): the first 8 sessions (17:09–17:24),
  with an earlier version that eased into landing over 1 s instead of 2 s. 5 of 8 attempts
  touched down; two of the misses were crashes after the drone exceeded the MPC's velocity
  bound.

Each `teleop_*` directory holds `teleop.csv`, `events.jsonl` and `infeasible.jsonl`; the
format is described in [docs/flight-logs.md](../../docs/flight-logs.md). Summarise a set
with `uv run landing-stats <directory>`.
