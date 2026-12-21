# LSTE Workspace Rules (`cut50try` Slim Architecture)

## 1. Architecture & Complexity Budget

- **Single-process navigation kernel**: Exploration, topological memory, target
  hypothesis tracking, rolling Navfn prefetch, and action watchdog live in one
  deterministic 20 Hz process (`lste_slim_navigator.py` + `slim/*.py`), paired
  with one minimal physical safety gateway (`lste_slim_safety_mux.py`).
- **Hard complexity gates** (verified via `python3 scripts/tools/audit_code_complexity.py`):
  - Core navigation + safety modules: `<= 9` cohesive files (`200–700` LOC each).
  - Effective code budget: `<= 3,800` LOC.
  - Physical configuration budget (`scripts/config/slim_defaults.yaml`): `<= 55`
    parameters with explicit physical units.
- **Anti-Patch Rule**: Never add single-run special-case `if/else` flags,
  duplicate state machines, or nested inter-process timeout watchdogs. Fixes
  must resolve root geometric, reachability, or state-unification causes. Every
  new parameter should justify why existing physical parameters cannot cover it.
- **Keep ROS entrypoints thin**: Entrypoints only wire ROS topics/TF/services
  and invoke ROS-free core modules so every physical invariant stays unit-testable
  offline (`src/lste_topo_access/test/test_slim_kernel.py`).

## 2. Documentation Naming

- Except for `docs/introduction.md`, files under `docs/` use
  `YYYYMMDD_topic.md` (year, month, day in order).

## 3. Telemetry & Failure Evidence

- `lste_navigation_metrics` keeps a bounded in-memory ring and writes per-run
  structured logs and atomic `<run_timestamp>_failure_<sequence>.json` snapshots
  inside the run directory (15-day retention).
- Runtime nodes record objective physical state (pose, velocity, clearance,
  active goal, detection frames, A6 target events); root-cause classification
  belongs in offline analysis scripts.
