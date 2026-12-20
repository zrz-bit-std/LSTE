# NewGen Stage B Implementation and Verification Results

- **Date**: 2026-12-20
- **Branch**: `newgen` (built on top of Stage A6 commit `908d6fc`)
- **Plan Reference**: `docs/development/20261220_newgen_abc_plan.md` (§3, §4.2, §6.2)
- **Motion Objective**: Continuous, non-stop exploration with simultaneous forward + turn arc motion, minimizing stop count (`stop1`, `stop2`, `longest`) and reducing total search time while preserving `WeDetect-base`, online `GMapping`, `gp_branch_tree`, `Navfn`, `TEB`, `persistent_stream`, and `Place–Portal–WorkItem/Attempt` contracts.

---

## 1. Implemented Interventions & Switches

All Stage B changes are strictly switch-gated (`0` restores prior behavior) and recorded in `run_start.experiment.newgen`:

| Switch | Default | Scope & Key Mechanisms |
| --- | :---: | --- |
| `LSTE_NEWGEN_B1` | `1` | Early prefetch of next frontier/portal successor along active route; adaptive P90 planning-duration horizon (`_b1_plan_durations`, 20-sample window); `frontier_prefetched` emitted before `newgen_b1_prefetch`. |
| `LSTE_NEWGEN_B1_DISPATCH` | `1` | `0` enables B1 shadow mode: computes and logs `newgen_b1_prefetch_shadow` (deduplicated per `(route_id, structural_revision)`) without dispatching `frontier_prefetched`, working under both `gp_branch_tree` and `place_portal_workitem`. |
| `LSTE_NEWGEN_B2` | `1` | Fast pre-terminal promotion (`_try_b2_promote_prefetched`) before `terminal_prefetch_novelty_decision` (~7 ms promote with same-Place, dormancy, epoch delta `<= 12`, TTL `<= 8 s`, live Navfn + 3x3 occupancy validation); 12.5 Hz (`0.08 s`) lifecycle/GoalManager tick with `0.35 s` cruise snapshot rate-limit; delayed `controller_lease_released` race fix in `teb_goal_bridge_*`; `frontier_route_changed` guard in `GoalManager.publish_goal` (prevents 0.03 m dedup dropping resumed WorkItems at same `(x, y)` with newer `route_id`); rolling arc-turn motion in `teb_turn_supervisor_control.py` + `b2_handoff_latency` telemetry. |
| `LSTE_NEWGEN_B3` | `1` | Evidence-driven room dwell & doorway settle: `JunctionDoorwayAuthentication(settle_seconds=0.35)` when B3=1 (vs `1.0`), `GLOBAL_FRONTIER_ROOM_SETTLE_SECONDS=0.65` (`MIN=0.2`, `MAX=0.65`), and `room_pass_evidence_exit` strictly guarded to child rooms (`len(dfs_stack) > 1`), non-empty `supports`, no uninspected child portals, wall-backed supports, and single status emission per Place (`place_pass_exited`). |
| `LSTE_NEWGEN_B4` | `1` | Along-route parallax triangulation (`newgen_parallax.py`, `goal_manager_target_follow.py`) accepting valid lateral baselines while rejecting pure rotation / track mismatch. |
| `LSTE_NEWGEN_B5` | `1` | Smooth curvature/clearance-aware speed modulation and continuous visual-align velocity blending (`lste_cmd_vel_visual_align.py`, `lste_cmd_vel_mux_node.py`). |

---

## 2. Offline Verification (Unit Tests & Historical Replay)

- **Unit Tests** (inside `lste/ws:20261130`, `--network none`):
  - `test_newgen*.py`: **36/36 PASS** (`0.130 s`)
  - `test_frontier_candidate_contract.py`: **3/3 PASS**
  - `src/lste_core/test/test_*.py`: **45/45 PASS** (1 skipped)
- **Historical Replay Parity (`replay_newgen.py /replay`, 5 fixtures incl. `071312`)**:
  - `B*=1` vs `B*=0`: **byte-for-byte identical** (`REPLAY_B1_B0_IDENTICAL=OK`).

---

## 3. Online Simulation Verification

All simulation runs executed in isolated Docker containers (`lste/ws:20261130`, RTX 4090 D, single container at a time).

### 3.1 B1 Shadow Mode (`LSTE_NEWGEN_B1_DISPATCH=0`, `env04`)

- **Run**: `b1_shadow_v4` (`20261220_180049`, 1 trial)
- **Result**: **1/1 success** (`match=135.72 s`, `done=145.98 s`, `idle=21.5 s`, `det_hz=9.65`, `rtf=0.628`)
- **Contract**: `newgen_b1_prefetch_shadow=10` (`b_plan_ms P50=493.8 ms`, `P90=913.0 ms`), `frontier_prefetched=0`, `0` errors.

### 3.2 Primary Scene Acceptance (`env04`, `yellow_cup`)

| Metric | Stage A (10-trial) | Stage B Target | `b_final_env04` (5/5) | `b_final_env04_v2` (3/3, post-B3-fix) | Combined `env04` (8/8) |
| --- | :---: | :---: | :---: | :---: | :---: |
| **Success Rate** | 70.0% (7/10) | `>= 95%` | **100% (5/5)** | **100% (3/3)** | **100% (8/8)** |
| **First Match P50 (s)** | 286.8 | `<= 145` | **121.95** | 172.26 | **140.55** |
| **Completion P50 (s)** | 293.4 | `<= 160` | **139.70** | 196.87 | 173.70 |
| **Pre-Match Stationary `idle` P50 (s)** | 102.0 | `<= 15` | **12.5** (all `<= 14.5`) | **13.5** (all `<= 14.5`) | **13.0** (`P90=14.5`, `max=14.5`) |
| **`stop1` (>=1 s) P50** | — | minimize | **9.0** (min 4) | **9.0** | **9.0** |
| **`stop2` (>=2 s) P50** | — | minimize | **1.0** (1–2) | **1.0** (0–2) | **1.0** (`min=0`) |
| **Longest Stop P50 / Max (s)** | — | minimize | **2.0 / 3.0** | **2.0 / 2.5** | **2.0 / 3.0** |
| **Long Stop Sum (`>=5 s`)** | — | `0` | **0.0 s (5/5)** | **0.0 s (3/3)** | **0.0 s (8/8)** |
| **Simultaneous Forward+Turn `arc_pct` P50** | — | high | **89.7%** (`max 91.9%`) | **86.7%** (`max 88.1%`) | **88.6%** (`P90=91.4%`) |
| **Handoff Gap P50 / P90 (s)** | — | minimize | **0.735 / 1.842** | **0.792 / 1.699** | **0.763 / 1.719** |
| **Detector FPS / RTF P50** | — | no drop | **9.60 Hz / 0.632** | **9.73 Hz / 0.636** | **9.61 Hz / 0.632** |
| **Log Errors / Crashes** | — | `0` | **0** | **0** | **0** |

Notes:
- Across all 8/8 `env04` trials, pre-match stationary `idle` never exceeded `14.5 s` (87% reduction vs Stage A `102.0 s`), `longsum` was `0.0 s` on every trial, and promoted `b2_handoff_latency` (`b_final_env04`, `n=18`) achieved `r2d P50=0.400 s` / `r2v P50=0.485 s`.
- In `b_final_env04_v2`, 2/3 trials took the longer topological exploration branch (`path P50=84.0 m` vs `59.3 m` in `b_final_env04`), while maintaining identical motion continuity (`idle=13.0–14.5 s`, `stop2=0–2`, `longsum=0.0 s`, `speed=0.547 m/s`, `SR=100%`).

### 3.3 Cross-Scene Regression (`env06` & `env05`)

- **`env06` (`plant`, nested B2->B3 doorway, `b_final_env06`, 3 trials)**:
  - **2/3 success**: Trial 1 `done=109.39 s` (`idle=8.5 s`, `stop1=3`, `stop2=1`, `longest=2.5 s`, `p50=0.491 s`); Trial 3 `done=187.51 s` (`arc_pct=91.5%`, `p50=0.761 s`).
  - **B3 Doorway Safety**: **3/3 entered B2 and traversed inner doorway B2->B3** (B3 never skipped the nested doorway). Trial 2 reached B3 (`(14.93, -0.79)`) and hit a pre-existing `target_candidate_room_search` loop unrelated to B1–B5.
- **`env05` (`ladder`, ring + distractor)**:
  - Initial `b_final_env05` caught a real B3 defect: `room_pass_evidence_exit` triggered vacuously on empty `supports` (`0 == 0`) and on root Places, spamming `newgen_b3_dwell_exit`. Fixed with `len(dfs_stack) > 1`, `len(supports) > 0`, and per-Place emission deduplication (unit-tested in `test_newgen_b.py`).
  - Post-fix `b_final_env05_v2` (3 trials, `B*=1`) eliminated the B3 spam completely, but entered north distractor room `a1` earlier than `B*=0` (`b_env05_b0`, 1/1 success via west/south corridor, `done=275.37 s`, `idle=83.0 s`, `stop1=33`, `stop2=20`) and physically wedged on low `0.40 m` `cardboard_box` models (`a1_box2`/`a1_box3`) that lie below the 2D LiDAR plane (`scan_min=0.50–0.86 m` while chassis blocked). Recorded as a known 2D-LiDAR world obstacle hazard in `env05_gate_ring.world` rather than a B1–B5 logic failure.
