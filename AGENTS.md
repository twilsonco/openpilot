# Agent Instructions

## Project Info

This a fork of OpenPilot, an open-source driving agent that enables autonomous driving capabilities for
supported vehicles. This fork concentrates on GM vehicles, specifically the Chevy Volt
(`CAR.VOLT` = `CHEVROLET VOLT PREMIER 2017`, `selfdrive/car/gm/values.py:85`;
`CAR.VOLT18` = `CHEVROLET VOLT PREMIER 2018`, `selfdrive/car/gm/values.py:86`).

## Coding Practices & Contracts

Forward-looking rules for new work. The ~7,000-commit history predates them — do not read conformance into
old commits. The Volt commits awaiting a backfill note were inventoried in the doc-writing plan; that file was
removed from the tree (`c84ed455ff`) and lives in git history:
`git show f7eed40839:docs/plan-nested-agents-md.md` §9.

### 1. Conventional commits

Subject line: `<type>(<scope>): <imperative summary>` — lowercase, no trailing period, ≤72 chars. The body
explains what and why, quoting the values/routes/files that changed.

| Type | Used for |
| --- | --- |
| `feat` / `fix` | new behaviour / behaviour correction (incl. tuning that fixes a driving symptom) |
| `docs` / `test` | documentation only, incl. these AGENTS.md files / tests only (`panda/tests/`, `common/tests/`, `tools/`) |
| `refactor` / `perf` | no behaviour change (renames, extraction) / faster, no behaviour change |
| `chore` | repo plumbing: `.gitignore`, releases, submodule bumps (`chore(cereal): bump`) |
| `build` / `ci` / `style` | SCons/toolchain, CI, formatting-only |
| `revert` | name the reverted subject and its type/scope in the body |

Breaking change: `feat(gm)!: …` **plus** a `BREAKING CHANGE:` footer naming the migration. Scope is the
area touched — `gm`, `controls`, `long`, `lat`, `mads`, `ui`, `params`, `opparams`, `safety`, `cereal`,
`panda`; omit it only for repo-wide work. Volt work must say so: `fix(gm): lower VOLT18 low-speed long kp`,
never `fix: tuning`.

### 2. Parameters

Parameters are a public surface: drivers tune them, the UI renders them, other processes read them. A
parameter change lands **in the same commit** as the code that consumes it.

* **New opParam (driver tuning).** Add a `Param(...)` entry to the `self.fork_params` registry
  (`common/op_params.py:329`, ends `common/op_params.py:791`; 211 declarations) — key, default, allowed
  types, description, `min_val`/`max_val`, `unit`, `live`/`static`, `is_common`, per the `Param` contract
  (`common/op_params.py:117-136`). Consume it through the per-file `opParams` facade and refresh it where
  the file already does (`selfdrive/car/gm/carstate.py:217`, `selfdrive/car/gm/carcontroller.py:90`). The
  key is the API: renaming it is a breaking change. Editor UI: `opparams.py:11`.
* **New `Params` key (device state, not tuning).** Register it in the key map
  `selfdrive/common/params.cc:124` (174 keys) with a persistence class from
  `selfdrive/common/params.h:7` (`PERSISTENT`, `CLEAR_ON_MANAGER_START`, `CLEAR_ON_IGNITION_ON/OFF`,
  `DONT_LOG`). Read it through `common/params.py` → `common/params_pyx.pyx:30`; from a daemon use
  `put_nonblocking` so the control loop never blocks.
* **Changing a default, range, unit or description** ⇒ update the declaration *and* every surface that
  renders it (`selfdrive/ui/qt/offroad/AGENTS.md`); state old → new in the commit body, since existing
  vehicles keep their stored value. **Tuning constants in code** (`CarControllerParams`, module BP/V
  tables) are not parameters: note the change in the commit body, promote it to an opParam when drivers
  need it.

### 3. Keep the docs in sync

* Any change to a file documented in a nested `AGENTS.md` ⇒ update that doc **in the same commit** and
  re-run its `## Verify` block; cited line numbers are part of the contract.
* New/renamed/moved file or directory ⇒ update the nested doc's file map and, if top-level, this index.
  Behaviour-contract changes (opParam keys, `Params` keys, CAN messages, event names, safety limits) ⇒
  the nested doc **and** the matching Volt Quick Facts row. Validate before committing:

  ```bash
  python3 .probe/volt_scan.py --refs --strict <doc>   # every path:line citation resolves
  python3 .probe/pathcheck.py <doc>                   # every path referenced exists
  ```

## Relevant Directories/Files

The nested `AGENTS.md` links carry the per-directory overviews. Paths marked `DRIFT:` are listed in the
original version of this file but do not exist in the tree.

- [`common/`](common/AGENTS.md) — configuration planes: `common/op_params.py` (opParams),
  `common/params.py` → `common/params_pyx.pyx` (Params), `common/params_pxd.pxd`, primitives
  (`common/numpy_fast.py`, `common/realtime.py`, `common/filter_simple.py`);
  `DRIFT:common/param_definitions.py` — key metadata lives in `selfdrive/common/params.cc:124`
- `panda/` — panda firmware
  - [`panda/board/safety/`](panda/board/safety/AGENTS.md) — the safety models (14 headers): the Volt runs
    `panda/board/safety/safety_gm.h` (`SAFETY_GM`, `selfdrive/car/gm/interface.py:315`);
    `panda/board/safety/safety_gm_ascm.h` (`SAFETY_GM_ASCM`) and `panda/board/safety/safety_defaults.h`
    are `ALLOW_DEBUG`-only; `DRIFT:panda/safety/` and `DRIFT:safety.c` do not exist (registry:
    `panda/board/safety.h:253`)
- [`selfdrive/car/`](selfdrive/car/AGENTS.md) — the generic car layer: `selfdrive/car/car_helpers.py`
  (fingerprint + `get_car`, incl. the fork's `FORCE_VOLT`/`FPVolt` at `selfdrive/car/car_helpers.py:179`),
  `selfdrive/car/interfaces.py` (`CarInterfaceBase`, `CarStateBase`, `RadarInterfaceBase`, `FluxModel` NNFF),
  `selfdrive/car/__init__.py` (shared helpers, `STD_CARGO_KG`, `apply_std_steer_torque_limits`),
  `selfdrive/car/fingerprints.py`, `selfdrive/car/fw_versions.py`, `selfdrive/car/vin.py`,
  `selfdrive/car/isotp_parallel_query.py`
  - [`selfdrive/car/gm/`](selfdrive/car/gm/AGENTS.md) — the GM/Volt car port: `selfdrive/car/gm/values.py`,
  `selfdrive/car/gm/carstate.py`, `selfdrive/car/gm/interface.py`, `selfdrive/car/gm/carcontroller.py`,
  `selfdrive/car/gm/gmcan.py`, `selfdrive/car/gm/radar_interface.py`, `selfdrive/car/gm/models/`
- [`selfdrive/controls/`](selfdrive/controls/AGENTS.md) — the three daemons:
  `selfdrive/controls/controlsd.py`, `selfdrive/controls/plannerd.py`, `selfdrive/controls/radard.py`;
  `DRIFT:selfdrive/controls/lib/torque_parameters.py` does not exist (the Volt torque tune is
  `selfdrive/car/gm/interface.py:365-379`)
  - [`selfdrive/controls/lib/`](selfdrive/controls/lib/AGENTS.md) — 28 files: planners, lateral and
    longitudinal control, events, MADS — `selfdrive/controls/lib/events.py`,
    `selfdrive/controls/lib/lane_planner.py`, `selfdrive/controls/lib/latcontrol_torque.py`,
    `selfdrive/controls/lib/lateral_planner.py`, `selfdrive/controls/lib/lead_mpc.py`,
    `selfdrive/controls/lib/long_mpc.py`, `selfdrive/controls/lib/longitudinal_planner.py`,
    `selfdrive/controls/lib/turn_speed_controller.py`,
    `selfdrive/controls/lib/vision_turn_controller.py`;
    `DRIFT:selfdrive/controls/lib/rader_helpers.py` → `selfdrive/controls/lib/radar_helpers.py`;
    `DRIFT:selfdrive/controls/lib/speed_limit_helpers.py` →
    `selfdrive/controls/lib/speed_limit_controller.py`
- [`selfdrive/ui/`](selfdrive/ui/AGENTS.md) — `selfdrive/ui/main.cc`, `selfdrive/ui/paint.cc`,
  `selfdrive/ui/ui.cc`, `selfdrive/ui/ui.h`
  - [`selfdrive/ui/qt/`](selfdrive/ui/qt/AGENTS.md) — `selfdrive/ui/qt/home.cc`,
    `selfdrive/ui/qt/home.h`, `selfdrive/ui/qt/onroad.cc`, `selfdrive/ui/qt/onroad.h`
    - [`selfdrive/ui/qt/offroad/`](selfdrive/ui/qt/offroad/AGENTS.md) —
      `selfdrive/ui/qt/offroad/settings.cc`, `selfdrive/ui/qt/offroad/settings.h` + the settings screens

## Volt Quick Facts

| Fact | Value · citation |
| --- | --- |
| Fingerprints | `CAR.VOLT` = `CHEVROLET VOLT PREMIER 2017` `selfdrive/car/gm/values.py:85`; `CAR.VOLT18` = `…2018` `selfdrive/car/gm/values.py:86` |
| Lateral limits | `STEER_MAX = 300`, `STEER_STEP = 3` (16.7 Hz) `selfdrive/car/gm/values.py:12-13`; firmware `GM_MAX_STEER 300` `panda/board/safety/safety_gm.h:29` |
| Longitudinal limits | `MAX_GAS 4095` `selfdrive/car/gm/values.py:31`, `ZERO_GAS 2048` `:32`, `MAX_BRAKE 350` `:33`, `ACCEL_MAX 3.0` `:35`, `ACCEL_MIN -3.5` `:42`, `MAX_ACC_REGEN 1404` `:44`; firmware `GM_MAX_BRAKE 500` `panda/board/safety/safety_gm.h:37` |
| EV regen blend | `EV_GAS_BRAKE_THRESHOLD_BP` / `_V` / `_ICE_V` `selfdrive/car/gm/values.py:70-72`, applied per-frame by `update_gas_brake_threshold` `selfdrive/car/gm/values.py:75` |
| 2017-only stop-and-go | `is_ev` / `do_sng` `selfdrive/car/gm/carstate.py:91-92`; auto-resume stub `selfdrive/car/gm/carcontroller.py:359` |
| Regen paddle | `EBCMRegenPaddle` = 0xBD (189), 50 Hz `selfdrive/car/gm/carstate.py:399`; panda counts a paddle press as brake `panda/board/safety/safety_gm.h:170` |
| Volt EV gear state | `ECMPRDNL2.PRNDL2` → `gear_shifter_ev` `selfdrive/car/gm/carstate.py:408`, one-pedal gates `selfdrive/car/gm/carcontroller.py:46` |
| NNFF models | `/data/openpilot/selfdrive/car/gm/models/CHEVROLET VOLT PREMIER 2017.json` `selfdrive/car/gm/interface.py:285`, `… steer angle.json` `selfdrive/car/gm/interface.py:293` |
| 2017 physics | `mass 1607 + STD_CARGO_KG`, `wheelbase 2.69`, `steerRatio 17.7`, `tire_stiffness_factor 0.469`, `centerToFront 0.45 * wheelbase` `selfdrive/car/gm/interface.py:356-362` |
| Safety model | `SafetyModel.gm` = 4 `selfdrive/car/gm/interface.py:315`; `panda/board/safety.h:24`, registry `panda/board/safety.h:258` |
| Fork-only driving features | MADS `selfdrive/controls/lib/mads/`, one-pedal `selfdrive/car/gm/carcontroller.py:216-245`, lead+1 follow distance `selfdrive/controls/lib/lead_mpc.py:400-450`, auto-hold `selfdrive/car/gm/carstate.py:109` + `selfdrive/car/gm/carcontroller.py:326` |
| Lane position without lane lines | opt-in, off by default: `LP_offset_ignore_laneline_prob` `common/op_params.py:534` (manual), `LP_auto_position_ignore_laneline_prob` `common/op_params.py:545` (auto), `LP_auto_auto_ignore_laneline_prob` `common/op_params.py:546` (traffic-driven); cap `LP_offset_no_laneline_m` `common/op_params.py:536`, road-edge / radar envelope `LaneOffset.no_laneline_target` `selfdrive/controls/lib/lane_planner.py:772`; contract `selfdrive/controls/lib/AGENTS.md` §5.1 |
| Lane position: what stays gated on lane lines | lane changes keep their geometry precondition (`adjacentLaneWidth` from lane-line y at `selfdrive/controls/lib/lateral_planner.py:226-233`, refused below `0.6 * lane_width` `:257`); the lane-line overlay keeps alpha = `laneLineProbs` (`selfdrive/ui/paint.cc:619`) and the positioning indication is the planned path, not the overlay; this fork has no driver-nudge reposition path at all (`selfdrive/controls/lib/AGENTS.md` §5.1) |
| Force-Volt fingerprint | `FPVolt` → `FORCE_VOLT` `selfdrive/car/car_helpers.py:179`, applied `selfdrive/car/car_helpers.py:191-194` (forces `CAR.VOLT`, needs a restart); `RECHECK_CANDIDATES` `selfdrive/car/car_helpers.py:178` |
| Parameter planes | 211 opParams `common/op_params.py:329-791`; 174 `Params` keys `selfdrive/common/params.cc:124` |

## Nested Documentation

| Directory | Doc | Scope |
| --- | --- | --- |
| `selfdrive/car/` | [`selfdrive/car/AGENTS.md`](selfdrive/car/AGENTS.md) | generic car layer: fingerprint/selection, `CarInterfaceBase`/`CarStateBase`, NNFF, shared helpers |
| `selfdrive/car/gm/` | [`selfdrive/car/gm/AGENTS.md`](selfdrive/car/gm/AGENTS.md) | GM/Volt car port: values, CAN, state, interface, controller, radar |
| `selfdrive/controls/` | [`selfdrive/controls/AGENTS.md`](selfdrive/controls/AGENTS.md) | `controlsd` / `plannerd` / `radard` daemons |
| `selfdrive/controls/lib/` | [`selfdrive/controls/lib/AGENTS.md`](selfdrive/controls/lib/AGENTS.md) | planners, lateral/longitudinal control, events, MADS |
| `selfdrive/ui/` | [`selfdrive/ui/AGENTS.md`](selfdrive/ui/AGENTS.md) | C++ UI core: `selfdrive/ui/main.cc`, `selfdrive/ui/ui.cc`, `selfdrive/ui/paint.cc` |
| `selfdrive/ui/qt/` + `selfdrive/ui/qt/offroad/` | [`selfdrive/ui/qt/AGENTS.md`](selfdrive/ui/qt/AGENTS.md), [`selfdrive/ui/qt/offroad/AGENTS.md`](selfdrive/ui/qt/offroad/AGENTS.md) | Qt widgets: home, onroad; settings screens, `ParamControl` |
| `common/` | [`common/AGENTS.md`](common/AGENTS.md) | opParams plane, `Params` plane, primitives |
| `panda/board/safety/` | [`panda/board/safety/AGENTS.md`](panda/board/safety/AGENTS.md) | panda safety models, incl. `SAFETY_GM` |

Doc conventions: docs are Volt-first, cite `path:line`, flag `INFERRED:`/`UNVERIFIED:`, and spell stale
paths as `DRIFT:path` (no space) so `python3 .probe/pathcheck.py` reports 0 missing. Probes live in
`.probe/` (git-ignored); the doc-writing plan + progress log is in git history
(`git show f7eed40839:docs/plan-nested-agents-md.md`).
