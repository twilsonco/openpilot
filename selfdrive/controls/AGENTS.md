# AGENTS.md — `selfdrive/controls/`

**Scope:** the three control daemons — `controlsd` (100 Hz state machine + CAN I/O), `plannerd`
(lateral + longitudinal planning at model rate), `radard` (radar tracks + lead selection). The
control law itself lives in [`selfdrive/controls/lib/AGENTS.md`](lib/AGENTS.md).
**Target vehicle:** Chevy Volt — `CAR.VOLT` (`CHEVROLET VOLT PREMIER 2017`), `CAR.VOLT18`
(`CHEVROLET VOLT PREMIER 2018`); fork `tw-dev`, tree `1d01e1e7fc`.

## 1. Overview

`controlsd` owns the CAN boundary: it imports the car port (`get_car` `controlsd.py:131`), calls
`CI.update()` (`controlsd.py:567`) and `CI.apply()` (`controlsd.py:940`), runs the openpilot state
machine, and publishes `controlsState`/`carState`/`carControl`/`carEvents`/`carParams`/`sendcan`
(`controlsd.py:92-93`). `plannerd` and `radard` are plain publishers of `longitudinalPlan`/
`lateralPlan` and `radarState` with no car-specific code: the car port is selected by `carName` in
`controlsd` (`controlsd.py:131`) and in `radard` (`radard.py:545`). All three are `PythonProcess`
entries in `selfdrive/manager/process_config.py` — `controlsd`
(`selfdrive/manager/process_config.py:27`), `plannerd` (`selfdrive/manager/process_config.py:33`),
`radard` (`selfdrive/manager/process_config.py:34`). Volt-specific behaviour reaches these files
only through `CarParams`, `CarState.events`, op-params and `Params` keys.

## 2. Directory map

| Path | Role |
|---|---|
`controlsd.py` | `Controls` (`controlsd.py:66`): CAN in/out, state machine, alerts, metrics (§3) |
`plannerd.py` | 50 L wrapper: builds `Planner` + `LateralPlanner`, runs both on every `modelV2` (`plannerd.py:38-42`) |
`radard.py` | Track Kalman filters, lead matching to model path/lanelines, long-range leads (§5) |
`lib/` | Control law — see [`selfdrive/controls/lib/AGENTS.md`](lib/AGENTS.md) |
`tests/` | `tests/test_alerts.py`, `tests/test_clustering.py`, `tests/test_dynamic_follow.py`,
`tests/test_following_distance.py`, `tests/test_lateral_mpc.py`, `tests/test_drive_helpers.py`
(cruise set-speed grid snapping), `tests/test_startup.py` |
`__init__.py` | package marker (0 L) |

## 3. `controlsd.py` — 100 Hz loop

`__init__` (`controlsd.py:67`) pins the process (`config_realtime_process(4 if TICI else 3,
Priority.CTRL_HIGH)` `:68`), opens `opParams("controlsd", check_for_reset=True)` (`:80`), builds
`PubMaster` (`:92`) and a 15-topic `SubMaster` (`:113-118`), subscribes raw `can` (`:122`), waits for one
frame (`get_one_can` `:129`), then `get_car()` (`:131`). Chassis identity is handed to the rest of the
stack here: `params.put("CarParams", cp_bytes)` (`:156`) + `put_nonblocking("CarParamsCache", ...)` (`:157`).

Controllers are chosen once, from `CarParams`: `LongControl` (`:163`), `VehicleModel` (`:164`) and the
lateral controller by `lateralTuning.which()` — `LatControlTorque` (`:175`) is the Volt default,
`LatControlPID` (`:169`) the fallback (see [`selfdrive/controls/lib/AGENTS.md`](lib/AGENTS.md)). Loop:
`step()` (`:1080`) = `data_sample` (`:562`) → `update_events` (`:287`) → `state_transition` (`:598`) →
`state_control` (`:766`) → `publish_logs` (`:880`), paced by `Ratekeeper(100)` (`:284`).

Volt-relevant behaviour:

- **MADS** (manual ADS, the Volt's no-openpilot-longitudinal mode): `MADSEnabled` /
  `MADSLeadBraking` / `AccelModeButton` are read at `controlsd.py:193-195` and re-read at 1 Hz
  (`controlsd.py:381`); lateral authority in MADS requires `cruiseMain` + calibration
  (`controlsd.py:757-758`); `LoC.update(...)` is passed `MADS_lead_braking_enabled=`
  (`controlsd.py:809`); `controlsState.madsEnabled` is published at `controlsd.py:977` and the UI
  reads it (see [`selfdrive/ui/AGENTS.md`](../ui/AGENTS.md)).
- **Accel modes** (ECO/normal/SPORT via the Volt's drive-mode button) are gated by
  `accel_modes_enabled` (`controlsd.py:195`, used `controlsd.py:653`); the modes themselves are
  applied in the planners and the car port.
- **Lateral/longitudinal op-param overrides** are enabled by `OPParamsLateralOverride` /
  `OPParamsLongitudinalOverride` (`controlsd.py:262-263`); when set, `LaC`/`LoC`
  `update_op_params()` run in the 1 Hz block (`controlsd.py:310-313`) and
  `EventName.opParamsParamChanged` fires (`controlsd.py:424`). Registry:
  [`common/AGENTS.md`](../../common/AGENTS.md).
- **Metrics** written by this file: `TripDistance`, `CarSecondsRunning`, `EngagedDistance`,
  `NumberOfDisengagements`/`Interactions`/`Interventions`/`Distractions`, `OpenPilotSecondsEngaged`
  (read `controlsd.py:220-235`, reset via `MetricResetSwitch` `controlsd.py:218-226`).
  `ControlsReady` follows `CI.init()` (`controlsd.py:569-575`); `ScreenTapped`/`LowOverheadMode` 1 Hz.

## 4. `plannerd.py` — planner host

`plannerd_thread` (`plannerd.py:12`) blocks on `CarParams` (`plannerd.py:17`), reads `EndToEndToggle`
and `EnableWideCamera` (`plannerd.py:20-21`), then builds `Planner(CP)` (`plannerd.py:25`) and
`LateralPlanner(CP, use_lanelines=..., wide_camera=...)` (`plannerd.py:26`). Subscribed:
`carState`, `controlsState`, `radarState`, `modelV2`, `lateralPlan`, `longitudinalPlan`,
`liveMapData`, `liveParameters` (`plannerd.py:29-30`); published: `longitudinalPlan`,
`liveLongitudinalMpc`, `lateralPlan`, `liveMpc` (`plannerd.py:33`). Both planners run only on
`sm.updated['modelV2']` (`plannerd.py:38-42`) — plan latency is model-rate, not 100 Hz.

## 5. `radard.py` — tracks and leads

`radard_thread` (`radard.py:535`) blocks on `CarParams` (`radard.py:540`), imports the car's radar
interface by name — `selfdrive.car.%s.radar_interface` (`radard.py:545`), i.e.
`selfdrive/car/gm/radar_interface.py` for the Volt (LRR bus 1, VOACC fusion: see
[`selfdrive/car/gm/AGENTS.md`](../car/gm/AGENTS.md)) — and runs at `CP.radarTimeStep`
(`Ratekeeper` `radard.py:557`). Subscribed: `modelV2`, `carState`, `lateralPlan`
(`radard.py:551`); published: `radarState`, `liveTracks` (`radard.py:553`). Leads are only tracked
when `enable_lead = CP.openpilotLongitudinalControl or not CP.radarOffCan` (`radard.py:561`,
`radard.py:572`) — the MADS lead-braking feature relies on that second term.

Inside `RadarD` (`radard.py:388`): `ExtendedRadar` and `LongRangeLeadsEnabled` gates
(`radard.py:400-401`), three `LongRangeLead` filters (`radard.py:403-405`, class `radard.py:266`),
and an op-params handle whose tag string is copied from the car port — `opParams("gm CarState")`
(`radard.py:407`) — polled at 2 Hz (`radard.py:412`) for the `XR_LRL_*` / `XR_v_lat_*` group. Lead
selection: `get_lead` (`radard.py:230`) with model-path matching (`radard.py:83`), laneline matching
(`radard.py:117`) and adjacent-lead lookup (`radard.py:168`). The lead+1 block needs `ExtendedRadar`
(`LongRangeLeadsEnabled` is ANDed with it, `radard.py:401`), `abs(steeringAngleDeg) < 15` and a
confident `leadOne` (`radard.py:517`); it publishes `radarState.leadOnePlus` (`radard.py:523` →
`lib/longitudinal_planner.py:177`) and `leadsLeft`/`leadsCenter`/`leadsRight` (`radard.py:527-529` →
`lib/lane_planner.py:276`).

## 6. Editing rules for this directory

1. Do not add car-specific branches here. Per-car behaviour belongs in `selfdrive/car/gm/`
   (`CarParams`, events, feed-forward) or the op-param registry
   ([`common/AGENTS.md`](../../common/AGENTS.md)). Per-car paths that already exist: the `importlib`
   lookup (`radard.py:545`), the controller switch (`controlsd.py:166-179`),
   `lib/latcontrol_torque.py:11` (`gm.values.CAR` → `ROLL_FF_CARS`) and `lib/longcontrol.py:6`
   (`GAS_PRESSED_THRESHOLD`) — see `lib/AGENTS.md` §1 for the full list, incl. a dead GM import.
2. New `Params` keys read here (e.g. next to `controlsd.py:193-195`) must be registered in
   `selfdrive/common/params.cc` and surfaced in the settings UI —
   see [`selfdrive/ui/qt/offroad/AGENTS.md`](../ui/qt/offroad/AGENTS.md).
3. Rate changes are cross-cutting: `Ratekeeper(100)` (`controlsd.py:284`), `DT_CTRL` in the car
   controller, and `CP.radarTimeStep` (`radard.py:557`) stay consistent; param polling belongs in
   the 1 Hz block (`controlsd.py:308-375`), not the 100 Hz path. Tests: `pytest
   selfdrive/controls/tests selfdrive/controls/lib/tests`.

## 7. Hotspots (`git log --since="2 years ago"`, branch `tw-dev`)

38 commits in 2 years, 9 in 18 months — all in `lib/` (lane position, lead MPC buffers, MADS
regen-paddle pause `e6da9e4e08` 2025-06-27). Daemons frozen (0 commits in 18 months; last
`controlsd.py` `8fa5d35afb` 2025-02-15, `radard.py` `c67633f61a` 2025-05-10, `plannerd.py`
`7420ef1d72` 2022-07-30): plumbing, reviewed carefully because every feature flows through them.

## 8. Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/controls/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/controls/AGENTS.md                   # 0 missing paths
```
