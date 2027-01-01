# AGENTS.md — `selfdrive/controls/lib/`

**Scope:** the control-law library behind `controlsd`, `plannerd` and `radard` — lateral/longitudinal
planners, the seven lateral controllers, longitudinal control, alert/event text, lead clustering and
the turn/speed-limit helpers. No daemons here; see [`selfdrive/controls/AGENTS.md`](../AGENTS.md) for the processes.
**Target vehicle:** Chevy Volt — `CAR.VOLT` (`CHEVROLET VOLT PREMIER 2017`), `CAR.VOLT18`
(`CHEVROLET VOLT PREMIER 2018`); fork `tw-dev`, tree `1d01e1e7fc`.

## 1. Overview

Every tuning knob in this directory is a live `opParams` value (18 instantiation sites, §3) — read at
runtime, no restart. GM leaks into this "generic" library in exactly three places:
`from selfdrive.car.gm.values import CAR` (`latcontrol_torque.py:11`) and the same import in
`latcontrol_pid.py:8` (unused there), plus `from selfdrive.car.gm.carstate import GAS_PRESSED_THRESHOLD`
(`longcontrol.py:6`, used `:214`). It runs the other way too: `BRAKE_SOURCES` / `COAST_SOURCES`
(`longitudinal_planner.py:29`, `:33`) are consumed by the GM car controller. Toyota leaks in as well: the
INDI controllers import `apply_toyota_steer_torque_limits` + `toyota.values.CarControllerParams`
(`latcontrol_indi.py:9-10`, `latcontrol_torque_indi.py:9-10`) and apply that limiter only when
`CP.carName == "toyota"` (`latcontrol_indi.py:40`, used `:143`; `latcontrol_torque_indi.py:42`, used `:160`)
— imported on GM builds, never applied.
## 2. Directory map

| Path | Role |
|---|---|
`events.py` | Alert catalog + `Events`/`Alert`/`Priority`/`ET` (`events.py:49`, `events.py:59`, `events.py:75`, `events.py:137`); all MADS/regen text (§4) |
`latcontrol_torque.py` | **Default GM/Volt lateral controller** — torque-based (§5) |
`lateral_planner.py` | `LateralPlanner` (`lateral_planner.py:51`): path → curvature plan, lane-change state machine, publishes `lateralPlan` (`lateral_planner.py:411`) |
`longitudinal_planner.py` | `Planner` (`longitudinal_planner.py:88`): accel limits, 3 lead MPCs, turn/speed-limit controllers, MADS + coasting state (§6) |
`lead_mpc.py` | `DynamicFollow` (`lead_mpc.py:129`) + `LeadMpc` (`lead_mpc.py:301`); MADS lead-braking gate `lead_mpc.py:335`, `lead_mpc.py:401` |
`long_mpc.py` · `fcw.py` · `limits_long_mpc.py` | `LongitudinalMpc` (`long_mpc.py:11`) cruise-only MPC ·
`FCWChecker` (`fcw.py:10`, thresholds `fcw.py:6-7`) · `LimitsLongitudinalMpc` (`limits_long_mpc.py:11`) |
`lane_planner.py` | `LaneOffset` (`lane_planner.py:76`) / `LanePlanner` (`lane_planner.py:523`): model lanelines + traffic → lane position |
`turn_speed_controller.py` | `TurnSpeedController` (`turn_speed_controller.py:40`): map-data turn speed limit (`_get_limit_from_map_data` `turn_speed_controller.py:120`) |
`vision_turn_controller.py` | `VisionTurnController` (`vision_turn_controller.py:63`): model-path curvature → turn speed limit |
`radar_helpers.py` | `Track` (`radar_helpers.py:17`) / `Cluster` (`radar_helpers.py:59`), `get_RadarState` (`radar_helpers.py:118`) — **root doc calls this "rader_helpers.py" (typo)** |
`speed_limit_controller.py` | `SpeedLimitResolver` (`speed_limit_controller.py:44`) + `SpeedLimitController` (`speed_limit_controller.py:192`) — **root doc calls this "speed_limit_helpers.py"** |
`longcontrol.py` | `LongControl` (`longcontrol.py:78`): cruise-state machine + velocity PID (§6) |
`latcontrol_pid.py` · `latcontrol_angle.py` · `latcontrol_indi.py` · `latcontrol_lqr.py` ·
`latcontrol_torque_indi.py` · `latcontrol_torque_lqr.py` · `latcontrol.py` | Alternative lateral
controllers selected by op-param (§5); `latcontrol.py` is the `LatControl` ABC (`latcontrol.py:9`,
`MIN_STEER_SPEED` `:6`); `latcontrol_pid.py` is the Volt's stock tune, `latcontrol_angle.py` = no control |
`alertmanager.py` | `AlertManager` (`alertmanager.py:29`), `set_offroad_alert` (`alertmanager.py:18`); offroad strings from `alerts_offroad.json` (`Offroad_ChargeDisabled`, …) |
`drive_helpers.py` | Shared constants + helpers: `CONTROL_N`/`LAT_MPC_N`/`LON_MPC_N` (`drive_helpers.py:17-19`), `ClusterSpeed` (op-param tag `drive_helpers.py:69`), `apply_deadzone`; `update_v_cruise` short-press snaps to the next/previous `5k + V_CRUISE_OFFSET` set-speed grid point (`drive_helpers.py:141`, tested `selfdrive/controls/tests/test_drive_helpers.py`) |
`pid.py` · `vehicle_model.py` | `PIDController` (`pid.py:17`, extra error gains `k_11`/`k_12`/`k_13`) · `VehicleModel` bicycle model (`vehicle_model.py:26`, `ACCELERATION_DUE_TO_GRAVITY` `:23`) |
`cluster/` | Vendored `fastcluster` C++ lead clustering (`cluster/fastcluster.cpp`, `cluster/fastcluster_py.py`, `cluster/SConscript`) used by `radard` |
`lateral_mpc/` · `lead_mpc_lib/` · `longitudinal_mpc_lib/` | ACADOS-generated MPCs (`lateral_mpc/lateral_mpc.c`, `lead_mpc_lib/longitudinal_mpc.c`, `longitudinal_mpc_lib/longitudinal_mpc.c`), each with `*/generator.cpp` + `*/libmpc_py.py` — edit the generator and rebuild, never the exported C |
`tests/` · `__init__.py` · `__pycache__/` | `tests/test_vehicle_model.py` only (rest of suite: `selfdrive/controls/tests/`); package marker; build artifacts (untracked, ignore) |

## 3. `opParams` instantiation sites (18)

Every module polls its own handle: `events.py:24` (global) · `drive_helpers.py:69` ·
`lane_planner.py:97`+`:522` · all seven `latcontrol_*` (`latcontrol_torque.py:68`, `latcontrol_pid.py:36`,
`latcontrol_indi.py:51`, `latcontrol_lqr.py:30`, `latcontrol_torque_indi.py:55`, `latcontrol_torque_lqr.py:35`) ·
`lateral_planner.py:63` · `lead_mpc.py:188`+`:341` · `longcontrol.py:81` · `longitudinal_planner.py:127` ·
`speed_limit_controller.py:195` · `turn_speed_controller.py:43` · `vision_turn_controller.py:66` ·
registry + rules: [`common/AGENTS.md`](../../../common/AGENTS.md).

## 4. MADS / Volt alert text (`events.py`)

`EventName.regenPaddleSteeringPaused` (`events.py:1196`) — "Autosteer paused for regen paddle",
`ET.WARNING` + `ET.PERMANENT` (`events.py:1196-1207`); `pauseLongOnGasPress` (`events.py:1209`) —
"Manual gas control". MADS alerts (`events.py:1225`–`events.py:1334`): `madsAlert3` "MADS | One-pedal
L-mode driving" / "Toggle with regen paddle double-tap" (`events.py:1246-1249`), `madsAlert6` "MADS |
One-pedal regen paddle" (`events.py:1253-1255`), `madsOnePedalEnabled` (`:1284-1287`),
`madsLeadBrakingEnabled`/`Disabled` (`:1268`, `:1276`), `madsOnePedalTemporary` (`:1300`),
`madsAutosteerEnabled`/`Disabled` (`:1308`, `:1316`), `madsEnabled`/`madsDisabled` (`:1324`, `:1332`).
`LaneChangeAlert.nudgelessBlockedMADS` (`events.py:357`); the nudgeless speed text reads an op-param at
`events.py:355`. Events are raised in the car port — [`selfdrive/car/gm/AGENTS.md`](../../car/gm/AGENTS.md).

## 5. Lateral chain (Volt default = torque controller)

`controlsd` picks the controller class at `selfdrive/controls/controlsd.py:167-179`
(`LatControlAngle`/`PID`/`INDI`/`LQR`/`Torque`/`TorqueINDI`/`TorqueLQR`) from `TUNE_LAT_type`
(`common/op_params.py:569`, default `'torque'`), read in the car port at `selfdrive/car/gm/interface.py:527`.
Lateral overrides are the `TUNE_LAT_*` / `TUNE_LAT_TRX_*` group (`common/op_params.py:557-593`), gated by
`TUNE_LAT_do_override` (`:557`, default `False`); roll scale `:575`, NN FF `:579` (`Params` `EnableNNFF`).

`LatControlTorque.__init__` (`latcontrol_torque.py:66`): Volt gets full roll feed-forward —
`ROLL_FF_CARS = [CAR.VOLT, CAR.VOLT18]` (`:19`) selects `self.roll_k = 1.0` vs `0.55` for other GM cars
(`:85`), used as `ff_roll = self.get_roll_ff(...) * self.roll_k` (`:248`), subtracted from the feed-forward
at `:266`. `update_op_params` (`:149`) returns early unless `TUNE_LAT_do_override` (`:150-151`); when enabled
it overwrites `roll_k` with `TUNE_LAT_TRX_roll_compensation` (`:164`) — the op-param default `0.4` **replaces
the Volt-specific 1.0**. Feed-forward hooks: `get_steer_feedforward_function_torque` / `_lat_jerk` / `_roll`
(`:82-84`).

`LateralPlanner` (`lateral_planner.py:51`) owns `LanePlanner` (`lateral_planner.py:55`) and blocks
nudgeless lane changes in MADS (`:248-250`, flag refreshed `:131`). Lane position/traffic:
`lane_planner.py:228`, `lane_planner.py:267`; traffic thresholds `XR_TD_*` (`common/op_params.py:549-553`).

**Lane positioning laneline-independence contract.** The commanded position offset is generated
independent of lanelines (`LaneOffset.update` `lane_planner.py:421`); laneline confidence only gates
*application*, controlled by two opt-in thresholds: `LP_offset_min_laneline_prob`
(`common/op_params.py:533`, manual buttons) and `LP_auto_position_min_laneline_prob`
(`common/op_params.py:534`, traffic-based auto position; replaces the hard 0.5 gates at
`lane_planner.py:388`/`:393`). In `LanePlanner.parse_model` (`lane_planner.py:551`) the gate block
(`lane_planner.py:556-575`): threshold > 0 → offset zeroed when raw `d_prob` (combined from the two
current-lane `md.laneLineProbs` entries)
is below the threshold; threshold == 0.0 → laneline-independent mode: at `d_prob >=
LP_no_laneline_d_prob_threshold` (`common/op_params.py:536`, 0.5) the full commanded offset goes
through the normal laneline blend (identical to baseline on healthy lines); below the split the
position becomes `no_laneline_direct_offset = clip(offset, ±LP_offset_no_laneline_m)`
(`common/op_params.py:535`, 0.35 m; the cap is clamped at read time to at most `LP_offset_maximum_m`
and `LP_offset_maximum_m` × `LP_offset_factor_automatic`, `lane_planner.py:110`/`:185`) while lanelines
keep steering unshifted; `get_d_path` adds the direct offset to the blended path once per frame
(`lane_planner.py:639-641`, `_direct_offset_applied`
idempotency flag — `get_d_path` may be called twice per frame from `lateral_planner.py:323`/`:329`). The ONCOMING-traffic geometry clear
now requires that laneline to exist (`lane_planner.py:457`, `:461`, `>= AUTO_MIN_ADJACENT_LANELINE_PROB`
0.15) so traffic states survive on lineless roads instead of being cleared against zero-filled
`md.laneLines[].y`. Auto-auto engage/disengage (`do_auto_enable_traffic` `lane_planner.py:197`)
requires laneline prob ≥ `LP_auto_auto_minimum_laneline_prob` **and a centered manual position**:
ENGAGE is gated on `_manual_lane_pos == 0.` (`lane_planner.py:213`, recorded in `update()`
`lane_planner.py:424`), so an active manual `Params` `LanePosition` (±1) blocks auto activation and
re-arms at the next engage edge after the driver centers; DISENGAGE requires `_auto_is_active`
(`lane_planner.py:216`), so a manual position is never wiped to center. On never-lined roads the driver
enables auto position via `Params` `AutoLanePositionActive` (`lateral_planner.py:146`). Adjacent-traffic
detection (`lane_planner.py:279`) keeps its own laneline logic (radar-only fallback classes ONCOMING/
STOPPED work without lanelines; ONGOING still requires them). Probes: `.probe/lanepos3/test_matrix3.py`
(13/13), manual-position gate `.probe/lanepos4/p3_verify_patched.py` (11/11), baseline comparison rig
`.probe/lanepos3/harness3.py`.

## 6. Longitudinal chain (coasting, regen, MADS lead braking)

`Planner.__init__` (`longitudinal_planner.py:92`) builds three `LeadMpc` instances
(`longitudinal_planner.py:96-98`) plus `VisionTurnController` (`:126`), `SpeedLimitController`
(`:127`) and `TurnSpeedController` (`:129`). Cruise accel limits are mode-indexed — ECO / normal
/ FOLLOWING / SPORT (`_A_CRUISE_MIN_V*` `:45-48`, `_A_CRUISE_MAX_V*` `:53-56`,
`_A_CRUISE_HIGHER_ACCEL_INDEX` `:61`) via `calc_cruise_accel_limits` (`:67`).

Volt-relevant state: `MADS_enabled` / `MADSLeadBraking` params (`longitudinal_planner.py:136-137`,
re-read `:239-240`); coasting lead tracking in `coasting_lead_d`/`_v`/`_a` (`:142-143`, set `:206-216`,
published `:389-390`); and the MADS lead-braking gate that keeps a lead tracked while openpilot
longitudinal is off (`:278`, `:292`, `:329` → `lead_mpc.py:401`).

**Over-speed coasting (planner-level dual MPC).** When `carState.coastingActive` (set by
`selfdrive/car/gm/carstate.py:547-560`), the cruise plan is split in two `LongitudinalMpc`s:
`mpcs['cruise']` targets `v_cruise` with limits clamped to `a ≥ 0` and `mpcs['cruise_over']` targets
`v_cruise * (1 + interp(v, COAST_MARGIN_BP, MISC_coasting_speed_over))` with limits clamped to
`a ≤ 0` (band math `:185-191`, limit split `:262-273`, run-loop gate `:338-346`). Below set speed
the lower planner accelerates; inside the band both saturate at `a ≈ 0` (pure coasting); above the
cap the upper planner brakes back to it when `CoastingBrakeOverSpeed` is on (`:342`), otherwise pure
coasting continues. While coasting, the speed-limit controller is excluded from the custom-MPC
target pick (`mpc_solutions` `:452`, `:466`) so limit deceleration is suppressed while turns keep
full authority; lead plans win via the usual min-accel pick. Both cruise MPCs reset on toggle edges
(`:189-191`); degenerate limit ranges are guarded (`:266-270`).

`LongControl` (`longcontrol.py:78`): `BRAKE_SOURCES` (`:12`), MADS lead-braking pass-through (`:164`),
**Volt gear gate** — pid skipped when `CS.gearShifter not in ['drive','low']` (`:175`) — and the GM gas
threshold `CS.gas > GAS_PRESSED_THRESHOLD` (`:214`). MADS can also start longitudinal from a coasting
state: `long_control_state_trans` goes to `pid` while `not active` when the brake was released >3 s ago or
at >2 m/s, gear `drive`/`low`, gas `< 1e-5` and the plan source is a brake source (`:48-53`). Speed-limit
source resolution defaults to `Policy.map_data_priority` (`speed_limit_controller.py:57`), not the car's own
sign feed. The Volt car controller maps accel to gas/regen/friction: [`selfdrive/car/gm/AGENTS.md`](../../car/gm/AGENTS.md).

`lead0p1` is a state holder, not a running MPC: built at `longitudinal_planner.py:94` with the lead+1
stopping-distance offset (`:98`), skipped by the run loop (`:255`), marked "Irrelevant" in the solution
map (`:429`, `:437`); only its lead+1 tailgate buffer feeds `lead0` (`:243-283`). The follow profile index
comes from the dash, not a param: `int(CS.readdistancelines) - 1` (`lead_mpc.py:400`), forced to 1 (medium)
under MADS lead braking without long-active (`:401-402`), clamped to 1 out of range (`:420-421`).

`radar_helpers.py` feeds `radard` (`selfdrive/controls/radard.py:215-262`): `get_RadarState` with
`source`/`checkSource` provenance tags (`radar_helpers.py:118`), fork `Cluster` fields `dPath` (`:89`)
and `vLat` (`:93`) for lateral lead motion, `potential_low_speed_lead` (`:156`), `is_potential_fcw`
(`:160`); backend `cluster/fastcluster_py.py`.

## 7. Hotspots (`git log --since="18 months ago"`, branch `tw-dev`)

`longitudinal_planner.py` 4 · `lateral_planner.py` 2 · `lane_planner.py` 2 · `lead_mpc.py` 1 · `events.py` 1.
Newest: `e6da9e4e08` "(opt-in) pause MADS lateral on regen paddle press" (2025-06-27), a lane-position series
on 2025-06-20 (`9745f6d28f`, `91e5b42436`, `ff0bde3c50`), steer-hunting fixes `4e91d0acee`/`f8f7b53840`
(2025-06-24/25) — lane planning is active, the Volt torque controller is stable.

## 8. Editing rules for this directory

1. Tune values belong in the op-param registry (`common/op_params.py`), not module constants — every §3
   module polls them live. Controller edits name the `TUNE_LAT_type` they affect (Volt default `torque`,
   fallback `pid`); MPC edits go in the generator sources (`lateral_mpc/`, `lead_mpc_lib/`,
   `longitudinal_mpc_lib/`), which are rebuilt — the exported C is generated, never hand-edited.
2. Never add a `selfdrive.car.gm` import here: the three in §1 are the accepted exceptions (the
   `latcontrol_pid.py:8` one is dead weight). New alerts go in the `events.py` catalog (text + `ET`
   status + `Priority`), raised from the car port — the UI only renders what `events.py` defines.

## 9. Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/controls/lib/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/controls/lib/AGENTS.md                   # 0 missing paths
python3 .probe/volt_scan.py --hotspot selfdrive/controls/lib                    # refresh section 7
```
