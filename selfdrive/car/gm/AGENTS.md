# selfdrive/car/gm — GM car port (Volt-focused)

> Parent: [`AGENTS.md`](../../../AGENTS.md) · Related: [`selfdrive/controls/AGENTS.md`](../../controls/AGENTS.md),
> [`selfdrive/controls/lib/AGENTS.md`](../../controls/lib/AGENTS.md), [`selfdrive/ui/AGENTS.md`](../../ui/AGENTS.md)
> Tree stamp: `tw-dev` @ `1d01e1e7fc` — every citation is `path:line` + symbol; re-check with
> `python3 .probe/volt_scan.py --refs --strict selfdrive/car/gm/AGENTS.md`.

**Scope.** The GM vehicle port: fingerprinting, CAN rx → `CarState`, CarParams/tuning,
steering feedforward, and CAN tx for gas/regen, friction brake, LKA torque, dash and ADAS
keepalives. It runs inside `controlsd` (lateral/longitudinal) and `radard` (radar), is driven
once per control frame (100 Hz) by `selfdrive/car/interfaces.py`, and must never command
outside the ceilings enforced in `panda/board/safety/safety_gm.h`.

## Overview — Volt relevance

- `CAR.VOLT` = "CHEVROLET VOLT PREMIER 2017" (`values.py:85`) and `CAR.VOLT18` = "…2018"
  (`values.py:86`) are 2 of the 11 GM platforms here; the whole EV feature set keys off
  `self.is_ev` (`carstate.py:91`) = `car_fingerprint in [CAR.VOLT, CAR.VOLT18]`.
- `self.do_sng` (`carstate.py:92`) is **2017-only** (`== CAR.VOLT`): suppresses ACC auto-resume
  at full stop, see `CS.do_sng` (`carcontroller.py:359`).
- Volt-only DBC: regen paddle, HV battery, EV gear shifter — `CAR.VOLT18` (`carstate.py:681`)
  adds 4 signals + 3 checks to the powertrain parser.
- Every steering feedforward used by Volt is Volt-specific: `get_steer_feedforward_volt`
  (`interface.py:133`), `get_steer_feedforward_volt_torque` (`interface.py:145`),
  `get_steer_feedforward_torque_roll_volt` (`interface.py:156`),
  `get_steer_feedforward_torque_lat_jerk_volt` (`interface.py:162`), plus 2 NNFF models.
- Gas and regen share one signal (`ASCMGasRegenCmd`), so longitudinal control is EV-physics
  coupled: `update_gas_brake_threshold` (`values.py:75`) rewrites the gas/brake lookups per
  frame from `EV_GAS_BRAKE_THRESHOLD_ICE_V` (`values.py:72`) when the ICE is running.

## File map

- `interface.py` (853 L, 406 commits) — CarParams + tuning + feedforward + events. Key:
  `CarInterface` (`interface.py:61`), `get_pid_accel_limits` (`interface.py:79`),
  `get_params` (`interface.py:312`), `update` (`interface.py:618`), `apply` (`interface.py:818`).
- `carstate.py` (729 L, 241 commits) — rx decode + EV telemetry + MADS state + power physics.
  Key: `CarState` (`carstate.py:46`), `ev_regen_accel` (`carstate.py:42`),
  `GEAR_SHIFTER2` (`carstate.py:32`), `update` (`carstate.py:253`),
  `get_can_parser` (`carstate.py:623`), `get_chassis_can_parser` (`carstate.py:704`),
  `get_loopback_can_parser` (`carstate.py:703`).
- `carcontroller.py` (412 L, 246 commits) — tx side. Key: `CarController` (`carcontroller.py:48`),
  `update` (`carcontroller.py:115`), `ONE_PEDAL_ALLOWED_GEARS` (`carcontroller.py:46`).
- `values.py` (177 L, 78 commits) — constants only. Key: `CarControllerParams` (`values.py:10`),
  `CAR` (`values.py:83`), `CanBus` (`values.py:110`), `FINGERPRINTS` (`values.py:117`),
  `STEER_THRESHOLD` (`values.py:175`), `DBC` (`values.py:177`).
- `radar_interface.py` (188 L, 25 commits) — LRR (+optional VOACC vision) objects on bus 1.
  Key: `create_radar_can_parser` (`radar_interface.py:26`), `RadarInterface` (`radar_interface.py:65`).
- `gmcan.py` (129 L, 13 commits) — stateless CAN packers, no platform branches:
  `create_steering_control` (`gmcan.py:3`), `create_adas_keepalive` (`gmcan.py:14`),
  `create_gas_regen_command` (`gmcan.py:18`), `create_friction_brake_command` (`gmcan.py:37`),
  `create_acc_dashboard_command` (`gmcan.py:65`), `create_lka_icon_command` (`gmcan.py:116`).
- `models/` — 6 NNFF FluxModel JSONs, 3 platforms × {torque, steer-angle}; the Volt torque model
  has 14 commits, its steer-angle twin only 1.
- `__init__.py` (1 L, empty) — package marker enabling `from selfdrive.car.gm import gmcan`.

## Data flow

```
 CAN bus 0 POWERTRAIN ──cp───────┐                gmcan.create_* ──► bus 0  ASCMLKASteeringCmd
 CAN bus 2 CHASSIS    ──cp_chassis├► CarState.update() ─► CarState.out ─► CarController.update()
 CAN bus 128 LOOPBACK ──cp_loopback┘  (carstate.py:253)                    (carcontroller.py:115)
        │                                                        ▲
        │                CarInterface.update() ──► CarEvents ────┤  actuators from controlsd
        └──────────────► (interface.py:618)  ──► car.CarState ───┘  gmcan.create_* ──► bus 1 ADAS
                                                                    gmcan.create_* ──► bus 3 LKA icon
```

| Bus (`CanBus`, `values.py:110`) | Out (from this dir) | In (Volt-only) |
|---|---|---|
| 0 POWERTRAIN | LKA torque, gas/regen, friction brake, dash ACC, keepalives | regen paddle, HVB V/I, PRNDL2 |
| 1 OBSTACLE | ADAS time/steering/speed status, headlight keepalive | LRR tracks (+VOACC) |
| 2 CHASSIS | `EBCMFrictionBrakeCmd` | friction brake pressure, park assist |
| 3 SW_GMLAN | LKA icon | — |
| 128 LOOPBACK | (echo of our own LKA cmd → counter) | `ASCMLKASteeringCmd` |

## Volt-specific sites

| Location | What it does |
|---|---|
| `self.is_ev` (`carstate.py:91`) | Gate for every EV path (regen paddle, HVB, one-pedal, coast) |
| `self.do_sng` (`carstate.py:92`) | 2017 Volt only: no ACC auto-resume from full stop |
| `self.coasting_dl_enabled` (`carstate.py:136`) | `is_ev` and `Params("CoastingDL")` — D/L coast control; toggle block (`carstate.py:547-560`) publishes `ret.coastingActive`, consumed by the planner-level dual-MPC coasting ([`selfdrive/controls/lib/AGENTS.md`](../../controls/lib/AGENTS.md) §6) — no actuator-level scaling remains in `carcontroller.py` |
| `self.hvb_wattage_bp` (`carstate.py:192`) | `[0., 53.]` kW → brake-indicator scale (HV saturation) |
| `self.hvb_wattage` (`carstate.py:54`) | FirstOrderFilter of HVB V·I, alpha from `MET_power_meter_smoothing_factor` |
| `pt_cp.vl["EBCMRegenPaddle"]` (`carstate.py:399`) | Regen paddle → `ret.regenPaddlePressed` (`carstate.py:400`) |
| `BECMBatteryVoltageCurrent` (`carstate.py:401`) | HVB current/voltage → `ret.hvbVoltage`/`hvbCurrent`/`hvbWattage` (`carstate.py:404`) |
| one-pedal double-press toggle (`carstate.py:416`) | Double-press paddle ≤ `MADS_OP_one_pedal_max_toggle_speed_mph` → `put_nonblocking` (`carstate.py:419`) |
| temporary one-pedal / one-time stop (`carstate.py:424`) | Hold paddle below `REGEN_PADDLE_STOP_SPEED` → one-time stop |
| `CAR.VOLT18` parser block (`carstate.py:681`) | Volt-only signals; checks at (`carstate.py:688`) |
| `candidate in [CAR.VOLT` (`interface.py:353`) | Volt geometry: mass 1607 kg, wheelbase 2.69, steerRatio 17.7, `centerToFront = 0.45 * ret.wheelbase` (`interface.py:362`), delay 0.18 |
| `FluxModel` torque NNFF (`interface.py:285`) | NNFF torque model; steer-angle twin at (`interface.py:293`) — both absolute install paths |
| `EventName.regenPaddleSteeringPaused` (`interface.py:723`) | Regen paddle held → pause MADS steering |
| Revert to regular auto-hold after one-time stop (`interface.py:843`) | Stopped + paddle released ≥1 s + `autoHold` → clears temporary one-pedal so a paddle tap releases brakes |
| auto-hold release on paddle (`interface.py:854`) | Paddle release + `autoHold` → release and creep smoothly |
| `self.params.update_gas_brake_threshold` (`carcontroller.py:164`) | Per-frame gas↔regen brake threshold (ICE-aware, one-pedal variant `carcontroller.py:162`) |
| `ONE_PEDAL_ALLOWED_GEARS` (`carcontroller.py:46`) | One-pedal PID only in LOW / REGEN_PADDLE_LOW / REGEN_PADDLE_DRIVE |
| `CS.hvb_wattage.x` (`carcontroller.py:311`) | Brake-percent UI estimate from HV saturation (also `carcontroller.py:307`, `carcontroller.py:313`) |
| `car_fingerprint not in (CAR.VOLT` (`radar_interface.py:27`) | Radar-present whitelist; returns None for Lacrosse/Regal/BoltEUV |

## Params / op_params touched (this dir)

- Params (C registry `selfdrive/common/params.cc`, read via `common/params.py`):
  `MADSEnabled`, `MADSAutosteerEnabled` (written `interface.py:669`), `MADSOnePedalMode`
  (written `carstate.py:419`), `MADSRegenPaddleSteeringPause` (`carstate.py:111`),
  `MADSLeadBraking`, `MADSPauseBlinkerSteering`, `GMAutoHold`, `Coasting`, `CoastingActive`,
  `CoastingDL`, `CoastingBrakeOverSpeed`, `RegenBraking`, `FollowLevel`, `AccelMode`,
  `BrakeIndicator`, `EnableTorqueControl` (`interface.py:364`), `EnableNNFF` (`interface.py:351`),
  `OPParamsLateralOverride` (`interface.py:525`), `ExtendedRadar` (`radar_interface.py:70`).
- op_params (registry `common/op_params.py`, editor `opparams.py`):
  `MADS_OP_*` (one-pedal decel/rate limits — `carcontroller.py:98`),
  `MADS_lead_braking_min_lead_dist_m` (lead-closer-than-X force of MADS lead braking with one-time-stop
  decel floor — `carcontroller.py:172`),
  `MET_power_meter_smoothing_factor` (`carstate.py:54`, `:216`),
  `TUNE_LONG_gas_overlap_cutoff` (→ global `GAS_PRESSED_THRESHOLD`, `carstate.py:29`),
  `TUNE_LAT_min_steer_speed_mph` (`carcontroller.py:61`), `TUNE_LAT_type` and the `TUNE_LAT_*`
  controller families via the override block (`interface.py:525`), plus `TUNE_LONG_kp`,
  `TUNE_LONG_ki`, `TUNE_LONG_kd` (`carcontroller.py:110`).
- Refresh cadence: `update_op_params` (`carstate.py:217`) at init + on demand;
  `update_op_params` (`carcontroller.py:90`) every 48 frames; Params polled at 1 Hz
  (`params_check_freq` `carstate.py:131`).

## Hotspots (git)

- Dir: 804 commits. Last 5: `1b530d1678` 2026-06-09 CC cancel cancels autohold + one-time
  one-pedal stop · `36ac73ade0` 2025-07-13 lower high-speed assumed regen for dynamic
  gas/brake threshold · `2eb16e9d02` 2025-07-13 revert brake command rate limiting ·
  `e6da9e4e08` 2025-06-27 (opt-in) pause MADS lateral on regen paddle press ·
  `23dad949d7` 2025-02-23 low-speed brake command rate limits.
- Hottest: `interface.py` 406 · `carcontroller.py` 246 · `carstate.py` 241 · `values.py` 78 ·
  `radar_interface.py` 25 · `gmcan.py` 13 · `models/CHEVROLET VOLT PREMIER 2017.json` 14.
- Last touch: `carstate.py`/`radar_interface.py` 2025-06-27, `gmcan.py` 2022-06-22 (stable).

## Gotchas / invariants

- **One gas/regen signal.** `create_gas_regen_command` (`gmcan.py:18`) carries throttle *and*
  regen: `GAS_LOOKUP_V` (`values.py:46`) = `[MAX_ACC_REGEN 1404, ZERO_GAS 2048, MAX_GAS 4095]`.
  Anything below 2048 is regen, so a gas/brake overlap faults the ECM — that is why
  `apply` sets `pause_long_on_gas_press` (`interface.py:825`) instead of commanding gas+brake.
- **`GAS_PRESSED_THRESHOLD` is a module global** mutated at runtime by op_params
  (`carstate.py:29`) and imported by `selfdrive/controls/lib/longcontrol.py` — never cache it.
- **NNFF model paths are absolute** install-path strings (`interface.py:285`,
  `interface.py:293`), not repo-relative: a checkout outside the install dir loads nothing.
- **LKA counter must be continuous.** GM EPS faults on a counter gap: the counter is derived
  from the panda loopback echo (`carstate.py:356`) and incremented as
  `(CS.lka_steering_cmd_counter + 1) % 4` — do not send from two places.
- **Steering is rate-limited in two layers**: `STEER_DELTA_UP` / `STEER_DELTA_DOWN` are
  `@property` lookups on speed *and* future curvature (`values.py:58`), then
  `apply_std_steer_torque_limits` (`carcontroller.py:136`) applies driver-override logic,
  with `STEER_MAX` (`values.py:12`) = 300 — the panda ceiling is `GM_MAX_STEER` 300 (600 for
  the trucks param). Raising one without the other gets silently clamped.
- **Brake ceilings**: `MAX_BRAKE` (`values.py:33`) = 350 can be raised to ~418 by
  `update_gas_brake_threshold` (`values.py:75`); panda allows `GM_MAX_BRAKE` 500, regen
  `GM_MAX_REGEN` 1404 = `MAX_ACC_REGEN` (`values.py:44`).
- **`BOLT_EUV` is EV in name only here**: `is_ev` (`carstate.py:91`) lists only the two VOLTs,
  so the Bolt EVUV has no regen-paddle/HVB path; do not assume `is_ev` means "EV car".
- Volt-only DBC frames (189 `EBCMRegenPaddle`, 501 `ECMPRDNL2`, 711
  `BECMBatteryVoltageCurrent`) are **not** in the Volt fingerprint's non-EV siblings — a
  fingerprint mismatch silently disables the whole EV feature set.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/car/gm/AGENTS.md   # 0 bad citations, 0 symbol mismatches
python3 .probe/pathcheck.py selfdrive/car/gm/AGENTS.md                   # 0 missing paths
python3 .probe/volt_scan.py --hotspot selfdrive/car/gm                   # refresh the Hotspots section
python3 -c "import selfdrive.car.gm.interface, selfdrive.car.gm.carcontroller"   # syntax/import
```

Touching gas/regen/brake/steer ceilings here requires a matching check in
`panda/board/safety/safety_gm.h` (see [`panda/board/safety/AGENTS.md`](../../../panda/board/safety/AGENTS.md)).
