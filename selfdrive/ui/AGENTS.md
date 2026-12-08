# selfdrive/ui — the on-device UI (NanoVG software render + Qt shell)

Part of the [root AGENTS.md](../../AGENTS.md) doc set · tree `tw-dev @ 1d01e1e7fc`.
Scope: `selfdrive/ui/*` (top level). The Qt widgets live in
[`selfdrive/ui/qt/AGENTS.md`](qt/AGENTS.md), settings in [`selfdrive/ui/qt/offroad/AGENTS.md`](qt/offroad/AGENTS.md).

## Overview

Two rendering systems share one state struct. `ui.cc` reads cereal + Params at `UI_FREQ` and fills
`UIScene`; `paint.cc` draws that struct with NanoVG every frame; Qt (`qt/`) draws widgets on top and
owns touch. Everything Volt/MADS specific is data-driven from Python — the car port publishes
`carState` fields, the UI renders them and writes Params back on tap. **There is no C++ car logic**:
`car_is_ev` decides which EV gauges exist, and it is auto-detected, never hand-set.

## File map

| File | Lines | Role |
| --- | --- | --- |
| `main.cc` | 28 | Qt entry point: `initApp`, `MainWindow` from `qt/window.h`, `setMainWindow`, event filter. No UI logic. |
| `ui.h` | 681 | All shared types: `Rect` (:83), `Alert` (:96), `typedef enum UIMeasure` (:188), `typedef struct UIScene` (:335), `typedef struct UIState` (:587), `class QUIState` (:623), `class Device` (:647, brightness/wake). |
| `ui.cc` | 1249 | The state machine: `update_state` (:311) reads cereal + Params, `update_params` (:974), `update_vision` (:983), `update_status` (:1002), `QUIState::QUIState` (:1117, SubMaster topics), `QUIState::update` (:1140, the tick), `Device` (:1160-1230). |
| `paint.h` | 11 | The draw API: `ui_draw`, `ui_draw_image`, `ui_draw_rect`, `ui_fill_rect`, `ui_nvg_init`, `ui_resize`. |
| `paint.cc` | 4456 | All NanoVG drawing. Entry `ui_draw` (:4237) → `ui_draw_vision` (:4189) → header/measures/power meter/leads/buttons. `ui_nvg_init` (:4325), `ui_resize` (:4422). |
| `soundd.cc` | 150 | Standalone `_soundd` program: maps `controlsState.alertSound` to a sound file. Alert text/sound originate in Python (`selfdrive/controls/lib/events.py`). |
| `SConscript` | — | Builds `_ui` (from `main.cc ui.cc paint.cc qt/*.cc nanovg`), `_soundd`, `qt/text`, `qt/spinner`, `qt_widgets` lib, installers, and `replay` (see the `qt_src` list). |
| `qt/` | — | Qt shell: window stack, home, onroad, sidebar, maps, widgets, offroad screens → [`selfdrive/ui/qt/AGENTS.md`](qt/AGENTS.md). |
| `tests/` | — | `tests/test_sounds.py`, `tests/test_sound_stability.py`, `tests/cycle_offroad_alerts.py` (alert/sound coverage). |
| `installer/`, `replay/`, `soundd/`, `spinner/`, `text/`, `ui/` | — | Build outputs / helper dirs (`ui/`, `text/` and `spinner/` are compiled binaries, not sources). |

## Data flow

1. `QUIState::QUIState` (`ui.cc:1117`) subscribes: `modelV2`, `controlsState`, `liveCalibration`,
   `deviceState`, `roadCameraState`, `liveMapData`, `pandaState`, `carParams`,
   `driverMonitoringState`, `sensorEvents`, **`carState`**, `radarState`, `liveLocationKalman`,
   `ubloxGnss`, `gpsLocationExternal`, `longitudinalPlan`, `lateralPlan`, `liveParameters`,
   `liveWeatherData` (`ui.cc:1118-1121`).
2. `QUIState::update` (`ui.cc:1140`) runs `update_params` → `update_sockets` → `update_state` →
   `update_status` → `update_vision`, then emits `uiUpdate(ui_state)`. Timer is `1000 / UI_FREQ` ms
   offroad and **0** onroad (`ui.cc:1153`) — onroad cadence is driven by vision frames.
3. `update_state` (`ui.cc:311`) polls Params at 10 Hz (`paramsCheckFreq = 0.1`, `ui.h:485`) and
   decodes cereal into `UIScene`.
4. Qt paints: `NvgWindow::paintGL` (`qt/onroad.cc:243`) calls `ui_draw` (`paint.cc:4237`);
   `resizeGL` calls `ui_resize`. Touch arrives in `HomeWindow::mousePressEvent` (`qt/home.cc`) and
   `OnroadWidget::mousePressEvent` (`qt/onroad.cc:88`), which hit-test `Rect`s that `paint.cc`
   published into the scene. **The Rects are the touch API** — a draw site that forgets to set its
   rect is untappable, and one that leaves a stale rect swallows taps.

## Volt-specific sites

| What | Where | Notes |
| --- | --- | --- |
| EV identity | `car_is_ev` (`ui.h:399`); auto-set from `carState.hvbWattage != 0.0` (`ui.cc:494`), persisted with `Params().putBool("CarIsEV", true)` (`ui.cc:496`), re-read at `ui.cc:365` | One-way latch: once a car reports HVB wattage it is an EV until `CarIsEV` is cleared by hand. Feeds `CarState.is_ev` on the Python side (see [`selfdrive/car/gm/AGENTS.md`](../car/gm/AGENTS.md)). |
| EV-only measures gate | `EVMeasures` (`ui.h:446-463`): `EV_FORCE`, `EV_POWER(_HP)`, `REGEN_FORCE`, `REGEN_POWER(_HP)`, `HVB_VOLTAGE` + `HVB_CURRENT` + `HVB_WATTAGE` + `HVB_WATTVOLT`, `EV_EFF_*`, `EV_CONSUM_*`, `EV_BOTH_NOW`, `EV_OBSERVED_DRIVETRAIN_EFF` (`ui.h:298-301` are the HVB block) | On a non-EV the tap-cycler skips these (`qt/home.cc:125-137`); on the Volt they are selectable in every slot. |
| HVB / efficiency | HVB cases read `carState` getters `getHvbVoltage`, `getHvbCurrent`, `getHvbWattage` (e.g. `HVB_VOLTAGE` `paint.cc:2535`); trip/5-mile efficiency math in `ui.cc:498-520` (`ev_eff_*`, `ui.h:490-498`), persisted to `EVConsumption5Mi` / `EVConsumptionTripkWh` | Reset path: `MetricResetSwitch` zeroes them (`ui.cc:1055-1062`) — driven by `MET_reset_trip_metrics` in op_params. |
| Power meter | `ui_draw_vision_power_meter` (`paint.cc:3496`): 4 stacked series from the `carState` power getters `getIcePower`, `getEvPower`, `getBrakePower`, `getRegenPower` (`paint.cc:3518-3521`), EV bar + ICE-only-when-`engineRPM>0` bar (`paint.cc:3543`, `:3583`), regen/brake bars, kW/hp readout from `-getHvbWattage()` (`paint.cc:3700-3706`) | `power_max {75, 100, 100, 55}` [kW] for ICE/EV/brake/regen (`ui.h:421`) — **the comment states these are Volt numbers** (149 hp EV, 101 hp motor, 55-60 kW regen, 3.5 m/s² at 45 mph). They auto-grow when more power is observed; smoothing is `power_meter_ema_k = 0.2` (`ui.h:425`, `paint.cc:3528`) ← op param `MET_power_meter_smoothing_factor`. |
| One-pedal / MADS badge | `one_pedal_fade` (`ui.h:534`) ramps from `controlsState.getMadsEnabled()` (`ui.cc:940-952`); drawn by `ui_draw_vision_maxspeed` (`paint.cc:801-826`) as the `one_pedal_mode` / `MADS` icon, extra ring when lead braking is on (`paint.cc:816-825`) | Tap rect `one_pedal_touch_rect` (`paint.cc:812`) is honoured in `qt/onroad.cc:103`; the toggle itself lives in `qt/home.cc`. Colors keyed to `getMadsLeadBrakingActive` / `getOnePedalModeTemporary` / `getOnePedalModeActive` (`paint.cc:802`). |
| Engine-temp gauges | `ENGINE_RPM_TEMPC` (`paint.cc:2310`), `ENGINE_RPM_TEMPF` (`:2336`), `COOLANT_TEMPC` (`:2362`), `COOLANT_TEMPF` (`:2385`); the green band is `50 ≤ temp < 66` °C (`paint.cc:2323`, `:2372`) and `122 ≤ temp < 151` °F (`paint.cc:2349`, `:2395`) | Comments at those four lines read “**Volt keeps engine temp between 50-65 when cold outside**” — the band is tuned to the Volt's ICE duty cycle, and the whole cell renders "OFF" while `engineRPM == 0 && temp < 55` (`paint.cc:2314`). |
| Brake / regen indicator | `ui_draw_vision_brake` (`paint.cc:3727`): `brake_percent` 0-50 = engine/regen, 51-100 = friction (`paint.cc:3729-3730`, value from Params `FrictionBrakePercent` at `ui.cc:1036`) | The 0-50 half is what shows Volt regen braking; the car port computes the percent (see the gm doc). |
| Lane lines / lane positioning | `ui_draw_vision_lane_lines` (`paint.cc:611`): alpha = `int(scene.lane_line_probs[i] * 180.)` (`paint.cc:619`); road edges are drawn only when `!scene.lateralPlan.lanelessModeStatus` (`paint.cc:622`) | No lane lines means a transparent overlay by design — the lane-position (Left/Center/Right, opt-in without lines: `selfdrive/controls/lib/AGENTS.md` §5.1) indication is the **planned** path diverging from the model path, not the overlay, so the alpha gate needs no change. |
| MADS-adjacent toggles | `onePedalModeActive ← MADSOnePedalMode`, `onePedalModeSimple ← !MADSLeadBraking`, `visionBrakingEnabled ← TurnVisionControl`, `mapBrakingEnabled ← TurnSpeedControl` (`ui.cc:339-344`) | All four are read only when `DisableDisengageOnGas` is on (`ui.cc:339`) — one-pedal UI is meaningless with gas-pedal disengagement. |
| Torque-control flag | `is_using_torque_control` from `carParams.lateralTuning.which() == TORQUE` (`ui.cc:849`) | True on the Volt's default tune; drives measure/debug presentation. |

## Params touched (read unless noted)

`CarIsEV` (also **written**, `ui.cc:496`), `MADSOnePedalMode`, `MADSLeadBraking`,
`DisableDisengageOnGas`, `TurnVisionControl`, `TurnSpeedControl`, `AccelMode`, `AccelModeButton`,
`DynamicFollow`, `DynamicFollowToggle`, `FrictionBrakePercent`, `LanePosition(Enabled)`,
`LanelessMode`, `MeasureConfigNum`, `MeasureSlot00`…`MeasureSlot09` (read `ui.cc:360-364`,
**written** by tap cycling `qt/home.cc:152`, count `ui.cc:1080-1091`), `LowOverheadMode`,
`AutoBrightness`, `PrintCurrentSpeed`, `SpeedLimitControl`, `ScreenDimMode`, `PrintLeadInfo`,
`PrintAdjacentLeadSpeeds`, `AdjacentPaths`, `EUSpeedLimitStyle`, `ShowDebugUI`, `BrakeIndicator`,
`WeatherDisplayEnabled` + `WeatherDisplayMode`, `TripDistance`, `EVConsumption5Mi`, `EVConsumptionTripkWh`,
`MetricResetSwitch` (**written** `ui.cc:1055`), `IsMetric`, `EnableWideCamera`.

**op_params coupling:** the metric pickers are op params `MET_00`…`MET_09`
(`common/op_params.py:751-769`), whose `allowed_vals` are produced by parsing the **C enum text** of
`selfdrive/ui/ui.h` — `UI_DOT_H_PATH = '/data/openpilot/selfdrive/ui/ui.h'`
(`common/op_params.py:74`), `parse_UIMeasure_enum` (`common/op_params.py:75`), `UI_METRICS`
(`common/op_params.py:93`) — bridged into the UI through `param_param='MeasureSlotNN'`. Consequence:
**reordering/renaming `UIMeasure` in `ui.h:188-333` silently renumbers every `MET_*` default and
every persisted `MeasureSlotNN` value.** Also `MET_reset_trip_metrics` ↔ `MetricResetSwitch` and
`MET_power_meter_smoothing_factor` → `power_meter_ema_k`. Details in [`common/AGENTS.md`](../../common/AGENTS.md).

## Hotspots (git)

`selfdrive/ui` is quiet compared to the control code: **3 commits since 2024-01-01**
(`git log --oneline --since=2024-01-01 -- selfdrive/ui | wc -l`), newest `e6da9e4e08` 2025-06-27
“(opt-in) pause MADS lateral on regen paddle press”. Per-file: `ui.cc` 2, `ui.h` 1, `paint.cc` 1.
So UI edits are rare, large, and feature-named — and the EV/one-pedal machinery above is
essentially frozen: **read it before changing it, it has no recent churn to learn from.**

## Gotchas / invariants

- **`ui.h` is a parsed interface, not just a header** (see op_params coupling above). Add new
  measures at the end, before `NUM_MEASURES` (`ui.h:331`).
- `paint.cc:910` `ui_draw_measures` is one ~2300-line function (`:910`-`:3280`) with a `switch`
  over `UIMeasure`; every case writes `name`/`unit`/`val`/colors and falls through to a common
  draw tail — keep the contract.
- Touch: `paint.cc` publishes rects into `scene`, `qt/onroad.cc:92-110` lists them in `ignorePress`,
  and `qt/home.cc` acts on them. Adding a control means touching all three.
- `CarIsEV` is a latch: `car_is_ev = car_state.getHvbWattage() != 0.0` (`ui.cc:494`) auto-writes the
  param (`:496`) and is sticky (`:498`), so an ICE car keeps EV measures until it is deleted.
  Non-EV cars also get `MeasureSlotXX` rewritten 100–130 frames after start (`ui.cc:366-380`).
- `MADSOnePedalMode`, `MADSLeadBraking`, `TurnVisionControl`, `TurnSpeedControl` are read **only**
  when `DisableDisengageOnGas` is on (`ui.cc:339-343`) while taps keep writing them
  (`../ui/qt/home.cc:180-220`): a setting can look enabled on-road and be inert.
- `power_max` (`ui.h:421`) has **no writer** — "these go up if more power is observed" is
  aspirational; scaling is the fixed Volt baseline `{75, 100, 100, 55}` kW (`paint.cc:3546`).
- `ui_draw` renders the vision scene only when `scene.started && vipc_client->connected`
  (`paint.cc:4238`); offroad the Qt widgets are the whole UI. `paintGL` logs `slow frame time`
  above 66 ms (`qt/onroad.cc:246-249`).
- No Python imports, no car-specific branches, no tuning constants here — car data arrives via cereal, behavior via Params.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/ui/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/ui/AGENTS.md                   # 0 missing paths
grep -c "case UIMeasure::" selfdrive/ui/paint.cc                      # measure cases (136)
grep -n "Volt keeps engine temp" selfdrive/ui/paint.cc                # 4 engine-temp band sites
```
