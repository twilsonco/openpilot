# selfdrive/ui/qt/offroad — the off-road window: settings panels, onboarding, networking

Part of the [root AGENTS.md](../../../../AGENTS.md) doc set · tree `tw-dev @ 1d01e1e7fc`.
Widget classes: `../widgets/controls.h` · on-road UI: [`selfdrive/ui/AGENTS.md`](../../AGENTS.md) · param
registry: [`common/AGENTS.md`](../../../../common/AGENTS.md).

## Overview

Everything shown while the car is off. `SettingsWindow` (`settings.h:51`, built at `settings.cc:572`) is a
sidebar + `QStackedWidget` of **Device**, **Network**, **Toggles**, **Software** (`settings.cc:612-616`)
and **Navigation** under `ENABLE_MAPS` (`settings.cc:618-620`). This is the **user-facing end of the
parameter pipeline**: a `ParamControl` toggle's only job is `params.putBool(key, state)`
(`../widgets/controls.h:126`), so every row here is the UI half of a key registered in
`common/params.py` (or `selfdrive/common/params.cc`) and read back by controlsd, the GM port,
`selfdrive/ui/ui.cc` — or the live-tune system in `common/op_params.py`.

## File map

| File | Lines | Role |
| --- | --- | --- |
| `settings.h` / `settings.cc` | 72 / 686 | `DevicePanel` (`settings.h:16`), `TogglesPanel` (`:25`), `SoftwarePanel` (`:31`), `SettingsWindow` (`:51`). Constructors: `TogglesPanel` `settings.cc:28`, `DevicePanel` `:365`, `SoftwarePanel` `:472` (`showEvent` `:518`, `updateLabels` `:522`), `network_panel()` `:538`, `SettingsWindow` `:572` (`showEvent` `:567`, `hideEvent` `:682`). |
| `onboarding.h` / `onboarding.cc` | 131 / 205 | `TrainingGuide` (`onboarding.h:12`), `TermsPage` (`:83`), `DeclinePage` (`:102`), `OnboardingWindow` (`:115`); loads `selfdrive/ui/qt/offroad/text_view.qml` at `onboarding.cc:85`. |
| `text_view.qml` | 47 | QML body for the training-guide text. |
| `networking.h` / `networking.cc` | 76 / 321 | `WifiUI` (`networking.h:13`), `AdvancedNetworking` (`:34`), `Networking` (`:53`) — the Network panel (`network_panel()` `settings.cc:538`). |
| `wifiManager.h` / `wifiManager.cc` | 103 / 528 | `Network` (`wifiManager.h:28`) + `WifiManager` (`:36`) — wpa_supplicant plumbing, built by `selfdrive/ui/SConscript:28`. |
| `networkmanager.h` | 37 | Freedesktop NetworkManager D-Bus path/interface constants (`networkmanager.h:18-26`). |
| `driverview.h` / `driverview.cc` | 48 / 101 | `DriverViewScene` (`driverview.h:10`) + `DriverViewWindow` (`:32`) — driver-camera preview opened from the Device panel via `DevicePanel::showDriverView` (`settings.h:20`). |

## `ParamControl` — the widget contract (read before adding a setting)

`ParamControl` (`../widgets/controls.h:119`) extends `ToggleControl` (`:96`); its first constructor
argument is the **param key**, `toggleFlipped` → `params.putBool(key, state)` (`:126`), and `showEvent`
re-syncs from `params.getBool(key)` (`:130-133`). So: it is **boolean-only** (numbers need
`ToggleControl` + custom code, or an `opParams` entry); the key must exist in `common/params.py` and
nothing validates the string, so a typo silently creates an orphan param file; and the description
string is the only in-car documentation of a parameter (`settings.cc:55-59`) — keep it true.
`TogglesPanel` appends all rows into one flat scrolling list (`settings.cc:28-363`).

### ⚠️ Known fork bug (found while writing this doc — not fixed here)

`settings.cc:121` and `settings.cc:126` pass the *display title* as the key:

```cpp
toggles.append(new ParamControl("TurnSpeedControl ⚠️ Tap me! ⚠️", ...
toggles.append(new ParamControl("SpeedLimitControl ⚠️ Tap me! ⚠️", ...
```

so they write `TurnSpeedControl ⚠️ Tap me! ⚠️` / `SpeedLimitControl ⚠️ Tap me! ⚠️`, while every consumer
reads the clean name — `selfdrive/controls/lib/turn_speed_controller.py:45`,
`selfdrive/controls/lib/speed_limit_controller.py:200`, `selfdrive/ui/ui.cc:343`,
`selfdrive/ui/qt/home.cc:185`. Toggling those two rows has no effect on controlsd; the on-road tap
paths (`selfdrive/ui/qt/home.cc:185-198`) write the clean key, which is why the feature appears to
work. Fix = pass the clean key and move the warning into the title argument.

## The 58 keyed toggles in `settings.cc` (line · key)

All rows are appended by `TogglesPanel` into one flat list (`settings.cc:28-363` is the surface).

| Group | Rows | Notes |
| --- | --- | --- |
| **MADS / GM (Volt-facing)** | `55` `MADSEnabled` · `60` `MADSLeadBraking` · `65` `MADSOnePedalMode` · `70` `MADSPauseBlinkerSteering` · `75` `MADSRegenPaddleSteeringPause` | Their descriptions are the canonical document of the MADS gestures (ACC-distance button → lead braking; regen-paddle double-press → one-pedal; tap the MADS icon). Icons `icon_car_MADS.png` / `icon_car_pedal.png`. |
| **Live tuning** | `81` `OPParamsLiveTuneEnabled` · `87` `OPParamsLateralOverride` · `93` `OPParamsLongitudinalOverride` · `99` `OPParamsReset` | Gate the `opParams` override path in `selfdrive/car/gm/interface.py:525` and `:596` (see [`selfdrive/car/gm/AGENTS.md`](../../../car/gm/AGENTS.md)). |
| **Longitudinal / driving** | `33` `OpenpilotEnabledToggle` · `50` `DisableDisengageOnGas` · `105` `LongRangeLeadsEnabled` · `111` `ExtendedRadar` · `116` `TurnVisionControl` · `121` `TurnSpeedControl` *(bugged key)* · `126` `SpeedLimitControl` *(bugged key)* · `131` `EUSpeedLimitStyle` · `136` `SpeedLimitPercOffset` · `141` `ReverseSpeedAdjust` · `146` `CruiseSpeedOffset` · `161` `AccelModeButton` · `166` `DynamicFollowToggle` · `176` `GMAutoHold` | `AccelModeButton` writes `AccelMode`, read by `selfdrive/car/gm/carstate.py`; `GMAutoHold` is the GM/Volt auto-hold port. |
| **Volt / EV drivetrain** | `151` `LanePositionEnabled` · `156` `AutoAutoLanePosition` · `171` `NudgelessLaneChange` · `181` `Coasting` · `186` `CoastingBrakeOverSpeed` · `191` `CoastingDL` · `196` `RegenBraking` · `201` `BrakeIndicator` | `Coasting*` + `RegenBraking`: `Coasting`/`CoastingActive`/`CoastingDL` toggle the D/L coast path in `selfdrive/car/gm/carstate.py`, which publishes `carState.coastingActive` for the planner-level dual-MPC coasting (`selfdrive/controls/lib/longitudinal_planner.py` §6); `CoastingBrakeOverSpeed` is read by the planner; `RegenBraking` disables cruise friction braking in the GM controller; `BrakeIndicator` is the EV regen/friction split bar. |
| **Lateral / controls** | `282` `EnableTorqueControl` · `288` `EnableNNFF` · `295` `IsLdwEnabled` | `EnableTorqueControl` selects the gm torque tune (`selfdrive/car/gm/interface.py:364`); `EnableNNFF` selects the Flux NN feed-forward (`selfdrive/car/gm/interface.py:351`). |
| **Vehicle / fleet** | `45` `MetricResetSwitch` · `216` `IgnoreMissingNVME` · `221` `GrayPandaSupport` · `226` `FPVolt` · `236` `WeatherDisplayEnabled` · `241` `WeatherSafetyEnabled` · `300` `IsRHD` · `305` `IsMetric` · `329` `EndToEndToggle` · `335` `HandsOnWheelMonitoring` | `FPVolt` is the Volt fingerprint-debug switch: it forces the Volt fingerprint during development. |
| **UI / camera / logging** | `39` `DisableUpdates` · `206` `CustomSounds` · `211` `SilentEngageDisengage` · `231` `LowOverheadMode` · `246` `AutoBrightness` · `251` `ColorPath` · `256` `AlternateColors` · `261` `AdjacentPaths` · `266` `PrintCurrentSpeed` · `271` `PrintLeadInfo` · `276` `PrintAdjacentLeadSpeeds` · `311` `UploadRaw` · `317` `DisableOnroadUploads` · `323` `RecordFront` · `340` `ShowDebugUI` · `347` `NavSettingTime24h` | On-screen debug read-outs (`Print*`, `ShowDebugUI`) are the fastest way to see the state the GM port computed. |

`MADS*`, `AccelMode`, `FollowLevel`, `EnableNNFF`, `EnableTorqueControl` are all consumed by the GM port; `CoastingBrakeOverSpeed` and opParam `MISC_coasting_speed_over` by the longitudinal planner — cross-index: [`common/AGENTS.md`](../../../../common/AGENTS.md).

## Where to add a setting

1. Register the key in `common/params.py` (bool → `ParamControl` works as-is), then append a row in
   `TogglesPanel`: `toggles.append(new ParamControl("Key", "Title", "Description", "../assets/…png", this));`
   — key first, **no spaces in the key** (see the bug above).
2. For a live-tunable number, add it to `fork_params` in `common/op_params.py` instead: it appears in the
   live-tune screen with no Qt code (the `MeasureSlot*` group is the exception — it needs the
   `selfdrive/ui/ui.h` mirror, see [`selfdrive/ui/AGENTS.md`](../../AGENTS.md)).
3. On-road controls are not here: NanoVG touch rects in `selfdrive/ui/paint.cc`, consumed by
   `selfdrive/ui/qt/home.cc:203-223` and `selfdrive/ui/qt/onroad.cc:100-106`.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/ui/qt/offroad/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/ui/qt/offroad/AGENTS.md                   # 0 missing paths
ls selfdrive/ui/qt/offroad/ | wc -l                                             # 13 entries
grep -c 'new ParamControl' selfdrive/ui/qt/offroad/settings.cc                  # 60 rows
grep -o 'new ParamControl("[A-Za-z0-9_]*"' selfdrive/ui/qt/offroad/settings.cc | sort -u | wc -l   # 58 clean keys
grep -n 'new ParamControl("[A-Za-z0-9_]* ' selfdrive/ui/qt/offroad/settings.cc  # 2 bugged rows: 121, 126
```
