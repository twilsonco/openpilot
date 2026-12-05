# selfdrive/ui/qt — the Qt shell: window stack, on-road widget, home screen, widgets

Part of the [root AGENTS.md](../../../AGENTS.md) doc set · tree `tw-dev @ 1d01e1e7fc`.
Scope: `selfdrive/ui/qt/*` (this file) · settings panels in [`selfdrive/ui/qt/offroad/AGENTS.md`](offroad/AGENTS.md) ·
the NanoVG layer in [`selfdrive/ui/AGENTS.md`](../AGENTS.md).

## Overview

Qt wraps the NanoVG canvas: `Window`/`NvgWindow` (`window.h:14`, `onroad.h:31`) own the GL surface,
`OnroadWidget` shows the on-road UI and camera, `HomeWindow` shows everything off-road, and
`widgets/` provides the reusable controls that the settings panels are built from. All of them read a
**single global** `QUIState::ui_state` published by `selfdrive/ui/ui.cc`, and all of them write
settings back through `Params().put…` — Qt never talks to controlsd directly. The one place the
screen mutates driving behaviour is by flipping `Params` keys (`home.cc:203-223`).

## File map

| File | Lines | Role |
| --- | --- | --- |
| `window.cc` + `window.h` | 94 / 28 | `Window` base (`window.h:14`) and `MainWindow` (`window.h:23`): the on-road/off-road widget stack, `setMainWindow`, `MainWindow` close handling. Instantiated by `selfdrive/ui/main.cc`. |
| `onroad.cc` + `onroad.h` | 253 / 75 | `NvgWindow` (`onroad.h:31`) — the NanoVG host: `paintGL` (`onroad.cc:243`) calls `ui_draw` (`../paint.cc:4237`), `resizeGL` calls `ui_resize`, `mousePressEvent` (`onroad.cc:88`) sets `screen_tapped*`. `OnroadWidget` (`onroad.h:43`) adds the camera view + driver camera; `OnroadAlert` (`onroad.h:63`) the alert overlay. `ignorePress` (`onroad.cc:100-106`) swallows taps that land on a `../paint.cc` touch rect — incl. `one_pedal_touch_rect` (`onroad.cc:103`). Frame-time warning at `onroad.cc:246-249` (>66 ms). |
| `home.cc` + `home.h` | 477 / 65 | `HomeWindow` (`home.h:19`): alerts, network status, drive stats, the MADS/one-pedal/accel-mode **tap targets**, the on-road text row and the camera preview. `HomeWindow::mousePressEvent` (from `:203`) is where on-screen taps become `Params` writes. |
| `sidebar.cc` + `sidebar.h` | 129 / 55 | Settings sidebar (tab buttons + close), driven by `SettingsWindow`. |
| `text.cc` | 64 | Standalone `text` binary (font/text metrics) built by `selfdrive/ui/SConscript`; no header. |
| `spinner.cc` (+ `spinner.h`) | 119 | Standalone boot spinner built as `spinner` by `selfdrive/ui/SConscript`; committed output `spinner_aarch64`. |
| `util.cc` + `util.h` | 122 / 45 | `initApp`, `setPath`, `getenv` helpers, `openqsi`, SVG/pixmap cache and `Rect`-style helpers shared by the whole Qt tree. |
| `api.cc` + `api.h` | 133 / 49 | `Api` singleton (`api.h:26`) + `UIStatus`/`UIResponse` (`api.h:34`) over offroad/networkmanager.h — the local JSON-RPC surface for external tools. |
| offroad/networkmanager.h | 37 | `NetworkManager` D-Bus/QtNetwork interface used by `api.cc` and `offroad/networking.cc`. |
| `qt_window.h` | 34 | Shared window declarations (`MainWindow`, `setMainWindow`) included by `selfdrive/ui/main.cc` and `window.cc`. |
| `request_repeater.cc` + `request_repeater.h` | 27 / 15 | `RequestRepeater` — caches a `QNetworkRequest` + reply so a panel can re-poll without re-sending. |
| `widgets/controls.h` + `widgets/controls.cc` | 139 / 119 | The control vocabulary every panel uses: `LabelControl`, `TextControl`, `ToggleControl`, `ParamControl` (`widgets/controls.h:87`), `ButtonControl`, `EnableOnlyButtonControl`, `ArgoButtonControl`, `HeaderControl`, `DividerControl`, `StatusControl`. See [`selfdrive/ui/qt/offroad/AGENTS.md`](offroad/AGENTS.md) for `ParamControl`. |
| `widgets/toggle.h` + `widgets/toggle.cc` | 44 / 83 | `Toggle` widget (the on-screen switch) and `ToggleRow`. |
| `widgets/input.h` + `widgets/input.cc` | 70 / 260 | `TextInput` with the on-screen keyboard (`widgets/keyboard.cc`). |
| `widgets/keyboard.h` + `widgets/keyboard.cc` | 38 / 160 | On-screen keyboard widget. |
| `widgets/cameraview.h` + `widgets/cameraview.cc` | 48 / 256 | `CameraView` / `DriverView` — FFmpeg/V4L2 preview used on the home screen and in onboarding. |
| `widgets/drive_stats.h` + `widgets/drive_stats.cc` | 25 / 97 | Drive stats card (distance/time/away) reading `Params` counters. |
| `widgets/offroad_alerts.h` + `widgets/offroad_alerts.cc` | 42 / 106 | `OffroadAlerts` + `AlertItem` — the off-road alert list (immersion, thermal, …). |
| `widgets/prime.cc` + `widgets/prime.h` | 299 / 58 | Prime/registration flow widgets (`Api`, pairing code, QR). |
| `widgets/scrollview.h` + `widgets/scrollview.cc` | 12 / 47 | `ScrollView` — the frame `SettingsWindow` puts each panel in. |
| `widgets/ssh_keys.cc` + `widgets/ssh_keys.h` | 66 / 34 | SSH-key upload/enable widgets (used by `offroad/networking.cc`). |
| `offroad/` | — | Settings + onboarding + networking + drive view → [`selfdrive/ui/qt/offroad/AGENTS.md`](offroad/AGENTS.md). |
| `maps/` | — | `maps/map.cc` (823), `maps/map_helpers.cc`, `maps/map_settings.cc`, `maps/set_destination.py` — the navigation panel (`MapPanel`, added by `SettingsWindow` at `offroad/settings.cc:619`). |
| `setup/` | — | First-boot flow: `setup/setup.cc` (366), `setup/updater.cc` (175), `setup/reset.cc` (116). |

## Where the Volt shows up in Qt

| Touch point | Citation | Behaviour |
| --- | --- | --- |
| The only EV branch in this directory | `home.cc:125` `if (!QUIState::ui_state.scene.car_is_ev){` | Inside the measure-tap cycler: on a non-EV the EV-only `MeasureSlot` entries are skipped (plus the duplicate-metric de-dupe at `:126-137`), so on the Volt **every** EV metric is selectable. `car_is_ev` itself is set in `selfdrive/ui/ui.cc:365` / auto-latched at `:494-498`. |
| Coasting tap target | `home.cc:203-210` | Tapping the max-speed area (`scene.maxspeed_touch_rect`, guarded by `one_pedal_fade <= 0.`) writes `Params().putBool("CoastingActive", …)` (`home.cc:208`). Read by `selfdrive/car/gm/carstate.py`. |
| One-pedal tap target | `home.cc:212-219` | Tapping `scene.one_pedal_touch_rect` toggles `Params().putBool("MADSOnePedalMode", …)` (`home.cc:217`) — the same key the regen paddle double-press writes in `selfdrive/car/gm/carstate.py`. |
| Accel-mode tap target | `home.cc:221-223` | Cycles `Params().put("AccelMode", (n+1) % 3)` — the 3 accels the Volt torque/long tune uses. |
| Tap-rect plumbing | `onroad.cc:100-106` (incl. `one_pedal_touch_rect` at `:103`) | Rects are **published by `../paint.cc`** and consumed here; a new control needs `../paint.cc` + `onroad.cc` + `home.cc` (see [`selfdrive/ui/AGENTS.md`](../AGENTS.md)). |

## Build

`selfdrive/ui/SConscript` compiles this tree into the `_ui` extension and the standalone
`qt/text` / `spinner` (`text_aarch64`, `text_larch64`, `spinner_aarch64`, `spinner_larch64` are committed build outputs) programs (built for `aarch64`/`larch64`), plus the `qt_widgets` library.
Qt sources are listed in `qt_src` there — a new `.cc` must be added to that list.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/ui/qt/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/ui/qt/AGENTS.md                   # 0 missing paths
ls selfdrive/ui/qt/*.cc selfdrive/ui/qt/*.h | wc -l                     # 20 top-level files, all above
grep -rn "car_is_ev" selfdrive/ui/qt/ | wc -l                           # 1 (home.cc:125)
grep -c "new ParamControl" selfdrive/ui/qt/offroad/settings.cc          # 60 → offroad/AGENTS.md
```
