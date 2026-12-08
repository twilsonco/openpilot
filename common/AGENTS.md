# common — the two configuration planes: `op_params` (fork tuning) and `Params` (persistent keys)

Part of the [root AGENTS.md](../AGENTS.md) doc set · tree `tw-dev @ 1d01e1e7fc`.
Scope: `common/*`. Small directory, highest blast radius: every process imports it.

## Overview

This fork configures itself twice over. **op_params** (`common/op_params.py`) is a fork-native
registry of **211 tuning knobs** with type/range validation, a change history and near-live reload,
edited by the `opparams.py` TUI at the repo root. **Params** (`common/params.py` → Cython →
`selfdrive/common/params.cc`) is upstream's persistent key→value store (one file per key under
`/data/params/d`), shared by C++ and Python; app toggles live there. An op param can **write through**
to a `Params` key (`param_param`, `common/op_params.py:131`). Every knob named in the gm/controls
docs is defined here.

## File map

| File | Lines | Role |
| --- | --- | --- |
| `common/op_params.py` | 1056 | The tuning plane: `class Param` (:116), `class opParams` (:306), registry `self.fork_params` (:329-791, **211 entries**), history/import helpers. |
| `opparams.py` (repo root, 540 L) | — | The editor: `class opEdit` (`opparams.py:11`). `python3 opparams.py` = TUI, `--dump` = every key. Lives outside `common/`. |
| `common/params.py` + `common/params_pyx.pyx` (+ `common/params_pxd.pxd`) | 24 / 118 | Thin Python re-export + CLI (`python3 -m common.params KEY [VAL]`), and the Cython `Params` binding: `ParamKeyType` (`PERSISTENT`, `CLEAR_ON_MANAGER_START`, `CLEAR_ON_PANDA_DISCONNECT`, `CLEAR_ON_IGNITION_ON` + `CLEAR_ON_IGNITION_OFF`, `ALL`, :12-19), `keys`, `UnknownKeyName`, `put_nonblocking`. |
| `common/filter_simple.py` | 35 | `FirstOrderFilter` (+`SecondOrderFilter`) with `rate_up`/`rate_down`/`min_val`/`max_val` — used by the Volt port for HVB wattage and efficiency smoothing. |
| `common/numpy_fast.py` + `common/realtime.py` | 29 / 86 | `clip`, `interp`, `mean`, `sign`, `int_rnd` (pure Python, **no numpy on device** — every car-port lookup table runs through `interp`); `DT_CTRL = 0.01` (`realtime.py:13`, controlsd loop), `DT_MDL = 0.05` (:14), `sec_since_boot`, `rate_limit`, `Priority`, `watchdog_kick`. |
| `common/transformations/`, `common/kalman/`, `common/api/` | — | Math packages (lat/lon ↔ xyz, euler/quaternion), Kalman libs, remote-API helpers (all packages, not modules). |
| `common/basedir.py` (gives `BASEDIR`, walked up one level at `op_params.py:27`), `colors.py`, `dict_helpers.py`, `differentiator.py`, `ffi_wrapper.py`, `file_helpers.py`, `gpio.py`, `integrator.py`, `lazy_property.py`, `logging_extra.py` (235, log handlers), `profiler.py`, `spinner.py`, `stat_live.py`, `string_helpers.py`, `text_window.py`, `timeout.py`, `window.py`, `xattr.py`, `clock.pyx`, `numpy_helpers.py`, `cython_hacks.py`, `travis_checker.py` | — | Utilities. Cloud logging is `selfdrive/swaglog.py`, not `common/`. |

## The `Param` contract (`common/op_params.py:117-136`)

```python
Param(default, allowed_types=[], description=None, *, static=False, live=False, hidden=False,
      allowed_vals=[], min_val=None, max_val=None, is_common=False, param_param='',
      param_param_use_ord=False, unit='', linked_op_param_check_param='',
      param_param_read_on_startup=False, show_op_param='', show_op_param_check_val=None,
      fake_live=False)
```
- **Refresh modes** (docstring `common/op_params.py:308-321`): `live=True` → refreshes within a
  second and shows in opEdit's *Live* section; `static=True` → cached, never re-read, so the
  **process must restart**; neither → refreshed ~every 10 s while `.get()` is called. `fake_live`
  (:125, "param is live but only read on OP startup", :147) is the escape hatch for static knobs.
- Non-static params are polled by a background thread (`_get_thread`, :150); the reader must call
  `.get()` inside its own loop to see edits — the gm pattern is `update_op_params()`
  (`../selfdrive/car/gm/carcontroller.py:90`, `../selfdrive/car/gm/carstate.py:217`).
- Validation: `type_is_valid` (:160), `value_is_valid` (:168, honours `allowed_vals`),
  `clip_val`/`value_clipped` (:174/:183, `min_val`/`max_val`) — writes are clipped, and
  `opParams.put` (`:885`) refuses invalid values. `show_op_param` + `show_op_param_check_val`
  (:138-139) gate visibility in the editor (shown only when a master switch matches); `hidden=True`
  hides a knob entirely.
- **Storage:** one file per key in `community/params/` (`PARAMS_DIR`, :28); history is
  `community/op_params_history.csv` (:34) written by `write_history` (:51), columns at :36-42.
  Legacy `/data/openpilot/op_params.json` (:30) is imported once into `PARAMS_DIR` by
  `_import_params` (:294) and marked `.imported` (:29) — **values survive updates and can shadow
  new defaults**.
- **Bridge to `Params`:** 15 params declare a non-empty `param_param`; `put_params` (:905) writes
  `/data/params/d/<KEY>` (`PARAM_PARAMS_DIR`, :32), `param_param_use_ord` writes the **index** in
  `allowed_vals`, `param_param_read_on_startup` pulls the `Params` value in at boot. All ten
  `MET_00`…`MET_09` UI-measure params use it (`:768-786` → `MeasureSlot00`…`09`).
- `self.fork_params` is grouped by `# --- section ---` comments; 108 of the 211 keys are
  `TUNE_*`/`MADS_*`/`COAST*`/`VOLT*`. Prefix new knobs by subsystem (`TUNE_LAT_*` — see
  `TUNE_LAT_type` :583, whose description documents the Volt default tune — `TUNE_LONG_*`, `MADS_*`,
  `VTC_*`, `STOCK_VTC_*`, `TSC_*`, `MET_*`, `LP_*`, `MISC_*`). The 18 `LP_*` lane-position keys sit at
  `:330`-`:332` (camera / path offsets) and `:522`-`:546`; the eight no-laneline lane-position knobs
  (`LP_offset_ignore_laneline_prob` `:534` … `LP_auto_auto_ignore_laneline_prob` `:546`) all default to
  today's behaviour and are documented in [`selfdrive/controls/lib/AGENTS.md`](../selfdrive/controls/lib/AGENTS.md) §5.1.
- `common/op_params.py:74` `UI_DOT_H_PATH = '/data/openpilot/selfdrive/ui/ui.h'` is parsed by
  `parse_UIMeasure_enum` (:75, `try`/`except` → `[]`) into `UI_METRICS` (:93) and used as
  `allowed_vals` for `MET_00`…`MET_09` — **`selfdrive/ui/ui.h` is a parsed interface**, and the
  device-absolute path means `UI_METRICS` is empty on a dev machine.

## `Params` — the persistent plane

- Registry is C++: **`selfdrive/common/params.cc` (174 keys)** + `selfdrive/common/params.h`,
  exposed to Python by `common/params_pyx.pyx`. Adding a persistent key **requires a rebuild**; the
  CLI in `common/params.py` validates keys against the compiled registry.
- Volt/fork keys (`selfdrive/common/params.cc`): `CarIsEV` :139, `EnableTorqueControl` :145,
  `EnableNNFF` :146, `DisableDisengageOnGas` :152, `MADSAutosteerEnabled` :154, `EVConsumption5Mi`
  :158, `MetricResetSwitch` :168, `EVDriveTrainEfficiency` :169, `FrictionBrakePercent` :173,
  `FPVolt` :208, `OPParamsLongitudinalOverride` :210, `OPParamsLateralOverride` :211,
  `MeasureConfigNum` :215, `MeasureSlot00` :216 … `MeasureSlot09` :225, `AccelMode` :259,
  `CoastingActive` :261, `CoastingDL` :262, `MADSOnePedalMode` :268, `MADSLeadBraking` :269 — all
  `PERSISTENT`.
- API: `Params().get(key)` (bytes), plus `get_bool`, `get_int`, `get_float`, `put`,
  `put_nonblocking` (background thread — the pattern used by the car port and
  `selfdrive/controls/lib/events.py`), `remove`. Unknown keys raise `UnknownKeyName`.
- **Tuning goes in `op_params.py`; toggles/state go in `Params`.** Do not add car-specific Volt
  branching to `common/` — car data belongs in `selfdrive/car/gm/`, the knob (with a Volt default)
  belongs in `fork_params`.

## Hotspots (git)

`common/op_params.py` is by far the busiest file here — every tuning change lands in its `TUNE_*` /
`MADS_*` blocks (`MADS_op_params` 706e3e7c05, `latControlTorqueParameter update` c619819998,
`feat(latctrl): add steering-angle-based roll feedforward` eb3455f68b). `realtime.py`, `numpy_fast.py`
and `filter_simple.py` are effectively frozen. Expect rebase conflicts in `self.fork_params`.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict common/AGENTS.md    # 0 bad citations
python3 .probe/pathcheck.py common/AGENTS.md                    # 0 missing paths
grep -c '{"' selfdrive/common/params.cc                          # 174 persistent keys
python3 -m pytest common/tests/test_params.py -q               # Params backend
```
