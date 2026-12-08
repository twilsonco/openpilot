# selfdrive/car/ — Generic car-interface layer (top-level files)

## Overview

**Scope:** the files **directly in** `selfdrive/car/` — the brand-agnostic interface/fingerprint layer every car
port plugs into. Brand directories have their own docs: [`gm/AGENTS.md`](gm/AGENTS.md).
**Target vehicle:** Chevy Volt — `CAR.VOLT` (`selfdrive/car/gm/values.py:85`), `CAR.VOLT18`
(`selfdrive/car/gm/values.py:86`). Fork `tw-dev`. Budget ≤125 lines.

**Fork footprint (git, author `twilsonco@gmail.com`, full history):** only two top-level files are
fork-modified — `interfaces.py` (45 commits, 22 since 2023: the hottest) and `car_helpers.py` (6 commits, all
2022). `__init__.py`, `fingerprints.py`, `fw_versions.py`, `isotp_parallel_query.py`, `vin.py`: **0** commits
by me; only `interfaces.py` was touched by anyone since 2023.

## Data Flow

`selfdrive/controls/controlsd.py:129` `get_one_can` → `selfdrive/controls/controlsd.py:131` `get_car()`
(`car_helpers.py:180`) → `fingerprint()` (`car_helpers.py:90`): VIN + FW query (`car_helpers.py:110-111`),
`match_fw_to_car` (`car_helpers.py:113`), CAN-message elimination over buses 0/1 (`car_helpers.py:122`,
`fingerprints.py:48`) → `interfaces[candidate]` (`car_helpers.py:210`, built by the walk at `car_helpers.py:63-82`) →
`CarInterface.get_params` (`interfaces.py:141`; Volt impl `selfdrive/car/gm/interface.py:312`) → instance
(`car_helpers.py:217`). Base-class hooks called back per frame: `interfaces.py:133`/`:137` accel hooks ←
`selfdrive/controls/controlsd.py:807`/`:902`; `interfaces.py:245` `create_common_events` ←
`selfdrive/car/gm/interface.py:702`; `interfaces.py:351` `update_speed_kf` ←
`selfdrive/car/gm/carstate.py:277`; `interfaces.py:129` `get_ff_nn` ←
`selfdrive/controls/lib/latcontrol_torque.py:116`.

## Files

| File | Lines | Role | Volt / fork notes |
| --- | --- | --- | --- |
| `interfaces.py` | 408 | `FluxModel` (`:32`), `CarInterfaceBase` (`:97`), `RadarInterfaceBase` (`:315`), `CarStateBase` (`:329`), `get_std_params` (`:206`), `create_common_events` (`:245`) | **45 fork commits** — MADS, NNFF, `cruiseMain` gating, accel-limit hooks |
| `car_helpers.py` | 217 | fingerprint + selection: `get_startup_event` (`:17`), `get_one_can` (`:35`), `load_interfaces` (`:42`), `_get_interface_names` (`:63`), `interfaces` (`:82`), `fingerprint` (`:90`), `get_car` (`:180`) | **6 fork commits** — `RECHECK_CANDIDATES` (`:178`), `FORCE_VOLT` (`:179`) |
| `__init__.py` | 123 | `STD_CARGO_KG` (`:5`), `gen_empty_fingerprint` (`:8`, buses 0-3), `scale_rot_inertia`/`scale_tire_stiffness` (`:26`,`:32`), `dbc_dict` (`:43`), `apply_std_steer_torque_limits` (`:47`), `apply_toyota_steer_torque_limits` (`:67`), `crc8_pedal` (`:87`), `create_gas_command` (`:101`), `make_can_msg` (`:122`) | upstream; Volt consumers `selfdrive/car/gm/interface.py:13,356`, `selfdrive/car/gm/carcontroller.py:136`, `selfdrive/car/gm/carstate.py:664` |
| `fingerprints.py` | 80 | `get_attr_from_cars` (`:5`), `FW_VERSIONS`/`_FINGERPRINTS` (`:37-38`), `_DEBUG_ADDRESS` 1880 (`:40`), `is_valid_for_fingerprint` (`:42`), `eliminate_incompatible_cars` (`:48`), `all_known_cars` (`:73`), `all_legacy_fingerprint_cars` (`:78`) | Volt CAN tables live in the port: `selfdrive/car/gm/values.py:117` `FINGERPRINTS`, `:122` VOLT, `:127` VOLT18 |
| `fw_versions.py` | 359 | UDS/ISO-TP query + match: `build_fw_dict` (`:152`), `match_fw_to_car_fuzzy` (`:161`), `_exact` (`:206`), `match_fw_to_car` (`:238`), `get_fw_versions` (`:253`), CLI (`:312`) | aggregates per-brand `FW_VERSIONS` at `:11`; imports Toyota CAR at `:13` |
| `isotp_parallel_query.py` | 130 | `IsoTpParallelQuery` (`:12`), `__init__` w/ `response_offset=0x8`/`functional_addr` (`:13`), `rx` (`:32`), `_can_tx`/`_can_rx`/`_drain_rx` (`:46`,`:51`,`:70`), `get_data` (`:74`) | upstream; used by `vin.py` + `fw_versions.py` |
| `vin.py` | 33 | `VIN_REQUEST`/`VIN_RESPONSE`/`VIN_UNKNOWN` (`:9-11`), `get_vin(…, timeout=0.1, retry=5)` (`:14`), CLI (`:27`) | upstream; `VIN_UNKNOWN` gates cache reuse (`car_helpers.py:101`) |
| `README.MD` | 11 | stale upstream port-structure note | unmaintained — trust [`gm/AGENTS.md`](gm/AGENTS.md) |
| `selfdrive/car/tests/` | 4 | `selfdrive/car/tests/test_car_interfaces.py`, `selfdrive/car/tests/test_fw_fingerprint.py` | needs device toolchain |

## Volt-Specific Notes

- **Force-Volt (`FPVolt`).** `FORCE_VOLT = Params().get_bool("FPVolt")` (`car_helpers.py:179`) is read **once
  at import**; a non-Volt candidate is replaced by `CAR.VOLT` and the loop breaks (`car_helpers.py:191-194`).
  It forces the **2017** string, never `CAR.VOLT18`, so 2018-only behaviour (`do_sng`,
  `selfdrive/car/gm/carstate.py:92`) follows the 2017 path; real FP/VIN/FW data is dropped for selection but
  still reaches `get_params` (`car_helpers.py:211`). Needs a `controlsd` restart.
- **Repeated fingerprinting.** `get_car` re-runs `fingerprint()` while `num_matches < num_matches_min`
  (`num_matches_min = 1`, `iter_max = 4` — `car_helpers.py:185-189`) and breaks early on an exact match
  **unless** the candidate is in `RECHECK_CANDIDATES = [CAR.ESCALADE_ESV]` (`car_helpers.py:178`, `:200`) — an
  Escalade-ESV misprint workaround that also costs the Volt extra query rounds at startup.
- **`cruiseMain` gating (fork).** `create_common_events` wraps the door/seatbelt/gear/gas/steer checks in
  `if cs_out.cruiseMain:` (`interfaces.py:248`, `:285`); the Volt port sets it from `cruiseState.available`
  (`selfdrive/car/gm/carstate.py:386-388`). Events added outside the gate fire unconditionally.
- **MADS in the base class.** `MADS_enabled` (`interfaces.py:111`); the 6-entry alert carousel
  `MADS_alerts`/`MADS_alert_dur`/`MADS_alery_delay` (sic) (`interfaces.py:113-115`) emitted at
  `interfaces.py:278-279`, silenced by a screen tap (`interfaces.py:276-277` ←
  `selfdrive/controls/controlsd.py:314-316`); `disengage_on_gas = not MADS_enabled and not
  Params().get_bool("DisableDisengageOnGas")` (`interfaces.py:116`, applied `interfaces.py:270`). Alerts:
  `selfdrive/controls/lib/events.py:1225-1260`.
- **NNFF (`FluxModel`, `interfaces.py:32`).** Pure-numpy MLP from a JSON weight file: activation names are
  code (`interfaces.py:34`, `sigmoid`/`identity` `:59`,`:62`), `validate_layers` raises on unknown names
  (`interfaces.py:90`), `evaluate` zero-pads short inputs then normalises via `input_mean`/`input_std`
  (`interfaces.py:71-88`). Base `ff_nn_model` is `None` (`interfaces.py:109`); the Volt port loads
  `…/gm/models/CHEVROLET VOLT PREMIER 2017.json` (`selfdrive/car/gm/interface.py:285`) and
  `…steer angle.json` (`:293`); controllers enable NNFF only with a model
  (`selfdrive/controls/lib/latcontrol_torque.py:81`, `selfdrive/controls/lib/latcontrol_pid.py:47`).
- **Feed-forward hook contract.** Base defaults + accessors: angle `interfaces.py:149`/`:181`, torque
  `:155`/`:185`, NN `:159`,`:163`/`:189`,`:193`, torque-roll `:167`/`:201`, torque-lat-jerk `:171`/`:197`
  (default clamps negative friction to 0, `interfaces.py:172-175`). The Volt port overrides the accessors per
  fingerprint (`selfdrive/car/gm/interface.py:259,271,283,291,299,305`; Volt curves `:133,145,156,162`).
- **Accel limits.** `get_pid_accel_limits(CP, current_speed, cruise_speed, CI = None)` (`interfaces.py:133`) —
  `CI` is a fork addition, passed by `selfdrive/controls/controlsd.py:807`; base returns `ACCEL_MIN -3.5` /
  `ACCEL_MAX 2.0` (`interfaces.py:28-29`), Volt overrides (`selfdrive/car/gm/interface.py:79`).
  `calc_accel_override` (`interfaces.py:137`) returns 1.0; GM does not override. `MAX_CTRL_SPEED` `:27`.

## Params

`Params` read here: `FPVolt` (`car_helpers.py:179`), `MADSEnabled` (`interfaces.py:111`),
`DisableDisengageOnGas` (`interfaces.py:116`) — all `PERSISTENT` (`selfdrive/common/params.cc:208`, `:153`,
`:152`). Written: `CarVin` (`car_helpers.py:119`). Cache path: `CarParamsCache` (`car_helpers.py:98`;
`selfdrive/common/params.cc:137`, `CarParams` `:136`). Env: `FINGERPRINT`/`SKIP_FW_QUERY`
(`car_helpers.py:91-92`), `NO_RADAR_SLEEP` (`interfaces.py:320`). **No `opParams` in these files** — all reads
are import/init-time, so toggles are **not live**; live tuning belongs in the consumer
([`../controls/lib/AGENTS.md`](../controls/lib/AGENTS.md)).

## Hotspots (git, author `twilsonco@gmail.com`)

`interfaces.py` — 45 commits, 22 since 2023-01-01: `f5538af91a` 2025-02-23 Revert "apply mochi's
drag+rolling resistance modification…", `63fa2aa834` 2025-02-15 (that change), `e0eff7df2b` 2023-07-26 NNFF
class, `1d19f86eca` 2023-05-26 "lat_pid nnff for volt", the 2023-04-09…29 NNFF series (`57aa040e7b`,
`269553f605`, `a186428e8d`), `41a8be1d08` 2023-03-30, `e1439cc0e8` 2023-03-20 "Volt custom fit roll FF".
`car_helpers.py` — 6 commits, all 2022: `b446f32e9c` 04-23, `8a2cc5f5f9` 04-22 ("discern '17/'18 volt"),
`8554bc766a` 03-31 ("force Volt fingerprint toggle"), `bd38aaa9dc` 01-31, `df36f22698`/`75c90b7f24` 01-30.

## Rules for Editing

- Brands are discovered by walking `selfdrive/car/` and importing `<brand>/values.CAR`
  (`car_helpers.py:63-74`); `ImportError`/`IOError` is swallowed, so a directory with no `CAR` enum
  **silently contributes no models**. `selfdrive/car/gm/carstate.py` /
  `selfdrive/car/gm/carcontroller.py` are optional (`car_helpers.py:47-56`) — the classes become `None`
  (`car_helpers.py:52`,`:58`, consumed `interfaces.py:118-127`).
- Keep this layer brand-agnostic. `car_helpers.py:11` imports `selfdrive.car.gm.values.CAR` only for
  `FORCE_VOLT`/`RECHECK_CANDIDATES` — fork debt; prefer `CP`-based checks: a new top-level import here runs in
  every process that imports the car layer.
- New per-brand hook: base staticmethod + accessor default here, override in the port (pattern
  `interfaces.py:149-202` ↔ `selfdrive/car/gm/interface.py:259-309`). Hooks are called from ports **and** from
  `selfdrive/controls/controlsd.py`, so keep signatures identical (`CI=` keyword included).
- Params read at import/init are not live (`car_helpers.py:179`, `interfaces.py:111`,`:116`) — say so in the
  param description, and register new keys in `selfdrive/common/params.cc:124` in the same commit.
- Changes here hit every port: run the interface/FW tests, not just GM ones, and re-check
  `interfaces.py:248`/`:285` when touching events. Doc-sync (root `AGENTS.md` §3): update this file in the
  same commit and re-run the block below (`.probe/` is git-ignored; cite `path:line` in prose).

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict selfdrive/car/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py selfdrive/car/AGENTS.md                   # 0 missing paths
python3 .probe/volt_scan.py params selfdrive/car/interfaces.py        # Params keys cited above
python3 -c "import ast; [ast.parse(open(p).read()) for p in ['selfdrive/car/interfaces.py','selfdrive/car/car_helpers.py']]"
python3 -m pytest selfdrive/car/tests/test_car_interfaces.py -q       # SKIP: needs device toolchain
python3 -m pytest selfdrive/car/tests/test_fw_fingerprint.py -q       # SKIP: needs device toolchain
```
