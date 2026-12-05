# panda/board/safety — panda firmware safety hooks (the last line of defence)

Part of the [root AGENTS.md](../../../AGENTS.md) doc set · tree `tw-dev @ 1d01e1e7fc`. The root doc's
`DRIFT:panda/safety/`, `DRIFT:panda/safety_gm.h`, `DRIFT:panda/safety_gm_ascm.h`,
`DRIFT:panda/safety_defaults.h` and `DRIFT:safety.c` entries all point here. Tests:
`panda/tests/safety/test_gm.py`.

## Overview

Each file is one **safety model**: the hooks panda runs on every CAN frame — which messages may be sent, with
what values, and how the camera bus is forwarded. openpilot asks panda to install a model by number; for the
Volt at `selfdrive/car/gm/interface.py:315` (`safetyModel = car.CarParams.SafetyModel.gm`). Bare-metal C pulled
in by `panda/board/main.c`; registry `panda/board/safety.h:253`, `set_safety_hooks`
`panda/board/safety.h:279`. **The one place a small change can remove a safety property** — the Volt behaviour
below (regen paddle → brake, `lateral_allowed`, forwarded stock ACC) is load-bearing for MADS and the
regen/friction split. Model numbers `panda/board/safety.h:24` `SAFETY_GM 4U` / `panda/board/safety.h:35`
`SAFETY_GM_ASCM 18U` mirror `cereal.car.CarParams.SafetyModel`; the registry entries are
`panda/board/safety.h:258` `{SAFETY_GM, &gm_hooks}` and `panda/board/safety.h:274`
`{SAFETY_GM_ASCM, &gm_ascm_hooks}` — **the ASCM one is inside `#ifdef ALLOW_DEBUG`**
(`panda/board/safety.h:268-276`), absent from release builds. Includes: `panda/board/safety.h:8` then
`:9`; hooks are `.init`/`.rx`/`.tx`/`.tx_lin`/`.fwd` from `panda/board/safety_declarations.h`.

## Files (14)

`safety_gm.h` (442 L, **the GM/Volt model**), `safety_gm_ascm.h` (43 L, ASCM-side forwarding),
`panda/board/safety/safety_defaults.h` (73 L: `default_rx_hook` `:6`, `nooutput_init` `:13` /
`nooutput_tx_hook` `:20` / `nooutput_hooks` `:38`, `alloutput_init` `:48` / `alloutput_tx_hook` `:55` /
`alloutput_hooks` `:67`) — plus one file per other OEM (`safety_chrysler.h`, `safety_elm327.h`,
`safety_ford.h`, `safety_honda.h`, `safety_hyundai.h`, `safety_mazda.h`, `safety_nissan.h`,
`safety_subaru.h`, `safety_tesla.h`, `safety_toyota.h`, `safety_volkswagen.h`).

## `safety_gm.h` — the model the Volt uses

**Limits are a table, not defines.** `GM_LIMIT` (`:14-24`) + `GM_LIMITS[]` (`:26-50`), indexed by
`gm_safety_param` (`:52`) via the macros at `:61-69`; the Volt runs **param 0** (stored at `:407`).

| Field | param 0 “Default” (`:28-38`) | param 1 “Trucks” (`:39-49`) |
| --- | --- | --- |
| `GM_MAX_STEER` | **300** (`:29`) | 600 (`:40`) |
| `GM_MAX_RT_DELTA` | 256 | 319 |
| `GM_MAX_RATE_UP` / `_DOWN` | 36 / 36 | 36 / 36 |
| `GM_DRIVER_TORQUE_ALLOWANCE` / `_FACTOR` | 100 / 4 | 100 / 4 |
| `GM_MAX_GAS` / `GM_MAX_REGEN` / `GM_MAX_BRAKE` | **4095** (`:35`) / **1404** (`:36`) / **500** (`:37`) | 4095 / 1404 / 500 (`:46-48`) |

`GM_MAX_STEER 300` pairs with `CarControllerParams.STEER_MAX = 300` (`selfdrive/car/gm/values.py:12`),
`GM_MAX_REGEN 1404` with `MAX_ACC_REGEN = 1404` (`selfdrive/car/gm/values.py:44`); firmware `GM_MAX_BRAKE 500`
is **looser** than the port's `MAX_BRAKE = 350` (`selfdrive/car/gm/values.py:33`) — firmware is the guardrail,
Python is the tuning. Also `GM_RT_INTERVAL = 250000` µs (`:71`), `GM_GAS_INTERCEPTOR_THRESHOLD = 458` (`:72`),
`GM_GET_INTERCEPTOR` (`:73`).

**Allow-lists.** `GM_TX_MSGS` (`:75`): bus 0 (PT) `384` LKASteeringCmd, `1033`/`1034` keepalives, `715`
GasRegenCmd, `880`, `512` GasInterceptor, `789` FrictionBrake, `800`; bus 1 (obs) `161`, `774`, `776`, `784`;
bus 2 (chassis) `789`; bus 3 (gmlan) `0x104c006c`, `0x10400060`. `gm_addr_checks` (`:81-87`), RX bus 0 only
(`:95`): `388` PSCMStatus, `842` wheel speed, `481` SteeringButton, `241` ECMEngineStatus, `452`
AcceleratorPedal2, all 100 ms.

**`gm_rx_hook` (`:91`) — what sets `controls_allowed`.** `388` driver torque → `update_sample` (`:98`); `842` →
`vehicle_moving` (`:107`); `481` LKA button sets `controls_allowed` **and** `lateral_allowed` (`:114-120`),
buttons 2/3 (resume/set) set both while 6 (cancel) clears `controls_allowed` and keeps `lateral_allowed`
(`:123-131`); `201` ACC main-on rising edge enables / falling edge disables both (`:141-152`); `241` brake
pedal `>= 15` (`:157`); `452` gas `>= 40` plus `gas_pressed_slight` on any non-zero (`:163`); `513` gas
interceptor (`:178`); `generic_rx_checks(addr == 384)` (`:190`). Volt / MADS — the regen paddle (`:170`):

```c
if (addr == 189) {   // EBCMRegenPaddle — EV-only message, present on the Volt
  brake_pressed = controls_allowed && GET_BYTE(to_push, 0) & 0x20U;
}
```

Pulling the paddle while engaged reaches panda as a brake press, latching controls off: the firmware half of
the one-pedal/regen gestures in [`selfdrive/car/gm/AGENTS.md`](../../../selfdrive/car/gm/AGENTS.md).
**Fork-specific `lateral_allowed`:** upstream has only `controls_allowed`; here steering can stay enabled while
longitudinal control is disallowed (`:114-120`, `:123-131`, `:141-152`, init in `gm_init`) — that is what lets
MADS autosteer run without ACC. Grep before removing it.

**`gm_tx_hook` (`:202`) — the actuator gates.** Allow-list `:207`; pedal latch `:213-219`
(`brake_pressed_prev && vehicle_moving`, plus `gas_pressed_prev` unless `UNSAFE_DISABLE_DISENGAGE_ON_GAS`).
`512` GasInterceptor (`:221-227`): bytes 0-1 must be zero when control is not allowed. `789`
EBCMFrictionBrake (`:230-242`): decodes `(0x1000 - raw) & 0xFFF`, blocks non-zero braking unless
`current_controls_allowed || lateral_allowed`, **blocks all braking on `gas_pressed_slight`**, blocks
`brake > GM_MAX_BRAKE`. `384` ASCMLKASteeringCmd (`:244-303`): `max_limit_check(±GM_MAX_STEER)` (`:254`) +
`driver_limit_check(...)` (`:257`); the real-time rate check is **commented out** (`:266`, “Reenable after
finding better numbers”); torque forced to 0 when control is not allowed; **13 ms minimum inter-frame gap**
(`:296`). `715` ASCMGasRegenCmd (`:308-325`): with longitudinal control off the value must equal
`GM_MAX_REGEN` (stock sends full regen when disengaged), the apply bit is blocked unless `controls_allowed`,
`gas_regen > GM_MAX_GAS` is blocked.

**`gm_fwd_hook` (`:367`) + camera validation (`:334`).** Bus 0 → `gm_camera_bus`; camera bus → bus 0 blocking
`384` (stock LKA). `is_acc_msg` is hardcoded `false` (`:393-394`) so **stock ACC messages are forwarded** — the
hook that keeps stock ACC usable alongside openpilot steering. `gm_validate_camera` (`:334-364`) requires
4-byte `384` frames from the camera bus, stops forwarding on `1120`/`784`/`309`/`192` or after 3 s of silence.
`gm_init` (`:406-431`): `gm_camera_bus = 2` with a harness relay; `HARNESS_STATUS_NC` (OBD/giraffe) → bus 1
and forwarding disabled (`:415-421`).

## `safety_gm_ascm.h` — ASCM-side panda (43 lines, debug builds only)
`gm_ascm_fwd_hook` (`panda/board/safety/safety_gm_ascm.h:4`): bus 0 → 2, blocking `0x152`/`0x154` (stock ASCM
LKA) **unless the supercruise bit** (`GET_BYTE(to_fwd, 4) & 0x10`, bit 36, `:16-19`); remaps
`0x151`/`0x153`/`0x314` by +1 (`:25-26`) so OBD-injected commands reach the actuator on the addresses EPS
expects; bus 2 → 0 (`:30-32`). Hooks `:37-43` = `nooutput_init` + `default_rx_hook` + `alloutput_tx_hook`
(`panda/board/safety/safety_defaults.h:48`, `:6`, `:55`). Two-panda harness option — the Volt uses `SAFETY_GM`.

## Rules
1. Changes here require `panda/tests/safety/test_gm.py` **and** re-checking `selfdrive/car/gm/values.py` (300
   steer, 1404 regen stay consistent). A new TX message needs a `GM_TX_MSGS` (`:75`) entry **and** a builder in
   `selfdrive/car/gm/gmcan.py`, or panda silently drops it.
2. `lateral_allowed`, the `addr == 189` paddle rule and forwarded-ACC are fork features — removing one is a
   behaviour change, not cleanup. Keep firmware limits ≥ the port's: tuning in Python, guardrails here.

## Verify

```bash
python3 .probe/volt_scan.py --refs --strict panda/board/safety/AGENTS.md   # 0 bad citations
python3 .probe/pathcheck.py panda/board/safety/AGENTS.md                   # 0 missing paths
ls panda/board/safety/*.h | wc -l                                          # 14 files
grep -n "SAFETY_GM" panda/board/safety.h                                   # :24, :35, :258, :274
grep -n "GM_MAX_STEER = \|addr == 189" panda/board/safety/safety_gm.h      # 300 :29, 600 :40, 189 :170
python3 -m pytest panda/tests/safety/test_gm.py -q                         # needs libpanda/panda
```
