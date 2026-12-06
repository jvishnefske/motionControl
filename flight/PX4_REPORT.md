# Validating `flight/` against real PX4 and real Gazebo

Everything in `flight/` had previously been exercised only against its Rust
stand-ins (plus a real QGroundControl attached to the Rust autopilot). No real
PX4 and no real Gazebo had ever run, so every PX4-facing assumption in
`flight-mav` and `flight-launch` was inference from reading the PX4 sources.

This is what happened when they were actually run.

**Result: all 16 preset × airframe × mission combinations pass**, including
`full-stack` (real PX4 + real Gazebo Harmonic + real QGroundControl + the real
middleware over Zenoh). Seven bugs were found and fixed. Five assumptions were
checked and held exactly.

## What ran

| | |
|---|---|
| Host | NixOS 26.05 (`nixpkgs` `0dc498bf`), x86-64, 20 cores / 62 GB |
| PX4 | `v1.18.0`, tag object `e148285b`, commit `935addf1d6`, submodules recursive |
| PX4 build | `make px4_sitl` in `nix develop ./flight#px4` → `build/px4_sitl_default/bin/px4`, 59.8 MB, with `gz_bridge` linked and all 9 `gz_plugins` built |
| Gazebo | gz-sim **8.15.0** (Harmonic), gz-transport 13.6.0, gz-msgs 10.4.0, sdformat 14.9.0, from `nix-ros-overlay` `c1b3e6b7` |
| QGroundControl | nixpkgs `qgroundcontrol` 4.4.5, headless under `xvfb-run` |
| Middleware | `jvishnefske/middleware` `ac0b741`, unchanged as required, Zenoh 1.x |
| Rust | 1.100.0 (`rust-overlay` `8771c4ab`) |
| `flight/` base commit | `3accc0f`, branch `px4-verify` |

Nix inputs added: `nix-ros-overlay` (`c1b3e6b7`), which pulls `rosdistro`,
`flake-utils` and `systems`. `nixpkgs`, `rust-overlay` and the `middleware`
pin are untouched.

### Baseline before any change

`cargo test --workspace`: **46 passed, 2 ignored**. `cargo clippy --workspace
--all-targets -- -D warnings`: clean. After this work: **51 passed, 4 ignored**,
clippy still clean.

## Bugs found and fixed

### 1. The `flight/` workspace could not be built or tested at all

`cargo test --workspace` failed immediately with `can't find crate for 'std'`.
The repository root's `.cargo/config.toml` sets `[build] target =
"thumbv7em-none-eabihf"` for the printer firmware, and cargo walks *up* from the
invocation directory, so every cargo command inside `flight/` tried to
cross-compile a host-only workspace to bare-metal ARM.

**Fix** — `flight/.cargo/config.toml` pinning `[build] target =
"x86_64-unknown-linux-gnu"`. This is why the documented `cargo test --workspace`
in `flight/README.md` and `just test` had never worked from inside `flight/`.

### 2. Fixed-wing missions were rejected at upload: `MAV_MISSION_INVALID_PARAM5_X`

The first real fixed-wing run failed in 4 seconds, before arming.

PX4 v1.18 added a strict per-command parameter mask
(`src/modules/mavlink/mavlink_command_params.hpp`). `NAV_RETURN_TO_LAUNCH`'s
entry is

```c
{   20, 0x00, 0x00 }, // NAV_RETURN_TO_LAUNCH:         no params
```

— *no* parameters, so all seven must be "unset". Two things went wrong:

* The harness sent the RTL item with `x = 0, y = 0`. For an int-frame item PX4
  only accepts `INT32_MAX`/`INT32_MIN` as "unset" (`int_param_is_unset`); `0`
  is a perfectly good latitude, so param 5 was rejected.
* More fundamentally, the item was sent in `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`.
  PX4 branches on the frame (`mavlink_mission.cpp:1468`) and the only `case
  MAV_CMD_NAV_RETURN_TO_LAUNCH` lives in the `MAV_FRAME_MISSION` branch
  (`:1765`). In a global frame RTL falls through to `default:` and returns
  `MAV_MISSION_UNSUPPORTED` — so fixing only the sentinels would have swapped
  one rejection for another.

**Fix** — `mission_item_int` now chooses the frame per item: positional items
keep the `_INT` global frame, and `ReturnToLaunch` goes out in
`MAV_FRAME_MISSION` with all params NaN and `x`/`y` set to `i32::MAX`
(`flight-mav/src/link.rs`). Covered by `rtl_item_carries_no_position` and
`positional_items_use_the_int_global_frame`.

### 3. Fixed-wing missions were then refused for having no landing

With the upload fixed, PX4 accepted the mission and immediately marked it
invalid. `ROMFS/px4fmu_common/init.d/rc.fw_defaults:48` sets

```sh
param set-default MIS_TKO_LAND_REQ 2      # "require a landing"
```

and both fixed-wing airframes source it. `NAV_RETURN_TO_LAUNCH` does not count:
PX4's `FeasibilityChecker` only sets `_landing_valid` for `NAV_LAND` or a
fully validated fixed-wing landing pattern. The failure mode is nasty because
the *upload* still succeeds — feasibility runs later, so `AUTO.MISSION` is
refused with `Switching to Mission is currently not available`, `MISSION_START`
answers `DENIED` with `Mission start denied! No valid mission`, and the harness
only fails much later on its own timeout.

**Fix** — `PX4_PARAM_MIS_TKO_LAND_REQ=0` for fixed-wing in
`flight_launch::env::px4_env`. `rcS` applies `PX4_PARAM_<NAME>` *after* sourcing
the airframe file (`init.d-posix/rcS:229`), so it reliably overrides the
airframe default. Confirmed in the PX4 console: `MIS_TKO_LAND_REQ: curr: 2 ->
new: 0`.

The alternative — emitting a real landing pattern — was rejected: at
`FW_LND_ANG = 5°` a 60 m approach needs ~686 m of final, more than the 300 m
mission scale, and it would have changed what the test measures.

### 4. Fixed-wing runway takeoff can never complete under SIH

Next failure: armed, but taxiing in circles at ~7 m/s with `landed` still true
until timeout. `10041_sihsim_airplane:28` sets `param set-default RWTO_TKOFF 1`,
but SIH has no landing gear and no ground-roll model, so the runway-takeoff
state machine never reaches its airspeed threshold.

**Fix** — `PX4_PARAM_RWTO_TKOFF=0` for fixed-wing **SIH only**. PX4 then takes
the launch-detector path, and since `FW_LAUN_DETCN_ON` defaults to `0` the
detector is force-set to flying at once (`FixedWingModeManager.cpp:1150`) — a
hand launch, which is what this model can represent. The Gazebo cessna keeps
`RWTO_TKOFF 1`; that model does have wheels and a runway.

### 5. PX4's SIH aeroplane is missing its entire propulsion configuration

This was the deepest one. After fixes 2–4 the aeroplane flew, but at **5.2 m/s
true airspeed at 100 % throttle** — below its own `FW_AIRSPD_MIN` of 10 m/s. It
climbed at ~0.18 m/s, a 1:30 gradient, so it needed 320 s and 1.8 km of ground
track to reach the 60 m takeoff altitude, overshooting the whole 300 m mission
box; then on the first turn toward waypoint 1 it sank from 54 m to the ground
and slid along it, still "in mission", until the test timed out.

Raising `SIH_T_MAX` changed nothing at all — **6 N, 20 N and 60 N all produced
the same 5.2 m/s**, which is what exposed the cause. SIH's fixed-wing branch
takes thrust from `_thruster[0]`, driven by `SIH_F_T_MAX`/`SIH_F_CT*`:

```c
} else if (_vehicle == VehicleType::FixedWing) {
        _T[0] = _thruster[0].compute_thrust_from_throttle(_u[3], _v_B(0));
```

`SIH_T_MAX` — the only thrust parameter `10041_sihsim_airplane` sets — is read
*solely* by the multicopter and VTOL branches. So the aeroplane was flying on
the `SIH_F_T_MAX` **default of 2.0 N**.

PX4's own tree has the right numbers: `1101_rc_plane_sih.hil`, the HIL airframe
for the *same* 0.3 kg aeroplane, configures the full propeller model
(`SIH_F_T_MAX 6`, `SIH_F_CT0 0.131`, `SIH_F_RPM_MAX 9000`, …) **and** a matching
`FW_AIRSPD_MIN/TRIM/MAX` of `7/10/12` in place of the `10/15/20` fixed-wing
default. `10041_sihsim_airplane` has none of it. This is an upstream PX4 bug.

**Fix** — `flight_launch::env::sih_airplane_params()` applies PX4's own HIL
values as `PX4_PARAM_*` overrides. The model then holds **9.6 m/s at 0.65
throttle** with climb margin, and the fixed-wing box mission went from timing
out at 540 s to passing in 130 s.

Retuning the other way was tried and is worse: lowering `FW_AIRSPD_MIN/TRIM` to
match the 5.2 m/s the model could actually reach stopped the climb altogether.

### 6. The fixed-wing mission timeout assumed a speed the vehicle never flies

`Airframe::cruise_speed_ms` returned 15.0 m/s for fixed-wing, which sized
`Mission::timeout_s`. The SIH aeroplane cruises ~9.6 m/s even when correctly
configured, so the budget was ~⅓ short of what the mission needs.

**Fix** — 10.0 m/s, measured rather than nominal, with the derivation recorded
at the constant (`flight-core/src/types.rs`).

### 7. `SET_MESSAGE_INTERVAL` for `MISSION_CURRENT` always fails

The harness asked for eight streams at startup. PX4 v1.18 has **no
`MISSION_CURRENT` stream** — no `streams/MISSION_CURRENT.hpp`, and
`get_stream_name()` cannot resolve message id 42 — so
`MAV_CMD_SET_MESSAGE_INTERVAL` returned `MAV_RESULT_FAILED` every time. It was
invisible because the result was swallowed at `tracing::debug!`, but it burned
two retries × 500 ms on every connect. PX4 pushes `MISSION_CURRENT` from
`MavlinkMissionManager` whenever the sequence or finished flag changes, which is
all the runner needs.

**Fix** — dropped id 42 from `STREAMS` (`flight-mav/src/link.rs`), pinned by
`stream_requests_exclude_mission_current`.

### Also fixed, smaller

* **Non-reproducible PX4 state.** PX4 persists changed parameters to
  `rootfs/parameters.bson` and reloads them next boot, so a run inherited
  `SYS_AUTOSTART`, the `CAL_*` sensor ids, `EKF2_MAG_DECL` and `SENS_DPRES_OFF`
  from whatever ran before. `Px4Sitl::start` now clears both parameter files so
  every run starts from PX4's compiled-in defaults. (I had initially suspected
  this leaked `SIH_VEHICLE_TYPE` across airframes and so silently flew a
  quadrotor model under fixed-wing control laws — I tested that directly and it
  is **not** true, because the airframe files use `param set-default`. The fix
  is kept for reproducibility, not for a behaviour change.)
* **A wrong port in a warning message.** It claimed PX4 instance 0 "always uses
  udp 14550 (GCS) and 14540 (API)". PX4 actually *binds* **18570** (GCS link,
  mode `normal`, pushing to 14550) and **14580** (API link, mode `onboard`,
  pushing to 14540); it never binds 14550 or 14540. Confirmed live: `mode:
  Normal, data rate: 4000000 B/s on udp port 18570 remote port 14550`.

## Assumptions that turned out to be correct

Checked against v1.18.0 source and live behaviour; no change needed.

| Assumption | Verdict |
|---|---|
| `READY`/`FAIL` log markers the launcher greps for | **Correct.** `Startup script returned successfully` / `... returned with return value` are literal in `platforms/posix/src/px4/common/main.cpp:630,633`, flushed to stdout. All five strings match, and `proc.rs` uses `contains`, so the Gazebo ones match as prefixes of PX4's longer messages. |
| `DO_SET_MODE` with main mode in param2, sub mode in param3 | **Correct.** `Commander.cpp:930` reads exactly that; `param1` needs bit 0 (`CUSTOM_MODE_ENABLED = 1`). `PX4_CUSTOM_MAIN_MODE_AUTO = 4` and `PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4` both confirmed in `px4_custom_mode.h`. `MAV_CMD_DO_SET_STANDARD_MODE` (262, param1 = 6) also exists but was not needed. |
| `MISSION_START` with param1 = 0 | **Correct.** `Commander.cpp:1280` accepts any finite param1 in `[-1, seq_total)`. It also arms, making the harness's explicit `arm()` redundant on PX4 (but harmless). |
| `NAV_TAKEOFF` field layout | **Correct.** `[0, 0, 0, NaN]` with `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT` is right. PX4 ignores param1 for multicopters and whitelists it for FW/VTOL; param4 NaN is what the navigator wants ("don't set a yaw setpoint for takeoff", `mission_block.cpp:669`). |
| Arming and preflight pass in SIH with no RC | **Correct.** `init.d-posix/rcS:161` already sets `COM_RC_IN_MODE 1` ("MAVLink only, RC checks disabled"), and auto modes carry no manual-control requirement. No `COM_RC_IN_MODE` override was needed, and **no `PARAM_SET` sender had to be written** — `PX4_PARAM_*` env overrides covered every parameter this work needed. A transient `Preflight Fail: no heading reference` (EKF2 yaw convergence) appears on the first arm attempt and the existing retry absorbs it. |

One correction to the plan's premises: `LAUN_ALL_ON`, `LAUN_CAT_*` and
`src/lib/launchdetection/` do not exist in v1.18 — launch detection moved to
`fw_mode_manager/launchdetection/` and the parameter is now
`FW_LAUN_DETCN_ON` (default 0). The feared "fixed-wing auto-takeoff waits
forever on launch detection" could not happen at defaults; the real fixed-wing
blockers were #2–#5.

## Toolchain work

`flight/flake.nix` gained:

* input **`nix-ros-overlay`**, whose `rosPackages.jazzy.gz-*-vendor` packages
  provide the complete gz Harmonic 8 stack. nixpkgs still has no gz-sim. These
  were *not* in any configured binary cache on this host (the overlay's
  `ros.cachix.org` lives in its flake `nixConfig`, which inputs do not inherit),
  so they compiled from source — about 50 minutes on 20 cores, once.
* **`devShells.px4`** — PX4's build toolchain. Three non-obvious pieces:
  `empy` pinned to **3.3.4** (nixpkgs has 4.2; PX4 requires `empy>=3.3,<4` and
  breaks on 4.x), **`pyros-genmsg` vendored** from PyPI because nixpkgs lacks it
  and without it the build dies at uORB header generation with `No module named
  'genmsg'`, and **`future` deliberately excluded** (nixpkgs' `future-1.0.0` is
  unsupported on Python 3.13 and breaks evaluation; PX4's SITL build does not
  need it). The gz 8 prefixes and **OpenCV 4.13** are on `CMAKE_PREFIX_PATH`:
  without the former cmake silently skips `gz_bridge` (and every `gz_*` airframe
  then dies at runtime with "gz_bridge failed"), and without the latter PX4's
  `optical_flow` gz plugin fails configure on an unconditional
  `find_package(OpenCV REQUIRED)`.
* **`devShells.default`** extended with a working `gz` plus `GZ_CONFIG_PATH`,
  `GZ_SIM_RESOURCE_PATH` and `GZ_SIM_SYSTEM_PLUGIN_PATH`, which is what turns
  `Factory::available(Physics)` green.

Two packaging workarounds, both contained in the flake and commented there:

* `gz-transport-vendor`'s `libexec/gz/transport13/gz-transport-{service,topic}`
  ship an RPATH that omits their own `$out/lib`, so `gz service` and `gz topic`
  fail with `libgz-transport13.so.13: cannot open shared object file`. That
  breaks *every* `GzCli` call the Gazebo module makes, including the
  `scene/info` probe `wait_world` depends on. Rather than rebuild the whole gz
  stack with an `overrideAttrs`, `gz` on PATH is a `makeWrapper` shim that
  prefixes `LD_LIBRARY_PATH` with the vendor lib dirs (gz libraries only, so
  nothing shadows QGroundControl's Qt). This is a genuine upstream
  `nix-ros-overlay` packaging bug and worth reporting there.
* gz-transport's multicast discovery does not reach a second process on this
  host, so `GZ_IP=127.0.0.1` is set in both shells — the same value
  `flight_launch::env::GZ_IP` already passes to both sides, so nothing changes
  semantically.

## Verdict matrix

All runs serial: PX4 instance 0 hard-codes udp 14550/14540/18570. Driven through
the web API — `POST` preset/airframe/mission, then poll `GET /api/state` to a
terminal verdict — with the SSE `/api/events` stream captured per run.

<!--MATRIX-->

## Still unverified

Honest list of what this work did *not* establish.

* **The `--gui` paths.** Every run was headless. `gz sim -g` (the Gazebo GUI
  client) and QGroundControl with a real display were never started; QGC ran
  under `xvfb-run` throughout. The vendored gz stack pulls in `gz-ogre-next`,
  and nothing here proves rendering works on this host's GPU.
* **The docker route.** `docker/px4-gz.Dockerfile`, `just px4-image` and the
  whole `Runner::Docker` branch of `flight-launch` are untested — there is no
  docker on this host. Only `Runner::Native` ran. The `docker_run_args` unit
  tests still only check string construction.
* **The Gazebo *visualizer* mode** — `GazeboSim` with a *simulated* autopilot,
  where gz follows Rust telemetry instead of PX4 driving it (the `follower`
  task). The matrix only exercises gz as physics for real PX4 (`full-stack`) or
  not at all.
* **Fixed-wing landing.** The fixed-wing missions end in RTL and are judged
  "back home" within 150 m. No fixed-wing `NAV_LAND` or landing pattern was
  ever flown, and `MIS_TKO_LAND_REQ` is explicitly disabled to allow that —
  so PX4's fixed-wing autoland is entirely unexercised, as is the
  `FeasibilityChecker`'s landing-pattern geometry.
* **PX4's `gz_rc_cessna` propulsion.** Fix #5 applies only to SIH. The Gazebo
  cessna has its own model-side propulsion and was left alone; it passes, but
  whether *its* airspeed envelope is well matched was not investigated.
* **`PARAM_SET` over MAVLink.** Still no sender in `flight-mav`; every
  parameter this work needed went through `PX4_PARAM_*` at PX4 startup instead.
  The audited PARAM_SET details (strict `param_type` matching, int32 bit
  patterns in the float field, `PARAM_ERROR` id 345 for failures, `target_system`
  must not be 0) are recorded here but untested.
* **Multi-instance / non-default ports.** `MavPorts` other than the default
  only produce a warning; PX4 instance > 0 was never run.
* **`cargo fmt --all --check` is red, and was red before this work.** 123 hunks
  in `flight/`'s own crates plus ~40 files in the pinned `middleware` checkout,
  which `--all` reaches through the path dependency. The code was written to a
  rustfmt config that is not checked in (`use_small_heuristics = "Max"` was
  tried and is worse, 178 hunks). It is not part of `just test` and was left
  alone rather than burying this diff in reformatting.
* **Flakiness.** Each matrix cell ran once. The one timing-sensitive thing
  observed was the transient `Preflight Fail: no heading reference` on first
  arm, which the existing retry handles. Runs near their timeout — particularly
  fixed-wing `survey` — have not been characterised for margin.
* **Long-run stability.** Nothing ran longer than ~10 minutes. The audit noted
  that the gz airframes set `NAV_DLL_ACT 2`, which makes the harness's 1 Hz GCS
  heartbeat load-bearing for arming and would trigger an RTL failsafe on a
  >10 s link stall (`COM_DL_LOSS_T`). That is a plausible flake source for long
  Gazebo runs and was not provoked.

## Reproducing

```bash
git clone --recursive https://github.com/PX4/PX4-Autopilot ~/src/PX4-Autopilot
cd ~/src/PX4-Autopilot && git checkout v1.18.0 && git submodule update --init --recursive
nix develop ./flight#px4 --command make -C ~/src/PX4-Autopilot px4_sitl

nix develop ./flight                      # cargo, gz 8.15, QGroundControl, xvfb-run
export FLIGHT_PX4_DIR=$HOME/src/PX4-Autopilot
cargo test --workspace                    # 51 passed, 4 ignored
cargo clippy --workspace --all-targets -- -D warnings
just test-px4                             # the 4 ignored tests, with real PX4 and gz

cargo run -p flightsim -- --preset px4-sih --run box
cargo run -p flightsim -- --airframe fixed_wing --preset px4-sih --run box
cargo run -p flightsim -- --preset full-stack --run box
```

On a host that already runs something on `tcp/0.0.0.0:7447` — this one has a
system `zenohd` — set `FLIGHT_ZENOH_LISTEN=tcp/127.0.0.1:<free port>` for the
`full-stack` and `sim+qgc` presets, or the bus cannot bind and the run fails for
an unrelated reason.
