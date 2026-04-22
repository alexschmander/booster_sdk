# Rust SDK v1.6 Phase 1 Breaking Changes

This document lists the breaking changes introduced when aligning the Rust
`booster_sdk` crate with the upstream C++ SDK at firmware v1.6. Parity with
upstream takes precedence over backward compatibility in Phase 1.

## Types

- `types::WholeBodyDanceId::MoonWalk` **removed**. Use `MichaelDance1And2`,
  `ShanHeGuRenDance`, `GaiGeChunFengDance`, `BoxingStyleKick`, or
  `RoundhouseKick` depending on intent.
- `types::WholeBodyDanceId` gains `ShanHeGuRenDance (7)`,
  `GaiGeChunFengDance (8)`, `MichaelDance1And2 (9)`.
- `types::BodyControl` gains `LionDancePreparePose = 13`.
- `types::GetRobotInfoResponse` gains required fields `edition: String` and
  `region: String`. All deserializers must supply them; constructors must pass
  them in.
- New enums: `types::GaitType`, `types::VisualKickVersion`.
- New API IDs: `LocoApiId::LionDancePrepare (2039)`, `LionDanceStart (2040)`,
  `LionDanceMove (2041)`, `SwitchGait (2042)`.
- New request body structs: `VisualKickBody`, `SwitchGaitBody`,
  `LionDancePrepareBody`, `LionDanceMoveBody`, `LionDanceStartBody`.

## RPC protocol

- Request headers always serialize `expect_response` (boolean).
  Existing callers get `expect_response: true` automatically; fire-and-forget
  paths must explicitly set it to `false` via
  `RpcClient::call_void_fire_and_forget`.
- New helpers on `RpcClient`:
  - `RpcClient::wait_for_service(timeout, require_response_path)`
    (best-effort; currently returns `true` after the wait).
  - `RpcClient::call_void_fire_and_forget(api_id, body)`.

## Locomotion client (`BoosterClient`)

- `visual_kick(start: bool)` → `visual_kick(start: bool, version: VisualKickVersion)`.
  Callers must pass an explicit `VisualKickVersion` (use `V1` for the
  pre-v1.6 behavior).
- New methods:
  - `wait_for_service(timeout, require_response_path)`
  - `move_command(vx, vy, vyaw)` (fire-and-forget)
  - `lion_dance_prepare(start)`, `lion_dance_start(dance_idx)`,
    `lion_dance_move(start)`
  - `switch_gait(gait_type)`
  - `publish_kick_reference(Kick)`
  - `subscribe_robocup_behavior_status()`

## Non-loco B1 additions

- New DDS message structs (in `dds::*`): `Kick`, `RobocupBehaviorStatusMsg`,
  `Odometer`, `LowState`, `LowCmd`, `MotorState`, `MotorCmd`, `ImuState`,
  `StdHeader`, `BuiltinTime`.
- New DDS topic helpers: `kick_reference_topic`,
  `robocup_behavior_status_topic`, `odometer_state_topic`, `low_state_topic`,
  `joint_ctrl_topic`.
- New high-level controllers:
  - `client::MoveController` (pose-tracking + go-to-target).
  - `client::ArmController` (`UpperBodyCustomControl` + per-joint motion).

## Out of scope in Phase 1 (deferred)

- **Audio API** (entire `booster::robot::audio` namespace). Deferred to
  Phase 2.
- **Python bindings**. `booster_sdk_py` is kept compilable via minimal
  bridge updates only. A proper v1.6 Python port is deferred:
  - `PyBoosterClient.visual_kick` currently defaults to `VisualKickVersion::V1`.
  - Python `WholeBodyDanceId.MOON_WALK` was removed to match Rust.
  - `PyGetRobotInfoResponse.__init__` now accepts optional `edition` and
    `region` (default `""`).
- **Deep DDS executor/metrics refactor** — `ChannelSubscriberOptions`,
  `DdsReaderExecutorMetrics`, overflow policies, and per-subscriber dedicated
  executors. Current Rust implementation uses a Tokio-channel-backed reader;
  mapping the full FastDDS executor surface is deferred.
