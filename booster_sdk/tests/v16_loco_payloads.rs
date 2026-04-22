//! Firmware v1.6 loco request payload schema tests.
//!
//! These tests assert the exact JSON payload shape sent to the robot so that
//! drift from upstream cannot go unnoticed.

use booster_sdk::types::{
    GaitType, LionDanceMoveBody, LionDancePrepareBody, LionDanceStartBody, SwitchGaitBody,
    VisualKickBody, VisualKickVersion,
};

#[test]
fn visual_kick_payload_contains_start_and_version() {
    let body = VisualKickBody {
        start: true,
        version: VisualKickVersion::V2,
    };
    let json = serde_json::to_value(&body).unwrap();
    assert_eq!(json["start"], true);
    assert_eq!(json["version"], 1);
}

#[test]
fn switch_gait_payload_contains_gait_type() {
    let body = SwitchGaitBody {
        gait_type: GaitType::HalfBodyHumanlikeGaitV2,
    };
    let json = serde_json::to_value(&body).unwrap();
    assert_eq!(json["gait_type"], 2);
}

#[test]
fn lion_dance_prepare_payload_contains_start() {
    let body = LionDancePrepareBody { start: true };
    let json = serde_json::to_value(&body).unwrap();
    assert_eq!(json["start"], true);
}

#[test]
fn lion_dance_move_payload_contains_start() {
    let body = LionDanceMoveBody { start: false };
    let json = serde_json::to_value(&body).unwrap();
    assert_eq!(json["start"], false);
}

#[test]
fn lion_dance_start_payload_contains_dance_idx() {
    let body = LionDanceStartBody { dance_idx: 3 };
    let json = serde_json::to_value(&body).unwrap();
    assert_eq!(json["dance_idx"], 3);
}
