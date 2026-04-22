//! Firmware v1.6 type-parity tests.
//!
//! These tests lock down the numeric and structural parity between the
//! booster_sdk Rust API and the upstream C++ SDK at firmware 1.6.

use booster_sdk::types::{GaitType, LocoApiId, VisualKickVersion, WholeBodyDanceId};

#[test]
fn loco_api_ids_match_v16() {
    assert_eq!(i32::from(LocoApiId::ChangeMode), 2000);
    assert_eq!(i32::from(LocoApiId::Move), 2001);
    assert_eq!(i32::from(LocoApiId::VisualKick), 2038);
    assert_eq!(i32::from(LocoApiId::LionDancePrepare), 2039);
    assert_eq!(i32::from(LocoApiId::LionDanceStart), 2040);
    assert_eq!(i32::from(LocoApiId::LionDanceMove), 2041);
    assert_eq!(i32::from(LocoApiId::SwitchGait), 2042);
}

#[test]
fn gait_type_values_match_v16() {
    assert_eq!(i32::from(GaitType::WholeBodyHumanlikeGait), 0);
    assert_eq!(i32::from(GaitType::HalfBodyHumanlikeGait), 1);
    assert_eq!(i32::from(GaitType::HalfBodyHumanlikeGaitV2), 2);
}

#[test]
fn visual_kick_version_values_match_v16() {
    assert_eq!(i32::from(VisualKickVersion::V1), 0);
    assert_eq!(i32::from(VisualKickVersion::V2), 1);
}

#[test]
fn whole_body_dance_matches_v16() {
    // Removed in v1.6: MoonWalk (4). Added: ShanHeGuRenDance (7),
    // GaiGeChunFengDance (8), MichaelDance1And2 (9).
    assert_eq!(i32::from(WholeBodyDanceId::ArbicDance), 0);
    assert_eq!(i32::from(WholeBodyDanceId::MichaelDance1), 1);
    assert_eq!(i32::from(WholeBodyDanceId::MichaelDance2), 2);
    assert_eq!(i32::from(WholeBodyDanceId::MichaelDance3), 3);
    assert_eq!(i32::from(WholeBodyDanceId::BoxingStyleKick), 5);
    assert_eq!(i32::from(WholeBodyDanceId::RoundhouseKick), 6);
    assert_eq!(i32::from(WholeBodyDanceId::ShanHeGuRenDance), 7);
    assert_eq!(i32::from(WholeBodyDanceId::GaiGeChunFengDance), 8);
    assert_eq!(i32::from(WholeBodyDanceId::MichaelDance1And2), 9);

    // Confirm moonwalk (id 4) is no longer a valid variant.
    assert!(WholeBodyDanceId::try_from(4).is_err());
}

#[test]
fn robot_info_response_has_edition_and_region() {
    use booster_sdk::types::GetRobotInfoResponse;
    let raw = r#"{
        "name":"booster","nickname":"nick","version":"1.6","model":"K1",
        "serial_number":"SN-123","edition":"K1 Plus","region":"CN"
    }"#;
    let parsed: GetRobotInfoResponse = serde_json::from_str(raw).expect("parse robot info");
    assert_eq!(parsed.edition, "K1 Plus");
    assert_eq!(parsed.region, "CN");
}
