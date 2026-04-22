//! Firmware v1.6 RPC protocol header parity tests.

use booster_sdk::dds::rpc::build_request_header;

#[test]
fn default_request_header_sets_expect_response_true() {
    let header = build_request_header(2001, true);
    let parsed: serde_json::Value = serde_json::from_str(&header).unwrap();
    assert_eq!(parsed["api_id"], 2001);
    assert_eq!(parsed["expect_response"], true);
}

#[test]
fn fire_and_forget_header_sets_expect_response_false() {
    let header = build_request_header(2001, false);
    let parsed: serde_json::Value = serde_json::from_str(&header).unwrap();
    assert_eq!(parsed["api_id"], 2001);
    assert_eq!(parsed["expect_response"], false);
}
