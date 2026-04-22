//! DDS message types matching the Booster robot topics.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RpcReqMsg {
    pub uuid: String,
    pub header: String,
    pub body: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RpcRespMsg {
    pub uuid: String,
    pub header: String,
    pub body: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotDdsJointStatus {
    pub name: String,
    pub index: i32,
    pub is_connected: bool,
    pub temperature: i32,
    pub is_limited: bool,
    pub status_code: i32,
    pub temperature_level: i32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotDdsImuStatus {
    pub name: String,
    pub index: i32,
    pub is_connected: bool,
    pub status_code: i32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotDdsBatteryStatus {
    pub name: String,
    pub index: i32,
    pub soc: f32,
    pub status_code: i32,
    pub soc_level: i32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotStatusDdsMsg {
    pub joint_vec: Vec<RobotDdsJointStatus>,
    pub imu_vec: Vec<RobotDdsImuStatus>,
    pub battery_vec: Vec<RobotDdsBatteryStatus>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MotionState {
    pub current_mode: i32,
    pub target_mode: i32,
    pub is_transitioning: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BatteryState {
    pub voltage: f32,
    pub current: f32,
    pub temperature: f32,
    pub soc: f32,
    pub health: i32,
    pub status_code: i32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ButtonEventMsg {
    pub event_type: u8,
    pub button_id: u32,
    pub timestamp: i64,
    pub data: String,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RemoteControllerState {
    pub event: u32,
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
    pub a: bool,
    pub b: bool,
    pub x: bool,
    pub y: bool,
    pub lb: bool,
    pub rb: bool,
    pub lt: bool,
    pub rt: bool,
    pub ls: bool,
    pub rs: bool,
    pub back: bool,
    pub start: bool,
    pub hat_c: bool,
    pub hat_u: bool,
    pub hat_d: bool,
    pub hat_l: bool,
    pub hat_r: bool,
    pub hat_lu: bool,
    pub hat_ld: bool,
    pub hat_ru: bool,
    pub hat_rd: bool,
    pub hat_pos: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotProcessStatus {
    pub name: String,
    pub index: i32,
    pub pid: i32,
    pub status: i32,
    pub status_level: i32,
    pub can_restart: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RobotProcessStateMsg {
    pub process_vec: Vec<RobotProcessStatus>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BinaryData {
    pub data: Vec<u8>,
    pub timestamp: i64,
    pub sequence_num: u32,
    pub encoding: String,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct GripperControl {
    pub hand_index: u8,
    pub position: i32,
    pub force: i32,
    pub speed: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LightPixel {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LightControlMsg {
    pub pixels: Vec<LightPixel>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SafeMode {
    /// Raw payload for safe mode (schema not documented in DDS reference).
    pub data: Vec<u8>,
}

// ---------------------------------------------------------------------------
// Firmware v1.6 additions (non-audio)
// ---------------------------------------------------------------------------

/// `builtin_interfaces::msg::Time` payload used inside ROS-style headers.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BuiltinTime {
    pub sec: i32,
    pub nanosec: u32,
}

/// `std_msgs::msg::Header` payload used inside topic messages that follow the
/// ROS 2 convention of nesting a timestamp and a frame identifier.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StdHeader {
    pub stamp: BuiltinTime,
    pub frame_id: String,
}

/// `brain::msg::Kick` payload published on `rt/kick_ball` in firmware v1.6.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Kick {
    pub header: StdHeader,
    pub x: f64,
    pub y: f64,
    pub dir: f64,
    pub goal_x: f64,
    pub goal_y: f64,
    pub robot_theta_to_field: f64,
    pub power: f64,
}

/// `booster_interface::msg::RobocupBehaviorStatus` payload on
/// `rt/robocup_behavior_status` in firmware v1.6.
///
/// The `status` field encodes values from [`RobocupBehaviorStatus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RobocupBehaviorStatusMsg {
    pub status: i32,
}

crate::api_id_enum! {
    /// Robocup behavior status values (firmware v1.6).
    RobocupBehaviorStatus {
        Running = 0,
        Shooting = 1,
        Passing = 2,
    }
}

/// `booster_interface::msg::Odometer` payload on `rt/odometer_state`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Odometer {
    pub x: f32,
    pub y: f32,
    pub theta: f32,
}

/// IMU state snapshot included in [`LowState`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct ImuState {
    pub rpy: [f32; 3],
    pub gyro: [f32; 3],
    pub acc: [f32; 3],
}

/// Per-motor state snapshot used in [`LowState`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MotorState {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub ddq: f32,
    pub tau_est: f32,
    pub temperature: u8,
    pub lost: u32,
    pub reserve: [u32; 2],
}

/// `booster_interface::msg::LowState` payload on `rt/low_state`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LowState {
    pub imu_state: ImuState,
    pub motor_state_parallel: Vec<MotorState>,
    pub motor_state_serial: Vec<MotorState>,
}

/// Per-motor command used in [`LowCmd`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MotorCmd {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub kp: f32,
    pub kd: f32,
    pub weight: f32,
}

/// Command kind included in [`LowCmd`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(into = "u32", try_from = "u32")]
#[repr(u32)]
pub enum LowCmdType {
    #[default]
    Parallel = 0,
    Serial = 1,
}

impl From<LowCmdType> for u32 {
    fn from(value: LowCmdType) -> Self {
        value as u32
    }
}

impl TryFrom<u32> for LowCmdType {
    type Error = &'static str;

    fn try_from(value: u32) -> std::result::Result<Self, Self::Error> {
        match value {
            0 => Ok(LowCmdType::Parallel),
            1 => Ok(LowCmdType::Serial),
            _ => Err("invalid LowCmdType value"),
        }
    }
}

/// `booster_interface::msg::LowCmd` payload on `rt/joint_ctrl`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LowCmd {
    pub cmd_type: LowCmdType,
    pub motor_cmd: Vec<MotorCmd>,
}
