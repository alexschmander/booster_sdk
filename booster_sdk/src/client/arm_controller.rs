//! Arm-joint controller built on top of [`BoosterClient`].
//!
//! Ports `booster::robot::b1::ArmController` from the C++ SDK at firmware
//! v1.6. The controller enables `UpperBodyCustomControl`, queues per-joint
//! goal poses, then drives a 10 ms interpolation loop that publishes
//! [`LowCmd`] messages on `rt/joint_ctrl` while non-arm joints are held in
//! damping.
//!
//! Behavior parity with the C++ implementation:
//! - Arm joint indices are 2..=9 (inclusive), matching `ArmJoint`.
//! - Pending actions below 50 ms are clamped to 50 ms.
//! - The control loop ticks every 10 ms and tolerates 20 ms of overshoot at
//!   the end to ensure the final target position is published.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::sync::RwLock;
use tokio::time::sleep;
use tracing::warn;

use crate::client::loco::BoosterClient;
use crate::dds::{
    DdsPublisher, LowCmd, LowCmdType, LowState, MotorCmd, joint_ctrl_topic, low_state_topic,
};
use crate::types::{BoosterError, Result};

/// Arm joint indices (firmware v1.6 parity with C++ `ArmJoint`).
#[repr(usize)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ArmJoint {
    LeftPitch = 2,
    LeftRoll = 3,
    LeftYaw = 4,
    LeftElbow = 5,
    RightPitch = 6,
    RightRoll = 7,
    RightYaw = 8,
    RightElbow = 9,
}

impl From<ArmJoint> for usize {
    fn from(value: ArmJoint) -> Self {
        value as usize
    }
}

const ARM_JOINT_START: usize = 2;
const ARM_JOINT_END: usize = 9;
/// Default B1 joint count. Callers targeting the K1 variant should use 22.
const LOW_LEVEL_JOINT_COUNT: usize = 23;
const CONTROL_TICK: Duration = Duration::from_millis(10);
const FINISH_SLACK: Duration = Duration::from_millis(20);
const MIN_DURATION_MS: f32 = 50.0;
const ARM_JOINT_KP: f32 = 60.0;
const ARM_JOINT_KD: f32 = 3.0;
const MOTOR_MODE_PD: u8 = 0x0A;

#[derive(Clone, Copy)]
struct PendingAction {
    target_rad: f32,
    duration_s: f32,
}

#[derive(Clone, Copy, Default)]
struct PlannedTask {
    start_q: f32,
    end_q: f32,
    duration_s: f32,
}

#[derive(Default, Clone)]
struct JointPositions {
    values: Vec<f32>,
    ready: bool,
}

/// Arm-joint controller that interpolates smooth per-joint motions.
pub struct ArmController {
    client: Arc<BoosterClient>,
    publisher: DdsPublisher<LowCmd>,
    positions: Arc<RwLock<JointPositions>>,
    pending: HashMap<usize, PendingAction>,
    joint_count: usize,
    enabled: bool,
}

impl ArmController {
    /// Create a controller using the default B1 joint count (23).
    pub async fn from_client(client: Arc<BoosterClient>) -> Result<Self> {
        Self::from_client_with_joint_count(client, LOW_LEVEL_JOINT_COUNT).await
    }

    /// Create a controller with an explicit low-level joint count.
    ///
    /// Pass `22` for the K1 variant, `23` for the default B1 variant, or `29`
    /// for the 7-DoF-arm variant.
    pub async fn from_client_with_joint_count(
        client: Arc<BoosterClient>,
        joint_count: usize,
    ) -> Result<Self> {
        assert!(
            joint_count > ARM_JOINT_END,
            "joint_count must be greater than the last arm joint index ({ARM_JOINT_END})"
        );

        let publisher = client
            .node()
            .publisher::<LowCmd>(&joint_ctrl_topic())?;
        let mut subscription = client
            .node()
            .subscribe::<LowState>(&low_state_topic(), 16)?;

        let positions = Arc::new(RwLock::new(JointPositions {
            values: vec![0.0; joint_count],
            ready: false,
        }));

        {
            let positions = Arc::clone(&positions);
            tokio::spawn(async move {
                while let Some(state) = subscription.recv().await {
                    let mut guard = positions.write().await;
                    for (i, motor) in state.motor_state_parallel.iter().enumerate() {
                        if i >= guard.values.len() {
                            break;
                        }
                        guard.values[i] = motor.q;
                    }
                    guard.ready = true;
                }
            });
        }

        // Enable upper-body custom control before publishing LowCmd messages.
        client.upper_body_custom_control(true).await?;

        Ok(Self {
            client,
            publisher,
            positions,
            pending: HashMap::new(),
            joint_count,
            enabled: true,
        })
    }

    /// Wait until the first [`LowState`] sample has been observed.
    pub async fn wait_for_state(&self, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        loop {
            if self.positions.read().await.ready {
                return true;
            }
            if Instant::now() >= deadline {
                return false;
            }
            sleep(Duration::from_millis(10)).await;
        }
    }

    /// Queue a goal position for a named arm joint.
    pub fn control_arm(
        &mut self,
        joint: ArmJoint,
        target_rad: f32,
        duration_ms: f32,
    ) -> &mut Self {
        self.control_arm_index(joint as usize, target_rad, duration_ms)
    }

    /// Queue a goal position by raw joint index (must be in 2..=9).
    pub fn control_arm_index(
        &mut self,
        joint_idx: usize,
        target_rad: f32,
        duration_ms: f32,
    ) -> &mut Self {
        if !(ARM_JOINT_START..=ARM_JOINT_END).contains(&joint_idx) {
            return self;
        }

        let duration_ms = duration_ms.max(MIN_DURATION_MS);
        self.pending.insert(
            joint_idx,
            PendingAction {
                target_rad,
                duration_s: duration_ms / 1000.0,
            },
        );
        self
    }

    /// Execute all pending arm actions by running an interpolation loop.
    ///
    /// Returns `Ok(true)` if every tick published successfully, `Ok(false)` if
    /// any publish failed (the final tick still ran), and `Err` if the low
    /// state was never received before executing.
    pub async fn finish(&mut self) -> Result<bool> {
        if self.pending.is_empty() {
            return Ok(true);
        }

        if !self.positions.read().await.ready {
            return Err(BoosterError::Other(
                "ArmController: low_state not received yet".to_owned(),
            ));
        }

        let mut tasks: HashMap<usize, PlannedTask> = HashMap::new();
        let mut max_duration = 0.0_f32;
        {
            let positions = self.positions.read().await;
            for (&joint, action) in &self.pending {
                let start_q = positions.values.get(joint).copied().unwrap_or(0.0);
                let duration = action.duration_s;
                max_duration = max_duration.max(duration);
                tasks.insert(
                    joint,
                    PlannedTask {
                        start_q,
                        end_q: action.target_rad,
                        duration_s: duration,
                    },
                );
            }
        }

        let start_time = Instant::now();
        let mut success = true;

        loop {
            let elapsed = start_time.elapsed().as_secs_f32();
            if elapsed > max_duration + FINISH_SLACK.as_secs_f32() {
                break;
            }

            let current = self.positions.read().await.values.clone();
            let mut motor_cmd = Vec::with_capacity(self.joint_count);

            for i in 0..self.joint_count {
                let mut motor = MotorCmd {
                    mode: MOTOR_MODE_PD,
                    ..MotorCmd::default()
                };

                if let Some(task) = tasks.get(&i) {
                    let progress = (elapsed / task.duration_s).min(1.0);
                    let target_q = task.start_q + (task.end_q - task.start_q) * progress;
                    motor.q = target_q;
                    motor.kp = ARM_JOINT_KP;
                    motor.kd = ARM_JOINT_KD;
                } else if (ARM_JOINT_START..=ARM_JOINT_END).contains(&i) {
                    motor.q = current.get(i).copied().unwrap_or(0.0);
                    motor.kp = ARM_JOINT_KP;
                    motor.kd = ARM_JOINT_KD;
                }

                motor_cmd.push(motor);
            }

            let cmd = LowCmd {
                cmd_type: LowCmdType::Parallel,
                motor_cmd,
            };

            if let Err(err) = self.publisher.write(cmd) {
                warn!(
                    target: "booster_sdk::arm_controller",
                    error = %err,
                    "failed to publish LowCmd tick"
                );
                success = false;
            }

            sleep(CONTROL_TICK).await;
        }

        self.pending.clear();
        Ok(success)
    }

    /// Disable upper-body custom control and release resources.
    pub async fn close(&mut self) -> Result<()> {
        self.pending.clear();
        if self.enabled {
            self.client.upper_body_custom_control(false).await?;
            self.enabled = false;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{ArmJoint, ARM_JOINT_END, ARM_JOINT_START};

    #[test]
    fn arm_joint_indices_lie_in_expected_range() {
        for joint in [
            ArmJoint::LeftPitch,
            ArmJoint::LeftRoll,
            ArmJoint::LeftYaw,
            ArmJoint::LeftElbow,
            ArmJoint::RightPitch,
            ArmJoint::RightRoll,
            ArmJoint::RightYaw,
            ArmJoint::RightElbow,
        ] {
            let idx: usize = joint.into();
            assert!((ARM_JOINT_START..=ARM_JOINT_END).contains(&idx));
        }
    }
}
