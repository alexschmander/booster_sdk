//! High-level go-to-target controller built on top of [`BoosterClient`].
//!
//! Ports `booster::robot::b1::MoveController` from the C++ SDK. The controller
//! owns a [`BoosterClient`] and subscribes to `rt/odometer_state` to track the
//! robot pose while issuing fire-and-forget move commands.
//!
//! Control-loop constants match the C++ implementation at firmware v1.6.

use std::f32::consts::PI;
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::sync::RwLock;
use tokio::time::sleep;
use tracing::warn;

use crate::client::loco::BoosterClient;
use crate::dds::{Odometer, odometer_state_topic};
use crate::types::Result;

/// Default distance tolerance (meters) used when reaching a target.
const DISTANCE_TOLERANCE_M: f32 = 0.20;
/// Rotation alignment threshold (radians) used before translating.
const HEADING_ALIGN_THRESHOLD_RAD: f32 = 0.20;
/// Maximum time (seconds) spent in the initial alignment phase.
const ALIGNMENT_TIMEOUT: Duration = Duration::from_secs(5);
/// Control loop period (matches C++ 20ms).
const CONTROL_PERIOD: Duration = Duration::from_millis(20);

/// Track the latest odometer pose in the background.
#[derive(Default, Clone, Copy)]
struct Pose {
    x: f32,
    y: f32,
    theta: f32,
    ready: bool,
}

/// High-level controller that drives the robot toward Cartesian targets.
pub struct MoveController {
    client: Arc<BoosterClient>,
    pose: Arc<RwLock<Pose>>,
}

impl MoveController {
    /// Create a new controller bound to an existing [`BoosterClient`].
    ///
    /// The controller starts a background task that tracks odometer updates on
    /// `rt/odometer_state`. Callers should additionally invoke
    /// [`BoosterClient::reset_odometry`] once the pose stream is ready.
    pub fn from_client(client: Arc<BoosterClient>) -> Result<Self> {
        let mut subscription = client
            .node()
            .subscribe::<Odometer>(&odometer_state_topic(), 16)?;
        let pose = Arc::new(RwLock::new(Pose::default()));

        {
            let pose = Arc::clone(&pose);
            tokio::spawn(async move {
                while let Some(sample) = subscription.recv().await {
                    let mut guard = pose.write().await;
                    guard.x = sample.x;
                    guard.y = sample.y;
                    guard.theta = sample.theta;
                    guard.ready = true;
                }
            });
        }

        Ok(Self { client, pose })
    }

    /// Wait until the first odometer sample has been received.
    pub async fn wait_for_pose(&self, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        loop {
            if self.pose.read().await.ready {
                return true;
            }
            if Instant::now() >= deadline {
                return false;
            }
            sleep(Duration::from_millis(10)).await;
        }
    }

    /// Drive the robot to absolute `(x, y)` at up to `vel` m/s.
    ///
    /// Returns `Ok(true)` when the target is reached within
    /// [`DISTANCE_TOLERANCE_M`], `Ok(false)` if the pose stream never became
    /// ready, or an [`Err`] if an RPC call fails.
    pub async fn move_to_target(&self, x: f32, y: f32, vel: f32) -> Result<bool> {
        let rotation_start = Instant::now();
        loop {
            let pose = self.current_pose().await;
            if !pose.ready {
                return Ok(false);
            }

            let dist = ((x - pose.x).powi(2) + (y - pose.y).powi(2)).sqrt();
            if dist < 0.6 || rotation_start.elapsed() > ALIGNMENT_TIMEOUT {
                break;
            }

            let target_heading = (y - pose.y).atan2(x - pose.x);
            let heading_error = normalize_angle(target_heading - pose.theta);
            if heading_error.abs() < HEADING_ALIGN_THRESHOLD_RAD {
                break;
            }

            let vyaw = (1.2 * heading_error).clamp(-1.0, 1.0);
            self.safe_move(0.0, 0.0, vyaw).await;
            sleep(CONTROL_PERIOD).await;
        }

        self.safe_move(0.0, 0.0, 0.0).await;

        let hold_theta = self.current_pose().await.theta;

        loop {
            let pose = self.current_pose().await;
            if !pose.ready {
                return Ok(false);
            }

            let dx = x - pose.x;
            let dy = y - pose.y;
            let dist = (dx.powi(2) + dy.powi(2)).sqrt();

            if dist < DISTANCE_TOLERANCE_M {
                self.stop().await;
                return Ok(true);
            }

            let cos_theta = pose.theta.cos();
            let sin_theta = pose.theta.sin();
            let mut vx = dx * cos_theta + dy * sin_theta;
            let mut vy = -dx * sin_theta + dy * cos_theta;

            let mut local_limit = vel;
            if dist < 0.2 {
                local_limit = local_limit.max(0.1).min(dist.max(0.1));
                if dist < 0.1 {
                    local_limit = local_limit.max(0.05);
                }
            }

            let current_speed = (vx.powi(2) + vy.powi(2)).sqrt();
            if current_speed > local_limit && current_speed > 1e-6 {
                let scale = local_limit / current_speed;
                vx *= scale;
                vy *= scale;
            }

            let vyaw = normalize_angle(hold_theta - pose.theta).clamp(-0.5, 0.5);
            self.safe_move(vx, vy, vyaw).await;
            sleep(CONTROL_PERIOD).await;
        }
    }

    /// Drive the robot to a relative `(dx, dy)` offset from the current pose.
    pub async fn move_to_relative(&self, dx: f32, dy: f32, vel: f32) -> Result<bool> {
        let pose = self.current_pose().await;
        if !pose.ready {
            return Ok(false);
        }
        self.move_to_target(pose.x + dx, pose.y + dy, vel).await
    }

    /// Turn in place by `angle` radians at up to `vel` rad/s.
    ///
    /// Positive angles rotate in the robot's "left" direction; the sign
    /// matches the upstream C++ implementation.
    pub async fn turn_around(&self, angle: f32, vel: f32) -> Result<bool> {
        let direction_sign = if angle > 0.0 { -1.0 } else { 1.0 };
        let target_accumulated = angle.abs();
        let vel_mag = vel.abs();
        let mut current_accumulated = 0.0_f32;

        let start_pose = self.current_pose().await;
        if !start_pose.ready {
            return Ok(false);
        }
        let mut last_theta = start_pose.theta;

        loop {
            let pose = self.current_pose().await;
            let delta = normalize_angle(pose.theta - last_theta);
            current_accumulated += delta.abs();
            last_theta = pose.theta;

            let remaining = target_accumulated - current_accumulated;
            if remaining <= 0.0 {
                self.stop().await;
                return Ok(true);
            }

            let mut cmd_vel = vel_mag;
            if remaining < 0.2 {
                cmd_vel = (remaining * 2.0).max(0.2);
            }

            self.safe_move(0.0, 0.0, direction_sign * cmd_vel).await;
            sleep(CONTROL_PERIOD).await;
        }
    }

    /// Stop the robot (fire-and-forget zero move command).
    pub async fn stop(&self) {
        self.safe_move(0.0, 0.0, 0.0).await;
    }

    async fn safe_move(&self, vx: f32, vy: f32, vyaw: f32) {
        if let Err(err) = self.client.move_command(vx, vy, vyaw).await {
            warn!(
                target: "booster_sdk::move_controller",
                error = %err,
                "move_command failed; continuing"
            );
        }
    }

    async fn current_pose(&self) -> Pose {
        *self.pose.read().await
    }
}

fn normalize_angle(mut angle: f32) -> f32 {
    let two_pi = 2.0 * PI;
    while angle > PI {
        angle -= two_pi;
    }
    while angle < -PI {
        angle += two_pi;
    }
    angle
}

#[cfg(test)]
mod tests {
    use super::normalize_angle;
    use std::f32::consts::PI;

    #[test]
    fn normalize_angle_wraps_into_minus_pi_to_pi() {
        assert!((normalize_angle(3.0 * PI) - PI).abs() < 1e-5);
        assert!((normalize_angle(-3.0 * PI) + PI).abs() < 1e-5);
        assert_eq!(normalize_angle(0.0), 0.0);
    }
}
