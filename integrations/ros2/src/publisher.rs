// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Safe rclrs dynamic publishers using installed standard/Livox C introspection.
//! No generated Rust bindings or unsafe code. Publishing may block in the RMW;
//! call outside a shared simulation worker or provide caller-owned bounded queues.
use crate::{ImuUnit, LivoxPacket, RosTime, StampClock};
use anyhow::{Result, bail};
use rclrs::{
    DynamicMessage, DynamicPublisher, IntoPrimitiveOptions, MessageTypeName, Node,
    PublisherOptions, SequenceValueMut, SimpleValueMut, ValueMut,
};
macro_rules! scalar {
    ($view:expr,$name:expr,$kind:ident,$value:expr) => {
        match $view.get_mut($name) {
            Some(ValueMut::Simple(SimpleValueMut::$kind(v))) => *v = $value,
            _ => bail!("ROS message schema mismatch at {}", $name),
        }
    };
}
/// `topic` with a bounded history; best effort unless `reliable`.
fn quality(topic: &str, depth: u32, reliable: bool) -> PublisherOptions<'_> {
    let options = topic.keep_last(depth);
    let options = if reliable {
        options.reliable()
    } else {
        options.best_effort()
    };
    options.into()
}
/// One simulation time on the published clock.
fn stamp(clock: &StampClock, sim_ns: u64) -> Result<RosTime> {
    clock
        .stamp_ns(sim_ns)
        .and_then(RosTime::from_ns)
        .map_err(anyhow::Error::msg)
}
/// Fill a `std_msgs/Header`.
fn header(msg: &mut DynamicMessage, stamp: RosTime, frame_id: &str) -> Result<()> {
    if let Some(ValueMut::Simple(SimpleValueMut::Message(mut header))) = msg.get_mut("header") {
        scalar!(header, "frame_id", String, frame_id.into());
        if let Some(ValueMut::Simple(SimpleValueMut::Message(mut time))) = header.get_mut("stamp") {
            scalar!(time, "sec", Int32, stamp.sec);
            scalar!(time, "nanosec", Uint32, stamp.nanosec);
            return Ok(());
        }
    }
    bail!("ROS header schema mismatch")
}
/// Publishers for Driver 2 `CustomMsg` and ROS simulation clock. Points use
/// best-effort volatile depth 5; clock uses best-effort volatile depth 1.
pub struct LivoxPublisher {
    points: DynamicPublisher,
    clock: DynamicPublisher,
}
impl LivoxPublisher {
    /// Create DDS endpoints. Installed interfaces must contain unmodified
    /// `livox_ros_driver2/msg/CustomMsg` and `rosgraph_msgs/msg/Clock`.
    pub fn new(node: &Node, topic: &str) -> Result<Self> {
        Self::with_reliability(node, topic, false)
    }
    /// As [`Self::new`], with reliable points for subscribers that require them.
    pub fn with_reliability(node: &Node, topic: &str, reliable: bool) -> Result<Self> {
        Ok(Self {
            points: node.create_dynamic_publisher(
                MessageTypeName::try_from("livox_ros_driver2/msg/CustomMsg")?,
                quality(topic, 5, reliable),
            )?,
            clock: node.create_dynamic_publisher(
                MessageTypeName::try_from("rosgraph_msgs/msg/Clock")?,
                "/clock".keep_last(1).best_effort(),
            )?,
        })
    }
    /// Current DDS point-cloud subscriber count, useful for bounded startup waits.
    pub fn subscription_count(&self) -> Result<usize> {
        Ok(self.points.get_subscription_count()?)
    }
    /// Publish validated measured points. Header/timebase use simulation time;
    /// data remain distorted local sensor points with original per-point offsets.
    /// Reflectivity/tag/lane are explicit simulation policies, not sensor truth.
    pub fn publish(&self, packet: &LivoxPacket) -> Result<()> {
        let mut msg = DynamicMessage::new(MessageTypeName::try_from(
            "livox_ros_driver2/msg/CustomMsg",
        )?)?;
        scalar!(msg, "timebase", Uint64, packet.timebase_ns);
        scalar!(
            msg,
            "point_num",
            Uint32,
            u32::try_from(packet.points.len())?
        );
        scalar!(msg, "lidar_id", Uint8, packet.config.lidar_id);
        // rsvd is initialized to zero by the ROS generated message constructor.
        header(&mut msg, packet.stamp, &packet.config.frame_id)?;
        if let Some(ValueMut::Sequence(SequenceValueMut::MessageSequence(mut points))) =
            msg.get_mut("points")
        {
            points.reset(packet.points.len());
            for (view, p) in points.as_mut_slice().iter_mut().zip(&packet.points) {
                scalar!(view, "offset_time", Uint32, p.offset_time_ns);
                scalar!(view, "x", Float, p.x_m);
                scalar!(view, "y", Float, p.y_m);
                scalar!(view, "z", Float, p.z_m);
                scalar!(view, "reflectivity", Uint8, p.reflectivity);
                scalar!(view, "tag", Uint8, p.tag);
                scalar!(view, "line", Uint8, p.line);
            }
        } else {
            bail!("ROS points sequence schema mismatch");
        }
        self.points.publish(msg)?;
        Ok(())
    }
    /// Publish explicit simulation time. No wall-clock timestamp is substituted.
    pub fn publish_clock(&self, time_ns: u64) -> Result<()> {
        let time = RosTime::from_ns(time_ns).map_err(anyhow::Error::msg)?;
        let mut msg = DynamicMessage::new(MessageTypeName::try_from("rosgraph_msgs/msg/Clock")?)?;
        if let Some(ValueMut::Simple(SimpleValueMut::Message(mut clock))) = msg.get_mut("clock") {
            scalar!(clock, "sec", Int32, time.sec);
            scalar!(clock, "nanosec", Uint32, time.nanosec);
        } else {
            bail!("ROS clock schema mismatch");
        }
        self.clock.publish(msg)?;
        Ok(())
    }
}

/// Inertial publisher with no orientation estimate or privileged world pose.
pub struct ImuPublisher {
    publisher: DynamicPublisher,
    frame_id: String,
    unit: ImuUnit,
}
impl ImuPublisher {
    /// Create a best-effort volatile SI endpoint (depth 200) in a named sensor frame.
    pub fn new(node: &Node, topic: &str, frame_id: &str) -> Result<Self> {
        Self::with_options(node, topic, frame_id, false, ImuUnit::Si)
    }
    /// As [`Self::new`], with an explicit reliability and acceleration unit.
    pub fn with_options(
        node: &Node,
        topic: &str,
        frame_id: &str,
        reliable: bool,
        unit: ImuUnit,
    ) -> Result<Self> {
        anyhow::ensure!(
            !frame_id.is_empty() && !frame_id.contains('\0'),
            "invalid IMU frame ID"
        );
        Ok(Self {
            publisher: node.create_dynamic_publisher(
                MessageTypeName::try_from("sensor_msgs/msg/Imu")?,
                quality(topic, 200, reliable),
            )?,
            frame_id: frame_id.into(),
            unit,
        })
    }
    /// Current IMU subscription count for bounded startup discovery.
    pub fn subscription_count(&self) -> Result<usize> {
        Ok(self.publisher.get_subscription_count()?)
    }
    /// Publish rad/s and the configured acceleration unit (m/s² by default) at the
    /// sample time on `clock`. Orientation covariance[0] is -1 (unavailable); other
    /// zero covariances mean unknown, not perfect measurements.
    pub fn publish(
        &self,
        sample: &rm_sim_physics::sensors::imu::ImuSample,
        clock: &StampClock,
    ) -> Result<()> {
        anyhow::ensure!(
            sample
                .angular_velocity_rad_s
                .iter()
                .chain(&sample.specific_force_m_s2)
                .all(|v| v.is_finite()),
            "nonfinite inertial measurement"
        );
        let stamp = stamp(clock, sample.time_ns)?;
        let mut msg = DynamicMessage::new(MessageTypeName::try_from("sensor_msgs/msg/Imu")?)?;
        header(&mut msg, stamp, &self.frame_id)?;
        for (field, values) in [
            ("angular_velocity", sample.angular_velocity_rad_s),
            (
                "linear_acceleration",
                self.unit.convert(sample.specific_force_m_s2),
            ),
        ] {
            if let Some(ValueMut::Simple(SimpleValueMut::Message(mut vector))) = msg.get_mut(field)
            {
                scalar!(vector, "x", Double, values[0]);
                scalar!(vector, "y", Double, values[1]);
                scalar!(vector, "z", Double, values[2]);
            } else {
                bail!("IMU vector schema mismatch");
            }
        }
        if let Some(ValueMut::Array(rclrs::ArrayValueMut::DoubleArray(values))) =
            msg.get_mut("orientation_covariance")
        {
            values[0] = -1.;
        } else {
            bail!("IMU covariance schema mismatch");
        }
        self.publisher.publish(msg)?;
        Ok(())
    }
}

/// The gimbal board's readings: `sensor_msgs/JointState` with the one joint
/// `gimbal_yaw`, and the gimbal's heading as `geometry_msgs/QuaternionStamped`.
/// Both best effort. The heading is for the stand-in of the board that turns
/// velocity commands ([`scripts/control.py`]), not for an estimator.
///
/// [`scripts/control.py`]: https://github.com/hxyulin/rm-simulator/blob/main/integrations/ros2/scripts/control.py
pub struct GimbalPublisher {
    joints: DynamicPublisher,
    heading: DynamicPublisher,
}
impl GimbalPublisher {
    /// Create both endpoints, depth 50.
    pub fn new(node: &Node, joint_topic: &str, heading_topic: &str) -> Result<Self> {
        Ok(Self {
            joints: node.create_dynamic_publisher(
                MessageTypeName::try_from("sensor_msgs/msg/JointState")?,
                quality(joint_topic, 50, false),
            )?,
            heading: node.create_dynamic_publisher(
                MessageTypeName::try_from("geometry_msgs/msg/QuaternionStamped")?,
                quality(heading_topic, 50, false),
            )?,
        })
    }
    /// Publish one reading at its sample time on `clock`.
    pub fn publish(
        &self,
        sample: &rm_sim_physics::sensors::synchronized::GimbalSample,
        clock: &StampClock,
    ) -> Result<()> {
        let stamp = stamp(clock, sample.time_ns)?;
        let mut msg =
            DynamicMessage::new(MessageTypeName::try_from("sensor_msgs/msg/JointState")?)?;
        header(&mut msg, stamp, "")?;
        match msg.get_mut("name") {
            Some(ValueMut::Sequence(SequenceValueMut::StringSequence(names))) => {
                *names = [rclrs::rosidl_runtime_rs::String::from("gimbal_yaw")]
                    .as_slice()
                    .into();
            }
            _ => bail!("joint name schema mismatch"),
        }
        for (field, value) in [
            ("position", sample.yaw_rad),
            ("velocity", sample.yaw_rate_rad_s),
        ] {
            match msg.get_mut(field) {
                Some(ValueMut::Sequence(SequenceValueMut::DoubleSequence(values))) => {
                    *values = [value].as_slice().into();
                }
                _ => bail!("joint {field} schema mismatch"),
            }
        }
        self.joints.publish(msg)?;
        let mut msg = DynamicMessage::new(MessageTypeName::try_from(
            "geometry_msgs/msg/QuaternionStamped",
        )?)?;
        header(&mut msg, stamp, "gimbal_heading")?;
        if let Some(ValueMut::Simple(SimpleValueMut::Message(mut turn))) = msg.get_mut("quaternion")
        {
            let (z, w) = (sample.heading_rad / 2.).sin_cos();
            scalar!(turn, "z", Double, z);
            scalar!(turn, "w", Double, w);
        } else {
            bail!("heading schema mismatch");
        }
        self.heading.publish(msg)?;
        Ok(())
    }
}
