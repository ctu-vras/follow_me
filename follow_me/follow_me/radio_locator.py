#!/usr/bin/env python3
# N UWB TWR tags + M BT AoA anchors on the robot -> 1 UWB anchor + 1 BT tag on the human
#
# All raw measurements (every UWB range, every AoA azimuth) are fused in a single
# EKF, see follow_me.radio_fusion. This node only does the ROS plumbing.
#
# Filter frame:
#   map_frame == fixed_frame or map_frame == robot_frame (default, map_frame: base_link)
#       the estimate is filtered directly in the robot mounted fixed_frame; the robot
#       rotation (IMU yaw rate) and optionally its translation (twist_topic) are applied
#       to the estimate as ego-motion, no odometry frame is needed.
#   any other map_frame (odom, map, ...)
#       the estimate is filtered in that world frame, the pose of fixed_frame in it is
#       taken from TF for every measurement; the output is still in fixed_frame.

import math
from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from dwm1001_ros_interfaces.msg import UWBMeas
from follow_me_interfaces.msg import PositionEstimate
from follow_me.radio_fusion import RadioFusion
from follow_me.utils import get_transform
from xplraoa_ros_interfaces.msg import Angles


def planar_pose(T):
    """(x, y, yaw) of a 4x4 homogeneous transform"""
    return float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0])


class Locator(Node):
    def __init__(self):
        super().__init__("twr_locator")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.br = TransformBroadcaster(self)

        # frames
        self.map_frame = self.declare_parameter("map_frame", "base_link").value
        self.fixed_frame = self.declare_parameter("fixed_frame", Parameter.Type.STRING).value
        self.human_frame = self.declare_parameter("human_frame", Parameter.Type.STRING).value
        self.robot_frame = self.declare_parameter("robot_frame", "base_link").value
        self.robot_mode = self.map_frame in ("", self.fixed_frame, self.robot_frame)

        # measurements
        self.use_aoa = self.declare_parameter("use_aoa", True).value
        self.mount_height = self.declare_parameter("mount_height", 0.0).value
        self.max_msg_delay = self.declare_parameter("max_msg_delay", 0.3).value
        # values mirrored from the /uwb/twr node parameters (supplied via launch)
        ids = self.declare_parameter("twr_ids", Parameter.Type.STRING_ARRAY).value
        coords = self.declare_parameter("twr_positions", Parameter.Type.DOUBLE_ARRAY).value
        coeffs = self.declare_parameter("twr_calibration", Parameter.Type.DOUBLE_ARRAY).value
        self.target = self.declare_parameter("twr_target", Parameter.Type.STRING).value
        # values mirrored from the /bluetooth/aoa node parameters (supplied via launch)
        self.aoa_ids = list(self.declare_parameter("aoa_ids", [""]).value)
        self.aoa_frames = list(self.declare_parameter("aoa_frames", [""]).value)
        self.aoa_prefix = self.declare_parameter("aoa_prefix", "/bluetooth/aoa/").value
        # angles_raw: the sensor output (smoothed by the sensor, accepted_lag),
        # angles_unfiltered: the sensor's raw angles (needs raw_angles:=1),
        # angles_avg: angles_raw averaged over n_avg samples by the driver
        self.aoa_source = self.declare_parameter("aoa_angle_source", "angles_raw").value
        self.aoa_ids = [i for i in self.aoa_ids if i]
        if len(self.aoa_ids) != len(self.aoa_frames):
            raise ValueError("aoa_ids and aoa_frames have to be of the same length")
        imu_topic = self.declare_parameter("imu_topic", "/imu/data").value
        twist_topic = self.declare_parameter("twist_topic", "").value
        publish_rate = self.declare_parameter("publish_rate", 20.0).value

        # filter tuning (all live-tunable via `ros2 param set`)
        self.ekf_params = {
            "model": self.declare_parameter("model", "rw").value,
            "q_pos": self.declare_parameter("q_pos", 0.1).value,
            "q_acc": self.declare_parameter("q_acc", 2.0).value,
            "q_vel_damping": self.declare_parameter("q_vel_damping", 0.5).value,
            "gate": self.declare_parameter("gate", 9.0).value,
            "range_sigma": self.declare_parameter("range_sigma", 0.2).value,
            "aoa_sigma": math.radians(self.declare_parameter("aoa_sigma_deg", 6.0).value),
            "range_max_rate": self.declare_parameter("range_max_rate", 3.0).value,
            "range_jump_margin": self.declare_parameter("range_jump_margin", 0.3).value,
            "range_max_jump_rejects": self.declare_parameter("range_max_jump_rejects", 3).value,
            "aoa_yaw_comp_tau": self.declare_parameter("aoa_yaw_comp_tau", 0.0).value,
            "reinit_timeout": self.declare_parameter("reinit_timeout", 1.0).value,
        }

        self.tags = {}
        self.calibration = {}
        for i, id in enumerate(ids):
            self.tags[id] = tuple(coords[3 * i: 3 * i + 3])
            self.calibration[id] = coeffs[4 * i: 4 * i + 4]

        if self.robot_mode:
            self.get_logger().info(
                "Filtering in the robot frame %s (ego-motion from %s%s)"
                % (self.fixed_frame, imu_topic or "nothing",
                   (" and " + twist_topic) if twist_topic else "")
            )
        else:
            self.get_logger().info("Filtering in the world frame %s" % self.map_frame)

        self.fusion = None  # created once the static transforms are known
        self.anchors = {}
        self.imu_rot = {}  # imu frame id -> rotation into fixed_frame
        self.T_robot_fixed = None
        self.robot_twist = None  # (vx, vy) of robot_frame, in robot_frame
        self.started = False
        self.stale = set()
        self.last_wait_log = -math.inf

        # outputs
        self.pub = self.create_publisher(Bool, "/detection_ready", 1)
        self.estimate_pub = self.create_publisher(PositionEstimate, "estimate", 1)
        self.pose_pub = self.create_publisher(PoseStamped, "estimate_pose", 1)
        self.pose_cov_pub = self.create_publisher(PoseWithCovarianceStamped, "estimate_pose_cov", 1)
        self.sound_pub = self.create_publisher(String, "/log_sound", 1)

        # inputs
        for id in self.tags:
            self.create_subscription(
                UWBMeas, "/uwb/twr/ID_" + id + "/distances", partial(self.range_cb, id=id), 10
            )
        if self.use_aoa:
            for id in self.aoa_ids:
                self.create_subscription(
                    Angles, self.aoa_prefix + id + "/" + self.aoa_source,
                    partial(self.angle_cb, id=id), 10,
                )
        if imu_topic:
            self.create_subscription(Imu, imu_topic, self.imu_cb, qos_profile_sensor_data)
        if twist_topic:
            self.create_subscription(Odometry, twist_topic, self.twist_cb, 10)

        self.add_on_set_parameters_callback(self.param_cb)
        self.setup_timer = self.create_timer(0.5, self.setup)
        self.tim = self.create_timer(1.0 / publish_rate, self.publish_pose)
        self.stale_tim = self.create_timer(1.0, self.check_stale)

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ setup

    def setup(self):
        """wait for the static transforms of the AoA antennas, then start the filter"""
        missing = []
        if self.use_aoa:
            for id, frame in zip(self.aoa_ids, self.aoa_frames):
                if id in self.anchors:
                    continue
                T = get_transform(self, self.tf_buffer, self.fixed_frame, frame)
                if T is None:
                    missing.append(frame)
                else:
                    self.anchors[id] = planar_pose(T)
        if self.T_robot_fixed is None:
            self.T_robot_fixed = get_transform(self, self.tf_buffer, self.robot_frame, self.fixed_frame)
            if self.T_robot_fixed is None:
                missing.append(self.robot_frame)
        if missing:
            self.get_logger().warn(
                "Waiting for transforms %s -> %s" % (self.fixed_frame, ", ".join(missing)),
                throttle_duration_sec=5.0,
            )
            return
        self.setup_timer.cancel()
        p = self.ekf_params
        self.fusion = RadioFusion(
            self.tags,
            self.anchors,
            target_height=self.mount_height,
            ego_motion=self.robot_mode,
            model=p["model"],
            q_pos=p["q_pos"],
            q_acc=p["q_acc"],
            q_vel_damping=p["q_vel_damping"],
            gate=p["gate"],
            range_sigma=p["range_sigma"],
            aoa_sigma=p["aoa_sigma"],
            range_max_rate=p["range_max_rate"],
            range_jump_margin=p["range_jump_margin"],
            range_max_jump_rejects=p["range_max_jump_rejects"],
            aoa_yaw_comp_tau=p["aoa_yaw_comp_tau"],
            max_msg_delay=self.max_msg_delay,
            reinit_timeout=p["reinit_timeout"],
            use_aoa=self.use_aoa,
        )
        self.get_logger().info(
            "Starting radio localisation, tags %s, AoA anchors %s"
            % (list(self.tags), {k: tuple(round(v, 3) for v in a) for k, a in self.anchors.items()})
        )

    def param_cb(self, params):
        for prm in params:
            if self.fusion is None:
                break
            f, ekf = self.fusion, self.fusion.ekf
            if prm.name == "q_pos":
                ekf.q_pos = prm.value
            elif prm.name == "q_acc":
                ekf.q_acc = prm.value
            elif prm.name == "q_vel_damping":
                ekf.q_vel_damping = prm.value
            elif prm.name == "gate":
                ekf.gate = prm.value
            elif prm.name == "range_sigma":
                f.range_sigma = prm.value
            elif prm.name == "aoa_sigma_deg":
                f.aoa_sigma = math.radians(prm.value)
            elif prm.name == "aoa_yaw_comp_tau":
                f.aoa_yaw_comp_tau = prm.value
            elif prm.name == "reinit_timeout":
                f.reinit_timeout = prm.value
            elif prm.name in ("range_max_rate", "range_jump_margin"):
                attr = "max_rate" if prm.name == "range_max_rate" else "margin"
                for g in f.gates.values():
                    setattr(g, attr, prm.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs

    def sensor_pose(self):
        """pose of fixed_frame in the filter frame (None in robot frame mode)"""
        if self.robot_mode:
            return None
        T = get_transform(self, self.tf_buffer, self.map_frame, self.fixed_frame)
        if T is None:
            self.get_logger().warn(
                "No transform %s -> %s" % (self.map_frame, self.fixed_frame),
                throttle_duration_sec=2.0,
            )
            return False
        return planar_pose(T)

    def range_cb(self, msg, id):
        if self.fusion is None:
            return
        for m in msg.measurements:
            if m.id != self.target:
                continue
            if not m.dist > 0.0:
                # failed ranging is reported as 0.00
                continue
            p = self.calibration[id]
            d = p[0] * m.dist**3 + p[1] * m.dist**2 + p[2] * m.dist + p[3]
            pose = self.sensor_pose()
            if pose is False:
                return
            self.fusion.on_range(self.now_sec(), id, d, pose)

    def angle_cb(self, msg, id):
        if self.fusion is None:
            return
        pose = self.sensor_pose()
        if pose is False:
            return
        self.fusion.on_bearing(self.now_sec(), id, msg.azimuth, pose)

    def twist_cb(self, msg):
        self.robot_twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def imu_cb(self, msg):
        if self.fusion is None:
            return
        frame = msg.header.frame_id or self.robot_frame
        R = self.imu_rot.get(frame)
        if R is None:
            T = get_transform(self, self.tf_buffer, self.fixed_frame, frame)
            if T is None:
                self.get_logger().warn(
                    "No transform %s -> %s, IMU not used" % (self.fixed_frame, frame),
                    throttle_duration_sec=5.0,
                )
                return
            R = self.imu_rot[frame] = T[:3, :3]
        w = R @ np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        wz = float(w[2])
        if self.robot_mode:
            # velocity of the fixed_frame origin, in fixed_frame:
            # R_rf^T (v_robot + w x t_rf)
            R_rf = self.T_robot_fixed[:3, :3]
            t_rf = self.T_robot_fixed[:3, 3]
            v = np.zeros(3)
            if self.robot_twist is not None:
                v[:2] = self.robot_twist
            v = R_rf.T @ (v + np.cross(R_rf @ w, t_rf))
            self.fusion.on_robot_velocity(float(v[0]), float(v[1]))
        self.fusion.on_yaw_rate(self.now_sec(), wz)

    # ----------------------------------------------------------------- outputs

    def check_stale(self):
        if self.fusion is None:
            return
        stale = set(self.fusion.stale_tags(self.now_sec()))
        for id in stale - self.stale:
            self.get_logger().error(
                "No valid measurement from TWR tag %s for more than %.2f seconds"
                % (id, self.max_msg_delay)
            )
            self.sound_pub.publish(String(
                data="Warning: no measurement from T W R tag %s" % " ".join(id)
            ))
        self.stale = stale

    def publish_pose(self):
        if self.fusion is None:
            return
        pose = self.sensor_pose()
        if pose is False:
            return
        now = self.get_clock().now()
        est = self.fusion.estimate(now.nanoseconds * 1e-9, pose)
        if est is None:
            if now.nanoseconds * 1e-9 - self.last_wait_log > 5.0:
                self.last_wait_log = now.nanoseconds * 1e-9
                self.get_logger().warn("No radio estimate (waiting for enough valid measurements)")
            return
        pos, cov, _ = est
        x, y, z = float(pos[0]), float(pos[1]), float(self.mount_height)
        stamp = now.to_msg()

        p = PoseWithCovarianceStamped()
        p.header.frame_id = self.fixed_frame
        p.header.stamp = stamp
        p.pose.pose.position = Point(x=x, y=y, z=z)
        p.pose.pose.orientation.w = 1.0
        cov6 = np.zeros((6, 6))
        cov6[:2, :2] = cov
        cov6[2, 2] = 1e-4  # height is a parameter, not estimated
        p.pose.covariance = cov6.flatten().tolist()
        self.pose_cov_pub.publish(p)

        e = PositionEstimate()
        e.header = p.header
        e.position_estimate = Point(x=x, y=y, z=z)
        self.estimate_pub.publish(e)

        ps = PoseStamped()
        ps.header = p.header
        ps.pose = p.pose.pose
        self.pose_pub.publish(ps)

        t = TransformStamped()
        t.header = p.header
        t.child_frame_id = self.human_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.w = 1.0
        self.br.sendTransform(t)

        if not self.started:
            self.pub.publish(Bool(data=True))
            self.started = True


def main(args=None):
    rclpy.init(args=args)
    node = Locator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
