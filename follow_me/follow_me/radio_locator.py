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
from collections import Counter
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
        self.seen_tags = set()  # tags that delivered at least one valid range
        self.never_seen_reported = False
        self.start_time = self.now_sec()
        self.startup_grace = 10.0  # [s] the tag drivers take a few seconds to connect
        self.last_wait_log = -math.inf
        self.last_status_log = self.now_sec()
        self.rx = Counter()  # received / used messages since the last status log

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
            self.get_logger().warning(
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
            self.get_logger().warning(
                "No transform %s -> %s" % (self.map_frame, self.fixed_frame),
                throttle_duration_sec=2.0,
            )
            return False
        return planar_pose(T)

    def range_cb(self, msg, id):
        self.rx["range " + id] += 1
        if self.fusion is None:
            return
        for m in msg.measurements:
            if m.id != self.target:
                self.rx["other anchor " + m.id] += 1
                continue
            if not m.dist > 0.0:
                # failed ranging is reported as 0.00
                self.rx["range zero " + id] += 1
                continue
            self.seen_tags.add(id)
            p = self.calibration[id]
            d = p[0] * m.dist**3 + p[1] * m.dist**2 + p[2] * m.dist + p[3]
            pose = self.sensor_pose()
            if pose is False:
                return
            if self.fusion.on_range(self.now_sec(), id, d, pose):
                self.rx["range used " + id] += 1

    def angle_cb(self, msg, id):
        self.rx["aoa " + id] += 1
        if self.fusion is None:
            return
        pose = self.sensor_pose()
        if pose is False:
            return
        if self.fusion.on_bearing(self.now_sec(), id, msg.azimuth, pose):
            self.rx["aoa used " + id] += 1

    def twist_cb(self, msg):
        self.robot_twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def imu_cb(self, msg):
        self.rx["imu"] += 1
        if self.fusion is None:
            return
        frame = msg.header.frame_id or self.robot_frame
        R = self.imu_rot.get(frame)
        if R is None:
            T = get_transform(self, self.tf_buffer, self.fixed_frame, frame)
            if T is None:
                self.get_logger().warning(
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
        now = self.now_sec()
        # only tags that already delivered data can go stale; tags that never
        # delivered anything are reported once after the startup grace period
        stale = set(self.fusion.stale_tags(now)) & self.seen_tags
        for id in stale - self.stale:
            self.get_logger().error(
                "No valid measurement from TWR tag %s for more than %.2f seconds"
                % (id, self.max_msg_delay)
            )
            self.sound_pub.publish(String(
                data="Warning: no measurement from T W R tag %s" % " ".join(id)
            ))
        self.stale = stale
        never = [id for id in self.tags if id not in self.seen_tags]
        if never and not self.never_seen_reported and now - self.start_time > self.startup_grace:
            self.never_seen_reported = True
            self.get_logger().error(
                "No valid range to %s received yet from TWR tag(s) %s"
                % (self.target, ", ".join(never))
            )
            self.sound_pub.publish(String(data="Warning: T W R tags are not measuring"))

    def status(self):
        """what has been received / used since the last call"""
        parts = []
        for id in self.tags:
            parts.append("%s %d/%d/%d" % (
                id, self.rx["range " + id], self.rx["range zero " + id], self.rx["range used " + id]))
        s = "UWB msgs/zero/used: " + ", ".join(parts)
        other = sorted(k[len("other anchor "):] for k in self.rx if k.startswith("other anchor "))
        if other:
            s += " (ranges to other anchors %s, target is %s)" % (", ".join(other), self.target)
        if self.use_aoa:
            s += " | AoA msgs/used: " + ", ".join(
                "%s %d/%d" % (id, self.rx["aoa " + id], self.rx["aoa used " + id])
                for id in self.aoa_ids)
        s += " | IMU msgs: %d" % self.rx["imu"]
        self.rx.clear()
        return s

    def publish_pose(self):
        if self.fusion is None:
            return
        pose = self.sensor_pose()
        if pose is False:
            return
        now = self.get_clock().now()
        est = self.fusion.estimate(now.nanoseconds * 1e-9, pose)
        t_now = now.nanoseconds * 1e-9
        if est is None:
            if t_now - self.last_wait_log > 5.0 and t_now - self.start_time > self.startup_grace:
                self.last_wait_log = self.last_status_log = t_now
                self.get_logger().warning(
                    "No radio estimate yet (needs ranges from >= 3 tags%s); since last report: %s"
                    % (" and an AoA bearing" if self.use_aoa else "", self.status())
                )
            return
        if t_now - self.last_status_log > 30.0:
            self.last_status_log = t_now
            self.get_logger().info("Last 30 s: %s, filter totals %s" % (self.status(), self.fusion.stats))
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
