"""Radio (UWB TWR + Bluetooth AoA) target tracking - ROS independent core.

A single EKF estimates the planar position of the tracked tag. Every raw
measurement is fused directly, at the time it arrives:

* each UWB range from one of the robot mounted tags (3D range model, the
  target is assumed to be at a known height ``target_height``),
* each azimuth from one of the AoA anchors (bearing from the antenna origin,
  measured from the antenna x axis).

The filter state lives in a "filter frame". Two setups are supported:

* robot frame (``ego_motion=True``): the state is expressed in the robot
  mounted ``fixed_frame``. The robot's own motion (yaw rate from the IMU and,
  optionally, its linear velocity) is applied to the state in ``predict``, so
  turning the robot rotates the estimate immediately instead of the turn
  being seen as (lagged) target motion.
* world frame (``ego_motion=False``): the state is expressed in a world fixed
  frame (odom, map). Every measurement then comes with the pose of
  ``fixed_frame`` in that frame (``sensor_pose``) and no ego-motion is applied.

Gross outliers are removed before the filter by ``RangeGate`` (non-positive
ranges and implausible jumps); the rest is handled by a chi-square innovation
gate on every update.
"""

import math

import numpy as np
from scipy.optimize import least_squares


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


class RangeGate:
    """Per-tag range pre-filter.

    Rejects non-positive / non-finite ranges (the DWM1001 reports 0.00 when a
    ranging fails) and ranges that jump further from the last accepted one
    than ``max_rate * dt + margin``. After ``max_rejects`` consecutive jump
    rejections the new value is accepted anyway, so a genuine jump (or a bad
    first value) cannot lock the tag out.
    """

    def __init__(self, max_rate=3.0, margin=0.3, max_rejects=3):
        self.max_rate = max_rate
        self.margin = margin
        self.max_rejects = max_rejects
        self.last = None
        self.last_t = None
        self.rejects = 0

    def check(self, t, d):
        if not math.isfinite(d) or d <= 0.0:
            return False
        if self.last is not None:
            allowed = self.margin + self.max_rate * max(t - self.last_t, 0.0)
            if abs(d - self.last) > allowed and self.rejects < self.max_rejects:
                self.rejects += 1
                return False
        self.last = d
        self.last_t = t
        self.rejects = 0
        return True


class TargetEKF:
    """Planar EKF, state [x, y] (model "rw", random walk) or [x, y, vx, vy]
    (model "cv", constant velocity) in the filter frame."""

    def __init__(self, model="rw", q_pos=0.5, q_acc=1.0, q_vel_damping=0.5, gate=9.0):
        if model not in ("rw", "cv"):
            raise ValueError("model has to be 'rw' or 'cv'")
        self.model = model
        self.n = 2 if model == "rw" else 4
        self.q_pos = q_pos  # rw: position random walk [m^2/s]
        self.q_acc = q_acc  # cv: white acceleration noise [m/s^2]
        self.q_vel_damping = q_vel_damping  # cv: velocity decay rate [1/s]
        self.gate = gate  # chi-square gate on the normalised innovation squared (1 dof)
        self.x = np.zeros(self.n)
        self.P = np.eye(self.n)
        self.t = None

    def reset(self, t, pos, pos_var, vel_var=0.5**2):
        self.x = np.zeros(self.n)
        self.x[:2] = pos
        self.P = np.eye(self.n) * vel_var
        self.P[:2, :2] = np.eye(2) * pos_var
        self.t = t

    def predict(self, t, dyaw=0.0, dtrans=(0.0, 0.0)):
        """propagate to time t; dyaw / dtrans is the motion of the filter frame
        itself since the last call (robot frame filtering), expressed in the
        frame before the motion"""
        dt = t - self.t
        if dt < 0.0:
            # out of order message - do not go back in time
            dt = 0.0
        else:
            self.t = t
        if self.model == "rw":
            self.P = self.P + np.eye(2) * self.q_pos * dt
        else:
            decay = math.exp(-self.q_vel_damping * dt)
            F = np.eye(4)
            F[0, 2] = F[1, 3] = dt
            F[2, 2] = F[3, 3] = decay
            G = np.array([[0.5 * dt**2, 0.0], [0.0, 0.5 * dt**2], [dt, 0.0], [0.0, dt]])
            self.x = F @ self.x
            self.P = F @ self.P @ F.T + self.q_acc**2 * (G @ G.T)

        if dyaw != 0.0 or dtrans[0] != 0.0 or dtrans[1] != 0.0:
            # p_new = R(-dyaw) (p_old - dtrans), v_new = R(-dyaw) v_old
            R = rot(-dyaw)
            J = np.eye(self.n)
            J[:2, :2] = R
            self.x[:2] = R @ (self.x[:2] - np.asarray(dtrans))
            if self.n == 4:
                J[2:, 2:] = R
                self.x[2:] = R @ self.x[2:]
            self.P = J @ self.P @ J.T

    def _update(self, y, H, r):
        S = float(H @ self.P @ H) + r
        if y * y / S > self.gate:
            return False
        K = self.P @ H / S
        self.x = self.x + K * y
        self.P = (np.eye(self.n) - np.outer(K, H)) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def update_range(self, z, tag_xy, dz, sigma):
        """range from a point at tag_xy (filter frame) with vertical offset dz"""
        dx = self.x[0] - tag_xy[0]
        dy = self.x[1] - tag_xy[1]
        rng = math.sqrt(dx * dx + dy * dy + dz * dz)
        if rng < 1e-6:
            return False
        H = np.zeros(self.n)
        H[0] = dx / rng
        H[1] = dy / rng
        return self._update(z - rng, H, sigma**2)

    def update_bearing(self, z, origin_xy, axis_yaw, sigma):
        """azimuth measured from origin_xy relative to the direction axis_yaw (filter frame)"""
        dx = self.x[0] - origin_xy[0]
        dy = self.x[1] - origin_xy[1]
        r2 = dx * dx + dy * dy
        if r2 < 1e-4:
            return False
        H = np.zeros(self.n)
        H[0] = -dy / r2
        H[1] = dx / r2
        return self._update(wrap_angle(z - (math.atan2(dy, dx) - axis_yaw)), H, sigma**2)


class RadioFusion:
    """Bookkeeping around TargetEKF: pre-filtering, initialisation, recovery,
    ego-motion and the AoA lag compensation.

    Poses are planar (x, y, yaw). ``sensor_pose`` arguments are the pose of
    the robot mounted ``fixed_frame`` in the filter frame and are only needed
    when not filtering in the robot frame (ego_motion=False).
    """

    def __init__(
        self,
        tags,
        anchors,
        target_height=0.0,
        ego_motion=True,
        model="rw",
        q_pos=0.1,
        q_acc=2.0,
        q_vel_damping=0.5,
        gate=9.0,
        range_sigma=0.2,
        aoa_sigma=math.radians(6.0),
        range_max_rate=3.0,
        range_jump_margin=0.3,
        range_max_jump_rejects=3,
        aoa_yaw_comp_tau=0.0,
        max_msg_delay=0.3,
        reinit_timeout=1.0,
        max_range_rejects=12,
        max_aoa_rejects=30,
        init_aoa_wait=2.0,
        use_aoa=True,
    ):
        """
        :param tags: {id: (x, y, z)} UWB tag positions in fixed_frame
        :param anchors: {id: (x, y, yaw)} AoA antenna poses in fixed_frame
        """
        self.tags = {k: np.asarray(v, dtype=float) for k, v in tags.items()}
        self.anchors = {k: np.asarray(v, dtype=float) for k, v in anchors.items()}
        self.target_height = target_height
        self.ego_motion = ego_motion
        self.ekf = TargetEKF(model, q_pos, q_acc, q_vel_damping, gate)
        self.range_sigma = range_sigma
        self.aoa_sigma = aoa_sigma
        self.gates = {
            k: RangeGate(range_max_rate, range_jump_margin, range_max_jump_rejects)
            for k in self.tags
        }
        self.aoa_yaw_comp_tau = aoa_yaw_comp_tau
        self.max_msg_delay = max_msg_delay
        self.reinit_timeout = reinit_timeout
        self.max_range_rejects = max_range_rejects
        self.max_aoa_rejects = max_aoa_rejects
        self.init_aoa_wait = init_aoa_wait
        self.init_wait_start = None  # since when (re)initialisation only waits for the AoA
        self.use_aoa = use_aoa

        self.initialised = False
        # latest pre-filtered measurements, used for (re)initialisation
        self.last_range = {}  # id -> (t, d)
        self.last_bearing = {}  # id -> (t, az)
        self.last_accepted_range_t = None
        self.range_rejects = 0
        self.aoa_rejects = 0
        self.stats = {"range_ok": 0, "range_gated": 0, "range_ekf_rejected": 0,
                      "aoa_ok": 0, "aoa_rejected": 0, "inits": 0}

        # ego-motion bookkeeping
        self.imu_t = None
        self.yaw = 0.0  # integrated IMU yaw (arbitrary origin)
        self.yaw_lp = 0.0  # low-pass filtered yaw for the AoA lag compensation
        self.robot_vel = np.zeros(2)  # linear velocity of fixed_frame origin, in fixed_frame

    # ------------------------------------------------------------------ inputs

    def on_yaw_rate(self, t, wz):
        """yaw rate of the robot (rad/s, about fixed_frame z) - drives the
        ego-motion and the AoA lag compensation"""
        if self.imu_t is None:
            self.imu_t = t
            return
        dt = t - self.imu_t
        if dt <= 0.0:
            return
        if dt > 0.5:
            # gap in the IMU data, do not integrate over it
            self.imu_t = t
            return
        self.imu_t = t
        dyaw = wz * dt
        self.yaw += dyaw
        if self.aoa_yaw_comp_tau > 0.0:
            self.yaw_lp += (1.0 - math.exp(-dt / self.aoa_yaw_comp_tau)) * (self.yaw - self.yaw_lp)
        else:
            self.yaw_lp = self.yaw
        if self.initialised and self.ego_motion:
            self.ekf.predict(t, dyaw, tuple(self.robot_vel * dt))

    def on_robot_velocity(self, vx, vy):
        """linear velocity of the fixed_frame origin, expressed in fixed_frame
        (only used with ego_motion, applied on the following IMU messages)"""
        self.robot_vel = np.array([vx, vy], dtype=float)

    def on_range(self, t, tag_id, d, sensor_pose=None):
        """calibrated range from tag_id; returns True if it was used"""
        if tag_id not in self.tags or not self.gates[tag_id].check(t, d):
            self.stats["range_gated"] += 1
            return False
        self.last_range[tag_id] = (t, d)
        if not self.initialised:
            self._try_init(t, sensor_pose)
            return self.initialised
        self._check_timeout(t)
        if not self.initialised:
            self._try_init(t, sensor_pose)
            return self.initialised

        self.ekf.predict(t)
        sx, sy, syaw = self._pose(sensor_pose)
        tag = self.tags[tag_id]
        tag_xy = np.array([sx, sy]) + rot(syaw) @ tag[:2]
        ok = self.ekf.update_range(d, tag_xy, self.target_height - tag[2], self.range_sigma)
        if ok:
            self.stats["range_ok"] += 1
            self.last_accepted_range_t = t
            self.range_rejects = 0
        else:
            self.stats["range_ekf_rejected"] += 1
            self.range_rejects += 1
            if self.range_rejects >= self.max_range_rejects:
                self.initialised = False
        return ok

    def on_bearing(self, t, anchor_id, az, sensor_pose=None):
        """azimuth measured by anchor_id (rad, from the antenna x axis)"""
        if not self.use_aoa or anchor_id not in self.anchors or not math.isfinite(az):
            return False
        # the sensor smoothing lags behind robot rotation: undo the part of the
        # robot rotation the (approximately first order) sensor filter has not
        # caught up with yet
        az = wrap_angle(az + (self.yaw_lp - self.yaw))
        self.last_bearing[anchor_id] = (t, az)
        if not self.initialised:
            return False
        self.ekf.predict(t)
        sx, sy, syaw = self._pose(sensor_pose)
        ax, ay, ayaw = self.anchors[anchor_id]
        origin = np.array([sx, sy]) + rot(syaw) @ np.array([ax, ay])
        ok = self.ekf.update_bearing(az, origin, syaw + ayaw, self.aoa_sigma)
        if ok:
            self.stats["aoa_ok"] += 1
            self.aoa_rejects = 0
        else:
            self.stats["aoa_rejected"] += 1
            self.aoa_rejects += 1
            if self.aoa_rejects >= self.max_aoa_rejects:
                # the ranges alone constrain the bearing only weakly (short
                # baseline), a filter stuck on a wrong bearing would keep
                # rejecting the AoA forever -> start over
                self.initialised = False
        return ok

    # ----------------------------------------------------------------- outputs

    def estimate(self, t, sensor_pose=None):
        """(position in fixed_frame (2,), its 2x2 covariance, velocity or None)
        predicted to time t, or None when there is no valid estimate"""
        if not self.initialised:
            return None
        self._check_timeout(t)
        if not self.initialised:
            return None
        self.ekf.predict(t)
        pos = self.ekf.x[:2].copy()
        cov = self.ekf.P[:2, :2].copy()
        vel = self.ekf.x[2:4].copy() if self.ekf.n == 4 else None
        if not self.ego_motion:
            # filter frame -> fixed_frame
            sx, sy, syaw = self._pose(sensor_pose)
            R = rot(-syaw)
            pos = R @ (pos - np.array([sx, sy]))
            cov = R @ cov @ R.T
            if vel is not None:
                vel = R @ vel
        return pos, cov, vel

    def stale_tags(self, t):
        return [k for k in self.tags
                if k not in self.last_range or t - self.last_range[k][0] > self.max_msg_delay]

    # ---------------------------------------------------------------- internal

    def _pose(self, sensor_pose):
        if self.ego_motion or sensor_pose is None:
            return 0.0, 0.0, 0.0
        return sensor_pose

    def _check_timeout(self, t):
        if self.last_accepted_range_t is not None and t - self.last_accepted_range_t > self.reinit_timeout:
            self.initialised = False

    def _try_init(self, t, sensor_pose):
        """least squares solve from the latest ranges (and bearing if fresh)"""
        fresh = [k for k, (tk, _) in self.last_range.items() if t - tk <= self.max_msg_delay]
        if len(fresh) < 3:
            return
        bearings = []
        if self.use_aoa:
            bearings = [(k, az) for k, (tk, az) in self.last_bearing.items()
                        if t - tk <= self.max_msg_delay]
            if self.anchors and not bearings:
                # wait for the AoA, the ranges alone observe the bearing only
                # weakly; fall back to the ranges after init_aoa_wait
                if self.init_wait_start is None:
                    self.init_wait_start = t
                if t - self.init_wait_start < self.init_aoa_wait:
                    return
        tag_pos = np.array([self.tags[k] for k in fresh])
        d = np.array([self.last_range[k][1] for k in fresh])
        dz = self.target_height - tag_pos[:, 2]

        def residuals(p):
            r = np.sqrt((p[0] - tag_pos[:, 0]) ** 2 + (p[1] - tag_pos[:, 1]) ** 2 + dz**2) - d
            r = list(r / self.range_sigma)
            for k, az in bearings:
                ax, ay, ayaw = self.anchors[k]
                r.append(wrap_angle(math.atan2(p[1] - ay, p[0] - ax) - ayaw - az) / self.aoa_sigma)
            return r

        rho = float(np.sqrt(max(np.mean(d) ** 2 - np.mean(dz) ** 2, 0.25)))
        starts = [rho * np.array([math.cos(a), math.sin(a)])
                  for a in np.linspace(-math.pi, math.pi, 8, endpoint=False)]
        for k, az in bearings:
            ax, ay, ayaw = self.anchors[k]
            starts.append(np.array([ax, ay]) + rho * np.array([math.cos(az + ayaw), math.sin(az + ayaw)]))
        best = None
        for s in starts:
            sol = least_squares(residuals, s, loss="soft_l1", f_scale=3.0)
            if sol.success and (best is None or sol.cost < best.cost):
                best = sol
        if best is None:
            return
        pos = best.x
        if not self.ego_motion:
            sx, sy, syaw = self._pose(sensor_pose)
            pos = np.array([sx, sy]) + rot(syaw) @ pos
        self.ekf.reset(t, pos, 0.3**2)
        self.initialised = True
        self.init_wait_start = None
        self.last_accepted_range_t = t
        self.range_rejects = 0
        self.aoa_rejects = 0
        self.stats["inits"] += 1
