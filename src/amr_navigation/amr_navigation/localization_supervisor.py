"""Supervise Nav2 localization in the restaurant simulation."""

import math

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import ParticleCloud
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from .kidnapped_policy import Evidence, particle_metrics, Policy, ScanMap, wrap


def yaw(q):
    """Extract planar heading."""
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def pose(p):
    """Return planar coordinates."""
    return p.position.x, p.position.y, yaw(p.orientation)


def stamp(msg):
    """Read simulation seconds."""
    return Time.from_msg(msg.header.stamp).nanoseconds * 1e-9


def covariance_ok(c, distance, degrees):
    """Check both planar variances and heading variance."""
    return (0 <= c[0] <= distance**2 and 0 <= c[7] <= distance**2
            and 0 <= c[35] <= math.radians(degrees)**2)


def confident_pose(c):
    """Bound planar RMS spread and heading sigma, not absolute pose error."""
    return (0 <= c[0] and 0 <= c[7] and c[0] + c[7] < 0.20**2
            and 0 <= c[35] < math.radians(10)**2)


class LossDetector:
    """Require sustained scan disagreement, including when AMCL is overconfident."""

    def __init__(self):
        self.previous = None
        self.since = None
        self.jump_until = -1

    def lost(self, t, transform, match, uncertain):
        """Use a higher mismatch threshold with independent evidence of drift."""
        if self.previous:
            last, (x, y, th) = self.previous
            if not 0 < t - last < 0.5:
                self.since = None
            elif (math.hypot(transform[0] - x, transform[1] - y) > 0.30
                  or abs(wrap(transform[2] - th)) > math.radians(15)):
                self.jump_until = t + 1.5
        self.previous = t, transform
        threshold = 0.55 if uncertain or t < self.jump_until else 0.40
        if match >= threshold:
            self.since = None
        elif self.since is None:
            self.since = t
        return self.since is not None and t - self.since >= 1.0


def spin_clear(scan, laser):
    """Check measured endpoints in the swept disk, limited to visible space."""
    r = np.asarray(scan.ranges)
    valid = np.isfinite(r) & (r >= scan.range_min) & (r < scan.range_max)
    if valid.sum() < 60 or np.any(np.isnan(r) | (r < scan.range_min)):
        return False
    a = scan.angle_min + np.flatnonzero(valid)*scan.angle_increment + laser[2]
    return np.min(np.hypot(laser[0] + r[valid]*np.cos(a),
                           laser[1] + r[valid]*np.sin(a))) >= 0.575


class LocalizationSupervisor(Node):
    """Gate velocity and planning while gathering robot-only localization evidence."""

    def __init__(self):
        super().__init__('localization_supervisor')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.grid = self.scan = self.amcl = self.cloud = self.odom = None
        self.state = 'WAITING'
        self.detector = LossDetector()
        self.turn = 0.0
        self.last_scan = self.last_update = self.last_tick = -1.0
        self.evidence = None
        self.clear_count = 0
        self.pending = []
        self.output = self.create_publisher(Twist, 'cmd_vel_supervised', 1)
        self.permit = self.create_publisher(Header, 'localization_permit', 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.load_map, latched)
        # AMCL may have published its only stationary pose before we joined.
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, latched)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self.forward, 1)
        self.create_subscription(Odometry, 'odometry/filtered', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.manual, 1)
        for topic, kind, attr in [('scan', LaserScan, 'scan'),
                                  ('particle_cloud', ParticleCloud, 'cloud')]:
            self.create_subscription(kind, topic, lambda m, a=attr: setattr(self, a, m),
                                     qos_profile_sensor_data)
        self.reset = self.create_client(Empty, 'reinitialize_global_localization')
        self.update = self.create_client(Empty, 'request_nomotion_update')
        self.clear = [self.create_client(ClearEntireCostmap,
                      f'{name}_costmap/clear_entirely_{name}_costmap')
                      for name in ('local', 'global')]
        self.create_timer(0.05, self.tick)

    def on_pose(self, msg):
        """Cache the last transient-local AMCL estimate."""
        self.amcl = msg

    def load_map(self, msg):
        """Build the endpoint distance field once per map."""
        i = msg.info
        self.grid = ScanMap(msg.data, i.width, i.height, i.resolution, pose(i.origin))

    def forward(self, msg):
        """Pass Nav2 commands only when localization is available."""
        if self.state == 'READY' and self.now() - self.last_scan < 0.5:
            self.output.publish(msg)

    def now(self):
        """Read the ROS clock."""
        return self.get_clock().now().nanoseconds * 1e-9

    def transition(self, state):
        """Log state transitions once."""
        if self.state != state:
            self.get_logger().info(f'{self.state} -> {state} at {self.now():.2f} s')
            self.state = state
            if state != 'READY':
                self.output.publish(Twist())

    def on_odom(self, msg):
        """Integrate measured rotation without using ground truth."""
        if self.odom and self.state in ('SEARCH', 'HOLD'):
            self.turn += abs(wrap(pose(msg.pose.pose)[2] - pose(self.odom.pose.pose)[2]))
        self.odom = msg

    def manual(self, msg):
        """Accept a new RViz pose, but require fresh agreement before releasing."""
        if msg.header.frame_id == 'map':
            self.epoch = self.now()
            self.manual_since = None
            self.transition('MANUAL')

    def lookup(self, frame, child, when):
        """Look up a planar transform at scan time."""
        tr = self.tf.lookup_transform(frame, child, when).transform
        return tr.translation.x, tr.translation.y, yaw(tr.rotation)

    def observe(self, now):
        """Retry a pending scan until its timestamped TF becomes available."""
        s = self.scan
        if not self.grid or not s or not self.amcl or not self.odom:
            return
        t = stamp(s)
        if t <= self.last_scan or not -0.1 <= now - t < 0.5:
            return
        when = Time.from_msg(s.header.stamp)
        try:
            laser = self.lookup('base_footprint', s.header.frame_id, when)
            ml = self.lookup('map', s.header.frame_id, when)
            mo = self.lookup('map', 'odom', when)
        except TransformException:
            return
        angles = s.angle_min + np.arange(len(s.ranges))*s.angle_increment
        fit = self.grid.evaluate(s.ranges, angles, s.range_min, s.range_max, ml)
        # Empty render frames carry no evidence. Never refresh the 0.5 s watchdog
        # from them. A short return or invalid range still inhibits spin immediately.
        if not fit and np.all(np.isposinf(s.ranges)):
            return
        if not fit:
            self.get_logger().warn('Insufficient LiDAR returns. Holding motion.',
                                   throttle_duration_sec=5.0)
            self.clear_count = 0
            self.evidence = None
            return
        self.last_scan = t
        self.clear_count = self.clear_count + 1 if spin_clear(s, laser) else 0
        match = fit['match_fraction']
        c = self.amcl.pose.covariance
        confident = confident_pose(c)
        if self.state in ('READY', 'WAITING'):
            if self.detector.lost(t, mo, match, not covariance_ok(c, 0.30, 15)):
                self.get_logger().warn(f'Persistent scan mismatch: {match:.1%}')
                self.started = now
                self.turn = 0.0
                self.policy = Policy(hold=1.0, min_turn=0.0)
                self.transition('STOPPING')
            elif match >= 0.55:
                self.transition('READY')
        elif self.state == 'MANUAL':
            if (match >= 0.70 and confident and stamp(self.amcl) >= self.epoch
                    and abs(t - stamp(self.amcl)) < 1.5):
                if self.manual_since is None:
                    self.manual_since = t
                elif t - self.manual_since >= 2:
                    self.begin_clear(now)
            else:
                self.manual_since = None
        elif self.state in ('SEARCH', 'HOLD'):
            cloud = self.cloud
            self.evidence = None
            age_limit = 8 if self.state == 'HOLD' else 1.5
            if (cloud and self.amcl.header.frame_id == cloud.header.frame_id == 'map'
                    and min(stamp(self.amcl), stamp(cloud)) >= self.epoch
                    and -0.1 <= t - stamp(self.amcl) <= 1.5
                    and -0.1 <= t - stamp(cloud) <= age_limit):
                particles = [(*pose(p.pose), p.weight) for p in cloud.particles]
                metrics = particle_metrics(particles, pose(self.amcl.pose.pose))
                if metrics:
                    mass = metrics['hypothesis_mass']
                    self.evidence = Evidence(t, True, *mo, confident, mass, match)
                    self.get_logger().info(
                        f'match={match:.2f} mass={mass:.2f} covariance_ok={confident} '
                        f'turn={self.turn:.2f}', throttle_duration_sec=2.0)

    def begin_clear(self, now):
        """Wait for both costmaps to acknowledge clearing."""
        self.transition('CLEARING')
        self.deadline = now + 5
        self.pending = [c.call_async(ClearEntireCostmap.Request()) for c in self.clear]

    def fail(self, reason):
        """Latch the stop until a manual initial pose arrives."""
        self.transition('ASSISTANCE')
        self.get_logger().error(f'{reason}. Check surroundings and use RViz 2D Pose Estimate.')

    def recover(self, now, fresh):
        """Return the allowed spin rate for this recovery tick."""
        if self.state == 'CLEARING':
            if now > self.deadline:
                self.fail('Costmap or sensor timeout')
            elif all(f.done() for f in self.pending):
                if any(f.exception() for f in self.pending):
                    self.fail('Costmap clearing failed')
                elif fresh:
                    self.detector = LossDetector()
                    self.transition('READY')
            return 0.0
        if self.state not in ('STOPPING', 'RESETTING', 'SEARCH', 'HOLD'):
            return 0.0
        if now - self.started >= 120:
            self.fail('Recovery timeout')
        elif self.state == 'STOPPING':
            v = self.odom.twist.twist
            if (fresh and self.clear_count >= 3 and now - self.started >= 0.8
                    and abs(v.linear.x) < 0.02 and abs(v.angular.z) < 0.03
                    and self.reset.service_is_ready()):
                self.pending = [self.reset.call_async(Empty.Request())]
                self.transition('RESETTING')
            elif now - self.started > 2:
                self.get_logger().warn(
                    f'Waiting for stop, AMCL and spin clearance: fresh={fresh}, '
                    f'clear_scans={self.clear_count}', throttle_duration_sec=5.0)
        elif self.state == 'RESETTING':
            if self.pending[0].done():
                if self.pending[0].exception():
                    self.fail('AMCL service failed')
                else:
                    self.epoch = now
                    self.evidence = None
                    self.transition('SEARCH')
        else:
            action = self.policy.decide(now, self.turn, self.evidence,
                                        fresh and self.clear_count >= 3)
            if action == 'ROTATE':
                self.transition('SEARCH')
                return 0.20
            if action == 'HOLD_CANDIDATE':
                self.transition('HOLD')
            elif action == 'INTERNAL_CONVERGED':
                self.begin_clear(now)
            elif action == 'RESEED':
                self.transition('STOPPING')
            elif action != 'WAIT_SCAN':
                self.fail(self.policy.reason)
        return 0.0

    def tick(self):
        """Drive the interlock and issue bounded stationary updates."""
        now = self.now()
        if now < self.last_tick:
            self.last_scan = -1.0
            self.fail('Simulation clock moved backwards')
        self.last_tick = now
        self.observe(now)
        fresh = (self.odom is not None and -0.1 <= now - stamp(self.odom) < 0.5
                 and 0 <= now - self.last_scan < 0.5)
        if not fresh:
            self.clear_count = 0
            if self.state == 'READY':
                self.get_logger().warn('No usable scan/TF or odometry for 0.5 s')
                self.detector = LossDetector()
                self.transition('WAITING')
        if self.state == 'READY':
            self.permit.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id='map'))
            return
        self.permit.publish(Header())
        if (self.state in ('HOLD', 'MANUAL') and now - self.last_update >= 0.5
                and self.update.service_is_ready()):
            self.update.call_async(Empty.Request())
            self.last_update = now
        cmd = Twist()
        cmd.angular.z = self.recover(now, fresh)
        self.output.publish(cmd)


def main(args=None):
    """Run the supervisor with serialized callbacks."""
    rclpy.init(args=args)
    node = LocalizationSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
