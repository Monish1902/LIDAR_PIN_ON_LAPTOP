#!/usr/bin/env python3
"""
Waypoint marker node for lidar_slam_bringup.

Every `sample_period` seconds (default 10 s) the LiDAR position on the
SLAM map (TF map -> laser) is sampled.
  - If a flag already exists within `min_distance` of that position,
    nothing is placed; the node waits for the next sample.
  - Otherwise a red flag labelled P1..P6 is planted there.
At most `max_points` (default 6) flags are placed.
Only ONE instance of this node may run (it warns if it finds another).
"""

import math

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import (ConnectivityException, ExtrapolationException,
                     LookupException)
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# RGBA colours
RED = (1.0, 0.0, 0.0, 1.0)
DARK_RED = (0.55, 0.0, 0.0, 1.0)


class WaypointMarkerNode(Node):

    def __init__(self):
        super().__init__('waypoint_marker')

        # ---------------- Parameters (all adjustable) ----------------
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'laser')
        self.declare_parameter('sample_period', 10.0)   # seconds
        self.declare_parameter('min_distance', 0.5)     # metres
        self.declare_parameter('max_points', 6)
        self.declare_parameter('max_tf_age', 2.0)       # seconds
        self.declare_parameter('marker_topic', '/waypoint_markers')
        self.declare_parameter('marker_scale', 1.0)     # flag size factor
        self.declare_parameter('label_height', 0.25)    # metres
        self.declare_parameter('republish_period', 5.0)  # seconds

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.sample_period = float(
            self.get_parameter('sample_period').value)
        self.min_distance = float(self.get_parameter('min_distance').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.max_tf_age = float(self.get_parameter('max_tf_age').value)
        self.marker_topic = self.get_parameter('marker_topic').value
        self.marker_scale = float(self.get_parameter('marker_scale').value)
        self.label_height = float(self.get_parameter('label_height').value)
        republish_period = float(
            self.get_parameter('republish_period').value)

        # ---------------- TF listener (read-only, publishes nothing) -----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------------- Marker publisher ----------------
        marker_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, self.marker_topic, marker_qos)

        # ---------------- State ----------------
        self.accepted_points = []   # list of (x, y) in map frame
        self.sample_count = 0
        self.sample_timer = None

        # Remove flags left in RViz by a previous run of this node
        self.publish_delete_all()

        # Wait until SLAM provides map -> laser, then start 10 s timer
        self.wait_timer = self.create_timer(0.5, self.wait_for_slam)

        # Slow keep-alive re-publish (flags are also sent immediately
        # when planted), so a restarted RViz still gets them.
        self.republish_timer = self.create_timer(
            republish_period, self.publish_markers)

        self.get_logger().info(
            f'Waypoint marker started: tracking {self.map_frame} -> '
            f'{self.base_frame}, sample every {self.sample_period:.1f} s, '
            f'min distance {self.min_distance:.2f} m, '
            f'max {self.max_points} flags, publishing on '
            f'{self.marker_topic}')
        self.get_logger().info('Waiting for SLAM (map -> laser TF)...')

    # ================= Duplicate-instance guard =================

    def check_single_instance(self):
        """Warn if another node also publishes flags on our topic."""
        count = self.count_publishers(self.marker_topic)
        if count > 1:
            self.get_logger().error(
                f'{count} nodes are publishing on {self.marker_topic}! '
                'Only ONE waypoint_marker may run, otherwise flags jump '
                'and flicker. Stop the extra one '
                '(e.g. "pkill -f waypoint_marker", then relaunch).',
                throttle_duration_sec=10.0)

    # ================= 10-second timer =================

    def wait_for_slam(self):
        """Run every 0.5 s until the first valid pose is available."""
        if self.get_current_position() is None:
            return
        self.wait_timer.cancel()
        self.check_single_instance()
        self.sample_timer = self.create_timer(
            self.sample_period, self.sample_position)
        self.get_logger().info(
            f'SLAM is ready. First flag check in '
            f'{self.sample_period:.0f} s.')

    def sample_position(self):
        """Called exactly once every sample_period seconds."""
        self.check_single_instance()

        if len(self.accepted_points) >= self.max_points:
            self.sample_timer.cancel()
            return

        self.sample_count += 1
        n = self.sample_count

        position = self.get_current_position()
        if position is None:
            self.get_logger().warn(
                f'Check #{n}: no valid position - skipped')
            return
        x, y = position

        # ===== Is there already a flag on this spot? (only checked here)
        nearest_label, nearest_dist = self.find_nearest(x, y)
        if nearest_label is not None and nearest_dist < self.min_distance:
            self.get_logger().info(
                f'Check #{n} at ({x:+.2f}, {y:+.2f}): flag {nearest_label} '
                f'already here ({nearest_dist:.2f} m < '
                f'{self.min_distance:.2f} m) - waiting for a new location')
            return

        self.accepted_points.append((x, y))
        label = f'P{len(self.accepted_points)}'
        self.get_logger().info(
            f'Check #{n} at ({x:+.2f}, {y:+.2f}): no flag here - '
            f'PLANTED {label}')
        self.publish_markers()

        if len(self.accepted_points) >= self.max_points:
            self.sample_timer.cancel()
            self.get_logger().info(
                f'All {self.max_points} flags planted. '
                'Sampling stopped; flags stay on the map.')

    def find_nearest(self, x, y):
        """Return (label, distance) of the closest planted flag."""
        best_label, best_dist = None, math.inf
        for i, (px, py) in enumerate(self.accepted_points):
            dist = math.hypot(x - px, y - py)
            if dist < best_dist:
                best_label, best_dist = f'P{i + 1}', dist
        return best_label, best_dist

    # ================= Position from TF =================

    def get_current_position(self):
        """Return (x, y) of base_frame in map_frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except (LookupException, ConnectivityException,
                ExtrapolationException) as error:
            self.get_logger().info(
                f'Waiting for transform {self.map_frame} -> '
                f'{self.base_frame}: {error}',
                throttle_duration_sec=2.0)
            return None

        age = (self.get_clock().now()
               - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if age > self.max_tf_age:
            self.get_logger().warn(
                f'Transform is {age:.1f} s old - is SLAM still running?',
                throttle_duration_sec=2.0)
            return None

        return (tf.transform.translation.x, tf.transform.translation.y)

    # ================= RViz red flags =================

    def make_marker(self, ns, marker_id, marker_type, x, y, z,
                    size, color):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = TimeMsg()          # 0 = use latest data
        m.ns = ns
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = color
        # lifetime left at 0 = marker never expires
        return m

    def build_flag(self, index, x, y):
        """Red flag (base disc + pole + flag cloth) and label."""
        s = self.marker_scale
        pole_h = 0.60 * s

        base = self.make_marker(
            'flag_base', index, Marker.CYLINDER, x, y, 0.01 * s,
            (0.30 * s, 0.30 * s, 0.02 * s), RED)

        pole = self.make_marker(
            'flag_pole', index, Marker.CYLINDER, x, y, pole_h / 2.0,
            (0.03 * s, 0.03 * s, pole_h), DARK_RED)

        cloth = self.make_marker(
            'flag_cloth', index, Marker.TRIANGLE_LIST, x, y, 0.0,
            (1.0, 1.0, 1.0), RED)
        top = Point(x=0.0, y=0.0, z=pole_h)
        bottom = Point(x=0.0, y=0.0, z=pole_h - 0.20 * s)
        tip = Point(x=0.28 * s, y=0.0, z=pole_h - 0.10 * s)
        cloth.points = [top, bottom, tip, top, tip, bottom]

        label = self.make_marker(
            'flag_label', index, Marker.TEXT_VIEW_FACING, x, y,
            pole_h + 0.22 * s, (0.0, 0.0, self.label_height), RED)
        label.text = f'P{index + 1}'

        return [base, pole, cloth, label]

    def publish_markers(self):
        if not self.accepted_points:
            return
        array = MarkerArray()
        for i, (x, y) in enumerate(self.accepted_points):
            array.markers.extend(self.build_flag(i, x, y))
        self.marker_pub.publish(array)

    def publish_delete_all(self):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.action = Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[m]))


def main(args=None):
    rclpy.init(args=args)
    node = WaypointMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
