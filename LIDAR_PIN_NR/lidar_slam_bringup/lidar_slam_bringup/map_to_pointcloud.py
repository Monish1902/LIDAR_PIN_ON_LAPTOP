#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


class MapToPointCloud(Node):

    def __init__(self):
        super().__init__('map_to_pointcloud')

        # ==================================================
        # SETTINGS
        # ==================================================

        self.wall_height = 1.5

        self.occupancy_threshold = 50

        # A wall must be observed this many times
        # before becoming permanent.
        self.confirmation_required = 2

        # Minimum occupied neighbours.
        # This removes isolated points/noise.
        self.minimum_neighbours = 2

        # ==================================================
        # MEMORY
        # ==================================================

        # Number of times a possible wall has been observed
        self.wall_observations = {}

        # Permanent 3D wall map
        self.confirmed_walls = set()

        # ==================================================
        # SUBSCRIBER
        # ==================================================

        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        # ==================================================
        # POINT CLOUD
        # ==================================================

        self.pointcloud_publisher = self.create_publisher(
            PointCloud2,
            '/map_3d',
            10
        )

        # ==================================================
        # SOLID WALL MARKER
        # ==================================================

        self.wall_publisher = self.create_publisher(
            Marker,
            '/map_3d_walls',
            10
        )

        # Avoid unnecessarily rebuilding the marker
        self.marker_dirty = True

        self.get_logger().info(
            '=========================================='
        )
        self.get_logger().info(
            'PERSISTENT 2D -> 3D WALL MAP'
        )
        self.get_logger().info(
            'Wall height: 1.5 metres'
        )
        self.get_logger().info(
            'Confirmation: 2 observations'
        )
        self.get_logger().info(
            'Minimum neighbours: 2'
        )
        self.get_logger().info(
            'Confirmed walls are NEVER deleted'
        )
        self.get_logger().info(
            '=========================================='
        )

    # ======================================================
    # MAP CALLBACK
    # ======================================================

    def map_callback(self, msg):

        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        # --------------------------------------------------
        # Occupied cells
        # --------------------------------------------------

        occupied = set()

        for row in range(height):

            base = row * width

            for col in range(width):

                if msg.data[base + col] >= self.occupancy_threshold:

                    occupied.add((row, col))

        # --------------------------------------------------
        # Find possible wall cells
        # --------------------------------------------------

        candidates = []

        for row, col in occupied:

            up = (row + 1, col) in occupied
            down = (row - 1, col) in occupied
            left = (row, col - 1) in occupied
            right = (row, col + 1) in occupied

            neighbour_count = (
                int(up) +
                int(down) +
                int(left) +
                int(right)
            )

            # Ignore isolated points/noise
            if neighbour_count < self.minimum_neighbours:
                continue

            # Must touch free/unknown space somewhere
            if not (up and down and left and right):

                candidates.append((row, col))

        # --------------------------------------------------
        # Confirm persistent walls
        # --------------------------------------------------

        new_walls = 0

        for row, col in candidates:

            # Convert to world coordinates.

            x = origin_x + (col + 0.5) * resolution
            y = origin_y + (row + 0.5) * resolution

            # Quantize into a stable world-coordinate key.

            key = (
                round(x / resolution),
                round(y / resolution)
            )

            # Already permanent?
            if key in self.confirmed_walls:
                continue

            # Increase confidence.
            count = self.wall_observations.get(key, 0) + 1

            self.wall_observations[key] = count

            # Confirm.
            if count >= self.confirmation_required:

                self.confirmed_walls.add(key)

                new_walls += 1

        # --------------------------------------------------
        # Publish only if something changed
        # --------------------------------------------------

        if new_walls > 0:

            self.marker_dirty = True

            self.publish_walls(
                msg,
                resolution
            )

        # --------------------------------------------------
        # Point cloud of confirmed walls
        # --------------------------------------------------

        if self.marker_dirty:

            self.publish_pointcloud(
                msg,
                resolution
            )

            self.marker_dirty = False

        self.get_logger().info(
            f'Walls: {len(self.confirmed_walls)} | '
            f'new: {new_walls}',
            throttle_duration_sec=5.0
        )

    # ======================================================
    # POINT CLOUD
    # ======================================================

    def publish_pointcloud(self, msg, resolution):

        points = []

        # 5 cm vertical spacing
        z_resolution = 0.05

        z = 0.0

        while z <= self.wall_height:

            for key_x, key_y in self.confirmed_walls:

                x = key_x * resolution
                y = key_y * resolution

                points.append(
                    (x, y, z)
                )

            z += z_resolution

        header = Header()

        header.stamp = msg.header.stamp
        header.frame_id = msg.header.frame_id

        cloud = point_cloud2.create_cloud_xyz32(
            header,
            points
        )

        self.pointcloud_publisher.publish(cloud)

    # ======================================================
    # YELLOW SOLID WALL
    # ======================================================

    def publish_walls(self, msg, resolution):

        marker = Marker()

        marker.header.frame_id = msg.header.frame_id
        marker.header.stamp = msg.header.stamp

        marker.ns = 'persistent_3d_walls'

        marker.id = 0

        marker.type = Marker.CUBE_LIST

        marker.action = Marker.ADD

        # Each cube = one map cell
        marker.scale.x = resolution
        marker.scale.y = resolution
        marker.scale.z = self.wall_height

        # ==============================================
        # YELLOW
        # ==============================================

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        # ==============================================
        # ADD ALL CONFIRMED WALLS
        # ==============================================

        for key_x, key_y in self.confirmed_walls:

            p = Point()

            p.x = key_x * resolution

            p.y = key_y * resolution

            # Center vertically at 0.75 m
            p.z = self.wall_height / 2.0

            marker.points.append(p)

        self.wall_publisher.publish(marker)

        self.get_logger().info(
            f'3D WALL MAP UPDATED: '
            f'{len(self.confirmed_walls)} permanent cells'
        )


def main(args=None):

    rclpy.init(args=args)

    node = MapToPointCloud()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
