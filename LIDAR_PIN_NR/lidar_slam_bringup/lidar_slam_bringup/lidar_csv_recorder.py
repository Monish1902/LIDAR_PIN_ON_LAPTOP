#!/usr/bin/env python3

import csv
import math
import os
import glob

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry

from tf2_ros import Buffer, TransformListener


OUTPUT_DIR = os.path.expanduser("~/Documents/lidar_csv_data")


class LidarCSVRecorder(Node):

    def __init__(self):
        super().__init__("lidar_csv_recorder")

        # ---------------------------------------------------------
        # Create output directory
        # ---------------------------------------------------------
        os.makedirs(OUTPUT_DIR, exist_ok=True)

        # ---------------------------------------------------------
        # Find next CSV number
        # ---------------------------------------------------------
        existing_files = glob.glob(
            os.path.join(OUTPUT_DIR, "LIDAR_DATA_*.csv")
        )

        numbers = []

        for filename in existing_files:
            try:
                name = os.path.basename(filename)
                number = int(
                    name.replace("LIDAR_DATA_", "")
                        .replace(".csv", "")
                )
                numbers.append(number)
            except ValueError:
                pass

        if numbers:
            next_number = max(numbers) + 1
        else:
            next_number = 1

        self.output_file = os.path.join(
            OUTPUT_DIR,
            f"LIDAR_DATA_{next_number:03d}.csv"
        )

        # ---------------------------------------------------------
        # Open CSV
        # ---------------------------------------------------------
        self.csv_file = open(
            self.output_file,
            "w",
            newline="",
            buffering=1
        )

        self.writer = csv.writer(self.csv_file)

        # ---------------------------------------------------------
        # CSV HEADER
        # ---------------------------------------------------------
        self.writer.writerow([
            "scan_id",
            "timestamp",
            "quality",
            "angle_deg",
            "distance_mm",
            "x_position",
            "y_position",
            "orientation",
            "imu",
            "tf"
        ])

        # ---------------------------------------------------------
        # Scan counter
        # ---------------------------------------------------------
        self.scan_id = 0

        # ---------------------------------------------------------
        # Latest IMU
        # ---------------------------------------------------------
        self.latest_imu = None

        # ---------------------------------------------------------
        # TF
        # ---------------------------------------------------------
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # ---------------------------------------------------------
        # LiDAR
        # ---------------------------------------------------------
        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            10
        )

        # ---------------------------------------------------------
        # Optional IMU
        # ---------------------------------------------------------
        self.imu_subscription = self.create_subscription(
            Imu,
            "/imu",
            self.imu_callback,
            10
        )

        # ---------------------------------------------------------
        # Optional odometry
        # Your existing RF2O publishes /odom_rf2o
        # ---------------------------------------------------------
        self.odom_x = None
        self.odom_y = None
        self.odom_yaw = None

        self.odom_subscription = self.create_subscription(
            Odometry,
            "/odom_rf2o",
            self.odom_callback,
            10
        )

        # ---------------------------------------------------------
        # Status
        # ---------------------------------------------------------
        self.get_logger().info(
            "=============================================="
        )

        self.get_logger().info(
            "        LIDAR CSV RECORDER STARTED"
        )

        self.get_logger().info(
            f"CSV FILE: {self.output_file}"
        )

        self.get_logger().info(
            "Listening to /scan"
        )

        self.get_logger().info(
            "Listening to /odom_rf2o"
        )

        self.get_logger().info(
            "Listening to /imu (if available)"
        )

        self.get_logger().info(
            "=============================================="
        )

    # =============================================================
    # IMU
    # =============================================================

    def imu_callback(self, msg):

        self.latest_imu = msg

    # =============================================================
    # ODOMETRY
    # =============================================================

    def odom_callback(self, msg):

        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # Quaternion -> yaw
        sin_yaw = 2.0 * (qw * qz + qx * qy)

        cos_yaw = (
            1.0
            - 2.0 * (qy * qy + qz * qz)
        )

        self.odom_yaw = math.atan2(
            sin_yaw,
            cos_yaw
        )

    # =============================================================
    # LASER SCAN
    # =============================================================

    def scan_callback(self, msg):

        self.scan_id += 1

        timestamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        # ---------------------------------------------------------
        # Get TF pose
        # ---------------------------------------------------------

        x_position = ""
        y_position = ""
        orientation = ""
        tf_value = ""

        try:

            transform = self.tf_buffer.lookup_transform(
                "odom",
                msg.header.frame_id,
                rclpy.time.Time()
            )

            x_position = round(
                transform.transform.translation.x,
                6
            )

            y_position = round(
                transform.transform.translation.y,
                6
            )

            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w

            sin_yaw = 2.0 * (
                qw * qz + qx * qy
            )

            cos_yaw = (
                1.0
                - 2.0 * (
                    qy * qy
                    + qz * qz
                )
            )

            yaw = math.atan2(
                sin_yaw,
                cos_yaw
            )

            orientation = round(
                math.degrees(yaw),
                6
            )

            tf_value = (
                f"odom->{msg.header.frame_id}"
            )

        except Exception:

            # If TF isn't available yet,
            # use RF2O odometry if available.

            if (
                self.odom_x is not None
                and self.odom_y is not None
            ):

                x_position = round(
                    self.odom_x,
                    6
                )

                y_position = round(
                    self.odom_y,
                    6
                )

                if self.odom_yaw is not None:

                    orientation = round(
                        math.degrees(
                            self.odom_yaw
                        ),
                        6
                    )

                tf_value = "odom_rf2o"

        # ---------------------------------------------------------
        # IMU value
        # ---------------------------------------------------------

        imu_value = ""

        if self.latest_imu is not None:

            imu = self.latest_imu

            imu_value = (
                f"ax={imu.linear_acceleration.x:.6f};"
                f"ay={imu.linear_acceleration.y:.6f};"
                f"az={imu.linear_acceleration.z:.6f};"
                f"gx={imu.angular_velocity.x:.6f};"
                f"gy={imu.angular_velocity.y:.6f};"
                f"gz={imu.angular_velocity.z:.6f}"
            )

        # ---------------------------------------------------------
        # Every LiDAR point becomes one CSV row
        # ---------------------------------------------------------

        for i, distance in enumerate(msg.ranges):

            angle_rad = (
                msg.angle_min
                + i * msg.angle_increment
            )

            angle_deg = math.degrees(
                angle_rad
            )

            # -----------------------------------------------------
            # Distance in millimeters
            # -----------------------------------------------------

            if (
                math.isnan(distance)
                or math.isinf(distance)
                or distance < msg.range_min
                or distance > msg.range_max
            ):

                distance_mm = ""

            else:

                distance_mm = round(
                    distance * 1000.0,
                    2
                )

            # -----------------------------------------------------
            # Quality
            #
            # RPLIDAR ROS driver commonly places
            # measurement quality in LaserScan.intensities.
            # -----------------------------------------------------

            if (
                msg.intensities
                and i < len(msg.intensities)
            ):

                quality = msg.intensities[i]

            else:

                quality = ""

            # -----------------------------------------------------
            # Write row
            # -----------------------------------------------------

            self.writer.writerow([
                self.scan_id,
                f"{timestamp:.9f}",
                quality,
                f"{angle_deg:.4f}",
                distance_mm,
                x_position,
                y_position,
                orientation,
                imu_value,
                tf_value
            ])

        # ---------------------------------------------------------
        # Status every 10 scans
        # ---------------------------------------------------------

        if self.scan_id % 10 == 0:

            self.get_logger().info(
                f"Recorded scan {self.scan_id} | "
                f"{len(msg.ranges)} points | "
                f"{os.path.basename(self.output_file)}"
            )

    # =============================================================
    # SHUTDOWN
    # =============================================================

    def close_file(self):

        try:
            self.csv_file.flush()
            self.csv_file.close()

        except Exception:
            pass


def main():

    rclpy.init()

    node = LidarCSVRecorder()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().info(
            "Stopping CSV recorder..."
        )

    finally:

        node.close_file()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":

    main()
