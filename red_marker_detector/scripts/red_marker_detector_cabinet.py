#!/usr/bin/env python3
# """
# Red Marker Detector Node
# Author: Guangyuan Wang
# Date: August 2025

# This ROS node detects red markers in RGB-D images from an RGB-D camera (e.g., ASUS Xtion),
# estimates their 3D positions using depth data, and publishes:
# - Smoothed, stable 3D positions as PointStamped messages.
# - Pixel coordinates of each marker.
# - Visualization markers (RViz arrows for x/y/z axes).

# Markers are filtered based on temporal stability: only those with low deviation over
# the last N frames are published.

# Topics subscribed:
# - /xtion/rgb/image_raw (sensor_msgs/Image): RGB image
# - /xtion/depth_registered/image_raw (sensor_msgs/Image): Depth image
# - /xtion/rgb/camera_info (sensor_msgs/CameraInfo): Camera intrinsic parameters

# Topics published:
# - /marker_3d2_position_i (geometry_msgs/PointStamped): Stable 3D position for marker i
# - /marker_pixel_position_i (std_msgs/Int32MultiArray): 2D pixel position (u,v)
# - /marker_axes (visualization_msgs/Marker): x/y/z arrows for each marker

# """

import rospy
import cv2
import numpy as np
from collections import deque
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, Point
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
from std_msgs.msg import Int32MultiArray

class RedMarkerDetector:
    def __init__(self):
        rospy.init_node('red_marker_detector_node')
        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None
        self.latest_rgb = None
        self.latest_depth = None

        self.max_marker_count = 3
        self.history_len = 5
        self.stability_threshold = 0.01  # 1cm

        # For filtering
        self.marker_history = [deque(maxlen=self.history_len) for _ in range(self.max_marker_count)]

        rospy.Subscriber('/xtion/rgb/image_raw', Image, self.image_callback)
        rospy.Subscriber('/xtion/depth_registered/image_raw', Image, self.depth_callback)
        rospy.Subscriber('/xtion/rgb/camera_info', CameraInfo, self.camera_info_callback)

        self.marker_pub = rospy.Publisher('/marker_axes', Marker, queue_size=50)
        self.point_pubs = [
            rospy.Publisher(f'/marker_3d2_position_{i}', PointStamped, queue_size=1)
            for i in range(self.max_marker_count)
        ]
        self.pixel_pubs = [
        rospy.Publisher(f'/marker_pixel2_position_{i}', Int32MultiArray, queue_size=1)
        for i in range(self.max_marker_count)
]

        rospy.loginfo("Red marker detector with smoothing and stability check initialized.")
        rospy.spin()

    def camera_info_callback(self, msg):
        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]

    def image_callback(self, msg):
        self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.try_detect_markers()

    def depth_callback(self, msg):
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        self.try_detect_markers()

    def try_detect_markers(self):
        if self.latest_rgb is None or self.latest_depth is None:
            return
        if None in (self.fx, self.fy, self.cx, self.cy):
            return

        rgb = self.latest_rgb.copy()
        depth = self.latest_depth.copy()

        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [c for c in contours if cv2.contourArea(c) > 50]

        marker_list = []
        for c in contours:
            M = cv2.moments(c)
            if M["m00"] == 0:
                continue
            u = int(M["m10"] / M["m00"])
            v = int(M["m01"] / M["m00"])
            z = float(depth[v, u])
            if z == 0 or np.isnan(z):
                continue
            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy
            marker_list.append((x, y, z, u, v))

        # Sort by x descending
        marker_list.sort(key=lambda pt: pt[0], reverse=True)
        marker_list = marker_list[:self.max_marker_count]

        self.clear_old_markers()

        for i, (x, y, z, u, v) in enumerate(marker_list):
            pos = np.array([x, y, z])
            self.marker_history[i].append(pos)

            self.pixel_pubs[i].publish(Int32MultiArray(data=[u, v]))
            
            if len(self.marker_history[i]) < self.history_len:
                continue  # waiting for enough history

            history = np.array(self.marker_history[i])
            mean = np.mean(history, axis=0)
            max_dev = np.max(np.linalg.norm(history - mean, axis=1))

            if max_dev < self.stability_threshold:
                # stable, publish the filtered point
                self.publish_filtered_point(i, *mean)
                self.publish_axes(*mean, base_id=i * 10)
                rospy.loginfo(f"[Stable Marker #{i}] x={mean[0]:.3f}, y={mean[1]:.3f}, z={mean[2]:.3f}")
            else:
                rospy.loginfo(f"[Unstable Marker #{i}] deviation={max_dev:.4f}")

    def publish_filtered_point(self, i, x, y, z):
        point_msg = PointStamped()
        point_msg.header.stamp = rospy.Time.now()
        point_msg.header.frame_id = "xtion_rgb_optical_frame"
        point_msg.point.x = x
        point_msg.point.y = y
        point_msg.point.z = z
        self.point_pubs[i].publish(point_msg)

    def clear_old_markers(self):
        for marker_id in range(self.max_marker_count * 3):
            marker = Marker()
            marker.header.frame_id = "xtion_rgb_optical_frame"
            marker.header.stamp = rospy.Time.now()
            marker.ns = "marker_axes"
            marker.id = marker_id
            marker.action = Marker.DELETE
            self.marker_pub.publish(marker)

    def publish_axes(self, x, y, z, base_id):
        frame_id = "xtion_rgb_optical_frame"
        timestamp = rospy.Time.now()
        length = 0.1

        self.marker_pub.publish(self.create_arrow_marker(
            marker_id=base_id + 0,
            start=(x, y, z),
            end=(x + length, y, z),
            color=(1.0, 0.0, 0.0, 1.0),  # X
            frame_id=frame_id,
            timestamp=timestamp
        ))
        self.marker_pub.publish(self.create_arrow_marker(
            marker_id=base_id + 1,
            start=(x, y, z),
            end=(x, y + length, z),
            color=(0.0, 1.0, 0.0, 1.0),  # Y
            frame_id=frame_id,
            timestamp=timestamp
        ))
        self.marker_pub.publish(self.create_arrow_marker(
            marker_id=base_id + 2,
            start=(x, y, z),
            end=(x, y, z + length),
            color=(0.0, 0.0, 1.0, 1.0),  # Z
            frame_id=frame_id,
            timestamp=timestamp
        ))

    def create_arrow_marker(self, marker_id, start, end, color, frame_id, timestamp):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = timestamp
        marker.ns = "marker_axes"
        marker.id = marker_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.points = [Point(*start), Point(*end)]
        marker.scale.x = 0.02
        marker.scale.y = 0.04
        marker.scale.z = 0.06
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.lifetime = rospy.Duration(0)
        return marker

if __name__ == '__main__':
    try:
        RedMarkerDetector()
    except rospy.ROSInterruptException:
        pass
