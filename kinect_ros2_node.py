#!/usr/bin/env python3
"""
Kinect Xbox 360 ROS2 Point Cloud Publisher

Publishes live point cloud data from Xbox 360 Kinect sensor
as sensor_msgs/PointCloud2 messages for visualization in RViz
and integration with Isaac Sim.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
from std_msgs.msg import Header
import numpy as np
import freenect
import struct
import time

# Kinect camera intrinsic parameters
FX_DEPTH = 594.21
FY_DEPTH = 591.04
CX_DEPTH = 339.5
CY_DEPTH = 242.7

DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480


class KinectPointCloudPublisher(Node):
    def __init__(self):
        super().__init__('kinect_pointcloud_publisher')

        # Publishers
        self.pc_publisher = self.create_publisher(PointCloud2, '/kinect/points', 10)
        self.depth_publisher = self.create_publisher(Image, '/kinect/depth/image_raw', 10)
        self.rgb_publisher = self.create_publisher(Image, '/kinect/rgb/image_raw', 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, '/kinect/camera_info', 10)

        # Parameters
        self.declare_parameter('frame_rate', 30.0)
        self.declare_parameter('frame_id', 'kinect_frame')

        self.frame_rate = self.get_parameter('frame_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        # Timer for publishing
        timer_period = 1.0 / self.frame_rate
        self.timer = self.create_timer(timer_period, self.publish_pointcloud)

        # Test Kinect access
        self.init_kinect()

        self.get_logger().info(f'Kinect Point Cloud Publisher started at {self.frame_rate} Hz')
        self.get_logger().info('Publishing to /kinect/points (PointCloud2)')

    def init_kinect(self):
        """Test Kinect sensor access."""
        try:
            # Just test that we can get a frame - sync API handles device management
            depth, _ = freenect.sync_get_depth()
            if depth is None:
                raise RuntimeError("Could not get depth frame from Kinect")
            self.get_logger().info('Kinect initialized successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize Kinect: {e}')
            raise

    def get_depth(self):
        """Capture depth frame from Kinect."""
        depth, _ = freenect.sync_get_depth()
        return depth

    def get_rgb(self):
        """Capture RGB frame from Kinect."""
        rgb, _ = freenect.sync_get_video()
        return rgb

    def depth_to_pointcloud2(self, depth, rgb=None):
        """Convert depth image to PointCloud2 message."""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id

        # Create mesh grid of pixel coordinates
        u = np.arange(DEPTH_WIDTH)
        v = np.arange(DEPTH_HEIGHT)
        u, v = np.meshgrid(u, v)

        # Flatten arrays
        u = u.flatten().astype(np.float32)
        v = v.flatten().astype(np.float32)
        depth_flat = depth.flatten().astype(np.float32)

        # Filter out invalid depth values
        valid = (depth_flat > 0) & (depth_flat < 10000)
        u = u[valid]
        v = v[valid]
        depth_flat = depth_flat[valid]

        # Convert to meters
        z = depth_flat / 1000.0

        # Back-project to 3D
        x = (u - CX_DEPTH) * z / FX_DEPTH
        y = (v - CY_DEPTH) * z / FY_DEPTH

        # Get colors if available
        if rgb is not None:
            rgb_flat = rgb.reshape(-1, 3)[valid]
            r = rgb_flat[:, 0].astype(np.uint8)
            g = rgb_flat[:, 1].astype(np.uint8)
            b = rgb_flat[:, 2].astype(np.uint8)
        else:
            r = np.full(len(x), 255, dtype=np.uint8)
            g = np.full(len(x), 255, dtype=np.uint8)
            b = np.full(len(x), 255, dtype=np.uint8)

        # Pack RGB into single float
        rgb_packed = np.zeros(len(x), dtype=np.float32)
        for i in range(len(x)):
            rgb_int = (int(r[i]) << 16) | (int(g[i]) << 8) | int(b[i])
            rgb_packed[i] = struct.unpack('f', struct.pack('I', rgb_int))[0]

        # Create point cloud data
        points = np.zeros(len(x), dtype=[
            ('x', np.float32),
            ('y', np.float32),
            ('z', np.float32),
            ('rgb', np.float32)
        ])
        points['x'] = x
        points['y'] = y
        points['z'] = z
        points['rgb'] = rgb_packed

        # Create PointCloud2 message
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(x)
        msg.is_dense = False
        msg.is_bigendian = False

        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        msg.point_step = 16  # 4 floats * 4 bytes
        msg.row_step = msg.point_step * len(x)
        msg.data = points.tobytes()

        return msg

    def create_depth_image_msg(self, depth):
        """Create depth Image message."""
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = DEPTH_HEIGHT
        msg.width = DEPTH_WIDTH
        msg.encoding = '16UC1'
        msg.is_bigendian = False
        msg.step = DEPTH_WIDTH * 2
        msg.data = depth.astype(np.uint16).tobytes()
        return msg

    def create_rgb_image_msg(self, rgb):
        """Create RGB Image message."""
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = DEPTH_HEIGHT
        msg.width = DEPTH_WIDTH
        msg.encoding = 'rgb8'
        msg.is_bigendian = False
        msg.step = DEPTH_WIDTH * 3
        msg.data = rgb.tobytes()
        return msg

    def create_camera_info_msg(self):
        """Create CameraInfo message."""
        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = DEPTH_HEIGHT
        msg.width = DEPTH_WIDTH
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.k = [FX_DEPTH, 0.0, CX_DEPTH, 0.0, FY_DEPTH, CY_DEPTH, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [FX_DEPTH, 0.0, CX_DEPTH, 0.0, 0.0, FY_DEPTH, CY_DEPTH, 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg

    def publish_pointcloud(self):
        """Capture and publish point cloud."""
        try:
            depth = self.get_depth()
            if depth is None:
                self.get_logger().warn('Failed to get depth frame')
                return

            rgb = self.get_rgb()

            # Publish point cloud
            pc_msg = self.depth_to_pointcloud2(depth, rgb)
            self.pc_publisher.publish(pc_msg)

            # Publish depth image
            depth_msg = self.create_depth_image_msg(depth)
            self.depth_publisher.publish(depth_msg)

            # Publish RGB image
            if rgb is not None:
                rgb_msg = self.create_rgb_image_msg(rgb)
                self.rgb_publisher.publish(rgb_msg)

            # Publish camera info
            camera_info_msg = self.create_camera_info_msg()
            self.camera_info_pub.publish(camera_info_msg)

        except Exception as e:
            self.get_logger().error(f'Error publishing point cloud: {e}')

    def destroy_node(self):
        """Clean up on shutdown."""
        freenect.sync_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    print("=" * 50)
    print("Kinect Xbox 360 ROS2 Point Cloud Publisher")
    print("=" * 50)

    try:
        node = KinectPointCloudPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
