#!/usr/bin/env python3
"""
Kinect Xbox 360 Point Cloud Generator

Captures depth and RGB data from Xbox 360 Kinect sensor
and generates a 3D point cloud saved as PLY file.
"""

import numpy as np
import freenect
import cv2
import open3d as o3d
import os
from datetime import datetime


# Kinect camera intrinsic parameters (approximate values for Xbox 360 Kinect)
FX_DEPTH = 594.21
FY_DEPTH = 591.04
CX_DEPTH = 339.5
CY_DEPTH = 242.7

# Depth image dimensions
DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480


def get_depth():
    """Capture depth frame from Kinect."""
    depth, _ = freenect.sync_get_depth()
    return depth


def get_rgb():
    """Capture RGB frame from Kinect."""
    rgb, _ = freenect.sync_get_video()
    return rgb


def depth_to_pointcloud(depth, rgb=None):
    """
    Convert depth image to 3D point cloud.

    Args:
        depth: 2D numpy array of depth values (in mm)
        rgb: Optional RGB image for coloring the point cloud

    Returns:
        open3d.geometry.PointCloud object
    """
    # Create mesh grid of pixel coordinates
    u = np.arange(DEPTH_WIDTH)
    v = np.arange(DEPTH_HEIGHT)
    u, v = np.meshgrid(u, v)

    # Flatten arrays
    u = u.flatten()
    v = v.flatten()
    depth_flat = depth.flatten().astype(np.float32)

    # Filter out invalid depth values (0 or too far)
    valid = (depth_flat > 0) & (depth_flat < 10000)
    u = u[valid]
    v = v[valid]
    depth_flat = depth_flat[valid]

    # Convert to meters
    z = depth_flat / 1000.0

    # Back-project to 3D using pinhole camera model
    x = (u - CX_DEPTH) * z / FX_DEPTH
    y = (v - CY_DEPTH) * z / FY_DEPTH

    # Stack into Nx3 array
    points = np.stack([x, y, z], axis=-1)

    # Create Open3D point cloud
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)

    # Add colors if RGB image is provided
    if rgb is not None:
        rgb_flat = rgb.reshape(-1, 3)[valid]
        # Normalize to [0, 1] range and convert BGR to RGB if needed
        colors = rgb_flat.astype(np.float32) / 255.0
        pcd.colors = o3d.utility.Vector3dVector(colors)

    return pcd


def capture_pointcloud(output_dir="output", with_color=True):
    """
    Capture a single point cloud from Kinect.

    Args:
        output_dir: Directory to save output files
        with_color: Whether to include RGB color data

    Returns:
        Path to saved PLY file
    """
    os.makedirs(output_dir, exist_ok=True)

    print("Capturing depth frame...")
    depth = get_depth()

    rgb = None
    if with_color:
        print("Capturing RGB frame...")
        rgb = get_rgb()

    print("Converting to point cloud...")
    pcd = depth_to_pointcloud(depth, rgb)

    # Generate filename with timestamp
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    ply_path = os.path.join(output_dir, f"pointcloud_{timestamp}.ply")

    # Save point cloud
    o3d.io.write_point_cloud(ply_path, pcd)
    print(f"Point cloud saved to: {ply_path}")
    print(f"Number of points: {len(pcd.points)}")

    # Also save depth and RGB images for reference
    depth_vis = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
    depth_path = os.path.join(output_dir, f"depth_{timestamp}.png")
    cv2.imwrite(depth_path, depth_vis)
    print(f"Depth image saved to: {depth_path}")

    if rgb is not None:
        rgb_path = os.path.join(output_dir, f"rgb_{timestamp}.png")
        cv2.imwrite(rgb_path, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        print(f"RGB image saved to: {rgb_path}")

    return ply_path


def main():
    print("=" * 50)
    print("Kinect Xbox 360 Point Cloud Generator")
    print("=" * 50)

    try:
        # Initialize Kinect
        print("\nInitializing Kinect...")
        ctx = freenect.init()
        dev = freenect.open_device(ctx, 0)
        print("Kinect initialized successfully!")

        # Set LED to green to indicate ready
        freenect.set_led(dev, freenect.LED_GREEN)

        # Capture point cloud
        ply_path = capture_pointcloud(output_dir="/app/output", with_color=True)

        print("\n" + "=" * 50)
        print("Capture complete!")
        print(f"Output file: {ply_path}")
        print("=" * 50)

        # Set LED to yellow to indicate done
        freenect.set_led(dev, freenect.LED_YELLOW)

    except Exception as e:
        print(f"Error: {e}")
        raise
    finally:
        # Clean up
        freenect.sync_stop()


if __name__ == "__main__":
    main()
