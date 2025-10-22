"""
RGB-D Camera Simulator

Simulates a depth camera (like Intel RealSense D435) in PyBullet.
Provides RGB images and depth maps for vision-based navigation.
"""

import numpy as np
import pybullet as p
from typing import Tuple


class RGBDCamera:
    """
    RGB-D camera simulation using PyBullet rendering.
    
    Mimics real depth cameras like Intel RealSense D435:
    - RGB image: Color information
    - Depth map: Distance to each pixel in meters
    """
    
    def __init__(self, wheelchair_id: int, config: dict = None):
        """
        Initialize RGB-D camera.
        
        Args:
            wheelchair_id: PyBullet body ID of wheelchair
            config: Camera configuration dictionary
        """
        self.wheelchair_id = wheelchair_id
        
        # Default configuration (similar to RealSense D435)
        default_config = {
            'width': 640,
            'height': 480,
            'fov': 69,  # Field of view in degrees
            'near': 0.1,  # Minimum depth (10cm)
            'far': 10.0,  # Maximum depth (10m)
            'offset': [1.0, 0, 0.5]  # [forward, right, up] from wheelchair center
        }
        
        if config is not None:
            default_config.update(config)
        
        self.width = default_config['width']
        self.height = default_config['height']
        self.fov = default_config['fov']
        self.near = default_config['near']
        self.far = default_config['far']
        self.camera_offset = np.array(default_config['offset'])
        
        # Compute projection matrix (only once)
        self.projection_matrix = p.computeProjectionMatrixFOV(
            fov=self.fov,
            aspect=self.width / self.height,
            nearVal=self.near,
            farVal=self.far
        )
    
    def get_camera_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get camera position and orientation in world frame.
        
        Returns:
            (position, orientation) as numpy arrays
        """
        # Get wheelchair pose
        pos, orn = p.getBasePositionAndOrientation(self.wheelchair_id)
        
        # Convert to numpy
        pos = np.array(pos)
        
        # Get rotation matrix from quaternion
        rotation_matrix = np.array(
            p.getMatrixFromQuaternion(orn)
        ).reshape(3, 3)
        
        # Transform camera offset to world coordinates
        camera_offset_world = rotation_matrix @ self.camera_offset
        camera_pos = pos + camera_offset_world
        
        return camera_pos, np.array(orn)
    
    def capture(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Capture RGB-D image from current camera position.
        
        Returns:
            rgb: (H, W, 3) uint8 array - Color image
            depth: (H, W) float32 array - Depth in meters
        """
        # Get camera pose
        cam_pos, cam_orn = self.get_camera_pose()
        
        # Compute view matrix
        view_matrix = self._compute_view_matrix(cam_pos, cam_orn)
        
        # Render
        img_data = p.getCameraImage(
            width=self.width,
            height=self.height,
            viewMatrix=view_matrix,
            projectionMatrix=self.projection_matrix,
            renderer=p.ER_BULLET_HARDWARE_OPENGL
        )
        
        # Extract RGB (remove alpha channel)
        rgb = np.array(img_data[2], dtype=np.uint8).reshape(
            self.height, self.width, 4
        )
        rgb = rgb[:, :, :3]  # Drop alpha channel -> (H, W, 3)
        
        # Extract and convert depth
        depth_buffer = np.array(img_data[3], dtype=np.float32).reshape(
            self.height, self.width
        )
        
        # Convert from normalized depth buffer to metric depth
        depth = self._depth_buffer_to_meters(depth_buffer)
        
        return rgb, depth
    
    def _compute_view_matrix(self, cam_pos: np.ndarray, 
                            cam_orn: np.ndarray) -> list:
        """
        Compute view matrix from camera pose.
        
        Args:
            cam_pos: Camera position [x, y, z]
            cam_orn: Camera orientation as quaternion
            
        Returns:
            PyBullet view matrix
        """
        # Get rotation matrix
        rot_matrix = np.array(
            p.getMatrixFromQuaternion(cam_orn)
        ).reshape(3, 3)
        
        # Forward direction (where camera looks)
        forward = rot_matrix @ np.array([1, 0, 0])
        
        # Up direction
        up = rot_matrix @ np.array([0, 0, 1])
        
        # Target point (1 meter ahead)
        target = cam_pos + forward
        
        # Compute view matrix
        view_matrix = p.computeViewMatrix(
            cameraEyePosition=cam_pos.tolist(),
            cameraTargetPosition=target.tolist(),
            cameraUpVector=up.tolist()
        )
        
        return view_matrix
    
    def _depth_buffer_to_meters(self, depth_buffer: np.ndarray) -> np.ndarray:
        """
        Convert PyBullet depth buffer to metric depth.
        
        PyBullet returns depth in normalized [0, 1] range.
        Convert to actual distance in meters.
        
        Args:
            depth_buffer: Normalized depth values
            
        Returns:
            Depth in meters
        """
        # PyBullet depth buffer formula:
        # depth_buffer = far / (far - (far - near) * actual_depth / far)
        # Solving for actual_depth:
        depth = self.far * self.near / (
            self.far - (self.far - self.near) * depth_buffer
        )
        
        return depth.astype(np.float32)
    
    def pixel_to_3d(self, u: int, v: int, depth: float) -> np.ndarray:
        """
        Convert pixel coordinates to 3D point in camera frame.
        
        Args:
            u: Pixel column (x)
            v: Pixel row (y)
            depth: Depth value at that pixel (meters)
            
        Returns:
            3D point [x, y, z] in camera frame
        """
        # Camera intrinsics (approximate from FOV)
        fx = self.width / (2.0 * np.tan(np.radians(self.fov) / 2.0))
        fy = fx  # Assume square pixels
        
        cx = self.width / 2.0
        cy = self.height / 2.0
        
        # Unproject to 3D
        x = (u - cx) * depth / fx
        y = (v - cy) * depth / fy
        z = depth
        
        return np.array([x, y, z])
    
    def get_point_cloud(self, rgb: np.ndarray, 
                       depth: np.ndarray, 
                       downsample: int = 4) -> Tuple[np.ndarray, np.ndarray]:
        """
        Generate colored point cloud from RGB-D image.
        
        Args:
            rgb: RGB image
            depth: Depth map
            downsample: Skip factor for efficiency (e.g., 4 = every 4th pixel)
            
        Returns:
            points: (N, 3) array of XYZ coordinates
            colors: (N, 3) array of RGB colors
        """
        points = []
        colors = []
        
        for v in range(0, self.height, downsample):
            for u in range(0, self.width, downsample):
                d = depth[v, u]
                
                # Skip invalid depth
                if d < self.near or d > self.far:
                    continue
                
                # Convert to 3D
                point_3d = self.pixel_to_3d(u, v, d)
                points.append(point_3d)
                
                # Get color
                color = rgb[v, u] / 255.0
                colors.append(color)
        
        return np.array(points), np.array(colors)
