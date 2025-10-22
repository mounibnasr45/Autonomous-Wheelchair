"""
Coordinate Transforms

Utilities for converting between coordinate frames:
- Camera frame
- Robot/Wheelchair frame
- World frame
"""

import numpy as np
from typing import Tuple


class CoordinateTransforms:
    """
    Coordinate frame transformations.
    
    Frame definitions:
    - Camera: x=forward, y=right, z=down (camera optical frame)
    - Robot: x=forward, y=left, z=up (wheelchair center)
    - World: x=north, y=east, z=up (fixed reference)
    """
    
    def __init__(self, camera_offset: Tuple[float, float, float] = (0.3, 0.0, 0.5)):
        """
        Initialize coordinate transforms.
        
        Args:
            camera_offset: (x, y, z) camera offset from robot center in robot frame
        """
        self.camera_offset = np.array(camera_offset)
        print(f"[CoordinateTransforms] Camera offset: {camera_offset}")
    
    def camera_to_robot(self, 
                       point_camera: np.ndarray,
                       include_offset: bool = True) -> np.ndarray:
        """
        Transform point from camera frame to robot frame.
        
        Args:
            point_camera: [x, y, z] in camera frame
            include_offset: Add camera offset
            
        Returns:
            [x, y, z] in robot frame
        """
        # Camera to robot rotation: camera y becomes robot -y
        point_robot = np.array([
            point_camera[0],   # x stays same (forward)
            -point_camera[1],  # y flips (right → left)
            -point_camera[2]   # z flips (down → up)
        ])
        
        if include_offset:
            point_robot += self.camera_offset
        
        return point_robot
    
    def robot_to_camera(self,
                       point_robot: np.ndarray,
                       include_offset: bool = True) -> np.ndarray:
        """
        Transform point from robot frame to camera frame.
        
        Args:
            point_robot: [x, y, z] in robot frame
            include_offset: Subtract camera offset
            
        Returns:
            [x, y, z] in camera frame
        """
        if include_offset:
            point_robot = point_robot - self.camera_offset
        
        # Robot to camera rotation
        point_camera = np.array([
            point_robot[0],    # x stays same
            -point_robot[1],   # y flips (left → right)
            -point_robot[2]    # z flips (up → down)
        ])
        
        return point_camera
    
    def robot_to_world(self,
                      point_robot: np.ndarray,
                      robot_position: np.ndarray,
                      robot_heading: float) -> np.ndarray:
        """
        Transform point from robot frame to world frame.
        
        Args:
            point_robot: [x, y, z] in robot frame
            robot_position: [x, y, z] robot position in world
            robot_heading: Robot heading in radians
            
        Returns:
            [x, y, z] in world frame
        """
        # 2D rotation matrix
        cos_h = np.cos(robot_heading)
        sin_h = np.sin(robot_heading)
        
        # Rotate robot point to world orientation
        point_world_2d = np.array([
            cos_h * point_robot[0] - sin_h * point_robot[1],
            sin_h * point_robot[0] + cos_h * point_robot[1]
        ])
        
        # Add robot position
        point_world = np.array([
            robot_position[0] + point_world_2d[0],
            robot_position[1] + point_world_2d[1],
            robot_position[2] + point_robot[2] if len(robot_position) > 2 else point_robot[2]
        ])
        
        return point_world
    
    def world_to_robot(self,
                      point_world: np.ndarray,
                      robot_position: np.ndarray,
                      robot_heading: float) -> np.ndarray:
        """
        Transform point from world frame to robot frame.
        
        Args:
            point_world: [x, y, z] in world frame
            robot_position: [x, y, z] robot position in world
            robot_heading: Robot heading in radians
            
        Returns:
            [x, y, z] in robot frame
        """
        # Subtract robot position
        relative = point_world - robot_position
        
        # 2D inverse rotation matrix
        cos_h = np.cos(-robot_heading)
        sin_h = np.sin(-robot_heading)
        
        # Rotate to robot frame
        point_robot = np.array([
            cos_h * relative[0] - sin_h * relative[1],
            sin_h * relative[0] + cos_h * relative[1],
            relative[2] if len(relative) > 2 else 0.0
        ])
        
        return point_robot
    
    def camera_to_world(self,
                       point_camera: np.ndarray,
                       robot_position: np.ndarray,
                       robot_heading: float) -> np.ndarray:
        """
        Transform point from camera frame to world frame.
        
        Args:
            point_camera: [x, y, z] in camera frame
            robot_position: [x, y, z] robot position in world
            robot_heading: Robot heading in radians
            
        Returns:
            [x, y, z] in world frame
        """
        # Camera → Robot → World
        point_robot = self.camera_to_robot(point_camera)
        point_world = self.robot_to_world(point_robot, robot_position, robot_heading)
        return point_world
    
    def world_to_camera(self,
                       point_world: np.ndarray,
                       robot_position: np.ndarray,
                       robot_heading: float) -> np.ndarray:
        """
        Transform point from world frame to camera frame.
        
        Args:
            point_world: [x, y, z] in world frame
            robot_position: [x, y, z] robot position in world
            robot_heading: Robot heading in radians
            
        Returns:
            [x, y, z] in camera frame
        """
        # World → Robot → Camera
        point_robot = self.world_to_robot(point_world, robot_position, robot_heading)
        point_camera = self.robot_to_camera(point_robot)
        return point_camera
    
    def transform_depth_to_world(self,
                                depth_image: np.ndarray,
                                robot_position: np.ndarray,
                                robot_heading: float,
                                camera_fov: float = 69.0) -> np.ndarray:
        """
        Transform entire depth image to world coordinates.
        
        Args:
            depth_image: (H, W) depth map in meters
            robot_position: [x, y, z] robot position
            robot_heading: Robot heading in radians
            camera_fov: Camera horizontal FOV in degrees
            
        Returns:
            (H, W, 3) array of world coordinates
        """
        H, W = depth_image.shape
        fov_rad = np.deg2rad(camera_fov)
        
        # Create meshgrid for pixel coordinates
        u = np.arange(W)
        v = np.arange(H)
        u_grid, v_grid = np.meshgrid(u, v)
        
        # Compute angles for each pixel
        horizontal_angles = (u_grid - W/2) / (W/2) * (fov_rad / 2)
        
        # Convert to 3D points in camera frame
        x_camera = depth_image * np.cos(horizontal_angles)
        y_camera = depth_image * np.sin(horizontal_angles)
        z_camera = np.zeros_like(depth_image)  # Assume camera is horizontal
        
        # Stack to (H, W, 3)
        points_camera = np.stack([x_camera, y_camera, z_camera], axis=-1)
        
        # Transform each point to world (vectorized)
        # This is simplified - for full vectorization, use homogeneous transforms
        points_world = np.zeros_like(points_camera)
        
        for i in range(H):
            for j in range(W):
                if depth_image[i, j] > 0.1:  # Valid depth
                    points_world[i, j] = self.camera_to_world(
                        points_camera[i, j],
                        robot_position,
                        robot_heading
                    )
        
        return points_world


# Utility functions
def rotation_matrix_2d(angle: float) -> np.ndarray:
    """
    Create 2D rotation matrix.
    
    Args:
        angle: Rotation angle in radians
        
    Returns:
        2x2 rotation matrix
    """
    cos_a = np.cos(angle)
    sin_a = np.sin(angle)
    return np.array([
        [cos_a, -sin_a],
        [sin_a, cos_a]
    ])


def normalize_angle(angle: float) -> float:
    """
    Normalize angle to [-pi, pi].
    
    Args:
        angle: Angle in radians
        
    Returns:
        Normalized angle
    """
    while angle > np.pi:
        angle -= 2 * np.pi
    while angle < -np.pi:
        angle += 2 * np.pi
    return angle
