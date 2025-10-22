"""
PyBullet Wheelchair Environment

Provides physics simulation for wheelchair with:
- Differential drive dynamics
- Collision detection
- State tracking
- Action execution
"""

import numpy as np
import pybullet as p
import pybullet_data
from typing import List, Optional
from typing import Tuple, Dict, Optional


class WheelchairEnv:
    """
    Wheelchair simulation environment using PyBullet.
    
    The wheelchair uses differential drive (two powered wheels).
    State: [x, y, z, heading, velocity]
    Action: [left_wheel_speed, right_wheel_speed]
    """
    
    def __init__(self, gui: bool = True, time_step: float = 0.01):
        """
        Initialize the wheelchair environment.
        
        Args:
            gui: Show PyBullet GUI
            time_step: Physics simulation time step
        """
        self.time_step = time_step
        self.gui = gui
        
        # Connect to PyBullet
        if gui:
            self.client = p.connect(p.GUI)
        else:
            self.client = p.connect(p.DIRECT)
        
        # Set time step
        p.setTimeStep(time_step)
        p.setGravity(0, 0, -9.81)
        
        # Load assets
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        
        # Ground plane
        self.plane_id = p.loadURDF("plane.urdf")
        
        # Wheelchair parameters
        self.wheel_radius = 0.15
        self.wheel_base = 0.5
        
        # Create wheelchair
        self.wheelchair_id = self._create_wheelchair()
        
        # Obstacles list (for collision tracking)
        self.obstacles = []
        
        # Initial state
        self.reset()
        
    def _create_wheelchair(self) -> int:
        """
        Create wheelchair body and wheels.
        
        Returns:
            PyBullet body ID
        """
        # Wheelchair base (simple box for now)
        base_collision = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[0.3, 0.25, 0.1]
        )
        base_visual = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[0.3, 0.25, 0.1],
            rgbaColor=[0.5, 0.5, 0.8, 1.0]
        )
        
        wheelchair_id = p.createMultiBody(
            baseMass=80.0,
            baseCollisionShapeIndex=base_collision,
            baseVisualShapeIndex=base_visual,
            basePosition=[0, 0, 0.15]
        )
        
        return wheelchair_id
    
    def reset(self, position: Optional[np.ndarray] = None, 
              heading: float = 0.0) -> Dict:
        """
        Reset wheelchair to initial position.
        
        Args:
            position: Initial [x, y, z] position (default: origin)
            heading: Initial heading in radians
            
        Returns:
            Initial state dictionary
        """
        if position is None:
            position = np.array([0.0, 0.0, 0.15])
        
        # Convert heading to quaternion
        orientation = p.getQuaternionFromEuler([0, 0, heading])
        
        # Reset pose
        p.resetBasePositionAndOrientation(
            self.wheelchair_id,
            position,
            orientation
        )
        
        # Reset velocity
        p.resetBaseVelocity(
            self.wheelchair_id,
            linearVelocity=[0, 0, 0],
            angularVelocity=[0, 0, 0]
        )
        
        return self.get_state()
    
    def step(self, action: Tuple[float, float]) -> Dict:
        """
        Execute one simulation step.
        
        Args:
            action: (left_wheel_speed, right_wheel_speed) in rad/s
            
        Returns:
            New state dictionary
        """
        left_speed, right_speed = action
        
        # Convert wheel speeds to linear and angular velocity
        linear_vel, angular_vel = self._wheels_to_velocity(
            left_speed, right_speed
        )
        
        # Get current state
        pos, orn = p.getBasePositionAndOrientation(self.wheelchair_id)
        
        # Convert orientation to heading
        euler = p.getEulerFromQuaternion(orn)
        heading = euler[2]
        
        # Compute velocity in world frame
        vel_x = linear_vel * np.cos(heading)
        vel_y = linear_vel * np.sin(heading)
        
        # Apply velocity
        p.resetBaseVelocity(
            self.wheelchair_id,
            linearVelocity=[vel_x, vel_y, 0],
            angularVelocity=[0, 0, angular_vel]
        )
        
        # Step simulation
        p.stepSimulation()
        
        return self.get_state()
    
    def _wheels_to_velocity(self, left_speed: float, 
                           right_speed: float) -> Tuple[float, float]:
        """
        Convert wheel speeds to linear and angular velocity.
        
        Differential drive kinematics:
        v = r * (ω_l + ω_r) / 2
        ω = r * (ω_r - ω_l) / L
        
        Args:
            left_speed: Left wheel angular velocity (rad/s)
            right_speed: Right wheel angular velocity (rad/s)
            
        Returns:
            (linear_velocity, angular_velocity)
        """
        r = self.wheel_radius
        L = self.wheel_base
        
        linear_vel = r * (left_speed + right_speed) / 2.0
        angular_vel = r * (right_speed - left_speed) / L
        
        return linear_vel, angular_vel
    
    def get_state(self) -> Dict:
        """
        Get current wheelchair state.
        
        Returns:
            Dictionary with:
            - position: [x, y, z]
            - orientation: quaternion [x, y, z, w]
            - heading: yaw angle in radians
            - linear_velocity: [vx, vy, vz]
            - angular_velocity: [wx, wy, wz]
        """
        pos, orn = p.getBasePositionAndOrientation(self.wheelchair_id)
        lin_vel, ang_vel = p.getBaseVelocity(self.wheelchair_id)
        
        # Convert to numpy arrays
        position = np.array(pos)
        orientation = np.array(orn)
        
        # Extract heading (yaw angle)
        euler = p.getEulerFromQuaternion(orn)
        heading = euler[2]
        
        return {
            'position': position,
            'orientation': orientation,
            'heading': heading,
            'linear_velocity': np.array(lin_vel),
            'angular_velocity': np.array(ang_vel)
        }
    
    def check_collision(self) -> bool:
        """
        Check if wheelchair is in collision with any object.
        
        Returns:
            True if collision detected
        """
        contact_points = p.getContactPoints(bodyA=self.wheelchair_id)
        
        # Filter out ground contact
        collisions = [c for c in contact_points if c[2] != self.plane_id]
        
        return len(collisions) > 0
    
    def close(self):
        """Clean up and disconnect from PyBullet."""
        try:
            # Only disconnect if still connected
            # p.getConnectionInfo throws if already disconnected
            p.getConnectionInfo(self.client)
            p.disconnect(self.client)
        except Exception:
            # Already disconnected or invalid client
            pass
    
    def add_obstacle(self, position: np.ndarray, size: float = 0.5, color=None):
        """
        Add obstacle to environment.
        
        Args:
            position: [x, y, z] position
            size: Obstacle radius/size
            color: RGBA color [r, g, b, a] (default: red obstacle)
        """
        if color is None:
            color = [0.8, 0.3, 0.3, 1.0]  # Default red
            
        collision_shape = p.createCollisionShape(
            p.GEOM_CYLINDER,
            radius=size,
            height=1.0
        )
        visual_shape = p.createVisualShape(
            p.GEOM_CYLINDER,
            radius=size,
            length=1.0,
            rgbaColor=color
        )
        
        obstacle_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=collision_shape,
            baseVisualShapeIndex=visual_shape,
            basePosition=[position[0], position[1], position[2] if len(position) > 2 else 0.5]
        )
        
        self.obstacles.append(obstacle_id)
        return obstacle_id
    
    def add_box_obstacle(self, position: np.ndarray, half_extents: List[float], 
                        color=None, mass: float = 0.0):
        """
        Add box-shaped obstacle to environment.
        
        Args:
            position: [x, y, z] position
            half_extents: [half_width, half_depth, half_height]
            color: RGBA color [r, g, b, a] (default: red obstacle)
            mass: Mass of the obstacle (0.0 for static)
        """
        if color is None:
            color = [0.8, 0.3, 0.3, 1.0]  # Default red
            
        collision_shape = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=half_extents
        )
        visual_shape = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=half_extents,
            rgbaColor=color
        )
        
        obstacle_id = p.createMultiBody(
            baseMass=mass,
            baseCollisionShapeIndex=collision_shape,
            baseVisualShapeIndex=visual_shape,
            basePosition=[position[0], position[1], position[2] if len(position) > 2 else half_extents[2]]
        )
        
        self.obstacles.append(obstacle_id)
        return obstacle_id
    
    def add_goal_pipe(self, position: np.ndarray, size: float = 0.6):
        """
        Add a distinctive green goal pipe at the specified position.
        VISUAL ONLY - No collision!
        
        Args:
            position: [x, y] or [x, y, z] position
            size: Goal pipe radius/size
        """
        green_color = [0.2, 0.8, 0.2, 0.8]  # Bright green, semi-transparent
        
        # NO collision shape - visual only!
        visual_shape = p.createVisualShape(
            p.GEOM_CYLINDER,
            radius=size,
            length=1.5,
            rgbaColor=green_color
        )
        
        goal_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=-1,  # NO COLLISION!
            baseVisualShapeIndex=visual_shape,
            basePosition=[position[0], position[1], 0.75]  # Slightly elevated
        )
        
        # Don't add to obstacles list since it's the goal, not an obstacle
        return goal_id
    
    def clear_obstacles(self):
        """Remove all obstacles from environment."""
        for obstacle_id in self.obstacles:
            p.removeBody(obstacle_id)
        self.obstacles = []
    
    def __del__(self):
        """Destructor to ensure clean shutdown."""
        try:
            self.close()
        except:
            pass
