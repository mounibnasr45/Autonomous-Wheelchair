"""
High-Level Controller

Integrates perception, planning, and control for autonomous navigation.
Provides decision-making based on scene understanding and path planning.
"""

import numpy as np
from typing import Dict, List, Optional, Tuple
from .pid_controller import DualPIDController


class Controller:
    """
    High-level autonomous navigation controller.
    
    Combines:
    - Scene understanding (from perception)
    - Path planning (from world model)
    - Low-level control (PID)
    - Safety monitoring
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize controller.
        
        Args:
            config: Configuration dictionary
        """
        # Default configuration
        default_config = {
            # Speed limits
            'max_speed': 2.0,           # m/s
            'cruise_speed': 1.5,        # m/s
            'slow_speed': 0.5,          # m/s
            'min_speed': 0.1,           # m/s
            
            # Safety distances
            'danger_distance': 0.5,     # meters
            'caution_distance': 1.5,    # meters
            'safe_distance': 3.0,       # meters
            
            # Control parameters
            'angular_gain': 2.0,        # Turning responsiveness
            'waypoint_threshold': 0.5,  # Distance to consider waypoint reached
            'goal_threshold': 0.8,      # Distance to consider goal reached
            
            # PID gains
            'linear_pid': (1.0, 0.1, 0.05),   # (kp, ki, kd)
            'angular_pid': (2.0, 0.2, 0.1),   # (kp, ki, kd)
            
            # Emergency stop
            'emergency_stop_enabled': True,
            'collision_stop_time': 2.0,  # seconds to stop after collision
        }
        
        if config is not None:
            default_config.update(config)
        
        self.config = default_config
        
        # PID controller for smooth motion
        self.pid_controller = DualPIDController(
            linear_gains=default_config['linear_pid'],
            angular_gains=default_config['angular_pid'],
            max_linear_speed=default_config['max_speed'],
            max_angular_speed=3.0
        )
        
        # State tracking
        self.mode = "idle"  # idle, navigating, avoiding, emergency_stop
        self.current_waypoint_idx = 0
        self.path = None
        self.goal = None
        self.emergency_stop_timer = 0.0
        
        # Statistics
        self.stats = {
            'total_distance': 0.0,
            'collisions_avoided': 0,
            'emergency_stops': 0,
            'goals_reached': 0
        }
    
    def set_path(self, path: List[np.ndarray], goal: Optional[np.ndarray] = None):
        """
        Set navigation path.
        
        Args:
            path: List of waypoints [(x1,y1), (x2,y2), ...]
            goal: Final goal position [x, y]
        """
        self.path = path
        self.goal = goal if goal is not None else path[-1]
        self.current_waypoint_idx = 0
        self.mode = "navigating"
        print(f"[Controller] Path set with {len(path)} waypoints")
    
    def compute_action(self,
                      scene_analysis: Dict,
                      wheelchair_state: Dict,
                      dt: float) -> Tuple[float, float]:
        """
        Main control loop - computes wheel speeds based on perception and planning.
        
        Args:
            scene_analysis: Output from SceneUnderstanding.analyze_scene()
            wheelchair_state: Current wheelchair state (position, heading, velocity)
            dt: Time step in seconds
            
        Returns:
            (left_wheel_speed, right_wheel_speed) in rad/s
        """
        # Handle emergency stop
        if self.mode == "emergency_stop":
            self.emergency_stop_timer -= dt
            if self.emergency_stop_timer <= 0:
                self.mode = "idle"
                print("[Controller] Emergency stop released")
            return (0.0, 0.0)
        
        # Extract state
        position = wheelchair_state['position'][:2]
        heading = wheelchair_state['heading']
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # Safety check - HIGHEST PRIORITY
        safety_level = scene_analysis['safety']['level']
        min_distance = scene_analysis['safety']['min_distance']
        
        if safety_level == "DANGER":
            return self._emergency_response(scene_analysis, wheelchair_state, dt)
        
        # Path following mode
        if self.mode == "navigating" and self.path is not None:
            return self._path_following_control(
                scene_analysis, wheelchair_state, dt
            )
        
        # Exploration mode (no path set)
        elif self.mode == "idle":
            return self._exploration_control(
                scene_analysis, wheelchair_state, dt
            )
        
        # Default: stop
        return (0.0, 0.0)
    
    def _emergency_response(self, 
                           scene_analysis: Dict,
                           wheelchair_state: Dict,
                           dt: float) -> Tuple[float, float]:
        """
        Emergency response - immediate evasive action.
        """
        print("[Controller] ⚠️  DANGER DETECTED - Emergency response")
        self.stats['collisions_avoided'] += 1
        
        # Find best escape direction
        free_space = scene_analysis['free_space']
        best_angle = free_space['best_angle']
        
        # Quick turn away from danger
        if abs(best_angle) > 10:  # Need to turn
            angular_vel_cmd = np.sign(best_angle) * 1.5  # Fast turn
            linear_vel_cmd = 0.2  # Slow forward
        else:
            # Reverse slowly
            angular_vel_cmd = 0.0
            linear_vel_cmd = -0.3
        
        # Get current velocities
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # Compute wheel speeds
        return self.pid_controller.compute_wheel_speeds(
            linear_vel_cmd, angular_vel_cmd,
            current_linear_vel, current_angular_vel,
            dt
        )
    
    def _path_following_control(self,
                               scene_analysis: Dict,
                               wheelchair_state: Dict,
                               dt: float) -> Tuple[float, float]:
        """
        Follow planned path while avoiding obstacles.
        """
        position = wheelchair_state['position'][:2]
        heading = wheelchair_state['heading']
        
        # Get current waypoint
        if self.current_waypoint_idx >= len(self.path):
            print("[Controller] ✓ Path completed!")
            self.mode = "idle"
            return (0.0, 0.0)
        
        target_waypoint = self.path[self.current_waypoint_idx]
        
        # Check if waypoint reached
        distance_to_waypoint = np.linalg.norm(position - target_waypoint)
        if distance_to_waypoint < self.config['waypoint_threshold']:
            self.current_waypoint_idx += 1
            print(f"[Controller] Waypoint {self.current_waypoint_idx}/{len(self.path)} reached")
            
            if self.current_waypoint_idx >= len(self.path):
                self.stats['goals_reached'] += 1
                return (0.0, 0.0)
            
            target_waypoint = self.path[self.current_waypoint_idx]
        
        # Compute desired heading to waypoint
        direction_to_waypoint = target_waypoint - position
        desired_heading = np.arctan2(direction_to_waypoint[1], direction_to_waypoint[0])
        
        # Heading error (normalized to [-pi, pi])
        heading_error = desired_heading - heading
        while heading_error > np.pi:
            heading_error -= 2 * np.pi
        while heading_error < -np.pi:
            heading_error += 2 * np.pi
        
        # Obstacle-aware speed selection
        safety_level = scene_analysis['safety']['level']
        min_clearance = scene_analysis['safety']['min_distance']
        
        if safety_level == "CAUTION":
            target_speed = self.config['slow_speed']
        elif safety_level == "LIMITED":
            target_speed = self.config['slow_speed'] * 1.5
        else:
            target_speed = self.config['cruise_speed']
        
        # Reduce speed when turning
        if abs(heading_error) > np.deg2rad(30):
            target_speed *= 0.5
        
        # Compute commands
        linear_vel_cmd = target_speed
        angular_vel_cmd = heading_error * self.config['angular_gain']
        
        # Obstacle avoidance adjustment
        free_space_angle = scene_analysis['free_space']['best_angle']
        if abs(free_space_angle - np.rad2deg(heading_error)) > 30:
            # Path is blocked, bias toward free space
            avoidance_bias = np.deg2rad(free_space_angle) * 0.3
            angular_vel_cmd += avoidance_bias
        
        # Get current velocities
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # PID control for smooth motion
        return self.pid_controller.compute_wheel_speeds(
            linear_vel_cmd, angular_vel_cmd,
            current_linear_vel, current_angular_vel,
            dt
        )
    
    def _exploration_control(self,
                            scene_analysis: Dict,
                            wheelchair_state: Dict,
                            dt: float) -> Tuple[float, float]:
        """
        Exploration mode - navigate toward free space.
        """
        # Get best free space direction
        free_space = scene_analysis['free_space']
        best_angle = free_space['best_angle']
        free_space_pct = free_space.get('percentage', 50.0)
        
        # Convert to heading
        current_heading = wheelchair_state['heading']
        target_heading = current_heading + np.deg2rad(best_angle)
        
        # Heading error
        heading_error = np.deg2rad(best_angle)
        
        # Safety-based speed
        safety_level = scene_analysis['safety']['level']
        if safety_level == "CAUTION":
            target_speed = self.config['slow_speed']
        elif safety_level == "LIMITED":
            target_speed = self.config['cruise_speed'] * 0.7
        else:
            target_speed = self.config['cruise_speed']
        
        # Reduce speed when turning
        if abs(heading_error) > np.deg2rad(45):
            target_speed *= 0.5
        
        # Commands
        linear_vel_cmd = target_speed
        angular_vel_cmd = heading_error * self.config['angular_gain']
        
        # Get current velocities
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # PID control
        return self.pid_controller.compute_wheel_speeds(
            linear_vel_cmd, angular_vel_cmd,
            current_linear_vel, current_angular_vel,
            dt
        )
    
    def trigger_emergency_stop(self, reason: str = "collision"):
        """
        Trigger emergency stop.
        
        Args:
            reason: Reason for emergency stop
        """
        print(f"[Controller] 🛑 EMERGENCY STOP: {reason}")
        self.mode = "emergency_stop"
        self.emergency_stop_timer = self.config['collision_stop_time']
        self.stats['emergency_stops'] += 1
        self.pid_controller.reset()
    
    def reset(self):
        """Reset controller state."""
        self.mode = "idle"
        self.current_waypoint_idx = 0
        self.path = None
        self.goal = None
        self.emergency_stop_timer = 0.0
        self.pid_controller.reset()
    
    def get_status(self) -> Dict:
        """Get current controller status."""
        return {
            'mode': self.mode,
            'has_path': self.path is not None,
            'waypoint_progress': f"{self.current_waypoint_idx}/{len(self.path) if self.path else 0}",
            'stats': self.stats.copy()
        }
