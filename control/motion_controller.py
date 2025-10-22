# """
# Motion Controller - Pure Path Following

# Low-level motion control for path following.
# Computes wheel speeds using PID control and pure pursuit.
# """

# import numpy as np
# from typing import Dict, Optional, Tuple, List
# from .pid_controller import DualPIDController


# class MotionController:
#     """
#     Low-level motion control for path following.
    
#     Responsibilities:
#     - Follow planned paths
#     - Compute wheel speeds
#     - Pure pursuit path tracking
#     - Recovery behaviors (backup, rotate)
#     - No high-level decisions
#     """
    
#     def __init__(self, config: Optional[Dict] = None):
#         """
#         Initialize motion controller.
        
#         Args:
#             config: Configuration dictionary
#         """
#         default_config = {
#             # Speed limits
#             'max_linear_speed': 2.0,      # m/s
#             'max_angular_speed': 3.0,     # rad/s
#             'cruise_speed': 1.5,          # m/s
            
#             # Path following
#             'lookahead_distance': 1.0,    # Pure pursuit lookahead
#             'waypoint_threshold': 0.5,    # Distance to consider waypoint reached
#             'goal_threshold': 0.8,        # Distance to consider goal reached
            
#             # Control gains
#             'linear_pid': (1.0, 0.1, 0.05),
#             'angular_pid': (2.0, 0.2, 0.1),
#             'angular_gain': 2.0,          # Heading error gain
            
#             # Recovery
#             'backup_speed': -0.3,         # Backup speed (m/s)
#             'rotate_speed': 1.0,          # Rotation speed (rad/s)
#         }
        
#         if config:
#             default_config.update(config)
        
#         self.config = default_config
        
#         # PID controller
#         self.pid = DualPIDController(
#             linear_gains=default_config['linear_pid'],
#             angular_gains=default_config['angular_pid'],
#             max_linear_speed=default_config['max_linear_speed'],
#             max_angular_speed=default_config['max_angular_speed']
#         )
        
#         # Path following state
#         self.current_path = None
#         self.current_waypoint_idx = 0
        
#         # Recovery state
#         self.recovery_step = 0
        
#         print("[MotionController] Initialized")
    
#     def set_path(self, path: List[np.ndarray]):
#         """
#         Set path to follow.
        
#         Args:
#             path: List of waypoints [[x1, y1], [x2, y2], ...]
#         """
#         self.current_path = path
#         self.current_waypoint_idx = 0
#         print(f"[MotionController] Path set with {len(path)} waypoints")
    
#     def follow_path(self,
#                    path: List[np.ndarray],
#                    wheelchair_state: Dict,
#                    safety_speed_factor: float,
#                    dt: float) -> Tuple[float, float]:
#         """
#         Follow planned path.
        
#         Args:
#             path: List of waypoints
#             wheelchair_state: Current wheelchair state
#             safety_speed_factor: Speed multiplier from safety (0.0-1.0)
#             dt: Time step
            
#         Returns:
#             (left_wheel_speed, right_wheel_speed) in rad/s
#         """
#         if path is None or len(path) == 0:
#             return (0.0, 0.0)
        
#         # Update path if changed
#         if self.current_path != path:
#             self.set_path(path)
        
#         # Extract state
#         position = wheelchair_state['position'][:2]
#         heading = wheelchair_state['heading']
#         current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
#         current_angular_vel = wheelchair_state['angular_velocity'][2]
        
#         # Get target waypoint using pure pursuit
#         target_point, self.current_waypoint_idx = self._get_lookahead_point(
#             path, position, self.current_waypoint_idx
#         )
        
#         if target_point is None:
#             # No valid target point
#             return (0.0, 0.0)
        
#         # Compute desired heading to target
#         direction = target_point - position
#         desired_heading = np.arctan2(direction[1], direction[0])
        
#         # Heading error (normalized to [-pi, pi])
#         heading_error = self._normalize_angle(desired_heading - heading)
        
#         # Speed control - reduce speed when turning
#         target_speed = self.config['cruise_speed'] * safety_speed_factor
        
#         if abs(heading_error) > np.deg2rad(30):
#             target_speed *= 0.5  # Slow down for sharp turns
        
#         # Compute velocity commands
#         linear_vel_cmd = target_speed
#         angular_vel_cmd = heading_error * self.config['angular_gain']
        
#         # PID control for smooth motion
#         return self.pid.compute_wheel_speeds(
#             linear_vel_cmd,
#             angular_vel_cmd,
#             current_linear_vel,
#             current_angular_vel,
#             dt
#         )
    
#     def _get_lookahead_point(self,
#                             path: List[np.ndarray],
#                             position: np.ndarray,
#                             start_idx: int) -> Tuple[Optional[np.ndarray], int]:
#         """
#         Get lookahead point for pure pursuit.
        
#         Args:
#             path: Waypoint list
#             position: Current position [x, y]
#             start_idx: Starting waypoint index
            
#         Returns:
#             (lookahead_point, waypoint_index) or (None, start_idx)
#         """
#         if start_idx >= len(path):
#             return None, start_idx
        
#         lookahead = self.config['lookahead_distance']
        
#         # Find closest waypoint ahead
#         for i in range(start_idx, len(path)):
#             waypoint = path[i]
#             distance = np.linalg.norm(waypoint - position)
            
#             # If waypoint is close enough, mark as reached
#             if i == start_idx and distance < self.config['waypoint_threshold']:
#                 start_idx = min(i + 1, len(path) - 1)
#                 continue
            
#             # If waypoint is at lookahead distance, use it
#             if distance >= lookahead:
#                 return waypoint, start_idx
        
#         # Use last waypoint if nothing found
#         return path[-1], start_idx
    
#     def recovery_behavior(self,
#                          wheelchair_state: Dict,
#                          dt: float) -> Tuple[float, float]:
#         """
#         Execute recovery behavior (backup and rotate).
        
#         Args:
#             wheelchair_state: Current wheelchair state
#             dt: Time step
            
#         Returns:
#             (left_wheel_speed, right_wheel_speed)
#         """
#         current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
#         current_angular_vel = wheelchair_state['angular_velocity'][2]
        
#         # Simple recovery: alternate between backing up and rotating
#         if self.recovery_step < 20:  # Back up for 1 second (20 steps @ 50ms)
#             linear_cmd = self.config['backup_speed']
#             angular_cmd = 0.0
#             self.recovery_step += 1
#         else:  # Rotate for 1 second
#             linear_cmd = 0.0
#             angular_cmd = self.config['rotate_speed']
#             self.recovery_step += 1
            
#             if self.recovery_step > 40:  # Reset after full cycle
#                 self.recovery_step = 0
        
#         return self.pid.compute_wheel_speeds(
#             linear_cmd,
#             angular_cmd,
#             current_linear_vel,
#             current_angular_vel,
#             dt
#         )
    
#     def stop(self) -> Tuple[float, float]:
#         """
#         Full stop.
        
#         Returns:
#             (0.0, 0.0) wheel speeds
#         """
#         self.pid.reset()
#         return (0.0, 0.0)
    
#     def _normalize_angle(self, angle: float) -> float:
#         """
#         Normalize angle to [-pi, pi].
        
#         Args:
#             angle: Angle in radians
            
#         Returns:
#             Normalized angle
#         """
#         while angle > np.pi:
#             angle -= 2 * np.pi
#         while angle < -np.pi:
#             angle += 2 * np.pi
#         return angle
    
#     def reset(self):
#         """Reset motion controller."""
#         self.current_path = None
#         self.current_waypoint_idx = 0
#         self.recovery_step = 0
#         self.pid.reset()
#         print("[MotionController] Reset")
    
#     def get_status(self) -> Dict:
#         """Get motion controller status."""
#         return {
#             'has_path': self.current_path is not None,
#             'waypoint_idx': self.current_waypoint_idx,
#             'path_length': len(self.current_path) if self.current_path else 0,
#             'recovery_step': self.recovery_step,
#         }
"""
Motion Controller - Fixed Version with Stability Improvements

Fixes:
1. Reduced PID gains for stability
2. Added velocity rate limiting (acceleration limits)
3. Improved pure pursuit with dynamic lookahead
4. Added deadband to prevent micro-oscillations
5. Better waypoint progression logic
"""

import numpy as np
from typing import Dict, Optional, Tuple, List
from .pid_controller import DualPIDController


class MotionController:
    """
    Improved low-level motion control with stability enhancements.
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """Initialize motion controller with stable defaults."""
        default_config = {
            # Speed limits
            'max_linear_speed': 15.0,      # Increased from 1.5 for speed
            'max_angular_speed': 20.0,     # Increased from 2.0
            'cruise_speed': 10.0,          # Increased from 1.0
            
            # Acceleration limits (NEW - prevents sudden jumps)
            'max_linear_accel': 8.0,      # m/s^2
            'max_angular_accel': 20.0,     # rad/s^2
            
            # Path following
            'lookahead_min': 0.5,         # Minimum lookahead
            'lookahead_max': 2.0,         # Maximum lookahead
            'lookahead_speed_factor': 0.5, # Dynamic lookahead based on speed
            'waypoint_threshold': 0.4,    # Tighter threshold
            'goal_threshold': 0.6,
            
            # Control gains (REDUCED for stability)
            'linear_pid': (0.5, 0.02, 0.08),   # Was (1.0, 0.1, 0.05)
            'angular_pid': (1.2, 0.05, 0.15),  # Was (2.0, 0.2, 0.1)
            'angular_gain': 15.0,          # Increased from 1.5
            
            # Deadband (NEW - prevents micro-adjustments)
            'velocity_deadband': 0.05,    # m/s - ignore tiny velocities
            'heading_deadband': 0.05,     # rad - ignore tiny heading errors
            
            # Recovery
            'backup_speed': -3.0,
            'rotate_speed': 8.0,          # Increased from 0.8
        }
        
        if config:
            default_config.update(config)
        
        self.config = default_config
        
        # PID controller with new gains
        self.pid = DualPIDController(
            linear_gains=default_config['linear_pid'],
            angular_gains=default_config['angular_pid'],
            max_linear_speed=default_config['max_linear_speed'],
            max_angular_speed=default_config['max_angular_speed']
        )
        
        # Path following state
        self.current_path = None
        self.current_waypoint_idx = 0
        self.path_completion = 0.0  # Track progress along path
        
        # Previous commands for rate limiting
        self.prev_linear_cmd = 0.0
        self.prev_angular_cmd = 0.0
        
        # Recovery state
        self.recovery_step = 0
        
        # Statistics
        self.oscillation_count = 0
        self.last_heading_error = 0.0
        
        print("[MotionController] Initialized with stability improvements")
    
    def set_path(self, path: List[np.ndarray]):
        """Set path to follow."""
        self.current_path = path
        self.current_waypoint_idx = 0
        self.path_completion = 0.0
        print(f"[MotionController] Path set with {len(path)} waypoints")
    
    def follow_path(self,
                   path: List[np.ndarray],
                   wheelchair_state: Dict,
                   safety_speed_factor: float,
                   dt: float) -> Tuple[float, float]:
        """
        Follow planned path with stability improvements.
        """
        if path is None or len(path) == 0:
            return self._smooth_stop(dt)
        
        # Update path if changed
        if self.current_path is not path:
            self.set_path(path)
        
        # Extract state
        position = wheelchair_state['position'][:2]
        heading = wheelchair_state['heading']
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # Dynamic lookahead based on speed
        lookahead = self._compute_dynamic_lookahead(current_linear_vel)
        
        # Get target waypoint
        target_point, self.current_waypoint_idx = self._get_lookahead_point(
            path, position, self.current_waypoint_idx, lookahead
        )
        
        if target_point is None:
            return self._smooth_stop(dt)
        
        # Compute desired heading
        direction = target_point - position
        distance_to_target = np.linalg.norm(direction)
        
        if distance_to_target < 0.1:  # Too close, move to next waypoint
            self.current_waypoint_idx = min(self.current_waypoint_idx + 1, len(path) - 1)
            if self.current_waypoint_idx >= len(path):
                return self._smooth_stop(dt)
            target_point = path[self.current_waypoint_idx]
            direction = target_point - position
        
        desired_heading = np.arctan2(direction[1], direction[0])
        heading_error = self._normalize_angle(desired_heading - heading)
        
        # Detect oscillation (rapid heading error sign changes)
        if np.sign(heading_error) != np.sign(self.last_heading_error) and abs(heading_error) < 0.3:
            self.oscillation_count += 1
        else:
            self.oscillation_count = max(0, self.oscillation_count - 1)
        self.last_heading_error = heading_error
        
        # Apply deadband to heading error
        if abs(heading_error) < self.config['heading_deadband']:
            heading_error = 0.0
        
        # Compute target speed with multiple factors
        target_speed = self.config['cruise_speed'] * safety_speed_factor
        
        # Reduce speed for sharp turns
        turn_factor = np.cos(heading_error)  # 1.0 for straight, 0.0 for 90deg
        target_speed *= (0.3 + 0.7 * turn_factor)  # Min 30% speed when turning
        
        # Reduce speed when oscillating
        if self.oscillation_count > 3:
            target_speed *= 0.5
            print(f"[MotionController] Oscillation detected, reducing speed")
        
        # Reduce speed near goal
        if distance_to_target < 2.0:
            target_speed *= max(0.3, distance_to_target / 2.0)
        
        # Compute raw velocity commands
        linear_vel_cmd = target_speed
        angular_vel_cmd = heading_error * self.config['angular_gain']
        
        # Rate limiting (prevent sudden jumps)
        linear_vel_cmd = self._rate_limit(
            linear_vel_cmd, 
            self.prev_linear_cmd,
            self.config['max_linear_accel'] * dt
        )
        angular_vel_cmd = self._rate_limit(
            angular_vel_cmd,
            self.prev_angular_cmd,
            self.config['max_angular_accel'] * dt
        )
        
        # Store for next iteration
        self.prev_linear_cmd = linear_vel_cmd
        self.prev_angular_cmd = angular_vel_cmd
        
        # Apply velocity deadband
        if abs(linear_vel_cmd) < self.config['velocity_deadband']:
            linear_vel_cmd = 0.0
        if abs(angular_vel_cmd) < self.config['velocity_deadband']:
            angular_vel_cmd = 0.0
        
        # PID control
        wheel_speeds = self.pid.compute_wheel_speeds(
            linear_vel_cmd,
            angular_vel_cmd,
            current_linear_vel,
            current_angular_vel,
            dt
        )
        
        return wheel_speeds
    
    def _compute_dynamic_lookahead(self, current_speed: float) -> float:
        """
        Compute dynamic lookahead distance based on current speed.
        Longer lookahead at higher speeds for smoother paths.
        """
        speed_factor = current_speed / self.config['max_linear_speed']
        lookahead = self.config['lookahead_min'] + \
                   speed_factor * (self.config['lookahead_max'] - self.config['lookahead_min'])
        return lookahead
    
    def _rate_limit(self, 
                    desired: float, 
                    previous: float, 
                    max_change: float) -> float:
        """
        Limit rate of change to prevent sudden jumps.
        """
        change = desired - previous
        if abs(change) > max_change:
            return previous + np.sign(change) * max_change
        return desired
    
    def _smooth_stop(self, dt: float) -> Tuple[float, float]:
        """
        Smoothly decelerate to stop.
        """
        # Gradually reduce commands
        self.prev_linear_cmd = self._rate_limit(0.0, self.prev_linear_cmd, 
                                                self.config['max_linear_accel'] * dt)
        self.prev_angular_cmd = self._rate_limit(0.0, self.prev_angular_cmd,
                                                 self.config['max_angular_accel'] * dt)
        
        if abs(self.prev_linear_cmd) < 0.01 and abs(self.prev_angular_cmd) < 0.01:
            self.prev_linear_cmd = 0.0
            self.prev_angular_cmd = 0.0
            return (0.0, 0.0)
        
        return self.pid.compute_wheel_speeds(
            self.prev_linear_cmd,
            self.prev_angular_cmd,
            0.0, 0.0, dt
        )
    
    def _get_lookahead_point(self,
                            path: List[np.ndarray],
                            position: np.ndarray,
                            start_idx: int,
                            lookahead: float) -> Tuple[Optional[np.ndarray], int]:
        """
        Improved lookahead point selection.
        """
        if start_idx >= len(path):
            return None, start_idx
        
        # Track cumulative distance along path
        cumulative_dist = 0.0
        prev_waypoint = path[start_idx]
        
        # Check if current waypoint is reached
        dist_to_current = np.linalg.norm(path[start_idx] - position)
        if dist_to_current < self.config['waypoint_threshold']:
            start_idx = min(start_idx + 1, len(path) - 1)
            if start_idx >= len(path):
                return path[-1], start_idx
        
        # Find waypoint at lookahead distance
        for i in range(start_idx, len(path)):
            waypoint = path[i]
            
            # Distance from current position
            dist_from_pos = np.linalg.norm(waypoint - position)
            
            # If this waypoint is beyond lookahead, interpolate
            if dist_from_pos >= lookahead:
                # Use this waypoint or interpolate between previous and this
                if i > start_idx:
                    # Interpolate for smoother path following
                    prev = path[i-1]
                    segment = waypoint - prev
                    segment_len = np.linalg.norm(segment)
                    
                    if segment_len > 0.01:
                        # Find point on segment at lookahead distance
                        t = (lookahead - np.linalg.norm(prev - position)) / segment_len
                        t = np.clip(t, 0, 1)
                        lookahead_point = prev + t * segment
                        return lookahead_point, start_idx
                
                return waypoint, start_idx
            
            prev_waypoint = waypoint
        
        # Use last waypoint if nothing found
        return path[-1], len(path) - 1
    
    def recovery_behavior(self,
                         wheelchair_state: Dict,
                         dt: float) -> Tuple[float, float]:
        """
        Execute recovery with rate limiting.
        """
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        
        # Smoother recovery sequence
        if self.recovery_step < 30:  # Back up for 1.5 seconds
            linear_cmd = self.config['backup_speed']
            angular_cmd = 0.0
            self.recovery_step += 1
        else:  # Rotate for 1.5 seconds
            linear_cmd = 0.0
            angular_cmd = self.config['rotate_speed']
            self.recovery_step += 1
            
            if self.recovery_step > 60:
                self.recovery_step = 0
        
        # Apply rate limiting
        linear_cmd = self._rate_limit(linear_cmd, self.prev_linear_cmd,
                                      self.config['max_linear_accel'] * dt)
        angular_cmd = self._rate_limit(angular_cmd, self.prev_angular_cmd,
                                       self.config['max_angular_accel'] * dt)
        
        self.prev_linear_cmd = linear_cmd
        self.prev_angular_cmd = angular_cmd
        
        return self.pid.compute_wheel_speeds(
            linear_cmd,
            angular_cmd,
            current_linear_vel,
            current_angular_vel,
            dt
        )
    
    def stop(self) -> Tuple[float, float]:
        """Full stop."""
        self.prev_linear_cmd = 0.0
        self.prev_angular_cmd = 0.0
        self.pid.reset()
        return (0.0, 0.0)
    
    def _normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-pi, pi]."""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def reset(self):
        """Reset motion controller."""
        self.current_path = None
        self.current_waypoint_idx = 0
        self.path_completion = 0.0
        self.prev_linear_cmd = 0.0
        self.prev_angular_cmd = 0.0
        self.recovery_step = 0
        self.oscillation_count = 0
        self.last_heading_error = 0.0
        self.pid.reset()
        print("[MotionController] Reset")
    
    def get_status(self) -> Dict:
        """Get motion controller status."""
        return {
            'has_path': self.current_path is not None,
            'waypoint_idx': self.current_waypoint_idx,
            'path_length': len(self.current_path) if self.current_path else 0,
            'recovery_step': self.recovery_step,
            'oscillation_count': self.oscillation_count,
            'prev_linear_cmd': self.prev_linear_cmd,
            'prev_angular_cmd': self.prev_angular_cmd,
        }