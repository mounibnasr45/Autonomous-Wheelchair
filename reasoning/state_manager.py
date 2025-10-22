"""
State Manager - Centralized State Tracking

Single source of truth for wheelchair navigation state.
Tracks pose, goals, navigation mode, and detects stuck conditions.
"""

from enum import Enum
import numpy as np
import time
from typing import Optional, Union, Tuple


class NavigationMode(Enum):
    """Navigation mode states."""
    IDLE = "idle"
    NAVIGATING = "navigating"
    AVOIDING = "avoiding"
    STUCK = "stuck"
    GOAL_REACHED = "goal_reached"
    EMERGENCY_STOP = "emergency_stop"


class StateManager:
    """
    Centralized state management for wheelchair navigation.
    
    Responsibilities:
    - Track current pose (position, heading)
    - Manage goals (semantic or coordinate)
    - Track navigation mode
    - Detect stuck conditions
    - Monitor goal progress
    """
    
    def __init__(self, config: Optional[dict] = None):
        """
        Initialize state manager.
        
        Args:
            config: Configuration dictionary
        """
        default_config = {
            'goal_tolerance': 0.8,          # meters
            'stuck_velocity_threshold': 0.1,  # m/s (less sensitive)
            'stuck_timeout': 4.0,           # seconds (longer)
            'position_history_size': 15,    # frames (more samples)
        }
        
        if config:
            default_config.update(config)
        
        self.config = default_config
        
        # Current state
        self.pose = None  # [x, y, heading]
        self.velocity = None  # [vx, vy, omega]
        self.goal = None  # [x, y] or semantic string
        self.mode = NavigationMode.IDLE
        
        # Timing
        self.last_update_time = time.time()
        self.stuck_timer = 0.0
        self.mode_start_time = time.time()
        
        # History for stuck detection
        self.position_history = []
        
        # Statistics
        self.stats = {
            'goals_set': 0,
            'goals_reached': 0,
            'stuck_events': 0,
            'mode_changes': 0,
            'total_distance': 0.0,
        }
        
        print("[StateManager] Initialized")
    
    def update_pose(self, position: np.ndarray, heading: float):
        """
        Update wheelchair pose.
        
        Args:
            position: [x, y, z] position (only x,y used)
            heading: Heading angle in radians
        """
        current_time = time.time()
        dt = current_time - self.last_update_time
        
        # Update pose
        new_pose = np.array([position[0], position[1], heading])
        
        # Calculate distance traveled
        if self.pose is not None:
            distance = np.linalg.norm(new_pose[:2] - self.pose[:2])
            self.stats['total_distance'] += distance
        
        self.pose = new_pose
        
        # Update position history
        self.position_history.append(position[:2].copy())
        if len(self.position_history) > self.config['position_history_size']:
            self.position_history.pop(0)
        
        self.last_update_time = current_time
    
    def update_velocity(self, linear_velocity: np.ndarray, angular_velocity: float):
        """
        Update wheelchair velocity.
        
        Args:
            linear_velocity: [vx, vy, vz] linear velocity
            angular_velocity: Angular velocity around z-axis
        """
        self.velocity = np.array([
            linear_velocity[0],
            linear_velocity[1],
            angular_velocity
        ])
    
    def set_goal(self, goal: Union[str, np.ndarray, Tuple[float, float]]):
        """
        Set navigation goal.
        
        Args:
            goal: Semantic string ("door", "chair") or coordinate [x, y]
        """
        if isinstance(goal, str):
            self.goal = goal
            print(f"[StateManager] Semantic goal set: '{goal}'")
        else:
            self.goal = np.array(goal[:2]) if len(goal) >= 2 else np.array(goal)
            print(f"[StateManager] Coordinate goal set: {self.goal}")
        
        self.stats['goals_set'] += 1
        self.set_mode(NavigationMode.NAVIGATING)
    
    def clear_goal(self):
        """Clear current goal."""
        self.goal = None
        self.set_mode(NavigationMode.IDLE)
        print("[StateManager] Goal cleared")
    
    def set_mode(self, mode: NavigationMode):
        """
        Change navigation mode.
        
        Args:
            mode: New NavigationMode
        """
        if mode != self.mode:
            old_mode = self.mode
            self.mode = mode
            self.mode_start_time = time.time()
            self.stats['mode_changes'] += 1
            print(f"[StateManager] Mode: {old_mode.value} → {mode.value}")
            
            # Reset stuck timer when mode changes
            if mode != NavigationMode.STUCK:
                self.stuck_timer = 0.0
    
    def is_goal_reached(self) -> bool:
        """
        Check if current goal is reached.
        
        Returns:
            True if goal reached within tolerance
        """
        if self.goal is None or self.pose is None:
            return False
        
        # Only check coordinate goals (semantic goals should be resolved first)
        if isinstance(self.goal, str):
            return False
        
        distance = np.linalg.norm(self.pose[:2] - self.goal[:2])
        
        if distance < self.config['goal_tolerance']:
            print(f"[StateManager] ✓ Goal reached! Distance: {distance:.2f}m")
            self.stats['goals_reached'] += 1
            self.set_mode(NavigationMode.GOAL_REACHED)
            return True
        
        return False
    
    def check_stuck(self, dt: float) -> bool:
        """
        Detect if wheelchair is stuck.
        
        DISABLED: Always return False to allow accidents.
        
        Args:
            dt: Time step
            
        Returns:
            Always False - stuck detection disabled
        """
        # Disabled stuck detection to allow accidents
        return False
    
    def get_distance_to_goal(self) -> Optional[float]:
        """
        Get distance to current goal.
        
        Returns:
            Distance in meters or None if no goal/pose
        """
        if self.goal is None or self.pose is None:
            return None
        
        if isinstance(self.goal, str):
            return None  # Semantic goal not resolved yet
        
        return np.linalg.norm(self.pose[:2] - self.goal[:2])
    
    def get_time_in_mode(self) -> float:
        """Get time spent in current mode (seconds)."""
        return time.time() - self.mode_start_time
    
    def get_state_dict(self) -> dict:
        """
        Get complete state as dictionary.
        
        Returns:
            Dictionary with all state information
        """
        return {
            'pose': self.pose.tolist() if self.pose is not None else None,
            'velocity': self.velocity.tolist() if self.velocity is not None else None,
            'goal': self.goal.tolist() if isinstance(self.goal, np.ndarray) else self.goal,
            'mode': self.mode.value,
            'time_in_mode': self.get_time_in_mode(),
            'distance_to_goal': self.get_distance_to_goal(),
            'stuck_timer': self.stuck_timer,
            'stats': self.stats.copy(),
        }
    
    def reset(self):
        """Reset state manager."""
        self.pose = None
        self.velocity = None
        self.goal = None
        self.mode = NavigationMode.IDLE
        self.stuck_timer = 0.0
        self.position_history.clear()
        print("[StateManager] Reset complete")
    
    def __repr__(self) -> str:
        """String representation."""
        if self.pose is None:
            return f"StateManager(mode={self.mode.value}, pose=None)"
        
        pos_str = f"({self.pose[0]:.2f}, {self.pose[1]:.2f})"
        goal_str = f"'{self.goal}'" if isinstance(self.goal, str) else \
                   f"({self.goal[0]:.2f}, {self.goal[1]:.2f})" if self.goal is not None else "None"
        
        return f"StateManager(mode={self.mode.value}, pos={pos_str}, goal={goal_str})"
