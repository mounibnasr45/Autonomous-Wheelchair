"""
Dynamic Window Approach (DWA) Planner

Local reactive planner that generates immediate velocity commands
while avoiding obstacles. Samples velocity space and scores trajectories
based on clearance, progress toward goal, and smoothness.

This is the critical reactive layer between global planning and control.
"""

import numpy as np
from typing import Dict, Tuple, List, Optional


class DWAPlanner:
    """
    Dynamic Window Approach for local reactive planning
    
    Generates smooth, collision-free velocity commands by:
    1. Sampling velocities within dynamic window (acceleration limits)
    2. Predicting trajectories for each velocity sample
    3. Scoring trajectories by clearance, progress, and smoothness
    4. Selecting best safe velocity
    
    This ensures the wheelchair never follows paths into obstacles,
    even if the global planner suggests it.
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize DWA planner.
        
        Args:
            config: Configuration dictionary
        """
        # Default configuration
        default_config = {
            # Velocity limits
            'max_linear_vel': 1.5,      # m/s (reasonable speed)
            'min_linear_vel': -0.3,     # m/s (allow slight reverse)
            'max_angular_vel': 1.5,     # rad/s
            
            # Acceleration limits (dynamic window)
            'max_linear_accel': 0.8,    # m/s²
            'max_angular_accel': 2.0,   # rad/s²
            
            # Sampling
            'linear_samples': 10,       # Number of linear velocity samples
            'angular_samples': 15,      # Number of angular velocity samples
            
            # Trajectory prediction
            'prediction_time': 2.0,     # seconds to predict forward
            'prediction_dt': 0.1,       # timestep for prediction
            
            # Scoring weights
            'weight_clearance': 0.5,    # Priority: avoid obstacles
            'weight_progress': 0.3,     # Reach waypoint
            'weight_smoothness': 0.2,   # Smooth motion
            
            # Safety thresholds
            'min_clearance': 0.4,       # meters (reject unsafe trajectories)
            'danger_clearance': 0.8,    # meters (reduce speed)
            'safe_clearance': 2.0,      # meters (full speed ok)
            
            # Obstacle detection
            'obstacle_check_points': 20,  # Points to check along trajectory
        }
        
        if config is not None:
            default_config.update(config)
        
        self.config = default_config
        
        # Pre-generate angle bins for free space checking
        self.angle_bins = np.linspace(-np.pi, np.pi, 36)  # 10° resolution
        
        print(f"[DWA] Initialized: {self.config['linear_samples']}x{self.config['angular_samples']} velocity samples")
        print(f"[DWA] Safety: min_clearance={self.config['min_clearance']}m")
    
    def plan(
        self,
        wheelchair_state: Dict,
        scene_analysis: Dict,
        global_waypoint: Optional[np.ndarray] = None
    ) -> Tuple[float, float]:
        """
        Generate immediate velocity commands using DWA.
        
        Args:
            wheelchair_state: Current wheelchair state (position, velocity, heading)
            scene_analysis: Output from SceneUnderstanding.analyze_scene()
            global_waypoint: Next waypoint from global planner [x, y]
            
        Returns:
            (linear_velocity, angular_velocity) in m/s and rad/s
        """
        # Extract current state
        current_linear_vel = np.linalg.norm(wheelchair_state['linear_velocity'][:2])
        current_angular_vel = wheelchair_state['angular_velocity'][2]
        heading = wheelchair_state['heading']
        position = wheelchair_state['position'][:2]
        
        # Sample dynamic window (velocities reachable in dt)
        velocity_samples = self._sample_dynamic_window(
            current_linear_vel, current_angular_vel
        )
        
        # Score all velocity samples
        best_score = -float('inf')
        best_linear_vel = 0.0
        best_angular_vel = 0.0
        num_safe = 0
        
        for linear_vel, angular_vel in velocity_samples:
            # Predict trajectory
            trajectory = self._predict_trajectory(
                position, heading, linear_vel, angular_vel
            )
            
            # Score trajectory
            clearance_score = self._score_clearance(trajectory, scene_analysis)
            
            # Reject unsafe trajectories immediately
            if clearance_score < 0.1:  # Unsafe
                continue
            
            num_safe += 1
            
            # Score progress toward waypoint
            progress_score = self._score_progress(
                trajectory, global_waypoint, position, heading
            )
            
            # Score smoothness (prefer similar to current velocity)
            smoothness_score = self._score_smoothness(
                linear_vel, angular_vel,
                current_linear_vel, current_angular_vel
            )
            
            # Combined score
            total_score = (
                self.config['weight_clearance'] * clearance_score +
                self.config['weight_progress'] * progress_score +
                self.config['weight_smoothness'] * smoothness_score
            )
            
            if total_score > best_score:
                best_score = total_score
                best_linear_vel = linear_vel
                best_angular_vel = angular_vel
        
        # Emergency stop if no safe velocities
        if num_safe == 0:
            print(f"[DWA] ⚠️  No safe velocities! Emergency stop")
            return 0.0, 0.0
        
        # Adaptive speed reduction based on clearance
        min_clearance = scene_analysis['safety']['min_distance']
        if min_clearance < self.config['danger_clearance']:
            # Reduce speed proportionally to danger
            speed_factor = min_clearance / self.config['danger_clearance']
            speed_factor = max(0.3, speed_factor)  # At least 30% speed
            best_linear_vel *= speed_factor
        
        return best_linear_vel, best_angular_vel
    
    def _sample_dynamic_window(
        self,
        current_linear_vel: float,
        current_angular_vel: float
    ) -> List[Tuple[float, float]]:
        """
        Sample velocities within dynamic window.
        
        Dynamic window = velocities reachable given current velocity
        and acceleration limits.
        
        Args:
            current_linear_vel: Current linear velocity (m/s)
            current_angular_vel: Current angular velocity (rad/s)
            
        Returns:
            List of (linear_vel, angular_vel) tuples
        """
        dt = self.config['prediction_dt']
        
        # Compute reachable velocity range
        max_linear_accel = self.config['max_linear_accel']
        max_angular_accel = self.config['max_angular_accel']
        
        # Linear velocity window
        min_linear = max(
            self.config['min_linear_vel'],
            current_linear_vel - max_linear_accel * dt
        )
        max_linear = min(
            self.config['max_linear_vel'],
            current_linear_vel + max_linear_accel * dt
        )
        
        # Angular velocity window
        min_angular = max(
            -self.config['max_angular_vel'],
            current_angular_vel - max_angular_accel * dt
        )
        max_angular = min(
            self.config['max_angular_vel'],
            current_angular_vel + max_angular_accel * dt
        )
        
        # Sample within window
        linear_samples = np.linspace(
            min_linear, max_linear, self.config['linear_samples']
        )
        angular_samples = np.linspace(
            min_angular, max_angular, self.config['angular_samples']
        )
        
        # Generate all combinations
        velocity_samples = []
        for v in linear_samples:
            for omega in angular_samples:
                velocity_samples.append((v, omega))
        
        return velocity_samples
    
    def _predict_trajectory(
        self,
        position: np.ndarray,
        heading: float,
        linear_vel: float,
        angular_vel: float
    ) -> np.ndarray:
        """
        Predict trajectory for given velocities.
        
        Args:
            position: Current position [x, y]
            heading: Current heading (radians)
            linear_vel: Linear velocity to simulate (m/s)
            angular_vel: Angular velocity to simulate (rad/s)
            
        Returns:
            Trajectory as (N, 2) array of [x, y] positions
        """
        prediction_time = self.config['prediction_time']
        dt = self.config['prediction_dt']
        num_steps = int(prediction_time / dt)
        
        trajectory = np.zeros((num_steps, 2))
        
        x, y = position[0], position[1]
        theta = heading
        
        for i in range(num_steps):
            # Update pose using simple kinematic model
            x += linear_vel * np.cos(theta) * dt
            y += linear_vel * np.sin(theta) * dt
            theta += angular_vel * dt
            
            trajectory[i] = [x, y]
        
        return trajectory
    
    def _score_clearance(
        self,
        trajectory: np.ndarray,
        scene_analysis: Dict
    ) -> float:
        """
        Score trajectory based on obstacle clearance.
        
        Higher score = farther from obstacles = safer
        
        Args:
            trajectory: (N, 2) array of [x, y] positions
            scene_analysis: Scene understanding output
            
        Returns:
            Clearance score [0, 1]
        """
        # Get free space information
        free_space = scene_analysis['free_space']
        angles = free_space.get('angles', [])
        scores = free_space.get('scores', [])
        
        if len(angles) == 0 or len(scores) == 0:
            # No free space data, be cautious
            return 0.5
        
        # Check each trajectory point
        min_clearance = float('inf')
        
        for point in trajectory[::self.config['obstacle_check_points'] // 10]:
            # Compute angle to this point from current position
            dx = point[0] - trajectory[0, 0]
            dy = point[1] - trajectory[0, 1]
            
            if abs(dx) < 0.01 and abs(dy) < 0.01:
                continue
            
            angle_to_point = np.arctan2(dy, dx)
            angle_deg = np.rad2deg(angle_to_point)
            
            # Find closest angle bin
            angle_diffs = np.abs(np.array(angles) - angle_deg)
            closest_idx = np.argmin(angle_diffs)
            
            # Get clearance score for this direction
            clearance = scores[closest_idx]
            min_clearance = min(min_clearance, clearance)
        
        # Use minimum distance from safety info
        min_distance = scene_analysis['safety']['min_distance']
        
        # Normalize clearance to [0, 1]
        if min_distance < self.config['min_clearance']:
            return 0.0  # Unsafe
        elif min_distance < self.config['danger_clearance']:
            # Linear interpolation between min and danger
            return (min_distance - self.config['min_clearance']) / \
                   (self.config['danger_clearance'] - self.config['min_clearance'])
        elif min_distance < self.config['safe_clearance']:
            # Linear interpolation between danger and safe
            normalized = (min_distance - self.config['danger_clearance']) / \
                        (self.config['safe_clearance'] - self.config['danger_clearance'])
            return 0.5 + 0.5 * normalized
        else:
            return 1.0  # Very safe
    
    def _score_progress(
        self,
        trajectory: np.ndarray,
        waypoint: Optional[np.ndarray],
        current_position: np.ndarray,
        current_heading: float
    ) -> float:
        """
        Score trajectory based on progress toward waypoint.
        
        Higher score = more progress toward goal
        
        Args:
            trajectory: (N, 2) array of [x, y] positions
            waypoint: Target waypoint [x, y] or None
            current_position: Current position [x, y]
            current_heading: Current heading (radians)
            
        Returns:
            Progress score [0, 1]
        """
        if waypoint is None or len(trajectory) == 0:
            # No waypoint, prefer forward motion
            return 0.5
        
        # Get trajectory endpoint
        end_point = trajectory[-1]
        
        # Distance to waypoint from trajectory end
        dist_end_to_waypoint = np.linalg.norm(end_point - waypoint)
        
        # Distance to waypoint from current position
        dist_current_to_waypoint = np.linalg.norm(current_position - waypoint)
        
        # Progress = reduction in distance
        progress = dist_current_to_waypoint - dist_end_to_waypoint
        
        # Normalize: max progress = current distance
        if dist_current_to_waypoint > 0.1:
            progress_normalized = progress / dist_current_to_waypoint
            progress_normalized = np.clip(progress_normalized, -0.5, 1.0)
        else:
            # Already at waypoint
            progress_normalized = 1.0
        
        # Also consider heading alignment
        direction_to_waypoint = waypoint - current_position
        desired_heading = np.arctan2(direction_to_waypoint[1], direction_to_waypoint[0])
        
        heading_error = abs(desired_heading - current_heading)
        while heading_error > np.pi:
            heading_error -= 2 * np.pi
        heading_error = abs(heading_error)
        
        # Heading alignment score
        heading_score = 1.0 - (heading_error / np.pi)
        
        # Combined: 70% progress, 30% heading
        return 0.7 * (progress_normalized + 1.0) / 2.0 + 0.3 * heading_score
    
    def _score_smoothness(
        self,
        linear_vel: float,
        angular_vel: float,
        current_linear_vel: float,
        current_angular_vel: float
    ) -> float:
        """
        Score trajectory based on smoothness (similarity to current motion).
        
        Higher score = smoother transition = more comfortable
        
        Args:
            linear_vel: Candidate linear velocity
            angular_vel: Candidate angular velocity
            current_linear_vel: Current linear velocity
            current_angular_vel: Current angular velocity
            
        Returns:
            Smoothness score [0, 1]
        """
        # Linear velocity difference
        linear_diff = abs(linear_vel - current_linear_vel)
        max_linear_change = self.config['max_linear_accel'] * self.config['prediction_dt']
        linear_score = 1.0 - (linear_diff / max(max_linear_change, 0.1))
        linear_score = max(0.0, linear_score)
        
        # Angular velocity difference
        angular_diff = abs(angular_vel - current_angular_vel)
        max_angular_change = self.config['max_angular_accel'] * self.config['prediction_dt']
        angular_score = 1.0 - (angular_diff / max(max_angular_change, 0.1))
        angular_score = max(0.0, angular_score)
        
        # Combined: 60% linear, 40% angular
        return 0.6 * linear_score + 0.4 * angular_score
    
    def get_config(self) -> Dict:
        """Get current configuration."""
        return self.config.copy()
    
    def update_config(self, config: Dict):
        """
        Update configuration parameters.
        
        Args:
            config: Dictionary of parameters to update
        """
        self.config.update(config)
        print(f"[DWA] Configuration updated")
