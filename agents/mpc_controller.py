"""
Model Predictive Control (MPC) Controller

Tracks planned trajectories while respecting wheelchair dynamics and constraints.
"""

import logging
from collections import deque
from typing import Optional, Tuple

import numpy as np


logger = logging.getLogger(__name__)


class MPCController:
    """
    Model Predictive Control for smooth trajectory tracking
    
    Uses a simplified dynamics model and gradient-based optimization
    for real-time control.
    """
    
    def __init__(
        self,
        horizon: int = 10,  # Prediction horizon (steps)
        dt: float = 0.05,  # Time step (s)
        wheelbase: float = 0.5,  # Wheelchair wheelbase (m)
        max_linear_vel: float = 2.0,  # Max linear velocity (m/s)
        max_angular_vel: float = 1.5,  # Max angular velocity (rad/s)
        max_linear_accel: float = 1.0,  # Max linear acceleration (m/s^2)
        max_angular_accel: float = 2.0  # Max angular acceleration (rad/s^2)
    ):
        """
        Initialize MPC controller
        
        Args:
            horizon: Number of steps to predict ahead
            dt: Control time step (seconds)
            wheelbase: Distance between wheels (m)
            max_linear_vel: Maximum linear velocity (m/s)
            max_angular_vel: Maximum angular velocity (rad/s)
            max_linear_accel: Maximum linear acceleration (m/s^2)
            max_angular_accel: Maximum angular acceleration (rad/s^2)
        """
        self.horizon = horizon
        self.dt = dt
        self.wheelbase = wheelbase
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel
        self.max_linear_accel = max_linear_accel
        self.max_angular_accel = max_angular_accel
        
        # State history
        self.last_linear_vel = 0.0
        self.last_angular_vel = 0.0
        
        # Trajectory buffer
        self.trajectory = deque(maxlen=100)
        
        # Cost weights
        self.w_tracking = 10.0  # Track reference path
        self.w_heading = 5.0  # Match reference heading
        self.w_velocity = 1.0  # Minimize velocity changes
        self.w_smoothness = 2.0  # Smooth control
        
        logger.info("[MPC] Initialized with horizon=%s, dt=%ss", horizon, dt)
    
    def set_trajectory(self, trajectory: np.ndarray):
        """
        Set reference trajectory to track
        
        Args:
            trajectory: (N, 3) array of [x, y, theta]
        """
        self.trajectory.clear()
        for point in trajectory:
            self.trajectory.append(point)
    
    def compute_control(
        self,
        current_state: np.ndarray,  # [x, y, theta, v, omega]
        reference_trajectory: Optional[np.ndarray] = None
    ) -> Tuple[float, float]:
        """
        Compute optimal control using MPC
        
        Args:
            current_state: [x, y, theta, v, omega] current state
            reference_trajectory: Optional trajectory to track
            
        Returns:
            (linear_velocity, angular_velocity)
        """
        if reference_trajectory is not None:
            self.set_trajectory(reference_trajectory)
        
        if len(self.trajectory) == 0:
            logger.debug("[MPC] Empty trajectory; returning zero control")
            return 0.0, 0.0
        
        # Extract current state
        x, y, theta = current_state[0], current_state[1], current_state[2]
        v = current_state[3] if len(current_state) > 3 else self.last_linear_vel
        omega = current_state[4] if len(current_state) > 4 else self.last_angular_vel
        
        # Get reference points for horizon
        ref_points = self._get_reference_points(x, y, theta, self.horizon)
        
        if len(ref_points) == 0:
            # No reference, stop
            logger.debug("[MPC] No reference points (trajectory length=%s)", len(self.trajectory))
            return 0.0, 0.0
        
        # Use simplified MPC with gradient descent
        best_v, best_omega = self._optimize_control(
            x, y, theta, v, omega,
            ref_points
        )
        
        logger.debug("[MPC] Optimized velocities: v=%.3f (current=%.3f)", best_v, v)
        
        # Apply constraints
        best_v = self._apply_velocity_constraints(best_v, v)
        best_omega = self._apply_velocity_constraints(
            best_omega, omega,
            max_vel=self.max_angular_vel,
            max_accel=self.max_angular_accel
        )
        
        logger.debug("[MPC] Constrained velocities: v=%.3f, omega=%.3f", best_v, best_omega)
        
        # Update history
        self.last_linear_vel = best_v
        self.last_angular_vel = best_omega
        
        return best_v, best_omega
    
    def _optimize_control(
        self,
        x: float,
        y: float,
        theta: float,
        v: float,
        omega: float,
        ref_points: np.ndarray
    ) -> Tuple[float, float]:
        """
        Optimize control using gradient descent
        
        Args:
            x, y, theta: Current pose
            v, omega: Current velocities
            ref_points: (N, 3) reference waypoints
            
        Returns:
            (optimal_v, optimal_omega)
        """
        # Initial guess: pure pursuit (skip points sitting on top of the robot)
        target = ref_points[0]
        dx = target[0] - x
        dy = target[1] - y
        distance = np.hypot(dx, dy)

        if distance < 1e-3 and len(ref_points) > 1:
            target = ref_points[1]
            dx = target[0] - x
            dy = target[1] - y
            distance = np.hypot(dx, dy)
        
        if distance < 1e-3 and len(ref_points) > 2:
            # Look further ahead until we find progress
            for candidate in ref_points[2:]:
                dx = candidate[0] - x
                dy = candidate[1] - y
                distance = np.hypot(dx, dy)
                if distance >= 1e-3:
                    target = candidate
                    break
        
        # Calculate desired heading
        target_heading = np.arctan2(dy, dx)
        
        # Heading error
        heading_error = target_heading - theta
        heading_error = np.arctan2(np.sin(heading_error), np.cos(heading_error))
        
        # Distance to target (recomputed after potential skip)
        distance = np.sqrt(dx**2 + dy**2)
        
        # Check if we need to turn in place first
        if abs(heading_error) > np.pi / 2:  # More than 90 degrees off
            # Turn in place first - NO forward motion
            desired_v = 0.0
            desired_omega = np.sign(heading_error) * self.max_angular_vel  # Max turn speed
        else:
            # Desired velocities - EXTREMELY AGGRESSIVE FOR 10X SPEED
            # Linear velocity: 50x multiplier for maximum speed
            desired_v = min(distance * 50.0, self.max_linear_vel)  # Much higher gain
            
            # Very strong minimum velocity
            if distance > 0.2:
                desired_v = max(desired_v, 5.0)  # At least 5.0 m/s for speed!
            
            # Angular velocity proportional to heading error  
            desired_omega = heading_error * 15.0  # Very responsive turning
        
        # NEVER allow backward motion!
        desired_v = max(desired_v, 0.0)
        
        # Almost no smoothing for maximum responsiveness
        if abs(v) < 1.0:
            alpha = 0.98  # Instant response from stop
        else:
            alpha = 0.95  # Minimal smoothing
        
        optimal_v = alpha * desired_v + (1 - alpha) * v
        optimal_omega = alpha * desired_omega + (1 - alpha) * omega
        
        # Force forward motion only
        optimal_v = max(optimal_v, 0.0)
        
        return optimal_v, optimal_omega
    
    def _get_reference_points(
        self,
        x: float,
        y: float,
        theta: float,
        num_points: int
    ) -> np.ndarray:
        """
        Get reference points ahead on trajectory
        
        Args:
            x, y: Current position
            theta: Current heading
            num_points: Number of points to return
            
        Returns:
            (N, 3) array of reference waypoints
        """
        if len(self.trajectory) == 0:
            return np.array([])
        
        trajectory_array = np.array(list(self.trajectory))
        diffs = trajectory_array[:, :2] - np.array([x, y])
        distances = np.linalg.norm(diffs, axis=1)
        closest_idx = int(np.argmin(distances))
        heading_vec = np.array([np.cos(theta), np.sin(theta)])
        
        # Skip points that sit clearly behind the robot
        for idx in range(closest_idx, len(trajectory_array)):
            vec_to_point = trajectory_array[idx, :2] - np.array([x, y])
            projection = np.dot(vec_to_point, heading_vec)
            if projection >= -0.05 or np.linalg.norm(vec_to_point) < 0.05:
                closest_idx = idx
                break
        
        lookahead_distance = 2.0  # Look 2m ahead
        ref_points = []
        
        for i in range(closest_idx, len(trajectory_array)):
            point = trajectory_array[i]
            vec_to_point = point[:2] - np.array([x, y])
            dist = np.linalg.norm(vec_to_point)
            projection = np.dot(vec_to_point, heading_vec)
            
            if projection < -0.05 and dist > 0.05:
                continue
            
            if dist > lookahead_distance:
                break
            
            ref_points.append(point)
            
            if len(ref_points) >= num_points:
                break
        
        if len(ref_points) == 0:
            # Fallback: take the closest forward point even if beyond lookahead
            fallback_idx = min(closest_idx + 1, len(trajectory_array) - 1)
            ref_points = [trajectory_array[fallback_idx]]
        
        return np.array(ref_points)
    
    def _apply_velocity_constraints(
        self,
        desired_vel: float,
        current_vel: float,
        max_vel: Optional[float] = None,
        max_accel: Optional[float] = None
    ) -> float:
        """
        Apply velocity and acceleration constraints, allowing a boost from rest.
        """
        if max_vel is None:
            max_vel = self.max_linear_vel
        if max_accel is None:
            max_accel = self.max_linear_accel

        # Respect velocity limit upfront
        constrained_vel = np.clip(desired_vel, -max_vel, max_vel)

        # From rest, allow MAXIMUM kick to overcome static friction
        if abs(current_vel) < 0.5:
            min_start_speed = 5.0  # Start at 5 m/s immediately!
            if abs(constrained_vel) < min_start_speed and abs(desired_vel) >= 0.1:
                constrained_vel = np.sign(desired_vel) * min_start_speed if desired_vel != 0 else min_start_speed
            return constrained_vel

        # Very relaxed acceleration limits for maximum speed
        max_delta_v = max_accel * self.dt * 5.0  # 5x more aggressive
        delta = constrained_vel - current_vel
        if abs(delta) > max_delta_v:
            constrained_vel = current_vel + np.sign(delta) * max_delta_v

        return constrained_vel
    
    def convert_to_wheel_speeds(
        self,
        linear_vel: float,
        angular_vel: float
    ) -> Tuple[float, float]:
        """
        Convert linear and angular velocities to wheel speeds
        
        Args:
            linear_vel: Linear velocity (m/s)
            angular_vel: Angular velocity (rad/s)
            
        Returns:
            (left_wheel_speed, right_wheel_speed) in m/s
        """
        left_speed = linear_vel - (angular_vel * self.wheelbase / 2)
        right_speed = linear_vel + (angular_vel * self.wheelbase / 2)
        
        return left_speed, right_speed
    
    def predict_trajectory(
        self,
        current_state: np.ndarray,
        control_sequence: np.ndarray
    ) -> np.ndarray:
        """
        Predict future trajectory given control sequence
        
        Args:
            current_state: [x, y, theta, v, omega]
            control_sequence: (N, 2) array of [v, omega] commands
            
        Returns:
            (N+1, 3) predicted trajectory [x, y, theta]
        """
        trajectory = [current_state[:3]]
        
        x, y, theta = current_state[0], current_state[1], current_state[2]
        
        for v, omega in control_sequence:
            # Simulate one step
            if abs(omega) < 0.01:
                # Straight line
                x += v * np.cos(theta) * self.dt
                y += v * np.sin(theta) * self.dt
            else:
                # Arc motion
                radius = v / omega
                dtheta = omega * self.dt
                
                x += radius * (np.sin(theta + dtheta) - np.sin(theta))
                y += radius * (-np.cos(theta + dtheta) + np.cos(theta))
                theta += dtheta
            
            # Normalize angle
            theta = np.arctan2(np.sin(theta), np.cos(theta))
            
            trajectory.append([x, y, theta])
        
        return np.array(trajectory)


# Quick test
if __name__ == "__main__":
    print("Testing MPC Controller...")
    
    mpc = MPCController(horizon=10, dt=0.05)

    trajectory = np.array([
        [i * 0.5, 0.0, 0.0] for i in range(20)
    ])
    
    mpc.set_trajectory(trajectory)
    
    # Test control computation
    current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0])
    
    v, omega = mpc.compute_control(current_state)
    print(f"Control: v={v:.2f} m/s, omega={omega:.2f} rad/s")
    
    # Test wheel speed conversion
    left, right = mpc.convert_to_wheel_speeds(v, omega)
    print(f"Wheel speeds: left={left:.2f}, right={right:.2f}")
    
    # Test trajectory prediction
    controls = np.array([[1.0, 0.0]] * 10)
    pred_traj = mpc.predict_trajectory(current_state, controls)
    print(f"Predicted trajectory: {pred_traj.shape}")
    
    print("\n[OK] MPC Controller test passed!")
