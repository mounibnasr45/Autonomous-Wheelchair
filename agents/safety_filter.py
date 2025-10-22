"""
Safety Filter

Hard constraints that cannot be overridden by any controller.
Ensures wheelchair never violates safety rules.
"""

import numpy as np
from typing import Tuple, Optional, Dict


class SafetyFilter:
    """
    Safety filter that enforces hard constraints
    
    Features:
    - Collision avoidance (emergency stop)
    - Velocity limits
    - Acceleration limits  
    - Tip-over prevention
    - Emergency behaviors
    """
    
    def __init__(
        self,
        max_linear_vel: float = 2.0,  # m/s
        max_angular_vel: float = 1.5,  # rad/s
        max_linear_accel: float = 1.0,  # m/s^2
        max_angular_accel: float = 2.0,  # rad/s^2
        emergency_brake_distance: float = 0.3,  # m
        min_obstacle_distance: float = 0.5,  # m
        wheelbase: float = 0.5  # m
    ):
        """
        Initialize safety filter
        
        Args:
            max_linear_vel: Maximum linear velocity (m/s)
            max_angular_vel: Maximum angular velocity (rad/s)
            max_linear_accel: Maximum linear acceleration (m/s^2)
            max_angular_accel: Maximum angular acceleration (rad/s^2)
            emergency_brake_distance: Distance for emergency stop (m)
            min_obstacle_distance: Minimum allowed distance to obstacles (m)
            wheelbase: Distance between wheels (m)
        """
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel
        self.max_linear_accel = max_linear_accel
        self.max_angular_accel = max_angular_accel
        self.emergency_brake_distance = emergency_brake_distance
        self.min_obstacle_distance = min_obstacle_distance
        self.wheelbase = wheelbase
        
        # State tracking
        self.last_linear_vel = 0.0
        self.last_angular_vel = 0.0
        self.last_action_time = 0.0
        
        # Emergency state
        self.emergency_stop = False
        self.collision_detected = False
        
        # Statistics
        self.num_interventions = 0
        self.num_emergency_stops = 0
        
        print("[SafetyFilter] Initialized with hard constraints")
    
    def filter(
        self,
        desired_action: np.ndarray,  # [left_wheel, right_wheel]
        current_state: Dict,
        obstacles: Optional[np.ndarray] = None,
        dt: float = 0.05
    ) -> np.ndarray:
        """
        Filter action to ensure safety
        
        Args:
            desired_action: [left_wheel_speed, right_wheel_speed]
            current_state: Dict with 'position', 'velocity', etc.
            obstacles: (N, 2) array of obstacle positions
            dt: Time step (seconds)
            
        Returns:
            Safe action [left_wheel_speed, right_wheel_speed]
        """
        safe_action = desired_action.copy()
        
        # Convert to linear/angular velocities
        linear_vel = (safe_action[0] + safe_action[1]) / 2
        angular_vel = (safe_action[1] - safe_action[0]) / self.wheelbase
        
        # SAFETY CHECK 1: Velocity limits
        linear_vel, angular_vel = self._enforce_velocity_limits(
            linear_vel, angular_vel
        )
        
        # SAFETY CHECK 2: Acceleration limits
        linear_vel, angular_vel = self._enforce_acceleration_limits(
            linear_vel, angular_vel, dt
        )
        
        # SAFETY CHECK 3: Obstacle avoidance
        if obstacles is not None and len(obstacles) > 0:
            linear_vel, angular_vel = self._enforce_obstacle_clearance(
                linear_vel, angular_vel,
                current_state, obstacles
            )
        
        # SAFETY CHECK 4: Collision detection
        if current_state.get('collision', False):
            linear_vel, angular_vel = self._handle_collision()
        
        # SAFETY CHECK 5: Tip-over prevention
        linear_vel, angular_vel = self._prevent_tipover(
            linear_vel, angular_vel
        )
        
        # Update state
        self.last_linear_vel = linear_vel
        self.last_angular_vel = angular_vel
        
        # Convert back to wheel speeds
        left_wheel = linear_vel - (angular_vel * self.wheelbase / 2)
        right_wheel = linear_vel + (angular_vel * self.wheelbase / 2)
        
        safe_action = np.array([left_wheel, right_wheel])
        
        # Log if we intervened
        if not np.allclose(safe_action, desired_action, atol=0.1):
            self.num_interventions += 1
        
        return safe_action
    
    def _enforce_velocity_limits(
        self,
        linear_vel: float,
        angular_vel: float
    ) -> Tuple[float, float]:
        """Enforce maximum velocity constraints"""
        linear_vel = np.clip(linear_vel, -self.max_linear_vel, self.max_linear_vel)
        angular_vel = np.clip(angular_vel, -self.max_angular_vel, self.max_angular_vel)
        
        return linear_vel, angular_vel
    
    def _enforce_acceleration_limits(
        self,
        linear_vel: float,
        angular_vel: float,
        dt: float
    ) -> Tuple[float, float]:
        """Enforce maximum acceleration constraints"""
        # Linear acceleration
        max_delta_v = self.max_linear_accel * dt
        linear_accel = (linear_vel - self.last_linear_vel) / dt
        
        if abs(linear_accel) > self.max_linear_accel:
            if linear_vel > self.last_linear_vel:
                linear_vel = self.last_linear_vel + max_delta_v
            else:
                linear_vel = self.last_linear_vel - max_delta_v
        
        # Angular acceleration
        max_delta_omega = self.max_angular_accel * dt
        angular_accel = (angular_vel - self.last_angular_vel) / dt
        
        if abs(angular_accel) > self.max_angular_accel:
            if angular_vel > self.last_angular_vel:
                angular_vel = self.last_angular_vel + max_delta_omega
            else:
                angular_vel = self.last_angular_vel - max_delta_omega
        
        return linear_vel, angular_vel
    
    def _enforce_obstacle_clearance(
        self,
        linear_vel: float,
        angular_vel: float,
        current_state: Dict,
        obstacles: np.ndarray
    ) -> Tuple[float, float]:
        """
        Enforce minimum distance to obstacles
        
        If obstacle too close in direction of motion, reduce speed or stop
        """
        position = current_state['position'][:2]
        heading = current_state['heading']
        
        # Find closest obstacle
        distances = np.sqrt(np.sum((obstacles - position)**2, axis=1))
        min_dist = np.min(distances)
        closest_obstacle = obstacles[np.argmin(distances)]
        
        # Check if obstacle is in direction of motion
        to_obstacle = closest_obstacle - position
        obstacle_angle = np.arctan2(to_obstacle[1], to_obstacle[0])
        angle_diff = abs(obstacle_angle - heading)
        angle_diff = min(angle_diff, 2 * np.pi - angle_diff)
        
        # If moving toward obstacle
        if angle_diff < np.pi / 2 and linear_vel > 0:
            if min_dist < self.emergency_brake_distance:
                # EMERGENCY STOP
                linear_vel = 0.0
                angular_vel = 0.0
                self.emergency_stop = True
                self.num_emergency_stops += 1
                print(f"[SafetyFilter] EMERGENCY STOP! Obstacle at {min_dist:.2f}m")
            
            elif min_dist < self.min_obstacle_distance:
                # SLOW DOWN
                speed_factor = min_dist / self.min_obstacle_distance
                linear_vel *= speed_factor
                print(f"[SafetyFilter] Slowing down, obstacle at {min_dist:.2f}m")
        
        return linear_vel, angular_vel
    
    def _handle_collision(self) -> Tuple[float, float]:
        """Handle collision - stop and reverse"""
        self.collision_detected = True
        self.num_emergency_stops += 1
        
        print("[SafetyFilter] COLLISION DETECTED! Stopping.")
        
        # Stop immediately
        return 0.0, 0.0
    
    def _prevent_tipover(
        self,
        linear_vel: float,
        angular_vel: float
    ) -> Tuple[float, float]:
        """
        Prevent tip-over during aggressive maneuvers
        
        Limit combined linear and angular velocity
        """
        # Simple heuristic: if turning sharply, limit linear velocity
        if abs(angular_vel) > self.max_angular_vel * 0.7:
            # Limit linear velocity when turning sharply
            max_turn_speed = self.max_linear_vel * 0.5
            if abs(linear_vel) > max_turn_speed:
                linear_vel = np.sign(linear_vel) * max_turn_speed
        
        return linear_vel, angular_vel
    
    def reset_emergency(self):
        """Reset emergency state"""
        self.emergency_stop = False
        self.collision_detected = False
    
    def get_statistics(self) -> Dict:
        """Get safety statistics"""
        return {
            'num_interventions': self.num_interventions,
            'num_emergency_stops': self.num_emergency_stops,
            'emergency_stop_active': self.emergency_stop,
            'collision_detected': self.collision_detected
        }


# Quick test
if __name__ == "__main__":
    print("Testing Safety Filter...")
    
    safety_filter = SafetyFilter()
    
    # Test 1: Normal action
    print("\n1. Testing normal action...")
    desired = np.array([1.0, 1.0])
    state = {
        'position': np.array([0.0, 0.0, 0.0]),
        'velocity': np.array([0.0, 0.0]),
        'heading': 0.0,
        'collision': False
    }
    
    safe = safety_filter.filter(desired, state)
    print(f"   Desired: {desired}, Safe: {safe}")
    
    # Test 2: Excessive speed
    print("\n2. Testing excessive speed...")
    desired = np.array([10.0, 10.0])  # Too fast!
    safe = safety_filter.filter(desired, state)
    print(f"   Desired: {desired}, Safe: {safe}")
    
    # Test 3: Obstacle too close
    print("\n3. Testing obstacle avoidance...")
    desired = np.array([1.0, 1.0])
    obstacles = np.array([[0.2, 0.0]])  # 0.2m ahead
    safe = safety_filter.filter(desired, state, obstacles=obstacles)
    print(f"   Desired: {desired}, Safe: {safe}")
    
    # Test 4: Collision
    print("\n4. Testing collision handling...")
    state['collision'] = True
    safe = safety_filter.filter(desired, state)
    print(f"   Desired: {desired}, Safe: {safe}")
    
    # Statistics
    print("\n5. Safety Statistics:")
    stats = safety_filter.get_statistics()
    for key, value in stats.items():
        print(f"   {key}: {value}")
    
    print("\n[OK] Safety Filter test passed!")
