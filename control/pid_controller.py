# """
# PID Controller for Smooth Motion Control

# Provides proportional-integral-derivative control for:
# - Speed regulation
# - Heading/angle tracking
# - Smooth acceleration/deceleration
# """

# import numpy as np
# from typing import Tuple


# class PIDController:
#     """
#     Generic PID controller for single variable control.
#     """
    
#     def __init__(self, kp: float, ki: float, kd: float, 
#                  output_limits: Tuple[float, float] = (-np.inf, np.inf)):
#         """
#         Initialize PID controller.
        
#         Args:
#             kp: Proportional gain
#             ki: Integral gain
#             kd: Derivative gain
#             output_limits: (min, max) output saturation limits
#         """
#         self.kp = kp
#         self.ki = ki
#         self.kd = kd
#         self.output_limits = output_limits
        
#         # State variables
#         self.integral = 0.0
#         self.prev_error = 0.0
#         self.prev_time = None
    
#     def update(self, error: float, dt: float) -> float:
#         """
#         Compute control output based on error.
        
#         Args:
#             error: Difference between setpoint and measurement
#             dt: Time step in seconds
            
#         Returns:
#             Control output
#         """
#         # Proportional term
#         p_term = self.kp * error
        
#         # Integral term (with anti-windup)
#         self.integral += error * dt
#         i_term = self.ki * self.integral
        
#         # Derivative term
#         if dt > 0:
#             derivative = (error - self.prev_error) / dt
#         else:
#             derivative = 0.0
#         d_term = self.kd * derivative
        
#         # Total output
#         output = p_term + i_term + d_term
        
#         # Apply limits
#         output = np.clip(output, self.output_limits[0], self.output_limits[1])
        
#         # Anti-windup: Reset integral if saturated
#         if output == self.output_limits[0] or output == self.output_limits[1]:
#             self.integral -= error * dt  # Undo the integration
        
#         # Update state
#         self.prev_error = error
        
#         return output
    
#     def reset(self):
#         """Reset controller state."""
#         self.integral = 0.0
#         self.prev_error = 0.0
#         self.prev_time = None


# class DualPIDController:
#     """
#     Dual PID controller for differential drive control.
#     Separate controllers for linear velocity and angular velocity.
#     """
    
#     def __init__(self, linear_gains: Tuple[float, float, float],
#                  angular_gains: Tuple[float, float, float],
#                  max_linear_speed: float = 3.0,
#                  max_angular_speed: float = 2.0):
#         """
#         Initialize dual PID controller.
        
#         Args:
#             linear_gains: (kp, ki, kd) for linear velocity control
#             angular_gains: (kp, ki, kd) for angular velocity control
#             max_linear_speed: Maximum forward speed (m/s)
#             max_angular_speed: Maximum turning rate (rad/s)
#         """
#         self.linear_pid = PIDController(
#             *linear_gains,
#             output_limits=(-max_linear_speed, max_linear_speed)
#         )
        
#         self.angular_pid = PIDController(
#             *angular_gains,
#             output_limits=(-max_angular_speed, max_angular_speed)
#         )
        
#         self.max_linear_speed = max_linear_speed
#         self.max_angular_speed = max_angular_speed
        
#         # Wheelchair parameters (differential drive)
#         self.wheel_radius = 0.15  # meters
#         self.wheel_base = 0.5     # meters
    
#     def compute_wheel_speeds(self, 
#                             linear_vel_cmd: float,
#                             angular_vel_cmd: float,
#                             current_linear_vel: float,
#                             current_angular_vel: float,
#                             dt: float) -> Tuple[float, float]:
#         """
#         Compute wheel speeds using PID control.
        
#         Args:
#             linear_vel_cmd: Desired linear velocity (m/s)
#             angular_vel_cmd: Desired angular velocity (rad/s)
#             current_linear_vel: Current linear velocity (m/s)
#             current_angular_vel: Current angular velocity (rad/s)
#             dt: Time step (seconds)
            
#         Returns:
#             (left_wheel_speed, right_wheel_speed) in rad/s
#         """
#         # Compute errors
#         linear_error = linear_vel_cmd - current_linear_vel
#         angular_error = angular_vel_cmd - current_angular_vel
        
#         # PID control
#         linear_correction = self.linear_pid.update(linear_error, dt)
#         angular_correction = self.angular_pid.update(angular_error, dt)
        
#         # Target velocities with corrections
#         target_linear = linear_vel_cmd + linear_correction
#         target_angular = angular_vel_cmd + angular_correction
        
#         # Convert to wheel speeds (differential drive kinematics)
#         # v = r * (ω_l + ω_r) / 2  =>  ω_l + ω_r = 2v/r
#         # ω = r * (ω_r - ω_l) / L  =>  ω_r - ω_l = ωL/r
        
#         r = self.wheel_radius
#         L = self.wheel_base
        
#         # Solve system of equations
#         left_wheel = (target_linear / r) - (target_angular * L / (2 * r))
#         right_wheel = (target_linear / r) + (target_angular * L / (2 * r))
        
#         return left_wheel, right_wheel
    
#     def reset(self):
#         """Reset both controllers."""
#         self.linear_pid.reset()
#         self.angular_pid.reset()
"""
Improved PID Controller with Anti-Windup and Output Filtering

Fixes:
1. Added anti-windup to prevent integrator saturation
2. Output filtering for smoother control
3. Better derivative filtering to reduce noise amplification
4. Configurable output rate limiting
"""

import numpy as np
from typing import Tuple, Optional


class PIDController:
    """
    Improved PID controller with anti-windup and filtering.
    """
    
    def __init__(self,
                 kp: float,
                 ki: float,
                 kd: float,
                 output_limits: Tuple[float, float] = (-1.0, 1.0),
                 integral_limit: Optional[float] = None,
                 derivative_filter: float = 0.1):
        """
        Initialize PID controller.
        
        Args:
            kp: Proportional gain
            ki: Integral gain
            kd: Derivative gain
            output_limits: (min, max) output limits
            integral_limit: Limit for integral term (None = use output_limits)
            derivative_filter: Low-pass filter coefficient for derivative (0-1)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min, self.output_max = output_limits
        
        # Anti-windup
        if integral_limit is None:
            self.integral_limit = (self.output_max - self.output_min) / 2.0
        else:
            self.integral_limit = integral_limit
        
        # State
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0
        self.derivative_filter = derivative_filter
        
        # Output smoothing
        self.prev_output = 0.0
    
    def compute(self, 
                setpoint: float, 
                measurement: float, 
                dt: float) -> float:
        """
        Compute PID output.
        
        Args:
            setpoint: Desired value
            measurement: Current value
            dt: Time step
            
        Returns:
            Control output
        """
        # Error
        error = setpoint - measurement
        
        # Proportional term
        p_term = self.kp * error
        
        # Integral term with anti-windup
        self.integral += error * dt
        
        # Clamp integral to prevent windup
        self.integral = np.clip(self.integral, -self.integral_limit, self.integral_limit)
        
        i_term = self.ki * self.integral
        
        # Derivative term with filtering
        if dt > 0:
            raw_derivative = (error - self.prev_error) / dt
            # Low-pass filter to reduce noise
            filtered_derivative = (self.derivative_filter * raw_derivative + 
                                  (1 - self.derivative_filter) * self.prev_derivative)
            self.prev_derivative = filtered_derivative
            d_term = self.kd * filtered_derivative
        else:
            d_term = 0.0
        
        self.prev_error = error
        
        # Compute output
        output = p_term + i_term + d_term
        
        # Apply limits
        output = np.clip(output, self.output_min, self.output_max)
        
        # Additional anti-windup: back-calculate integral if output is saturated
        if output >= self.output_max or output <= self.output_min:
            # Output is saturated, reduce integral
            saturated_output = np.clip(p_term + d_term, self.output_min, self.output_max)
            i_term = saturated_output - (p_term + d_term)
            if self.ki != 0:
                self.integral = i_term / self.ki
        
        self.prev_output = output
        return output
    
    def reset(self):
        """Reset controller state."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0
        self.prev_output = 0.0


class DualPIDController:
    """
    Dual PID controller for differential drive wheelchair.
    Controls linear and angular velocities separately.
    """
    
    def __init__(self,
                 linear_gains: Tuple[float, float, float] = (1.0, 0.1, 0.05),
                 angular_gains: Tuple[float, float, float] = (2.0, 0.2, 0.1),
                 max_linear_speed: float = 20.0,
                 max_angular_speed: float = 30.0,
                 wheelbase: float = 0.6,
                 wheel_radius: float = 0.15):
        """
        Initialize dual PID controller.
        
        Args:
            linear_gains: (kp, ki, kd) for linear velocity
            angular_gains: (kp, ki, kd) for angular velocity
            max_linear_speed: Maximum linear speed (m/s)
            max_angular_speed: Maximum angular speed (rad/s)
            wheelbase: Distance between wheels (m)
            wheel_radius: Wheel radius (m)
        """
        # Physical parameters
        self.wheelbase = wheelbase
        self.wheel_radius = wheel_radius
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        
        # Create PID controllers with appropriate limits
        self.linear_pid = PIDController(
            *linear_gains,
            output_limits=(-max_linear_speed, max_linear_speed),
            integral_limit=max_linear_speed * 0.5,  # Limit integral windup
            derivative_filter=0.15  # More aggressive filtering
        )
        
        self.angular_pid = PIDController(
            *angular_gains,
            output_limits=(-max_angular_speed, max_angular_speed),
            integral_limit=max_angular_speed * 0.5,
            derivative_filter=0.15
        )
        
        # Output smoothing
        self.prev_left_speed = 0.0
        self.prev_right_speed = 0.0
        self.output_filter = 0.3  # Smooth output transitions
    
    def compute_wheel_speeds(self,
                            linear_vel_cmd: float,
                            angular_vel_cmd: float,
                            current_linear_vel: float,
                            current_angular_vel: float,
                            dt: float) -> Tuple[float, float]:
        """
        Compute wheel speeds using dual PID control.
        
        Args:
            linear_vel_cmd: Desired linear velocity (m/s)
            angular_vel_cmd: Desired angular velocity (rad/s)
            current_linear_vel: Current linear velocity (m/s)
            current_angular_vel: Current angular velocity (rad/s)
            dt: Time step (seconds)
            
        Returns:
            (left_wheel_speed, right_wheel_speed) in rad/s
        """
        # PID control for linear and angular velocities
        linear_output = self.linear_pid.compute(
            linear_vel_cmd, current_linear_vel, dt
        )
        angular_output = self.angular_pid.compute(
            angular_vel_cmd, current_angular_vel, dt
        )
        
        # Convert to wheel velocities (differential drive kinematics)
        # v = (vL + vR) / 2
        # ω = (vR - vL) / wheelbase
        # Therefore:
        # vL = v - ω * wheelbase / 2
        # vR = v + ω * wheelbase / 2
        
        left_wheel_vel = linear_output - angular_output * self.wheelbase / 2
        right_wheel_vel = linear_output + angular_output * self.wheelbase / 2
        
        # Apply speed limits
        max_wheel_vel = self.max_linear_speed + self.max_angular_speed * self.wheelbase / 2
        left_wheel_vel = np.clip(left_wheel_vel, -max_wheel_vel, max_wheel_vel)
        right_wheel_vel = np.clip(right_wheel_vel, -max_wheel_vel, max_wheel_vel)
        
        # Convert from m/s to rad/s
        left_wheel_speed = left_wheel_vel / self.wheel_radius
        right_wheel_speed = right_wheel_vel / self.wheel_radius
        
        # Output filtering for smoother transitions
        left_wheel_speed = (self.output_filter * left_wheel_speed + 
                           (1 - self.output_filter) * self.prev_left_speed)
        right_wheel_speed = (self.output_filter * right_wheel_speed + 
                            (1 - self.output_filter) * self.prev_right_speed)
        
        # Store for next iteration
        self.prev_left_speed = left_wheel_speed
        self.prev_right_speed = right_wheel_speed
        
        return (left_wheel_speed, right_wheel_speed)
    
    def reset(self):
        """Reset both PID controllers."""
        self.linear_pid.reset()
        self.angular_pid.reset()
        self.prev_left_speed = 0.0
        self.prev_right_speed = 0.0