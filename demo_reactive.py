"""
Simple Reactive Navigation Demo

Demonstrates vision-based reactive navigation WITHOUT path planning.
The wheelchair navigates toward a goal using only local visual feedback.
"""

import sys
import time
import numpy as np
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from simulation import WheelchairEnv, RGBDCamera
from perception import SceneUnderstanding
from control import PIDController

print("=" * 70)
print("REACTIVE NAVIGATION DEMO (No Planning)")
print("=" * 70)
print()

# Setup environment
print("[1/4] Creating environment...")
env = WheelchairEnv(gui=True)

# Configure camera view
import pybullet as p
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
p.resetDebugVisualizerCamera(
    cameraDistance=15.0,
    cameraYaw=45,
    cameraPitch=-40,
    cameraTargetPosition=[10, 5, 0]
)

# Simple scene - just a few obstacles
print("  Adding obstacles...")
env.add_obstacle([12, 5, 0.5], size=1.0)
env.add_obstacle([15, 8, 0.5], size=1.0)
env.add_obstacle([18, 3, 0.5], size=1.0)

# Starting position
start_pos = np.array([5.0, 5.0, 0.15])
env.reset(position=start_pos, heading=0.0)

# Goal
goal_position = np.array([20.0, 5.0])
env.add_goal_pipe(goal_position)

print(f"  Start: {start_pos[:2]}")
print(f"  Goal: {goal_position}")

print("\n[2/4] Initializing perception...")
camera = RGBDCamera(env.wheelchair_id)
# Configure scene understanding - detect obstacles close to wheelchair
perception_config = {
    'min_depth': 0.3,  # Detect very close obstacles (but not wheelchair itself at 0.0-0.2m)
    'max_depth': 10.0,
    'safety_distance': 1.2,  # Larger safety buffer
    'caution_distance': 2.5
}
scene_understanding = SceneUnderstanding(camera, config=perception_config)

print("\n[3/4] Initializing PID controller...")
linear_pid = PIDController(kp=1.5, ki=0.1, kd=0.1)
angular_pid = PIDController(kp=3.0, ki=0.2, kd=0.15)

print("\n[4/4] Starting reactive navigation...")
print("\nStrategy:")
print("  1. Calculate angle to goal")
print("  2. If path is clear: drive toward goal")
print("  3. If obstacle ahead: turn away from obstacle")
print("  4. Use PID for smooth control")
print()
print("=" * 70)
print("NAVIGATING - Watch PyBullet window!")
print("=" * 70)
print()

try:
    step = 0
    dt = 0.05
    last_print = time.time()
    
    # Track progress to detect getting stuck or going wrong direction
    last_distance = None
    stuck_counter = 0
    last_position = None
    
    while True:
        step += 1
        
        # Get wheelchair state
        state = env.get_state()
        position = state['position'][:2]
        heading = state['heading']
        linear_velocity = state['linear_velocity']
        angular_velocity = state['angular_velocity']
        
        # Perception
        rgb, depth = camera.capture()
        scene_analysis = scene_understanding.analyze_scene(rgb, depth)
        
        # Calculate direction to goal
        to_goal = goal_position - position
        distance_to_goal = np.linalg.norm(to_goal)
        angle_to_goal = np.arctan2(to_goal[1], to_goal[0])
        
        # Heading error (shortest angle)
        heading_error = angle_to_goal - heading
        heading_error = np.arctan2(np.sin(heading_error), np.cos(heading_error))
        
        # STUCK DETECTION: Check if we're moving away from goal or stuck in place
        if last_distance is not None:
            distance_change = distance_to_goal - last_distance
            
            # Moving AWAY from goal for too long?
            if distance_change > 0.05:  # Getting farther
                stuck_counter += 1
            else:
                stuck_counter = max(0, stuck_counter - 1)  # Decay counter
            
            # If stuck/moving away for 30 steps, do emergency recovery
            if stuck_counter > 30:
                print(f"\n[STUCK/WRONG DIRECTION] Distance increased from {last_distance:.2f}m to {distance_to_goal:.2f}m")
                print(f"  Emergency recovery: Backing up and turning 180 degrees!")
                
                # Back up significantly
                for _ in range(20):
                    env.step(np.array([-8.0, -8.0]))
                    time.sleep(0.01)
                
                # Turn 180 degrees
                for _ in range(25):
                    env.step(np.array([-5.0, 5.0]))  # Spin in place
                    time.sleep(0.01)
                
                stuck_counter = 0  # Reset
                continue
        
        last_distance = distance_to_goal
        last_position = position.copy()
        
        # Safety assessment
        safety = scene_analysis['safety']['level']
        min_distance = scene_analysis['safety']['min_distance']
        free_space = scene_analysis['free_space']
        best_angle = np.deg2rad(free_space['best_angle'])
        
        # IGNORE false positives (wheelchair body detected at 0m)
        if min_distance < 0.3:
            min_distance = 10.0  # Treat as safe
            safety = "SAFE"
        
        # Check if we're badly misaligned (> 90 degrees off)
        badly_misaligned = abs(heading_error) > np.pi/2  # > 90 degrees
        
        # IMPROVED REACTIVE STRATEGY
        if badly_misaligned:
            # PRIORITY: Turn in place or slowly when pointed wrong way
            linear_speed = 3.0  # Very slow forward
            angular_speed = angular_pid.update(heading_error, dt) * 5.0  # Strong turning
            mode = "REALIGNING"
            
        elif min_distance < 1.5 and abs(heading_error) > 0.5:
            # Obstacle close AND not aligned - turn toward goal while moving slowly
            linear_speed = 8.0  # SLOW near obstacles
            angular_speed = angular_pid.update(heading_error, dt) * 3.0
            mode = "OBSTACLE_TURN"
            
        elif min_distance < 1.5:
            # Very close obstacle - move slowly and turn away
            linear_speed = 6.0  # VERY SLOW
            # Turn toward free space
            turn_direction = np.sign(best_angle) if abs(best_angle) > 0.1 else np.sign(heading_error)
            angular_speed = turn_direction * 25.0
            mode = "EVADING"
            
        elif safety == "CAUTION":
            # Moderate speed - obstacle nearby but not immediate
            if abs(heading_error) > 0.5:  # > 30 degrees
                # First align with goal
                linear_speed = 24.0  # 6.0 * 4
                angular_speed = angular_pid.update(heading_error, dt)
                mode = "ALIGNING"
            else:
                # Move forward at good pace
                linear_speed = 32.0  # 8.0 * 4
                angular_speed = angular_pid.update(heading_error * 0.5, dt)
                mode = "CAUTIOUS"
                
        elif safety == "LIMITED":
            # Navigate at good speed
            if abs(heading_error) > 0.3:
                linear_speed = 32.0  # 8.0 * 4
                angular_speed = angular_pid.update(heading_error, dt)
                mode = "TURNING"
            else:
                linear_speed = 40.0  # 10.0 * 4
                angular_speed = angular_pid.update(heading_error * 0.3, dt)
                mode = "NAVIGATING"
                
        else:  # SAFE
            # Full speed ahead!
            if abs(heading_error) > 0.2:
                linear_speed = 40.0  # 10.0 * 4
                angular_speed = angular_pid.update(heading_error, dt)
                mode = "TURNING"
            else:
                linear_speed = 48.0  # 12.0 * 4
                angular_speed = angular_pid.update(heading_error * 0.2, dt)
                mode = "FULL_SPEED"
        
        # Clip speeds (16x multiplier - EXTREME SPEED!)
        linear_speed = np.clip(linear_speed, 0.0, 60.0)  # 15.0 * 4
        angular_speed = np.clip(angular_speed, -64.0, 64.0)  # 16.0 * 4
        
        # Convert to wheel speeds (differential drive)
        wheel_base = 0.5
        left_speed = linear_speed - (angular_speed * wheel_base / 2)
        right_speed = linear_speed + (angular_speed * wheel_base / 2)
        
        action = np.array([left_speed, right_speed])
        
        # Check collision BEFORE moving forward
        collision_detected = env.check_collision()
        
        if collision_detected:
            # EMERGENCY: Back up and turn significantly!
            print(f"\n[COLLISION] Step {step} - BACKING UP & TURNING!")
            
            # Back up for 10 steps
            for _ in range(10):
                env.step(np.array([-5.0, -5.0]))  # Back up fast
                time.sleep(0.01)
            
            # Turn sharply (pick direction based on free space)
            turn_dir = 1.0 if best_angle > 0 else -1.0
            for _ in range(15):
                env.step(np.array([-2.0 * turn_dir, 2.0 * turn_dir]))  # Turn while backing
                time.sleep(0.01)
            
            # Continue to next iteration without forward motion
            continue
        
        # Execute normal motion only if NOT in collision
        env.step(action)
        
        # Status every 2 seconds
        if time.time() - last_print > 2.0:
            print(f"\nStep {step:4d} | Time: {step*dt:6.1f}s")
            print(f"  Position: ({position[0]:5.2f}, {position[1]:5.2f})")
            print(f"  Distance to goal: {distance_to_goal:5.2f}m")
            print(f"  Heading error: {np.rad2deg(heading_error):6.1f} deg")
            print(f"  Safety: {safety:8s} | Min dist: {min_distance:4.2f}m")
            print(f"  Mode: {mode:15s}")
            print(f"  Speed: L={linear_speed:.2f} A={angular_speed:.2f}")
            print(f"  Free space: {free_space['percentage']:.1f}%")
            last_print = time.time()
        
        # Check if goal reached
        if distance_to_goal < 1.0:
            print("\n" + "=" * 70)
            print("[SUCCESS] GOAL REACHED!")
            print("=" * 70)
            print(f"Final position: {position}")
            print(f"Distance to goal: {distance_to_goal:.2f}m")
            print(f"Steps: {step}")
            print(f"Time: {step*dt:.1f}s")
            break
        
        # Timeout
        if step > 5000:
            print("\n[TIMEOUT] Demo ended")
            break
        
        time.sleep(dt)

except KeyboardInterrupt:
    print("\n\n[STOPPED] Demo interrupted by user")

finally:
    print("\nClosing...")
    env.close()
    print("Done!")
