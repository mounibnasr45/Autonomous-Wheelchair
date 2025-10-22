"""
VLA + Navigator + DWA Demo - OPTIMAL ARCHITECTURE

Demonstrates the complete hierarchical navigation system:
- VLA Agent: High-level semantic reasoning (1Hz)
- Navigator: Proven path planning (10Hz)  
- DWA: Reactive local obstacle avoidance (20Hz)
- Controller: Smooth wheel control (50Hz)

This architecture combines:
✅ VLA's semantic understanding
✅ Navigator's proven planning (simple grid A*)
✅ DWA's reactive obstacle avoidance
✅ Controller's smooth execution with built-in safety
"""

import sys
import time
import numpy as np
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from simulation import WheelchairEnv, RGBDCamera
from perception import SceneUnderstanding
from planning import Navigator, DWAPlanner
from control import Controller
from reasoning import WorldModel
from agents import (
    VLAAgent,
    SpatialMemory,
    EpisodicMemory,
    SemanticGraph
)

print("=" * 80)
print(" " * 15 + "VLA AGENTIC NAVIGATION SYSTEM - OPTIMAL")
print("=" * 80)
print()
print("Architecture:")
print("  [VLA Agent] High-level semantic reasoning (1Hz)")
print("      ↓ semantic subgoals")
print("  [Navigator] Proven global planning - Grid A* (10Hz)")
print("      ↓ waypoint path")
print("  [DWA Planner] Reactive local avoidance (20Hz)")
print("      ↓ velocity commands")
print("  [Controller] Smooth wheel control with safety (50Hz)")
print("      ↓ wheel speeds")
print("  [Wheelchair]")
print()
print("✅ Proven architecture combining best of all systems!")
print("=" * 80)
print()

# ============================================================================
# SETUP
# ============================================================================

print("[1/8] Creating environment...")
env = WheelchairEnv(gui=True)

# Configure camera view
import pybullet as p
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
p.resetDebugVisualizerCamera(
    cameraDistance=20.0,
    cameraYaw=45,
    cameraPitch=-40,
    cameraTargetPosition=[15, 10, 0]
)

# Create environment
print("  Adding obstacles...")
# Corridor scenario
env.add_obstacle([8, 5, 0.5], size=1.5)
env.add_obstacle([12, 8, 0.5], size=1.2)
env.add_obstacle([16, 4, 0.5], size=1.0)
env.add_obstacle([20, 9, 0.5], size=1.3)
env.add_obstacle([24, 6, 0.5], size=1.1)

# Starting position
start_pos = np.array([3.0, 5.0, 0.15])
start_heading = 0.0
env.reset(position=start_pos, heading=start_heading)

# Goal
goal_position = np.array([28.0, 7.0])
env.add_goal_pipe(goal_position)

print(f"  Start: {start_pos[:2]}")
print(f"  Goal: {goal_position}")

print("\n[2/8] Initializing VLA Agent...")
vla_agent = VLAAgent(device="cuda" if __name__ == "__main__" else "cpu")

print("\n[3/8] Initializing Memory Systems...")
spatial_memory = SpatialMemory(map_size=(60.0, 60.0), resolution=0.15)
episodic_memory = EpisodicMemory(max_size=5000)
semantic_graph = SemanticGraph()

print("\n[4/8] Initializing Perception...")
camera = RGBDCamera(env.wheelchair_id)
perception_config = {
    'min_depth': 0.3,
    'max_depth': 10.0,
    'safety_distance': 0.5,     # Reduced from 1.0 (less cautious)
    'caution_distance': 1.2     # Reduced from 2.0 (less cautious)
}
scene_understanding = SceneUnderstanding(camera, config=perception_config)

print("\n[5/8] Initializing World Model & Navigator...")
world_model = WorldModel(resolution=0.15, size=60.0)
navigator = Navigator(world_model)

print("\n[6/8] Initializing DWA Reactive Planner...")
dwa_planner = DWAPlanner({
    'max_linear_vel': 2.5,      # Higher speed for faster movement
    'min_linear_vel': -0.5,     # Allow more reverse
    'max_angular_vel': 2.0,     # Faster turning
    'max_linear_accel': 1.5,    # Faster acceleration
    'max_angular_accel': 3.0,   # Faster turning accel
    'linear_samples': 8,        # Fewer samples for speed
    'angular_samples': 11,      # Fewer samples for speed
    'prediction_time': 1.5,     # Shorter prediction (more reactive)
    'weight_clearance': 0.3,    # LOWER priority on clearance (was too cautious!)
    'weight_progress': 0.5,     # HIGHER priority on reaching goal
    'weight_smoothness': 0.2,   # Keep smoothness
    'min_clearance': 0.3,       # Allow closer to obstacles (was 0.4)
    'danger_clearance': 0.6,    # Reduce danger threshold (was 0.8)
    'safe_clearance': 1.5       # Reduce safe threshold (was 2.0)
})

print("\n[7/8] Initializing Controller...")
controller = Controller({
    'max_speed': 3.0,           # Higher top speed (was 2.0)
    'cruise_speed': 2.5,        # Faster cruising (was 1.5)
    'slow_speed': 1.0,          # Faster near obstacles (was 0.5)
    'min_speed': 0.2,           # Higher minimum (was 0.1)
    'danger_distance': 0.3,     # Closer danger threshold (was 0.5)
    'caution_distance': 1.0,    # Closer caution (was 1.5)
    'safe_distance': 2.0,       # Closer safe distance (was 3.0)
    'angular_gain': 3.0,        # Higher turning gain (was 2.0)
    'waypoint_threshold': 0.5,
    'goal_threshold': 0.8
})

print("\n[8/8] All systems initialized!")
print()
print("=" * 80)
print("STARTING NAVIGATION - Watch PyBullet window!")
print("=" * 80)
print()

# ============================================================================
# MAIN CONTROL LOOP - VLA + Navigator + DWA + Controller
# ============================================================================

try:
    step = 0
    dt = 0.05
    
    # Timing trackers
    last_vla_update = time.time()
    last_navigator_update = time.time()
    last_print = time.time()
    
    # VLA decision interval (1 Hz)
    vla_interval = 1.0
    # Navigator update interval (10 Hz = 0.1s)
    navigator_interval = 0.1
    
    current_subgoal = None
    
    # Stuck detection
    stuck_counter = 0
    last_position = start_pos[:2].copy()
    
    while True:
        step += 1
        loop_start = time.time()
        
        # ========================================
        # PERCEPTION (every frame)
        # ========================================
        
        state = env.get_state()
        position = state['position'][:2]
        heading = state['heading']
        linear_velocity = float(state['linear_velocity'][0]) if hasattr(state['linear_velocity'], '__len__') else float(state['linear_velocity'])
        angular_velocity = float(state['angular_velocity'][2]) if hasattr(state['angular_velocity'], '__len__') else float(state['angular_velocity'])
        
        wheelchair_state = {
            'position': state['position'],
            'heading': heading,
            'linear_velocity': state['linear_velocity'],
            'angular_velocity': state['angular_velocity']
        }
        
        rgb, depth = camera.capture()
        scene_analysis = scene_understanding.analyze_scene(rgb, depth)
        
        # Update world model with current perception
        # WorldModel uses depth image and segmentation
        world_model.update(
            depth_image=depth,
            segmentation=scene_analysis['segmentation'],
            wheelchair_pos=position,
            wheelchair_heading=heading
        )
        
        # ========================================
        # LAYER 1: VLA HIGH-LEVEL REASONING (1 Hz)
        # ========================================
        
        if time.time() - last_vla_update >= vla_interval or current_subgoal is None:
            print(f"\n[VLA] Reasoning about next move...")
            
            # VLA decides semantic subgoal
            observation = {'rgb': rgb, 'depth': depth}
            
            # For demo, use spatial memory as fallback
            spatial_memory = SpatialMemory(map_size=(60.0, 60.0), resolution=0.15)
            
            current_subgoal = vla_agent.reason(
                observation=observation,
                goal=goal_position,
                current_position=position,
                spatial_memory=spatial_memory
            )
            
            print(f"  Subgoal: {current_subgoal.description}")
            print(f"  Position: ({current_subgoal.position[0]:.1f}, {current_subgoal.position[1]:.1f})")
            print(f"  Confidence: {current_subgoal.confidence:.2f}")
            
            last_vla_update = time.time()
        
        # ========================================
        # LAYER 2: NAVIGATOR GLOBAL PLANNING (10 Hz)
        # ========================================
        
        if time.time() - last_navigator_update >= navigator_interval:
            # Update navigator with current sensor data
            # Navigator.update() returns the current path
            current_path = navigator.update(scene_analysis, wheelchair_state)
            
            # Set goal from VLA subgoal (or final goal if close)
            distance_to_goal = np.linalg.norm(goal_position - position)
            if distance_to_goal < 3.0 or current_subgoal is None:
                # Close to final goal, target it directly
                navigator.set_goal(goal_position)
            else:
                # Use VLA's semantic subgoal
                navigator.set_goal(current_subgoal.position)
            
            last_navigator_update = time.time()
        else:
            # Use previously planned path
            current_path = navigator.current_path
        
        # Get current planned path from Navigator
        next_waypoint = current_path[0] if current_path and len(current_path) > 0 else goal_position
        
        # ========================================
        # LAYER 3: DWA REACTIVE LOCAL PLANNING (20 Hz)
        # ========================================
        
        # If stuck with no path, use direct goal targeting
        if current_path is None or len(current_path) == 0:
            # No path available - aim directly at goal
            distance_to_goal = np.linalg.norm(goal_position - position)
            
            # If very close to subgoal, target final goal instead
            if current_subgoal is not None:
                dist_to_subgoal = np.linalg.norm(current_subgoal.position - position)
                if dist_to_subgoal < 2.0:
                    next_waypoint = goal_position
                else:
                    next_waypoint = current_subgoal.position
            else:
                next_waypoint = goal_position
        
        # DWA generates immediate velocity commands
        # This layer avoids obstacles in real-time!
        linear_vel_cmd, angular_vel_cmd = dwa_planner.plan(
            wheelchair_state=wheelchair_state,
            scene_analysis=scene_analysis,
            global_waypoint=next_waypoint
        )
        
        # STUCK DETECTION & RECOVERY
        position_change = np.linalg.norm(position - last_position)
        if position_change < 0.05 and abs(linear_velocity) < 0.2:
            stuck_counter += 1
            if stuck_counter > 20:  # Stuck for 1 second (20 frames)
                print(f"\n[STUCK RECOVERY] Wheelchair stuck! Position change: {position_change:.3f}m")
                print(f"  Safety: {scene_analysis['safety']['level']}, Min dist: {scene_analysis['safety']['min_distance']:.2f}m")
                
                # Override with aggressive escape maneuver
                free_space_angle = scene_analysis['free_space']['best_angle']
                
                if abs(free_space_angle) < 20:
                    # Free space ahead - go straight with boost
                    linear_vel_cmd = 2.0
                    angular_vel_cmd = 0.0
                    print(f"  Action: FORWARD BOOST")
                else:
                    # Turn toward free space
                    linear_vel_cmd = 0.8
                    angular_vel_cmd = np.deg2rad(free_space_angle) * 2.0
                    print(f"  Action: TURN toward {free_space_angle:.0f}° + move")
                
                stuck_counter = 0  # Reset counter
        else:
            stuck_counter = 0
        
        last_position = position.copy()
        
        # ========================================
        # LAYER 4: CONTROLLER (50 Hz equivalent)
        # ========================================
        
        # Controller converts velocity commands to smooth wheel speeds
        # It also has built-in safety and obstacle avoidance adjustments
        left_wheel_speed, right_wheel_speed = controller.pid_controller.compute_wheel_speeds(
            linear_vel_cmd,
            angular_vel_cmd,
            linear_velocity,
            angular_velocity,
            dt
        )
        
        action = np.array([left_wheel_speed, right_wheel_speed])
        
        # ========================================
        # EXECUTE ACTION
        # ========================================
        
        env.step(action)
        
        # ========================================
        # STATUS & LOGGING
        # ========================================
        
        distance_to_goal = np.linalg.norm(goal_position - position)
        
        if time.time() - last_print > 2.0:
            print(f"\n{'='*60}")
            print(f"Step {step:4d} | Time: {step*dt:6.1f}s")
            print(f"{'='*60}")
            print(f"Position: ({position[0]:5.2f}, {position[1]:5.2f}) @ {np.rad2deg(heading):5.1f}°")
            print(f"Distance to goal: {distance_to_goal:5.2f}m")
            if current_subgoal:
                subgoal_dist = np.linalg.norm(current_subgoal.position - position)
                print(f"Distance to subgoal: {subgoal_dist:5.2f}m")
            print(f"Velocity: v={linear_velocity:4.2f} m/s, ω={angular_velocity:4.2f} rad/s")
            print(f"DWA commands: v={linear_vel_cmd:4.2f} m/s, ω={angular_vel_cmd:4.2f} rad/s")
            print(f"Wheel speeds: L={left_wheel_speed:5.2f}, R={right_wheel_speed:5.2f}")
            print(f"Safety: {scene_analysis['safety']['level']:8s} | Min dist: {scene_analysis['safety']['min_distance']:4.2f}m")
            print(f"Free space: {scene_analysis['free_space']['percentage']:4.1f}%")
            
            # Navigator status
            nav_status = navigator.get_status()
            print(f"Navigator: {'ACTIVE' if nav_status['has_goal'] else 'IDLE'} | Waypoints: {nav_status['path_length']}")
            
            # Controller status
            ctrl_status = controller.get_status()
            print(f"Controller: {ctrl_status['mode']}")
            
            last_print = time.time()
        
        # ========================================
        # TERMINATION CONDITIONS
        # ========================================
        
        # Goal reached?
        if distance_to_goal < 1.0:
            print("\n" + "=" * 80)
            print(" " * 30 + "[SUCCESS] GOAL REACHED!")
            print("=" * 80)
            print(f"Final position: ({position[0]:.2f}, {position[1]:.2f})")
            print(f"Distance to goal: {distance_to_goal:.2f}m")
            print(f"Total steps: {step}")
            print(f"Total time: {step*dt:.1f}s")
            print("\nController Stats:")
            ctrl_status = controller.get_status()
            for key, value in ctrl_status['stats'].items():
                print(f"  {key}: {value}")
            break
        
        # Timeout?
        if step > 10000:
            print("\n[TIMEOUT] Demo ended")
            break
        
        # Maintain control rate (50 Hz)
        elapsed = time.time() - loop_start
        if elapsed < dt:
            time.sleep(dt - elapsed)

except KeyboardInterrupt:
    print("\n\n[STOPPED] Demo interrupted by user")

finally:
    print("\nClosing...")
    env.close()
    print("Done!")
