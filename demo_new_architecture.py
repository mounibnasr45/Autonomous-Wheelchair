# """
# New Architecture Demo - Properly Structured Navigation

# Demonstrates the rectified architecture:
# 1. StateManager - Centralized state tracking
# 2. GoalResolver - Semantic to coordinate conversion
# 3. SafetyMonitor - Explicit safety checking
# 4. BehaviorController - High-level decisions
# 5. MotionController - Pure path following
# 6. Navigator - Planning only

# Clear separation of concerns with proper data flow:
# Perception → Planning → Behavior → Motion → Execution
# """

# import sys
# import os
# import time
# import numpy as np
# from pathlib import Path

# sys.path.insert(0, str(Path(__file__).parent))

# print("=" * 70)
# print("AUTONOMOUS WHEELCHAIR - RECTIFIED ARCHITECTURE DEMO")
# print("=" * 70)
# print()

# # Import all components
# try:
#     from simulation import WheelchairEnv, RGBDCamera, SceneGenerator
#     from perception import SemanticSegmenter, SceneUnderstanding
#     from reasoning import WorldModel, StateManager, NavigationMode
#     from planning import Navigator, GoalResolver
#     from control import SafetyMonitor, BehaviorController, Behavior, MotionController
    
#     print("[OK] All modules imported successfully")
# except ImportError as e:
#     print(f"[ERROR] Import error: {e}")
#     import traceback
#     traceback.print_exc()
#     print("\nPlease ensure all dependencies are installed.")
#     sys.exit(1)

# # Reduce TensorFlow logging and disable oneDNN optimizations for reproducibility
# # See: set TF_ENABLE_ONEDNN_OPTS=0 to disable oneDNN
# os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
# os.environ.setdefault('TF_ENABLE_ONEDNN_OPTS', '0')


# class Timer:
#     """Simple timer for frequency control."""
#     def __init__(self, frequency: float):
#         self.interval = 1.0 / frequency
#         self.last_time = 0.0
    
#     def ready(self) -> bool:
#         current = time.time()
#         if current - self.last_time >= self.interval:
#             self.last_time = current
#             return True
#         return False


# def demo_new_architecture():
#     """
#     Complete demonstration with new architecture.
    
#     Architecture highlights:
#     - StateManager tracks all state
#     - GoalResolver converts semantic goals
#     - SafetyMonitor explicit safety checks
#     - BehaviorController makes decisions
#     - MotionController executes motion
#     - Navigator only plans paths
#     """
#     print("\n" + "="*70)
#     print("DEMO: New Architecture with Proper Separation")
#     print("="*70)
    
#     # ========== SETUP ==========
#     print("\n[1/7] Setting up environment...")
#     env = WheelchairEnv(gui=True)
    
#     # Configure PyBullet
#     import pybullet as p
#     p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
#     p.resetDebugVisualizerCamera(
#         cameraDistance=20.0,
#         cameraYaw=45,
#         cameraPitch=-35,
#         cameraTargetPosition=[10, 10, 0]
#     )
    
#     # Create simple scene
#     print("  Creating open space with obstacles...")
#     env.add_obstacle([8, 8, 0.5], size=1.0)
#     env.add_obstacle([12, 12, 0.5], size=1.0)
#     env.add_obstacle([15, 8, 0.5], size=1.0)
    
#     # Set start position
#     start_position = np.array([3.0, 3.0, 0.15])
#     env.reset(position=start_position, heading=0.0)
#     print(f"  Start: {start_position[:2]}")
    
#     # Set goal
#     goal_position = np.array([15.0, 3.0])
#     env.add_goal_pipe(goal_position)
#     print(f"  Goal: {goal_position}")
    
#     print("\n[2/7] Initializing perception...")
#     camera = RGBDCamera(env.wheelchair_id)
#     scene_understanding = SceneUnderstanding(camera)
#     print("  [OK] Perception ready")
    
#     print("\n[3/7] Initializing reasoning (state + world model)...")
#     state_manager = StateManager()
#     world_model = WorldModel(resolution=0.15, size=60.0)
    
#     # Add obstacles to world model manually for demo
#     obstacle_positions = [[8, 8], [12, 12], [15, 8]]
#     for obs_pos in obstacle_positions:
#         grid_pos = world_model.occupancy_grid.world_to_grid(np.array(obs_pos))
#         # Set a 1m radius around obstacle as occupied
#         radius = int(1.0 / world_model.occupancy_grid.resolution)
#         for di in range(-radius, radius+1):
#             for dj in range(-radius, radius+1):
#                 if di*di + dj*dj <= radius*radius:
#                     obs_grid = grid_pos + np.array([di, dj])
#                     world_model.occupancy_grid.set_occupied(obs_grid, confidence=1.0)
#     print("  Obstacles added to world model")
    
#     print("  [OK] State manager and world model ready")
    
#     print("\n[4/7] Initializing planning...")
#     navigator = Navigator(world_model)
#     goal_resolver = GoalResolver()
#     print("  [OK] Navigator and goal resolver ready")
    
#     print("\n[5/7] Initializing control...")
#     safety_monitor = SafetyMonitor()
#     behavior_controller = BehaviorController()
#     motion_controller = MotionController()
#     print("  [OK] Safety, behavior, and motion controllers ready")
    
#     print("\n[6/7] Setting goal...")
#     state_manager.set_goal(goal_position)
#     navigator.set_goal(goal_position)
#     print("  [OK] Goal set in state manager and navigator")
    
#     print("\n[7/7] Starting navigation...")
#     print("\n" + "="*70)
#     print("NAVIGATION IN PROGRESS")
#     print("="*70)
#     print("Architecture: Perception → Planning → Behavior → Motion → Execution")
#     print("Press Ctrl+C to stop\n")
    
#     # ========== MAIN LOOP ==========
#     try:
#         step = 0
#         dt = 0.05  # 20 Hz
        
#         # Different update frequencies
#         perception_timer = Timer(5)    # 5 Hz - perception
#         planning_timer = Timer(2)      # 2 Hz - planning
        
#         last_status_time = time.time()
        
#         # Initial perception
#         rgb, depth = camera.capture()
#         scene_analysis = scene_understanding.analyze_scene(rgb, depth)
        
#         while True:
#             step += 1
#             current_time = time.time()
            
#             # ===== 1. UPDATE STATE =====
#             wheelchair_state = env.get_state()
#             position = wheelchair_state['position']
#             heading = wheelchair_state['heading']
#             linear_vel = wheelchair_state['linear_velocity']
#             angular_vel = wheelchair_state['angular_velocity']
            
#             state_manager.update_pose(position, heading)
#             state_manager.update_velocity(linear_vel, angular_vel[2])
            
#             # Check stuck
#             state_manager.check_stuck(dt)
            
#             # ===== 2. PERCEPTION (5 Hz) =====
#             if perception_timer.ready():
#                 rgb, depth = camera.capture()
#                 scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
#             # ===== 3. SAFETY CHECK (always) =====
#             safety_status = safety_monitor.check(scene_analysis)
#             safety_monitor.update_emergency_stop(dt)
            
#             # ===== 4. PLANNING (2 Hz) =====
#             path = None
#             if planning_timer.ready():
#                 # Resolve semantic goal if needed
#                 if isinstance(state_manager.goal, str):
#                     resolved_goal = goal_resolver.resolve(
#                         state_manager.goal,
#                         scene_analysis,
#                         np.array([position[0], position[1], heading])
#                     )
#                     if resolved_goal is not None:
#                         navigator.set_goal(resolved_goal)
#                         state_manager.goal = resolved_goal  # Update to coordinates
                
#                 # Plan path
#                 path = navigator.update(scene_analysis, wheelchair_state)
#             else:
#                 # Use existing path
#                 path = navigator.current_path
            
#             # ===== 5. BEHAVIOR DECISION =====
#             behavior = behavior_controller.decide(
#                 state_manager,
#                 path,
#                 safety_status
#             )
            
#             # ===== 6. MOTION CONTROL =====
#             if behavior == Behavior.EMERGENCY or behavior == Behavior.STOP:
#                 action = motion_controller.stop()
            
#             elif behavior == Behavior.GOAL_REACHED:
#                 action = motion_controller.stop()
#                 print("\n" + "="*70)
#                 print("[SUCCESS] GOAL REACHED!")
#                 print("="*70)
#                 print(f"Final position: {position[:2]}")
#                 print(f"Steps: {step}, Time: {step*dt:.1f}s")
#                 print(f"State Manager: {state_manager.stats}")
#                 print(f"Navigator: {navigator.stats}")
#                 print(f"Safety: {safety_monitor.stats}")
#                 break
            
#             elif behavior == Behavior.RECOVERY:
#                 action = motion_controller.recovery_behavior(wheelchair_state, dt)
            
#             elif behavior == Behavior.FOLLOW_PATH:
#                 if path is not None:
#                     action = motion_controller.follow_path(
#                         path,
#                         wheelchair_state,
#                         safety_status['max_speed'],
#                         dt
#                     )
#                 else:
#                     action = motion_controller.stop()
            
#             else:
#                 action = motion_controller.stop()
            
#             # ===== 7. EXECUTION =====
#             env.step(action)
            
#             # ===== 8. COLLISION CHECK - DISABLED to allow accidents =====
#             # if env.check_collision():
#             #     print("\n[WARNING] COLLISION DETECTED!")
#             #     safety_monitor.force_emergency_stop("collision")
            
#             # ===== 9. GOAL CHECK =====
#             if state_manager.is_goal_reached():
#                 # Will be handled by behavior controller
#                 pass
            
#             # ===== STATUS DISPLAY =====
#             if current_time - last_status_time > 2.0:
#                 distance = state_manager.get_distance_to_goal()
#                 print(f"\n{'='*70}")
#                 print(f"Step {step} | Time: {step*dt:.1f}s")
#                 print(f"{'='*70}")
#                 # Compute scalar linear speed for display
#                 linear_speed = float(np.linalg.norm(linear_vel[:2])) if linear_vel is not None else 0.0
#                 print(f"Position: ({position[0]:.2f}, {position[1]:.2f}, {heading:.2f}) | Speed: {linear_speed:.2f} m/s")
#                 print(f"Mode: {state_manager.mode.value}")
#                 print(f"Distance to goal: {distance:.2f}m" if distance else "No goal")
#                 print(f"Behavior: {behavior.value}")
#                 print(f"Safety: {safety_status['safety_level']} (speed: {safety_status['max_speed']:.2f})")
                
#                 if path:
#                     print(f"Path: {len(path)} waypoints")
#                 else:
#                     print("Path: None")
                
#                 print(f"Objects: {len(scene_analysis.get('objects', []))}")
                
#                 last_status_time = current_time
            
#             # ===== TIMEOUT =====
#             if step > 10000:
#                 print("\n⏱️  Timeout - Demo ended")
#                 break
            
#             time.sleep(dt)
    
#     except KeyboardInterrupt:
#         print("\n\n" + "="*70)
#         print("Demo stopped by user")
#         print("="*70)
    
#     finally:
#         # Final statistics
#         print("\n" + "="*70)
#         print("FINAL STATISTICS")
#         print("="*70)
#         print(f"\nState Manager:")
#         for key, value in state_manager.stats.items():
#             print(f"  {key}: {value}")
        
#         print(f"\nNavigator:")
#         for key, value in navigator.stats.items():
#             print(f"  {key}: {value}")
        
#         print(f"\nSafety Monitor:")
#         for key, value in safety_monitor.stats.items():
#             print(f"  {key}: {value}")
        
#         print(f"\nBehavior Controller:")
#         for key, value in behavior_controller.stats.items():
#             print(f"  {key}: {value}")
        
#         env.close()
#         print("\nCleanup complete.")


# def demo_semantic_goal():
#     """
#     Demo with semantic goal ("door", "chair").
#     Shows GoalResolver in action.
#     """
#     print("\n" + "="*70)
#     print("DEMO: Semantic Goal Resolution")
#     print("="*70)
#     print("Goal: 'Navigate to the door'")
#     print()
    
#     # Similar setup but with semantic goal
#     # (Implementation similar to above, but with semantic goal string)
#     print("[This demo would show semantic goal resolution]")
#     print("Set goal: 'door' → GoalResolver finds door in scene")
#     print("         → Converts to world coordinates")
#     print("         → Navigator plans path")


# def main():
#     """Main entry point."""
#     import argparse
    
#     parser = argparse.ArgumentParser(
#         description="Autonomous Wheelchair - New Architecture Demo"
#     )
    
#     parser.add_argument(
#         '--demo',
#         choices=['new', 'semantic'],
#         default='new',
#         help='Demo to run (default: new)'
#     )
    
#     args = parser.parse_args()
    
#     print("\nAvailable Demos:")
#     print("  new      - New architecture with proper separation")
#     print("  semantic - Semantic goal resolution demo")
#     print()
    
#     if args.demo == 'new':
#         demo_new_architecture()
#     elif args.demo == 'semantic':
#         demo_semantic_goal()


# if __name__ == "__main__":
#     main()
"""
Autonomous Wheelchair Navigation System
with Real-Time Component Output Visualization

This shows ACTUAL component outputs in real-time:
1. RGB & Depth images from camera
2. Semantic segmentation map
3. Scene understanding results
4. World model occupancy grid
5. Planned path visualization
6. Safety zones
7. Control signals
8. System state metrics
"""

import sys
import os
import time
import numpy as np
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Wedge
import matplotlib.gridspec as gridspec

sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("AUTONOMOUS WHEELCHAIR - COMPONENT OUTPUT VISUALIZATION")
print("=" * 70)
print()

# Import all components
try:
    from simulation import WheelchairEnv, RGBDCamera, SceneGenerator
    from perception import SemanticSegmenter, SceneUnderstanding
    from reasoning import WorldModel, StateManager, NavigationMode
    from planning import Navigator, GoalResolver
    from control import SafetyMonitor, BehaviorController, Behavior, MotionController
    
    print("[OK] All modules imported successfully")
except ImportError as e:
    print(f"[ERROR] Import error: {e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
os.environ.setdefault('TF_ENABLE_ONEDNN_OPTS', '0')


class ComponentDashboard:
    """
    Real-time visualization dashboard showing actual component outputs.
    """
    
    def __init__(self):
        # Create figure with grid layout
        self.fig = plt.figure(figsize=(18, 12))
        self.fig.canvas.manager.set_window_title('Component Outputs Dashboard')
        
        # Create grid: 4 rows x 4 columns
        gs = gridspec.GridSpec(4, 4, figure=self.fig, hspace=0.4, wspace=0.3)
        
        # Row 1: Perception Layer
        self.ax_rgb = self.fig.add_subplot(gs[0, 0])
        self.ax_depth = self.fig.add_subplot(gs[0, 1])
        self.ax_segmentation = self.fig.add_subplot(gs[0, 2])
        self.ax_scene = self.fig.add_subplot(gs[0, 3])
        
        # Row 2: World Modeling
        self.ax_world_model = self.fig.add_subplot(gs[1, 0:2])
        self.ax_state = self.fig.add_subplot(gs[1, 2:4])
        
        # Row 3: Planning
        self.ax_path = self.fig.add_subplot(gs[2, 0:2])
        self.ax_goal = self.fig.add_subplot(gs[2, 2:4])
        
        # Row 4: Control
        self.ax_safety = self.fig.add_subplot(gs[3, 0])
        self.ax_behavior = self.fig.add_subplot(gs[3, 1])
        self.ax_motion = self.fig.add_subplot(gs[3, 2])
        self.ax_metrics = self.fig.add_subplot(gs[3, 3])
        
        self._setup_axes()
        
    def _setup_axes(self):
        """Setup all subplot titles and labels."""
        # Perception
        self.ax_rgb.set_title('RGB Camera', fontsize=10, fontweight='bold')
        self.ax_rgb.axis('off')
        
        self.ax_depth.set_title('Depth Map', fontsize=10, fontweight='bold')
        self.ax_depth.axis('off')
        
        self.ax_segmentation.set_title('Semantic Segmentation', fontsize=10, fontweight='bold')
        self.ax_segmentation.axis('off')
        
        self.ax_scene.set_title('Scene Understanding', fontsize=10, fontweight='bold')
        self.ax_scene.axis('off')
        
        # World Modeling
        self.ax_world_model.set_title('World Model (Occupancy Grid)', fontsize=10, fontweight='bold')
        self.ax_world_model.set_xlabel('X (m)')
        self.ax_world_model.set_ylabel('Y (m)')
        
        self.ax_state.set_title('State Manager', fontsize=10, fontweight='bold')
        self.ax_state.axis('off')
        
        # Planning
        self.ax_path.set_title('Navigator (Path Planning)', fontsize=10, fontweight='bold')
        self.ax_path.set_xlabel('X (m)')
        self.ax_path.set_ylabel('Y (m)')
        self.ax_path.grid(True, alpha=0.3)
        
        self.ax_goal.set_title('Goal Resolver', fontsize=10, fontweight='bold')
        self.ax_goal.axis('off')
        
        # Control
        self.ax_safety.set_title('Safety Monitor', fontsize=10, fontweight='bold')
        self.ax_safety.axis('off')
        
        self.ax_behavior.set_title('Behavior Controller', fontsize=10, fontweight='bold')
        self.ax_behavior.axis('off')
        
        self.ax_motion.set_title('Motion Controller', fontsize=10, fontweight='bold')
        self.ax_motion.axis('off')
        
        self.ax_metrics.set_title('System Metrics', fontsize=10, fontweight='bold')
        self.ax_metrics.axis('off')
    
    def update(self, rgb, depth, seg_map, scene_analysis, world_model, 
               state_manager, navigator, goal_resolver, safety_status,
               behavior, motion_output, wheelchair_state, step, dt):
        """Update all visualizations with current component outputs."""
        
        # Clear all axes
        for ax in [self.ax_rgb, self.ax_depth, self.ax_segmentation, self.ax_scene,
                   self.ax_state, self.ax_goal, self.ax_safety, self.ax_behavior,
                   self.ax_motion, self.ax_metrics]:
            ax.clear()
            ax.axis('off')
        
        self.ax_world_model.clear()
        self.ax_path.clear()
        
        self._setup_axes()
        
        # ===== 1. RGB CAMERA =====
        if rgb is not None:
            # Downsample for display
            rgb_small = rgb[::4, ::4]
            self.ax_rgb.imshow(rgb_small)
            self.ax_rgb.text(0.5, -0.1, f'Shape: {rgb.shape}', 
                           transform=self.ax_rgb.transAxes, 
                           ha='center', fontsize=8)
        
        # ===== 2. DEPTH MAP =====
        if depth is not None:
            depth_small = depth[::4, ::4]
            im = self.ax_depth.imshow(depth_small, cmap='viridis')
            self.ax_depth.text(0.5, -0.1, f'Range: {depth.min():.2f}-{depth.max():.2f}m',
                             transform=self.ax_depth.transAxes,
                             ha='center', fontsize=8)
        
        # ===== 3. SEMANTIC SEGMENTATION =====
        if seg_map is not None:
            seg_small = seg_map[::4, ::4]
            self.ax_segmentation.imshow(seg_small, cmap='tab20')
            unique_classes = len(np.unique(seg_small))
            self.ax_segmentation.text(0.5, -0.1, f'Classes: {unique_classes}',
                                     transform=self.ax_segmentation.transAxes,
                                     ha='center', fontsize=8)
        
        # ===== 4. SCENE UNDERSTANDING =====
        scene_text = "Scene Analysis:\n"
        if scene_analysis:
            objects = scene_analysis.get('objects', [])
            scene_text += f"Objects: {len(objects)}\n"
            
            # Show first 5 objects
            for i, obj in enumerate(objects[:5]):
                obj_type = obj.get('type', 'unknown')
                distance = obj.get('distance', 0)
                scene_text += f"  {obj_type}: {distance:.2f}m\n"
            
            if len(objects) > 5:
                scene_text += f"  ... +{len(objects)-5} more\n"
            
            safety = scene_analysis.get('safety', {})
            scene_text += f"\nMin Distance: {safety.get('min_distance', 0):.2f}m\n"
            scene_text += f"Navigable: {safety.get('navigable_area', 0):.1f}%"
        
        self.ax_scene.text(0.1, 0.95, scene_text, transform=self.ax_scene.transAxes,
                          va='top', fontsize=8, family='monospace')
        
        # ===== 5. WORLD MODEL =====
        if world_model and hasattr(world_model, 'occupancy_grid'):
            grid = world_model.occupancy_grid.grid
            
            # Convert log-odds to probability
            prob_grid = 1.0 / (1.0 + np.exp(-grid))
            
            extent = [
                -world_model.occupancy_grid.size / 2,
                world_model.occupancy_grid.size / 2,
                -world_model.occupancy_grid.size / 2,
                world_model.occupancy_grid.size / 2
            ]
            
            self.ax_world_model.imshow(prob_grid.T, origin='lower', 
                                      extent=extent, cmap='RdYlGn_r',
                                      vmin=0, vmax=1, alpha=0.7)
            
            # Plot wheelchair position
            if wheelchair_state:
                pos = wheelchair_state['position']
                self.ax_world_model.plot(pos[0], pos[1], 'bo', markersize=10, 
                                        label='Wheelchair')
            
            # Plot goal
            if state_manager and state_manager.goal is not None:
                if isinstance(state_manager.goal, np.ndarray):
                    goal = state_manager.goal
                    self.ax_world_model.plot(goal[0], goal[1], 'r*', 
                                           markersize=15, label='Goal')
            
            self.ax_world_model.legend(loc='upper right', fontsize=8)
            self.ax_world_model.grid(True, alpha=0.3)
        
        # ===== 6. STATE MANAGER =====
        state_text = "Current State:\n\n"
        if state_manager:
            state_text += f"Mode: {state_manager.mode.value}\n\n"
            
            if state_manager.pose is not None:
                state_text += f"Position:\n"
                state_text += f"  x: {state_manager.pose[0]:.2f} m\n"
                state_text += f"  y: {state_manager.pose[1]:.2f} m\n"
                state_text += f"  θ: {np.degrees(state_manager.pose[2]):.1f}°\n\n"
            
            if state_manager.velocity is not None:
                state_text += f"Velocity:\n"
                state_text += f"  v: {state_manager.velocity[0]:.2f} m/s\n"
                state_text += f"  ω: {np.degrees(state_manager.velocity[1]):.1f}°/s\n\n"
            
            dist = state_manager.get_distance_to_goal()
            if dist is not None:
                state_text += f"Goal Distance: {dist:.2f}m\n"
            
            if hasattr(state_manager, 'stuck_timer'):
                state_text += f"Stuck Timer: {state_manager.stuck_timer:.1f}s"
        
        self.ax_state.text(0.1, 0.95, state_text, transform=self.ax_state.transAxes,
                          va='top', fontsize=9, family='monospace')
        
        # ===== 7. NAVIGATOR (PATH PLANNING) =====
        if navigator and navigator.current_path:
            path = navigator.current_path
            path_array = np.array(path)
            
            # Plot path
            self.ax_path.plot(path_array[:, 0], path_array[:, 1], 
                            'b-', linewidth=2, label='Planned Path')
            self.ax_path.plot(path_array[:, 0], path_array[:, 1], 
                            'co', markersize=4, alpha=0.5)
            
            # Plot current position
            if wheelchair_state:
                pos = wheelchair_state['position']
                self.ax_path.plot(pos[0], pos[1], 'go', markersize=10,
                                label='Current')
            
            # Plot goal
            if len(path) > 0:
                self.ax_path.plot(path_array[-1, 0], path_array[-1, 1],
                                'r*', markersize=15, label='Goal')
            
            self.ax_path.legend(loc='upper right', fontsize=8)
            self.ax_path.set_xlim(path_array[:, 0].min()-2, path_array[:, 0].max()+2)
            self.ax_path.set_ylim(path_array[:, 1].min()-2, path_array[:, 1].max()+2)
            
            path_info = f"Waypoints: {len(path)}"
            if len(path) > 1:
                path_length = np.sum(np.linalg.norm(np.diff(path_array, axis=0), axis=1))
                path_info += f"\nLength: {path_length:.2f}m"
            
            self.ax_path.text(0.02, 0.98, path_info,
                            transform=self.ax_path.transAxes,
                            va='top', fontsize=8, family='monospace',
                            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
        else:
            self.ax_path.text(0.5, 0.5, 'No Path',
                            transform=self.ax_path.transAxes,
                            ha='center', va='center', fontsize=12, color='red')
        
        # ===== 8. GOAL RESOLVER =====
        goal_text = "Goal Resolution:\n\n"
        if state_manager and state_manager.goal is not None:
            goal = state_manager.goal
            if isinstance(goal, str):
                goal_text += f"Semantic Goal:\n  '{goal}'\n\n"
                goal_text += "Status: Resolving..."
            else:
                goal_text += "Coordinate Goal:\n"
                goal_text += f"  x: {goal[0]:.2f} m\n"
                goal_text += f"  y: {goal[1]:.2f} m\n\n"
                goal_text += "Status: ✓ Resolved"
        else:
            goal_text += "No goal set"
        
        self.ax_goal.text(0.1, 0.95, goal_text, transform=self.ax_goal.transAxes,
                         va='top', fontsize=9, family='monospace')
        
        # ===== 9. SAFETY MONITOR =====
        safety_text = "Safety Status:\n\n"
        if safety_status:
            level = safety_status.get('safety_level', 'UNKNOWN')
            max_speed = safety_status.get('max_speed', 0)
            emergency = safety_status.get('emergency_stop', False)
            
            # Color coding
            if level == 'SAFE':
                color = 'green'
            elif level == 'LIMITED':
                color = 'yellow'
            elif level == 'CAUTION':
                color = 'orange'
            else:
                color = 'red'
            
            safety_text += f"Level: {level}\n"
            safety_text += f"Max Speed: {max_speed*100:.0f}%\n"
            safety_text += f"Emergency: {'YES' if emergency else 'NO'}\n\n"
            
            if scene_analysis:
                safety_info = scene_analysis.get('safety', {})
                safety_text += f"Min Distance:\n  {safety_info.get('min_distance', 0):.2f}m\n"
                safety_text += f"Nearest Object:\n  {safety_info.get('nearest_object', 'None')}"
            
            # Draw status indicator
            status_color = {'SAFE': 'green', 'LIMITED': 'yellow', 
                          'CAUTION': 'orange', 'DANGER': 'red', 
                          'EMERGENCY': 'darkred'}.get(level, 'gray')
            
            circle = Circle((0.85, 0.9), 0.08, transform=self.ax_safety.transAxes,
                          color=status_color, alpha=0.7)
            self.ax_safety.add_patch(circle)
        
        self.ax_safety.text(0.1, 0.95, safety_text, transform=self.ax_safety.transAxes,
                           va='top', fontsize=8, family='monospace')
        
        # ===== 10. BEHAVIOR CONTROLLER =====
        behavior_text = "Behavior Decision:\n\n"
        if behavior:
            behavior_text += f"Current:\n  {behavior.value}\n\n"
            
            # Behavior history (if available)
            if hasattr(behavior, 'history'):
                behavior_text += "Recent:\n"
                for b in behavior.history[-3:]:
                    behavior_text += f"  {b}\n"
            
            # Decision factors
            behavior_text += "\nFactors:\n"
            if safety_status:
                behavior_text += f"  Safety: {safety_status.get('safety_level')}\n"
            if state_manager:
                behavior_text += f"  Mode: {state_manager.mode.value}\n"
            if navigator and navigator.current_path:
                behavior_text += f"  Path: Available"
            else:
                behavior_text += f"  Path: None"
        
        self.ax_behavior.text(0.1, 0.95, behavior_text, 
                             transform=self.ax_behavior.transAxes,
                             va='top', fontsize=8, family='monospace')
        
        # ===== 11. MOTION CONTROLLER =====
        motion_text = "Motion Output:\n\n"
        if motion_output:
            if isinstance(motion_output, dict):
                v = motion_output.get('linear', 0)
                omega = motion_output.get('angular', 0)
            else:
                v = motion_output[0] if len(motion_output) > 0 else 0
                omega = motion_output[1] if len(motion_output) > 1 else 0
            
            motion_text += f"Linear Velocity:\n  {v:.3f} m/s\n\n"
            motion_text += f"Angular Velocity:\n  {np.degrees(omega):.1f}°/s\n\n"
            
            # Calculate wheel speeds
            W = 0.6  # wheelbase
            vL = v - omega * W / 2
            vR = v + omega * W / 2
            
            motion_text += f"Wheel Speeds:\n"
            motion_text += f"  Left:  {vL:.3f} m/s\n"
            motion_text += f"  Right: {vR:.3f} m/s"
            
            # Draw velocity vector
            max_v = 1.0
            v_normalized = min(abs(v) / max_v, 1.0)
            omega_normalized = min(abs(omega) / 1.0, 1.0)
            
            # Linear velocity bar
            bar_length = v_normalized * 0.6
            bar = Rectangle((0.15, 0.3), bar_length, 0.08,
                          transform=self.ax_motion.transAxes,
                          color='blue', alpha=0.7)
            self.ax_motion.add_patch(bar)
            
            # Angular velocity indicator
            if abs(omega) > 0.01:
                if omega > 0:  # Left turn
                    arc = Wedge((0.45, 0.15), 0.1, 90, 180,
                              transform=self.ax_motion.transAxes,
                              color='red', alpha=0.5)
                else:  # Right turn
                    arc = Wedge((0.45, 0.15), 0.1, 0, 90,
                              transform=self.ax_motion.transAxes,
                              color='red', alpha=0.5)
                self.ax_motion.add_patch(arc)
        
        self.ax_motion.text(0.1, 0.95, motion_text,
                           transform=self.ax_motion.transAxes,
                           va='top', fontsize=8, family='monospace')
        
        # ===== 12. SYSTEM METRICS =====
        metrics_text = "System Metrics:\n\n"
        metrics_text += f"Step: {step}\n"
        metrics_text += f"Time: {step*dt:.1f}s\n"
        metrics_text += f"Freq: {1/dt:.0f}Hz\n\n"
        
        # Component stats
        if hasattr(state_manager, 'stats'):
            metrics_text += "Statistics:\n"
            for key, value in list(state_manager.stats.items())[:4]:
                metrics_text += f"  {key}: {value}\n"
        
        self.ax_metrics.text(0.1, 0.95, metrics_text,
                            transform=self.ax_metrics.transAxes,
                            va='top', fontsize=8, family='monospace')
        
        plt.draw()
        plt.pause(0.001)
    
    def show(self):
        """Show the dashboard."""
        plt.show(block=False)


class Timer:
    """Simple timer for frequency control."""
    def __init__(self, frequency: float):
        self.interval = 1.0 / frequency
        self.last_time = 0.0
    
    def ready(self) -> bool:
        current = time.time()
        if current - self.last_time >= self.interval:
            self.last_time = current
            return True
        return False


def demo_with_component_visualization():
    """
    Demo with real-time component output visualization.
    """
    print("\n" + "="*70)
    print("DEMO: Component Output Visualization")
    print("="*70)
    
    # ========== SETUP ==========
    print("\n[1/8] Setting up environment...")
    env = WheelchairEnv(gui=True)
    
    import pybullet as p
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
    p.resetDebugVisualizerCamera(
        cameraDistance=20.0,
        cameraYaw=45,
        cameraPitch=-35,
        cameraTargetPosition=[10, 10, 0]
    )
    
    print("  Creating scene...")
    env.add_obstacle([8, 8, 0.5], size=1.0)
    env.add_obstacle([12, 12, 0.5], size=1.0)
    env.add_obstacle([15, 8, 0.5], size=1.0)
    
    start_position = np.array([3.0, 3.0, 0.15])
    env.reset(position=start_position, heading=0.0)
    
    goal_position = np.array([15.0, 3.0])
    env.add_goal_pipe(goal_position)
    print(f"  Start: {start_position[:2]}, Goal: {goal_position}")
    
    print("\n[2/8] Initializing perception...")
    camera = RGBDCamera(env.wheelchair_id)
    segmenter = SemanticSegmenter()
    scene_understanding = SceneUnderstanding(camera)
    
    print("\n[3/8] Initializing reasoning...")
    state_manager = StateManager()
    world_model = WorldModel(resolution=0.15, size=60.0)
    
    # Add obstacles
    for obs_pos in [[8, 8], [12, 12], [15, 8]]:
        grid_pos = world_model.occupancy_grid.world_to_grid(np.array(obs_pos))
        radius = int(1.0 / world_model.occupancy_grid.resolution)
        for di in range(-radius, radius+1):
            for dj in range(-radius, radius+1):
                if di*di + dj*dj <= radius*radius:
                    obs_grid = grid_pos + np.array([di, dj])
                    world_model.occupancy_grid.set_occupied(obs_grid, confidence=1.0)
    
    print("\n[4/8] Initializing planning...")
    navigator = Navigator(world_model)
    goal_resolver = GoalResolver()
    
    print("\n[5/8] Initializing control...")
    safety_monitor = SafetyMonitor()
    behavior_controller = BehaviorController()
    motion_controller = MotionController()
    
    print("\n[6/8] Initializing component dashboard...")
    dashboard = ComponentDashboard()
    dashboard.show()
    print("  [OK] Dashboard window opened")
    
    print("\n[7/8] Setting goal...")
    state_manager.set_goal(goal_position)
    navigator.set_goal(goal_position)
    
    print("\n[8/8] Starting navigation...")
    print("\n" + "="*70)
    print("NAVIGATION IN PROGRESS")
    print("="*70)
    print("Windows:")
    print("  1. PyBullet - 3D simulation")
    print("  2. Component Dashboard - Real-time internal data")
    print("\nPress Ctrl+C to stop\n")
    
    # ========== MAIN LOOP ==========
    try:
        step = 0
        dt = 0.05
        
        perception_timer = Timer(5)
        planning_timer = Timer(2)
        viz_timer = Timer(5)  # Update dashboard at 5 Hz
        
        last_status_time = time.time()
        
        # Initial perception
        rgb, depth = camera.capture()
        seg_map = segmenter.segment(rgb)
        scene_analysis = scene_understanding.analyze_scene(rgb, depth)
        
        motion_output = [0, 0]
        
        while True:
            step += 1
            current_time = time.time()
            
            # ===== UPDATE STATE =====
            wheelchair_state = env.get_state()
            position = wheelchair_state['position']
            heading = wheelchair_state['heading']
            linear_vel = wheelchair_state['linear_velocity']
            angular_vel = wheelchair_state['angular_velocity']
            
            state_manager.update_pose(position, heading)
            state_manager.update_velocity(linear_vel, angular_vel[2])
            state_manager.check_stuck(dt)
            
            # ===== PERCEPTION =====
            if perception_timer.ready():
                rgb, depth = camera.capture()
                seg_map = segmenter.segment(rgb)
                scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # ===== SAFETY =====
            safety_status = safety_monitor.check(scene_analysis)
            safety_monitor.update_emergency_stop(dt)
            
            # ===== PLANNING =====
            path = None
            if planning_timer.ready():
                if isinstance(state_manager.goal, str):
                    resolved_goal = goal_resolver.resolve(
                        state_manager.goal,
                        scene_analysis,
                        np.array([position[0], position[1], heading])
                    )
                    if resolved_goal is not None:
                        navigator.set_goal(resolved_goal)
                        state_manager.goal = resolved_goal
                
                path = navigator.update(scene_analysis, wheelchair_state)
            else:
                path = navigator.current_path
            
            # ===== BEHAVIOR =====
            behavior = behavior_controller.decide(
                state_manager,
                path,
                safety_status
            )
            
            # ===== MOTION CONTROL =====
            if behavior == Behavior.EMERGENCY or behavior == Behavior.STOP:
                motion_output = motion_controller.stop()
            elif behavior == Behavior.GOAL_REACHED:
                motion_output = motion_controller.stop()
                print("\n[SUCCESS] GOAL REACHED!")
                
                # Update dashboard one last time
                dashboard.update(rgb, depth, seg_map, scene_analysis, world_model,
                               state_manager, navigator, goal_resolver, safety_status,
                               behavior, motion_output, wheelchair_state, step, dt)
                
                print("\nWindows will remain open. Close manually or press Ctrl+C.")
                try:
                    while True:
                        time.sleep(1)
                except KeyboardInterrupt:
                    break
                break
            elif behavior == Behavior.RECOVERY:
                motion_output = motion_controller.recovery_behavior(wheelchair_state, dt)
            elif behavior == Behavior.FOLLOW_PATH:
                if path is not None:
                    motion_output = motion_controller.follow_path(
                        path, wheelchair_state, safety_status['max_speed'], dt
                    )
                else:
                    motion_output = motion_controller.stop()
            else:
                motion_output = motion_controller.stop()
            
            # ===== EXECUTION =====
            env.step(motion_output)
            
            # ===== UPDATE DASHBOARD =====
            if viz_timer.ready():
                dashboard.update(rgb, depth, seg_map, scene_analysis, world_model,
                               state_manager, navigator, goal_resolver, safety_status,
                               behavior, motion_output, wheelchair_state, step, dt)
            
            # ===== STATUS DISPLAY =====
            if current_time - last_status_time > 2.0:
                distance = state_manager.get_distance_to_goal()
                print(f"\nStep {step} | Time: {step*dt:.1f}s")
                linear_speed = float(np.linalg.norm(linear_vel[:2])) if linear_vel is not None else 0.0
                print(f"Position: ({position[0]:.2f}, {position[1]:.2f}) | Speed: {linear_speed:.2f} m/s")
                print(f"Mode: {state_manager.mode.value} | Behavior: {behavior.value}")
                print(f"Safety: {safety_status['safety_level']} | Distance: {distance:.2f}m" if distance else "No goal")
                
                last_status_time = current_time
            
            # ===== TIMEOUT =====
            if step > 10000:
                print("\n⏱️  Timeout")
                break
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\nDemo stopped by user")
    
    finally:
        print("\n" + "="*70)
        print("FINAL STATISTICS")
        print("="*70)
        
        if hasattr(state_manager, 'stats'):
            print(f"\nState Manager: {state_manager.stats}")
        if hasattr(navigator, 'stats'):
            print(f"Navigator: {navigator.stats}")
        if hasattr(safety_monitor, 'stats'):
            print(f"Safety Monitor: {safety_monitor.stats}")
        if hasattr(behavior_controller, 'stats'):
            print(f"Behavior Controller: {behavior_controller.stats}")
        
        env.close()
        plt.close('all')
        print("\nCleanup complete.")


def main():
    """Main entry point."""
    print("\nAutonomous Wheelchair Navigation System")
    print("With Component Output Visualization Dashboard")
    print("\nThis demo shows REAL-TIME internal data from:")
    print("  • RGB & Depth Camera")
    print("  • Semantic Segmentation")
    print("  • Scene Understanding")
    print("  • World Model (Occupancy Grid)")
    print("  • State Manager")
    print("  • Path Planning (Navigator)")
    print("  • Goal Resolution")
    print("  • Safety Monitor")
    print("  • Behavior Controller")
    print("  • Motion Controller")
    print("  • System Metrics")
    print()
    
    input("Press Enter to start the demo...")
    
    demo_with_component_visualization()


if __name__ == "__main__":
    main()