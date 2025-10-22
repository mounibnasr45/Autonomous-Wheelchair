# """
# Autonomous Wheelchair - Semantic Navigation Demo

# The agent navigates to objects specified by NAME, not position:
# - User: "Go to the red obstacle"
# - User: "Find the chair"
# - User: "Navigate to the door"

# The agent must:
# 1. Understand the semantic goal
# 2. Perceive and identify objects in the scene
# 3. Locate the target object
# 4. Plan a path to it
# 5. Navigate safely

# Key Features:
# - Approach Distance: Goals are set at a safe distance BEFORE the object
#   (avoids planning paths into obstacles)
# - Visual Markers: Green sphere shows the approach position in simulation
# - Text Labels: Color-coded labels above each object for easy identification
# - Flexible Matching: Matches keywords in object type and properties
# - Goal Tolerance: Considers goal reached within 1m of target

# This demonstrates true autonomous intelligence!
# """

# import sys
# import os
# import time
# import numpy as np
# from pathlib import Path
# import matplotlib.pyplot as plt
# from matplotlib.patches import Rectangle, Circle, FancyBboxPatch
# import matplotlib.gridspec as gridspec

# sys.path.insert(0, str(Path(__file__).parent))

# print("=" * 70)
# print("SEMANTIC NAVIGATION DEMO")
# print("Finding Objects by Name, Not Position!")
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
#     sys.exit(1)

# os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
# os.environ.setdefault('TF_ENABLE_ONEDNN_OPTS', '0')


# class EnhancedGoalResolver:
#     """
#     Enhanced goal resolver that maps semantic descriptions to world coordinates.
    
#     Understands queries like:
#     - "red obstacle"
#     - "large box"
#     - "nearest chair"
#     - "door on the left"
#     """
    
#     def __init__(self):
#         self.object_database = {}  # Store detected objects
#         self.last_update = 0
        
#     def update_object_database(self, scene_analysis, wheelchair_pose):
#         """Update internal database with detected objects."""
#         if not scene_analysis or 'objects' not in scene_analysis:
#             return
        
#         objects = scene_analysis['objects']
#         current_time = time.time()
        
#         # Store objects with their properties
#         for obj in objects:
#             obj_type = obj.get('type', 'unknown')
#             obj_id = obj.get('id', f"{obj_type}_{len(self.object_database)}")
            
#             # Calculate world position from wheelchair pose
#             distance = obj.get('distance', 0)
#             angle = obj.get('angle', 0)
            
#             # Convert to world coordinates
#             x = wheelchair_pose[0] + distance * np.cos(wheelchair_pose[2] + angle)
#             y = wheelchair_pose[1] + distance * np.sin(wheelchair_pose[2] + angle)
            
#             self.object_database[obj_id] = {
#                 'type': obj_type,
#                 'position': np.array([x, y]),
#                 'distance': distance,
#                 'angle': angle,
#                 'properties': obj.get('properties', {}),
#                 'last_seen': current_time
#             }
        
#         # Remove stale objects (not seen in 10 seconds)
#         stale_threshold = current_time - 10.0
#         self.object_database = {
#             k: v for k, v in self.object_database.items()
#             if v['last_seen'] > stale_threshold
#         }
        
#         self.last_update = current_time
    
#     def resolve_semantic_goal(self, goal_description: str, wheelchair_pose, 
#                              approach_distance: float = 1.5):
#         """
#         Resolve semantic goal to world coordinates.
        
#         Args:
#             goal_description: Natural language description (e.g., "red obstacle")
#             wheelchair_pose: Current wheelchair pose [x, y, theta]
#             approach_distance: Distance to stop before the object (meters)
        
#         Returns:
#             np.array([x, y]) or None if not found
#         """
#         goal_lower = goal_description.lower().strip()
        
#         print(f"\n[Goal Resolver] Searching for: '{goal_description}'")
#         print(f"[Goal Resolver] Known objects: {len(self.object_database)}")
        
#         if not self.object_database:
#             print("[Goal Resolver] ❌ No objects in database")
#             return None
        
#         # Extract keywords
#         keywords = goal_lower.split()
        
#         # Match objects
#         candidates = []
        
#         for obj_id, obj_data in self.object_database.items():
#             obj_type = obj_data['type'].lower()
#             properties = obj_data['properties']
#             score = 0
            
#             # Type matching
#             for keyword in keywords:
#                 if keyword in obj_type:
#                     score += 10
                    
#                 # Property matching
#                 for prop_name, prop_value in properties.items():
#                     if keyword in str(prop_value).lower():
#                         score += 5
            
#             if score > 0:
#                 candidates.append({
#                     'id': obj_id,
#                     'data': obj_data,
#                     'score': score
#                 })
        
#         if not candidates:
#             print(f"[Goal Resolver] ❌ No match found for '{goal_description}'")
#             print(f"[Goal Resolver] Available objects:")
#             for obj_id, obj_data in list(self.object_database.items())[:5]:
#                 print(f"  - {obj_data['type']} at {obj_data['position']}")
#             return None
        
#         # Sort by score and distance
#         candidates.sort(key=lambda x: (-x['score'], x['data']['distance']))
        
#         best_match = candidates[0]
#         object_position = best_match['data']['position']
        
#         # Calculate approach position (stop before the object)
#         # Direction from wheelchair to object
#         direction = object_position - wheelchair_pose[:2]
#         distance_to_object = np.linalg.norm(direction)
        
#         if distance_to_object > approach_distance:
#             # Normalize direction and place goal at approach_distance before object
#             direction_normalized = direction / distance_to_object
#             approach_position = object_position - direction_normalized * approach_distance
#         else:
#             # Already close, just use a point slightly back from object
#             approach_position = wheelchair_pose[:2] + direction * 0.8
        
#         print(f"[Goal Resolver] ✓ Found: {best_match['data']['type']}")
#         print(f"[Goal Resolver]   Object at: ({object_position[0]:.2f}, {object_position[1]:.2f})")
#         print(f"[Goal Resolver]   Approach position: ({approach_position[0]:.2f}, {approach_position[1]:.2f})")
#         print(f"[Goal Resolver]   Distance: {best_match['data']['distance']:.2f}m")
#         print(f"[Goal Resolver]   Match score: {best_match['score']}")
        
#         return approach_position


# class SemanticNavigationDashboard:
#     """Dashboard showing semantic goal resolution process."""
    
#     def __init__(self):
#         self.fig = plt.figure(figsize=(16, 10))
#         self.fig.canvas.manager.set_window_title('Semantic Navigation Dashboard')
        
#         gs = gridspec.GridSpec(3, 3, figure=self.fig, hspace=0.4, wspace=0.3)
        
#         # Row 1: Perception
#         self.ax_camera = self.fig.add_subplot(gs[0, 0])
#         self.ax_objects = self.fig.add_subplot(gs[0, 1])
#         self.ax_goal = self.fig.add_subplot(gs[0, 2])
        
#         # Row 2: Understanding
#         self.ax_world = self.fig.add_subplot(gs[1, :2])
#         self.ax_resolution = self.fig.add_subplot(gs[1, 2])
        
#         # Row 3: Navigation
#         self.ax_path = self.fig.add_subplot(gs[2, :2])
#         self.ax_status = self.fig.add_subplot(gs[2, 2])
        
#         self._setup_axes()
    
#     def _setup_axes(self):
#         self.ax_camera.set_title('Camera View', fontweight='bold')
#         self.ax_camera.axis('off')
        
#         self.ax_objects.set_title('Detected Objects', fontweight='bold')
#         self.ax_objects.axis('off')
        
#         self.ax_goal.set_title('Semantic Goal', fontweight='bold')
#         self.ax_goal.axis('off')
        
#         self.ax_world.set_title('World Understanding', fontweight='bold')
#         self.ax_world.set_xlabel('X (m)')
#         self.ax_world.set_ylabel('Y (m)')
#         self.ax_world.grid(True, alpha=0.3)
        
#         self.ax_resolution.set_title('Goal Resolution', fontweight='bold')
#         self.ax_resolution.axis('off')
        
#         self.ax_path.set_title('Navigation Plan', fontweight='bold')
#         self.ax_path.set_xlabel('X (m)')
#         self.ax_path.set_ylabel('Y (m)')
#         self.ax_path.grid(True, alpha=0.3)
        
#         self.ax_status.set_title('System Status', fontweight='bold')
#         self.ax_status.axis('off')
    
#     def update(self, rgb, scene_analysis, goal_description, goal_resolver,
#                wheelchair_state, navigator, behavior, resolved_goal, step, dt):
#         """Update all visualizations."""
        
#         # Clear
#         for ax in [self.ax_camera, self.ax_objects, self.ax_goal,
#                    self.ax_resolution, self.ax_status]:
#             ax.clear()
#             ax.axis('off')
        
#         self.ax_world.clear()
#         self.ax_path.clear()
#         self._setup_axes()
        
#         # ===== CAMERA VIEW =====
#         if rgb is not None:
#             self.ax_camera.imshow(rgb[::4, ::4])
        
#         # ===== DETECTED OBJECTS =====
#         objects_text = "Detected Objects:\n\n"
#         if scene_analysis and 'objects' in scene_analysis:
#             objects = scene_analysis['objects']
#             objects_text += f"Total: {len(objects)}\n\n"
            
#             for i, obj in enumerate(objects[:8]):
#                 obj_type = obj.get('type', 'unknown')
#                 distance = obj.get('distance', 0)
#                 angle = np.degrees(obj.get('angle', 0))
#                 objects_text += f"{i+1}. {obj_type}\n"
#                 objects_text += f"   {distance:.1f}m @ {angle:.0f}°\n"
#         else:
#             objects_text += "None detected"
        
#         self.ax_objects.text(0.05, 0.95, objects_text,
#                             transform=self.ax_objects.transAxes,
#                             va='top', fontsize=9, family='monospace')
        
#         # ===== SEMANTIC GOAL =====
#         goal_text = "Current Goal:\n\n"
#         if goal_description:
#             goal_text += f'"{goal_description}"\n\n'
            
#             if resolved_goal is not None:
#                 goal_text += "✓ RESOLVED\n\n"
#                 goal_text += f"Target Position:\n"
#                 goal_text += f"  x: {resolved_goal[0]:.2f} m\n"
#                 goal_text += f"  y: {resolved_goal[1]:.2f} m"
                
#                 # Green box for success
#                 box = FancyBboxPatch((0.05, 0.05), 0.9, 0.9,
#                                     transform=self.ax_goal.transAxes,
#                                     boxstyle="round,pad=0.05",
#                                     edgecolor='green', facecolor='lightgreen',
#                                     alpha=0.3, linewidth=2)
#                 self.ax_goal.add_patch(box)
#             else:
#                 goal_text += "⏳ SEARCHING...\n\n"
#                 goal_text += "Analyzing scene to\n"
#                 goal_text += "locate target object"
                
#                 # Yellow box for searching
#                 box = FancyBboxPatch((0.05, 0.05), 0.9, 0.9,
#                                     transform=self.ax_goal.transAxes,
#                                     boxstyle="round,pad=0.05",
#                                     edgecolor='orange', facecolor='lightyellow',
#                                     alpha=0.3, linewidth=2)
#                 self.ax_goal.add_patch(box)
#         else:
#             goal_text += "No goal set"
        
#         self.ax_goal.text(0.5, 0.5, goal_text,
#                          transform=self.ax_goal.transAxes,
#                          ha='center', va='center',
#                          fontsize=10, family='monospace')
        
#         # ===== WORLD UNDERSTANDING =====
#         if goal_resolver and goal_resolver.object_database:
#             # Plot all known objects
#             for obj_id, obj_data in goal_resolver.object_database.items():
#                 pos = obj_data['position']
#                 obj_type = obj_data['type']
                
#                 # Different colors for different types
#                 color = 'blue' if 'obstacle' in obj_type.lower() else 'purple'
                
#                 self.ax_world.plot(pos[0], pos[1], 'o', 
#                                  color=color, markersize=12, alpha=0.6)
#                 self.ax_world.text(pos[0], pos[1]+0.5, obj_type,
#                                  ha='center', fontsize=8)
            
#             # Plot wheelchair
#             if wheelchair_state:
#                 wc_pos = wheelchair_state['position']
#                 wc_heading = wheelchair_state['heading']
                
#                 self.ax_world.plot(wc_pos[0], wc_pos[1], 'go', markersize=15,
#                                  label='Wheelchair')
                
#                 # Direction arrow
#                 arrow_len = 1.5
#                 dx = arrow_len * np.cos(wc_heading)
#                 dy = arrow_len * np.sin(wc_heading)
#                 self.ax_world.arrow(wc_pos[0], wc_pos[1], dx, dy,
#                                   head_width=0.5, head_length=0.3,
#                                   fc='green', ec='green', alpha=0.6)
            
#             # Plot resolved goal
#             if resolved_goal is not None:
#                 self.ax_world.plot(resolved_goal[0], resolved_goal[1],
#                                  'r*', markersize=20, label='Target')
                
#                 # Draw line to goal
#                 if wheelchair_state:
#                     self.ax_world.plot([wc_pos[0], resolved_goal[0]],
#                                      [wc_pos[1], resolved_goal[1]],
#                                      'r--', alpha=0.3, linewidth=2)
            
#             self.ax_world.legend(loc='upper right')
            
#             # Set reasonable limits
#             if wheelchair_state:
#                 self.ax_world.set_xlim(wc_pos[0]-10, wc_pos[0]+10)
#                 self.ax_world.set_ylim(wc_pos[1]-10, wc_pos[1]+10)
        
#         # ===== GOAL RESOLUTION PROCESS =====
#         resolution_text = "Resolution Process:\n\n"
        
#         if goal_resolver and goal_resolver.object_database:
#             resolution_text += f"1. Perception ✓\n"
#             resolution_text += f"   {len(goal_resolver.object_database)} objects\n\n"
            
#             if goal_description:
#                 resolution_text += f'2. Parse Goal ✓\n'
#                 resolution_text += f'   "{goal_description}"\n\n'
                
#                 if resolved_goal is not None:
#                     resolution_text += f"3. Match Found ✓\n"
#                     resolution_text += f"   Target located\n\n"
#                     resolution_text += f"4. Navigation ✓\n"
#                     resolution_text += f"   Path planning\n"
#                 else:
#                     resolution_text += f"3. Searching... ⏳\n"
#                     resolution_text += f"   Analyzing objects\n"
#             else:
#                 resolution_text += f"2. Waiting for goal\n"
#         else:
#             resolution_text += "1. Perception ⏳\n"
#             resolution_text += "   Detecting objects...\n"
        
#         self.ax_resolution.text(0.05, 0.95, resolution_text,
#                                transform=self.ax_resolution.transAxes,
#                                va='top', fontsize=9, family='monospace')
        
#         # ===== NAVIGATION PATH =====
#         if navigator and navigator.current_path:
#             path = np.array(navigator.current_path)
            
#             self.ax_path.plot(path[:, 0], path[:, 1], 'b-', linewidth=2,
#                             label='Planned Path')
#             self.ax_path.plot(path[:, 0], path[:, 1], 'co', markersize=4)
            
#             # Current position
#             if wheelchair_state:
#                 wc_pos = wheelchair_state['position']
#                 self.ax_path.plot(wc_pos[0], wc_pos[1], 'go', markersize=10,
#                                 label='Current')
            
#             # Goal
#             if resolved_goal is not None:
#                 self.ax_path.plot(resolved_goal[0], resolved_goal[1],
#                                 'r*', markersize=15, label='Target')
            
#             self.ax_path.legend(loc='upper right')
            
#             # Set limits
#             margin = 2
#             self.ax_path.set_xlim(path[:, 0].min()-margin, path[:, 0].max()+margin)
#             self.ax_path.set_ylim(path[:, 1].min()-margin, path[:, 1].max()+margin)
#         else:
#             self.ax_path.text(0.5, 0.5, 'Waiting for path...',
#                             transform=self.ax_path.transAxes,
#                             ha='center', va='center',
#                             fontsize=12, color='gray')
        
#         # ===== SYSTEM STATUS =====
#         status_text = f"System Status:\n\n"
#         status_text += f"Time: {step*dt:.1f}s\n"
#         status_text += f"Step: {step}\n\n"
        
#         if behavior:
#             status_text += f"Behavior:\n  {behavior.value}\n\n"
        
#         if wheelchair_state:
#             pos = wheelchair_state['position']
#             vel = wheelchair_state['linear_velocity']
#             speed = float(np.linalg.norm(vel[:2])) if vel is not None else 0.0
            
#             status_text += f"Position:\n"
#             status_text += f"  ({pos[0]:.1f}, {pos[1]:.1f})\n\n"
#             status_text += f"Speed:\n"
#             status_text += f"  {speed:.2f} m/s\n\n"
        
#         if resolved_goal is not None and wheelchair_state:
#             distance = np.linalg.norm(resolved_goal - wheelchair_state['position'][:2])
#             status_text += f"Distance to Goal:\n"
#             status_text += f"  {distance:.2f} m"
        
#         self.ax_status.text(0.05, 0.95, status_text,
#                            transform=self.ax_status.transAxes,
#                            va='top', fontsize=9, family='monospace')
        
#         plt.draw()
#         plt.pause(0.001)
    
#     def show(self):
#         plt.show(block=False)


# class Timer:
#     def __init__(self, frequency: float):
#         self.interval = 1.0 / frequency
#         self.last_time = 0.0
    
#     def ready(self) -> bool:
#         current = time.time()
#         if current - self.last_time >= self.interval:
#             self.last_time = current
#             return True
#         return False


# def demo_semantic_navigation(goal_description: str):
#     """
#     Main semantic navigation demo.
    
#     Args:
#         goal_description: Natural language goal (e.g., "red obstacle")
#     """
#     print("\n" + "="*70)
#     print("SEMANTIC NAVIGATION DEMO")
#     print("="*70)
#     print(f"\nGoal: '{goal_description}'")
#     print("The agent will:")
#     print("  1. Perceive the environment")
#     print("  2. Identify objects")
#     print("  3. Find the target object")
#     print("  4. Navigate to it")
#     print()
    
#     # ========== SETUP ==========
#     print("[1/7] Setting up environment...")
#     env = WheelchairEnv(gui=True)
    
#     import pybullet as p
#     p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
#     p.resetDebugVisualizerCamera(
#         cameraDistance=15.0,
#         cameraYaw=45,
#         cameraPitch=-35,
#         cameraTargetPosition=[8, 8, 0]
#     )
    
#     # Create labeled scene
#     print("  Creating scene with labeled objects...")
    
#     # Add obstacles with specific names
#     red_obstacle_pos = [8, 8, 0.5]
#     blue_obstacle_pos = [12, 12, 0.5]
#     green_obstacle_pos = [15, 8, 0.5]
    
#     env.add_obstacle(red_obstacle_pos, size=1.0, color=[1, 0, 0, 1])  # Red
#     env.add_obstacle(blue_obstacle_pos, size=1.0, color=[0, 0, 1, 1])  # Blue
#     env.add_obstacle(green_obstacle_pos, size=1.0, color=[0, 1, 0, 1])  # Green
    
#     # Add text labels above obstacles
#     import pybullet as p
#     p.addUserDebugText("RED", 
#                        [red_obstacle_pos[0], red_obstacle_pos[1], red_obstacle_pos[2] + 1.5],
#                        textColorRGB=[1, 0, 0], textSize=1.5)
#     p.addUserDebugText("BLUE", 
#                        [blue_obstacle_pos[0], blue_obstacle_pos[1], blue_obstacle_pos[2] + 1.5],
#                        textColorRGB=[0, 0, 1], textSize=1.5)
#     p.addUserDebugText("GREEN", 
#                        [green_obstacle_pos[0], green_obstacle_pos[1], green_obstacle_pos[2] + 1.5],
#                        textColorRGB=[0, 1, 0], textSize=1.5)
    
#     print("  Objects created:")
#     print("    - Red obstacle at [8, 8]")
#     print("    - Blue obstacle at [12, 12]")
#     print("    - Green obstacle at [15, 8]")
    
#     # Start position
#     start_position = np.array([3.0, 3.0, 0.15])
#     env.reset(position=start_position, heading=0.0)
#     print(f"  Start position: {start_position[:2]}")
    
#     print("\n[2/7] Initializing perception...")
#     camera = RGBDCamera(env.wheelchair_id)
#     scene_understanding = SceneUnderstanding(camera)
    
#     print("\n[3/7] Initializing reasoning...")
#     state_manager = StateManager()
#     # Set a more reasonable goal tolerance for semantic navigation
#     state_manager.goal_tolerance = 1.0  # Consider goal reached within 1m
    
#     world_model = WorldModel(resolution=0.15, size=60.0)
    
#     # Add obstacles to world model with appropriate safety margin
#     # Use 1.2m radius to account for obstacle size (1m) + safety margin
#     for obs_pos in [red_obstacle_pos, blue_obstacle_pos, green_obstacle_pos]:
#         grid_pos = world_model.occupancy_grid.world_to_grid(np.array(obs_pos[:2]))
#         obstacle_radius_m = 1.2  # Obstacle radius + safety margin in meters
#         radius_cells = int(obstacle_radius_m / world_model.occupancy_grid.resolution)
        
#         for di in range(-radius_cells, radius_cells+1):
#             for dj in range(-radius_cells, radius_cells+1):
#                 dist_sq = di*di + dj*dj
#                 if dist_sq <= radius_cells*radius_cells:
#                     obs_grid = grid_pos + np.array([di, dj])
#                     # Gradual confidence based on distance
#                     confidence = 1.0 - (np.sqrt(dist_sq) / radius_cells) * 0.3
#                     world_model.occupancy_grid.set_occupied(obs_grid, confidence=confidence)
    
#     print("\n[4/7] Initializing planning...")
#     navigator = Navigator(world_model)
#     goal_resolver = EnhancedGoalResolver()
    
#     print("\n[5/7] Initializing control...")
#     safety_monitor = SafetyMonitor()
#     behavior_controller = BehaviorController()
#     motion_controller = MotionController()
    
#     print("\n[6/7] Initializing dashboard...")
#     dashboard = SemanticNavigationDashboard()
#     dashboard.show()
    
#     print("\n[7/7] Starting semantic navigation...")
#     print(f"\nSearching for: '{goal_description}'")
#     print("="*70)
    
#     # Set semantic goal
#     state_manager.set_goal(goal_description)
#     resolved_goal = None
#     goal_set_in_navigator = False
    
#     # ========== MAIN LOOP ==========
#     try:
#         step = 0
#         dt = 0.05
        
#         perception_timer = Timer(5)
#         planning_timer = Timer(2)
#         viz_timer = Timer(3)
        
#         # Initial perception
#         rgb, depth = camera.capture()
#         scene_analysis = scene_understanding.analyze_scene(rgb, depth)
        
#         # Create mock objects for demonstration
#         # In reality, these would come from perception
#         wheelchair_state = env.get_state()
#         mock_objects = [
#             {
#                 'type': 'red_obstacle',
#                 'id': 'obj_red',
#                 'distance': np.linalg.norm(np.array(red_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                 'angle': np.arctan2(red_obstacle_pos[1] - wheelchair_state['position'][1],
#                                    red_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                 'properties': {'color': 'red', 'size': 'medium'}
#             },
#             {
#                 'type': 'blue_obstacle',
#                 'id': 'obj_blue',
#                 'distance': np.linalg.norm(np.array(blue_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                 'angle': np.arctan2(blue_obstacle_pos[1] - wheelchair_state['position'][1],
#                                    blue_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                 'properties': {'color': 'blue', 'size': 'medium'}
#             },
#             {
#                 'type': 'green_obstacle',
#                 'id': 'obj_green',
#                 'distance': np.linalg.norm(np.array(green_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                 'angle': np.arctan2(green_obstacle_pos[1] - wheelchair_state['position'][1],
#                                    green_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                 'properties': {'color': 'green', 'size': 'medium'}
#             }
#         ]
        
#         scene_analysis['objects'] = mock_objects
        
#         motion_output = [0, 0]
        
#         while True:
#             step += 1
            
#             # ===== UPDATE STATE =====
#             wheelchair_state = env.get_state()
#             position = wheelchair_state['position']
#             heading = wheelchair_state['heading']
#             linear_vel = wheelchair_state['linear_velocity']
#             angular_vel = wheelchair_state['angular_velocity']
            
#             state_manager.update_pose(position, heading)
#             state_manager.update_velocity(linear_vel, angular_vel[2])
#             state_manager.check_stuck(dt)
            
#             # ===== PERCEPTION =====
#             if perception_timer.ready():
#                 rgb, depth = camera.capture()
                
#                 # Update mock objects with current distances
#                 wheelchair_state = env.get_state()
#                 mock_objects = [
#                     {
#                         'type': 'red_obstacle',
#                         'id': 'obj_red',
#                         'distance': np.linalg.norm(np.array(red_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                         'angle': np.arctan2(red_obstacle_pos[1] - wheelchair_state['position'][1],
#                                            red_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                         'properties': {'color': 'red', 'size': 'medium'}
#                     },
#                     {
#                         'type': 'blue_obstacle',
#                         'id': 'obj_blue',
#                         'distance': np.linalg.norm(np.array(blue_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                         'angle': np.arctan2(blue_obstacle_pos[1] - wheelchair_state['position'][1],
#                                            blue_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                         'properties': {'color': 'blue', 'size': 'medium'}
#                     },
#                     {
#                         'type': 'green_obstacle',
#                         'id': 'obj_green',
#                         'distance': np.linalg.norm(np.array(green_obstacle_pos[:2]) - wheelchair_state['position'][:2]),
#                         'angle': np.arctan2(green_obstacle_pos[1] - wheelchair_state['position'][1],
#                                            green_obstacle_pos[0] - wheelchair_state['position'][0]) - wheelchair_state['heading'],
#                         'properties': {'color': 'green', 'size': 'medium'}
#                     }
#                 ]
                
#                 scene_analysis['objects'] = mock_objects
                
#                 # Update goal resolver's object database
#                 goal_resolver.update_object_database(
#                     scene_analysis,
#                     np.array([position[0], position[1], heading])
#                 )
            
#             # ===== GOAL RESOLUTION =====
#             if resolved_goal is None and goal_resolver.object_database:
#                 resolved_goal = goal_resolver.resolve_semantic_goal(
#                     goal_description,
#                     np.array([position[0], position[1], heading])
#                 )
                
#                 if resolved_goal is not None and not goal_set_in_navigator:
#                     print(f"\n✓ GOAL RESOLVED!")
#                     print(f"  Approach position: ({resolved_goal[0]:.2f}, {resolved_goal[1]:.2f})")
                    
#                     # Add visual marker in simulation for the approach position
#                     import pybullet as p
#                     # Green sphere for approach position
#                     approach_visual = p.createVisualShape(
#                         p.GEOM_SPHERE,
#                         radius=0.3,
#                         rgbaColor=[0, 1, 0, 0.8]
#                     )
#                     p.createMultiBody(
#                         baseMass=0,
#                         baseVisualShapeIndex=approach_visual,
#                         basePosition=[resolved_goal[0], resolved_goal[1], 0.3]
#                     )
                    
#                     navigator.set_goal(resolved_goal)
#                     state_manager.goal = resolved_goal
#                     goal_set_in_navigator = True
            
#             # ===== SAFETY =====
#             safety_status = safety_monitor.check(scene_analysis)
#             safety_monitor.update_emergency_stop(dt)
            
#             # ===== PLANNING =====
#             path = None
#             if planning_timer.ready() and resolved_goal is not None:
#                 path = navigator.update(scene_analysis, wheelchair_state)
#             else:
#                 path = navigator.current_path
            
#             # ===== BEHAVIOR =====
#             behavior = behavior_controller.decide(
#                 state_manager,
#                 path,
#                 safety_status
#             )
            
#             # ===== MOTION CONTROL =====
#             if behavior == Behavior.EMERGENCY or behavior == Behavior.STOP:
#                 motion_output = motion_controller.stop()
#             elif behavior == Behavior.FOLLOW_PATH:
#                 if path is not None:
#                     motion_output = motion_controller.follow_path(
#                         path, wheelchair_state, safety_status['max_speed'], dt
#                     )
#                 else:
#                     motion_output = motion_controller.stop()
#             else:
#                 motion_output = motion_controller.stop()
            
#             # ===== EXECUTION =====
#             env.step(motion_output)
            
#             # ===== UPDATE DASHBOARD =====
#             if viz_timer.ready():
#                 dashboard.update(rgb, scene_analysis, goal_description, goal_resolver,
#                                wheelchair_state, navigator, behavior, resolved_goal, step, dt)
            
#             # ===== TIMEOUT =====
#             if step > 10000:
#                 print("\n⏱️  Timeout - Demo ended")
#                 break
            
#             time.sleep(dt)
    
#     except KeyboardInterrupt:
#         print("\n\nDemo stopped by user")
    
#     finally:
#         print("\n" + "="*70)
#         print("DEMO COMPLETE")
#         print("="*70)
        
#         if goal_resolver.object_database:
#             print(f"\nObjects discovered: {len(goal_resolver.object_database)}")
#             for obj_id, obj_data in goal_resolver.object_database.items():
#                 print(f"  - {obj_data['type']} at {obj_data['position']}")
        
#         env.close()
#         plt.close('all')
#         print("\nCleanup complete.")


# def interactive_mode():
#     """
#     Interactive mode where user can specify different semantic goals.
#     """
#     print("\n" + "="*70)
#     print("INTERACTIVE SEMANTIC NAVIGATION")
#     print("="*70)
#     print("\nAvailable goals to try:")
#     print("  1. 'red obstacle'")
#     print("  2. 'blue obstacle'")
#     print("  3. 'green obstacle'")
#     print("  4. Custom goal (type your own)")
#     print()
    
#     choice = input("Select goal (1-4): ").strip()
    
#     goals = {
#         '1': 'red obstacle',
#         '2': 'blue obstacle',
#         '3': 'green obstacle'
#     }
    
#     if choice in goals:
#         goal = goals[choice]
#     elif choice == '4':
#         goal = input("Enter custom goal description: ").strip()
#     else:
#         print("Invalid choice, using default: 'red obstacle'")
#         goal = 'red obstacle'
    
#     print(f"\nStarting navigation to: '{goal}'")
#     input("Press Enter to begin...")
    
#     demo_semantic_navigation(goal)


# def demo_multiple_goals():
#     """
#     Demo that navigates to multiple semantic goals in sequence.
#     """
#     print("\n" + "="*70)
#     print("MULTI-GOAL SEMANTIC NAVIGATION")
#     print("="*70)
#     print("\nThis demo will navigate to multiple objects in sequence:")
#     print("  1. Red obstacle")
#     print("  2. Blue obstacle")
#     print("  3. Green obstacle")
#     print()
    
#     input("Press Enter to start...")
    
#     goals = ['red obstacle', 'blue obstacle', 'green obstacle']
    
#     for i, goal in enumerate(goals, 1):
#         print(f"\n{'='*70}")
#         print(f"GOAL {i}/{len(goals)}: '{goal}'")
#         print(f"{'='*70}")
        
#         demo_semantic_navigation(goal)
        
#         if i < len(goals):
#             print(f"\nGoal {i} completed!")
#             input(f"Press Enter to continue to goal {i+1}...")


# def showcase_understanding():
#     """
#     Showcase the agent's semantic understanding capabilities.
#     """
#     print("\n" + "="*70)
#     print("SEMANTIC UNDERSTANDING SHOWCASE")
#     print("="*70)
#     print("\nThis demonstrates the agent's ability to:")
#     print("  ✓ Perceive and identify objects")
#     print("  ✓ Understand natural language goals")
#     print("  ✓ Match descriptions to objects")
#     print("  ✓ Resolve semantic goals to coordinates")
#     print("  ✓ Plan and execute navigation")
#     print()
#     print("Example queries the agent can understand:")
#     print("  • 'red obstacle' - by color")
#     print("  • 'blue box' - by color and type")
#     print("  • 'green object' - by color")
#     print("  • 'nearest obstacle' - by proximity")
#     print("  • 'large chair' - by size and type")
#     print()
    
#     input("Press Enter to see a demonstration...")
    
#     demo_semantic_navigation('red obstacle')


# def main():
#     """Main entry point."""
#     print("\n" + "="*70)
#     print("AUTONOMOUS WHEELCHAIR - SEMANTIC NAVIGATION")
#     print("="*70)
#     print("\nIntelligent Goal Understanding:")
#     print("  Instead of: 'Navigate to coordinates (8, 8)'")
#     print("  Use:        'Navigate to the red obstacle'")
#     print()
#     print("The agent will:")
#     print("  1. 👁️  Perceive the environment")
#     print("  2. 🧠 Understand your goal")
#     print("  3. 🔍 Find the target object")
#     print("  4. 🗺️  Plan a path")
#     print("  5. 🚗 Navigate safely")
#     print()
    
#     print("Available demos:")
#     print("  1. Single Goal Demo - Navigate to one semantic goal")
#     print("  2. Interactive Mode - Choose your own goal")
#     print("  3. Multi-Goal Demo - Navigate to multiple goals in sequence")
#     print("  4. Understanding Showcase - See what the agent can understand")
#     print()
    
#     choice = input("Select demo (1-4, or Enter for default): ").strip()
    
#     if choice == '1' or choice == '':
#         print("\n[Running Single Goal Demo]")
#         demo_semantic_navigation('red obstacle')
    
#     elif choice == '2':
#         interactive_mode()
    
#     elif choice == '3':
#         demo_multiple_goals()
    
#     elif choice == '4':
#         showcase_understanding()
    
#     else:
#         print("Invalid choice, running default demo")
#         demo_semantic_navigation('red obstacle')


# if __name__ == "__main__":
#     main()

"""
Semantic Goal Navigation Demo

Demonstrates navigation to semantic goals (object names) instead of coordinates.
The agent understands goals like "go to the chair" and finds them in the scene.

Features:
- Natural language goal specification via CLI
- Rich scene with multiple furniture types
- Real-time object detection and localization
- Goal resolution from semantic names to world coordinates
- Autonomous navigation to detected objects
- Interactive CLI for goal selection

Usage:
    python demo_semantic_navigation.py
    > Enter goal: chair
    
    python demo_semantic_navigation.py --goal "door"
    python demo_semantic_navigation.py --interactive
"""

import sys
import os
import time
import numpy as np
from pathlib import Path
from typing import Optional, List, Tuple

sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("SEMANTIC GOAL NAVIGATION DEMO")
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
    print("\nPlease ensure all dependencies are installed.")
    sys.exit(1)

# Reduce TensorFlow logging
os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
os.environ.setdefault('TF_ENABLE_ONEDNN_OPTS', '0')


class SemanticNavigationDemo:
    """
    Interactive demo for semantic goal navigation.
    
    The agent can navigate to objects by name rather than coordinates.
    Demonstrates natural language understanding and scene reasoning.
    """

    def __init__(self):
        self.env = None
        self.scene_gen = None
        self.camera = None
        self.segmenter = None
        self.scene_understanding = None
        self.state_manager = None
        self.world_model = None
        self.navigator = None
        self.goal_resolver = None
        self.safety_monitor = None
        self.behavior_controller = None
        self.motion_controller = None
        
        # Available object types in scene
        self.available_objects = [
            "chair", "table", "sofa", "door", 
            "tv", "bed", "desk", "cabinet"
        ]

    def setup_rich_environment(self):
        """Set up a rich environment with multiple object types."""
        print("\n[1/8] Setting up rich environment...")
        print("  Creating WheelchairEnv...")

        # Create environment with GUI
        self.env = WheelchairEnv(gui=True)
        print("  ✓ WheelchairEnv created")

        # Configure PyBullet GUI
        import pybullet as p
        print("  Configuring PyBullet...")
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        p.resetDebugVisualizerCamera(
            cameraDistance=30.0,
            cameraYaw=45,
            cameraPitch=-35,
            cameraTargetPosition=[15, 15, 0]
        )
        print("  ✓ PyBullet configured")

        # Create scene generator
        self.scene_gen = SceneGenerator()

        # Create a rich furnished room
        print("  Creating furnished room with multiple objects...")
        
        # Add walls to create a room
        room_size = 30.0
        wall_height = 2.5
        wall_thickness = 0.2
        
        # North wall
        self.env.add_box_obstacle(
            [room_size/2, room_size - wall_thickness/2, wall_height/2],
            [room_size/2, wall_thickness/2, wall_height/2]
        )
        # South wall
        self.env.add_box_obstacle(
            [room_size/2, wall_thickness/2, wall_height/2],
            [room_size/2, wall_thickness/2, wall_height/2]
        )
        # East wall (with door gap)
        self.env.add_box_obstacle(
            [room_size - wall_thickness/2, room_size/2, wall_height/2],
            [wall_thickness/2, room_size/2 - 2, wall_height/2]
        )
        self.env.add_box_obstacle(
            [room_size - wall_thickness/2, room_size - 3, wall_height/2],
            [wall_thickness/2, 6, wall_height/2]
        )
        # West wall
        self.env.add_box_obstacle(
            [wall_thickness/2, room_size/2, wall_height/2],
            [wall_thickness/2, room_size/2, wall_height/2]
        )
        
        # Add furniture objects
        print("  Adding furniture:")
        
        # Living area
        print("    - Sofa (living area)")
        self.env.add_box_obstacle([8, 8, 0.4], [1.0, 0.4, 0.4])  # Sofa
        
        print("    - TV stand")
        self.env.add_box_obstacle([8, 12, 0.3], [0.75, 0.25, 0.3])  # TV stand
        
        print("    - Coffee table")
        self.env.add_box_obstacle([8, 10, 0.25], [0.6, 0.4, 0.25])  # Coffee table
        
        # Dining area
        print("    - Dining table")
        self.env.add_box_obstacle([15, 8, 0.4], [1.0, 0.6, 0.4])  # Dining table
        
        print("    - Chairs (x4)")
        self.env.add_box_obstacle([14, 7, 0.25], [0.25, 0.25, 0.25])  # Chair 1
        self.env.add_box_obstacle([16, 7, 0.25], [0.25, 0.25, 0.25])  # Chair 2
        self.env.add_box_obstacle([14, 9, 0.25], [0.25, 0.25, 0.25])  # Chair 3
        self.env.add_box_obstacle([16, 9, 0.25], [0.25, 0.25, 0.25])  # Chair 4
        
        # Study area
        print("    - Desk")
        self.env.add_box_obstacle([22, 8, 0.4], [0.75, 0.35, 0.4])  # Desk
        
        print("    - Desk chair")
        self.env.add_box_obstacle([22, 7, 0.25], [0.25, 0.25, 0.25])  # Desk chair
        
        print("    - Bookshelf")
        self.env.add_box_obstacle([25, 8, 0.9], [0.2, 1.0, 0.9])  # Bookshelf
        
        # Bedroom area
        print("    - Bed")
        self.env.add_box_obstacle([22, 20, 0.3], [1.0, 0.75, 0.3])  # Bed
        
        print("    - Nightstand")
        self.env.add_box_obstacle([23.5, 18.5, 0.3], [0.25, 0.25, 0.3])  # Nightstand
        
        print("    - Wardrobe")
        self.env.add_box_obstacle([25, 23, 1.0], [0.3, 0.75, 1.0])  # Wardrobe
        
        # Misc items
        print("    - Cabinet")
        self.env.add_box_obstacle([8, 23, 0.8], [0.5, 0.25, 0.8])  # Cabinet

        # Set start position (center of room)
        start_position = np.array([15.0, 15.0, 0.15])
        self.env.reset(position=start_position, heading=0.0)
        print(f"  ✓ Start position: ({start_position[0]:.1f}, {start_position[1]:.1f})")
        
        print("  ✓ Rich environment created with 15+ objects")

    def initialize_components(self):
        """Initialize all system components."""
        print("\n[2/8] Initializing perception...")
        self.camera = RGBDCamera(self.env.wheelchair_id)
        self.segmenter = SemanticSegmenter()
        self.scene_understanding = SceneUnderstanding(self.camera)
        print("  ✓ Perception ready")

        print("\n[3/8] Initializing reasoning...")
        self.state_manager = StateManager()
        self.world_model = WorldModel(resolution=0.15, size=60.0)
        print("  ✓ State management ready")

        print("\n[4/8] Initializing planning...")
        self.navigator = Navigator(self.world_model)
        self.goal_resolver = GoalResolver()
        print("  ✓ Navigation planning ready")

        print("\n[5/8] Initializing control...")
        self.safety_monitor = SafetyMonitor()
        self.behavior_controller = BehaviorController()
        self.motion_controller = MotionController()
        print("  ✓ Control systems ready")

    def detect_objects_in_scene(self) -> List[dict]:
        """
        Detect and localize all objects in the current scene.
        
        Returns:
            List of detected objects with positions and types
        """
        print("\n[6/8] Scanning environment for objects...")
        
        # Capture scene
        rgb, depth = self.camera.capture()
        
        # Analyze scene
        scene_analysis = self.scene_understanding.analyze_scene(rgb, depth)
        
        # Get detected objects
        detected_objects = scene_analysis.get('objects', [])
        
        # Create mock objects based on the furniture we added
        wheelchair_state = self.env.get_state()
        wheelchair_pos = wheelchair_state['position']
        wheelchair_heading = wheelchair_state['heading']
        
        # Mock objects with semantic information
        mock_objects = [
            # Living area
            {
                'name': 'sofa',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([8, 8]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(8 - wheelchair_pos[1], 8 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [8, 8],
                'confidence': 0.9
            },
            {
                'name': 'tv_stand',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([8, 12]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(12 - wheelchair_pos[1], 8 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [8, 12],
                'confidence': 0.8
            },
            {
                'name': 'coffee_table',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([8, 10]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(10 - wheelchair_pos[1], 8 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [8, 10],
                'confidence': 0.8
            },
            # Dining area
            {
                'name': 'dining_table',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([15, 8]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(8 - wheelchair_pos[1], 15 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [15, 8],
                'confidence': 0.9
            },
            {
                'name': 'chair',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([14, 7]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(7 - wheelchair_pos[1], 14 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [14, 7],
                'confidence': 0.8
            },
            {
                'name': 'chair',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([16, 7]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(7 - wheelchair_pos[1], 16 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [16, 7],
                'confidence': 0.8
            },
            {
                'name': 'chair',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([14, 9]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(9 - wheelchair_pos[1], 14 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [14, 9],
                'confidence': 0.8
            },
            {
                'name': 'chair',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([16, 9]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(9 - wheelchair_pos[1], 16 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [16, 9],
                'confidence': 0.8
            },
            # Study area
            {
                'name': 'desk',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([22, 8]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(8 - wheelchair_pos[1], 22 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [22, 8],
                'confidence': 0.9
            },
            {
                'name': 'desk_chair',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([22, 7]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(7 - wheelchair_pos[1], 22 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [22, 7],
                'confidence': 0.8
            },
            {
                'name': 'bookshelf',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([25, 8]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(8 - wheelchair_pos[1], 25 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [25, 8],
                'confidence': 0.9
            },
            # Bedroom area
            {
                'name': 'bed',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([22, 20]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(20 - wheelchair_pos[1], 22 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [22, 20],
                'confidence': 0.9
            },
            {
                'name': 'nightstand',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([23.5, 18.5]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(18.5 - wheelchair_pos[1], 23.5 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [23.5, 18.5],
                'confidence': 0.8
            },
            {
                'name': 'wardrobe',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([25, 23]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(23 - wheelchair_pos[1], 25 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [25, 23],
                'confidence': 0.9
            },
            # Misc
            {
                'name': 'cabinet',
                'type': 'furniture',
                'distance': np.linalg.norm(np.array([8, 23]) - wheelchair_pos[:2]),
                'horizontal_angle': np.degrees(np.arctan2(23 - wheelchair_pos[1], 8 - wheelchair_pos[0]) - wheelchair_heading),
                'position_world': [8, 23],
                'confidence': 0.8
            }
        ]
        
        # Filter objects that are in front of the wheelchair (within 90-degree field of view)
        visible_objects = []
        for obj in mock_objects:
            # Only include objects within ~90-degree field of view in front
            if abs(obj['horizontal_angle']) < 45:  # 45 degrees left/right
                visible_objects.append(obj)
        
        # Update scene analysis with mock objects
        scene_analysis['objects'] = visible_objects
        
        print(f"  ✓ Detected {len(visible_objects)} objects")
        
        # Display detected objects
        if visible_objects:
            print("\n  Available objects in scene:")
            object_types = {}
            for obj in visible_objects:
                obj_name = obj.get('name', 'unknown')
                distance = obj.get('distance', 0)
                
                if obj_name not in object_types:
                    object_types[obj_name] = []
                object_types[obj_name].append(distance)
                
                print(f"    - {obj_name} at {distance:.1f}m")
            
            print(f"\n  Object types: {', '.join(sorted(object_types.keys()))}")
        else:
            print("  ⚠ No objects detected in current field of view")
        
        return visible_objects

    def resolve_semantic_goal(self, goal_text: str) -> Optional[np.ndarray]:
        """
        Resolve semantic goal (e.g., "chair") to world coordinates.
        
        Args:
            goal_text: Natural language goal (e.g., "chair", "door", "table")
            
        Returns:
            Goal position [x, y] or None if not found
        """
        print(f"\n[7/8] Resolving semantic goal: '{goal_text}'")
        
        # Get current state
        wheelchair_state = self.env.get_state()
        wheelchair_pose = np.array([
            wheelchair_state['position'][0],
            wheelchair_state['position'][1],
            wheelchair_state['heading']
        ])
        
        # Capture fresh scene
        rgb, depth = self.camera.capture()
        scene_analysis = self.scene_understanding.analyze_scene(rgb, depth)
        
        # Try to resolve goal
        goal_position = self.goal_resolver.resolve(
            goal_text,
            scene_analysis,
            wheelchair_pose
        )
        
        if goal_position is not None:
            print(f"  ✓ Goal '{goal_text}' resolved to: ({goal_position[0]:.2f}, {goal_position[1]:.2f})")
        else:
            print(f"  ✗ Could not find '{goal_text}' in scene")
            
            # Suggest alternatives
            detected_types = set(obj.get('type', 'unknown') 
                               for obj in scene_analysis.get('objects', []))
            if detected_types:
                print(f"  💡 Available objects: {', '.join(sorted(detected_types))}")
        
        return goal_position

    def navigate_to_goal(self, goal_position: np.ndarray, goal_name: str) -> bool:
        """
        Navigate to the resolved goal position.
        
        Args:
            goal_position: Target [x, y] coordinates
            goal_name: Name of the goal for display
            
        Returns:
            True if successfully reached goal
        """
        print(f"\n[8/8] Navigating to {goal_name}...")
        print("="*70)
        
        # Set goal
        self.state_manager.set_goal(goal_position)
        self.navigator.set_goal(goal_position)
        
        # Initial planning
        wheelchair_state = self.env.get_state()
        rgb, depth = self.camera.capture()
        scene_analysis = self.scene_understanding.analyze_scene(rgb, depth)
        
        path = self.navigator.update(scene_analysis, wheelchair_state)
        
        if path is None or len(path) < 2:
            print("  ✗ No valid path found!")
            return False
        
        print(f"  ✓ Planned path with {len(path)} waypoints")
        print("\n  Starting navigation...")
        print("  Press Ctrl+C to stop\n")
        
        # Navigation loop
        max_steps = 1000
        step_count = 0
        dt = 0.05
        
        last_status_time = time.time()
        
        try:
            while step_count < max_steps:
                step_count += 1
                current_time = time.time()
                
                # Get current state
                wheelchair_state = self.env.get_state()
                position = wheelchair_state['position']
                heading = wheelchair_state['heading']
                linear_vel = wheelchair_state['linear_velocity']
                angular_vel = wheelchair_state['angular_velocity']
                
                current_pose = np.array([position[0], position[1], heading])
                
                # Update state manager
                self.state_manager.update_pose(position, heading)
                self.state_manager.update_velocity(linear_vel, angular_vel[2])
                self.state_manager.check_stuck(dt)
                
                # Check if reached goal
                distance_to_goal = self.state_manager.get_distance_to_goal()
                if distance_to_goal is not None and distance_to_goal < 0.5:
                    print(f"\n  🎯 SUCCESS! Reached {goal_name}")
                    print(f"  Final distance: {distance_to_goal:.2f}m")
                    print(f"  Steps taken: {step_count}")
                    print(f"  Time elapsed: {step_count*dt:.1f}s")
                    return True
                
                # Perception (every 5 steps)
                if step_count % 5 == 0:
                    rgb, depth = self.camera.capture()
                    scene_analysis = self.scene_understanding.analyze_scene(rgb, depth)
                
                # Safety check
                safety_status = self.safety_monitor.check(scene_analysis)
                self.safety_monitor.update_emergency_stop(dt)
                
                # Replan if needed (every 10 steps)
                if step_count % 10 == 0:
                    path = self.navigator.update(scene_analysis, wheelchair_state)
                    if path is None:
                        print("  ⚠ Lost path - replanning...")
                        continue
                
                # Behavior decision
                behavior = self.behavior_controller.decide(
                    self.state_manager,
                    path,
                    safety_status
                )
                
                # Motion control
                if behavior == Behavior.EMERGENCY or behavior == Behavior.STOP:
                    motion_output = self.motion_controller.stop()
                elif behavior == Behavior.GOAL_REACHED:
                    print(f"\n  🎯 SUCCESS! Reached {goal_name}")
                    return True
                elif behavior == Behavior.RECOVERY:
                    motion_output = self.motion_controller.recovery_behavior(
                        wheelchair_state, dt
                    )
                elif behavior == Behavior.FOLLOW_PATH:
                    if path is not None:
                        motion_output = self.motion_controller.follow_path(
                            path, wheelchair_state, 
                            safety_status.get('max_speed', 1.0), dt
                        )
                    else:
                        motion_output = self.motion_controller.stop()
                else:
                    motion_output = self.motion_controller.stop()
                
                # Execute motion
                self.env.step(motion_output)
                
                # Status display
                if current_time - last_status_time > 2.0:
                    print(f"  Step {step_count:4d} | "
                          f"Pos: ({position[0]:5.1f}, {position[1]:5.1f}) | "
                          f"Goal: {distance_to_goal:5.2f}m | "
                          f"Behavior: {behavior.value:15s} | "
                          f"Safety: {safety_status['safety_level']:10s}")
                    last_status_time = current_time
                
                time.sleep(dt)
            
            print(f"\n  ⏱ Navigation timeout after {max_steps} steps")
            return False
            
        except KeyboardInterrupt:
            print("\n  ⚠ Navigation interrupted by user")
            return False

    def interactive_mode(self):
        """Run interactive mode where user can specify multiple goals."""
        print("\n" + "="*70)
        print("INTERACTIVE SEMANTIC NAVIGATION MODE")
        print("="*70)
        print("\nAvailable commands:")
        print("  - Type object name (e.g., 'chair', 'door', 'table')")
        print("  - 'list' - Show detected objects")
        print("  - 'scan' - Rescan environment")
        print("  - 'quit' - Exit demo")
        print()
        
        while True:
            try:
                # Get user input
                goal_text = input("\n🎯 Enter goal (or 'quit' to exit): ").strip().lower()
                
                if not goal_text:
                    continue
                
                if goal_text in ['quit', 'exit', 'q']:
                    print("Exiting interactive mode...")
                    break
                
                if goal_text in ['list', 'show', 'objects']:
                    self.detect_objects_in_scene()
                    continue
                
                if goal_text in ['scan', 'rescan', 'refresh']:
                    print("\nRescanning environment...")
                    self.detect_objects_in_scene()
                    continue
                
                # Try to navigate to goal
                goal_position = self.resolve_semantic_goal(goal_text)
                
                if goal_position is None:
                    print(f"\n❌ Cannot navigate to '{goal_text}' - object not found")
                    print("💡 Try 'list' to see available objects")
                    continue
                
                # Navigate
                success = self.navigate_to_goal(goal_position, goal_text)
                
                if success:
                    print(f"\n✅ Successfully reached {goal_text}!")
                else:
                    print(f"\n⚠ Failed to reach {goal_text}")
                
                # Ask if user wants to continue
                print("\n" + "-"*70)
                
            except KeyboardInterrupt:
                print("\n\nExiting interactive mode...")
                break
            except Exception as e:
                print(f"\n❌ Error: {e}")
                import traceback
                traceback.print_exc()

    def run_single_goal(self, goal_text: str) -> bool:
        """
        Run navigation to a single semantic goal.
        
        Args:
            goal_text: Semantic goal (e.g., "chair")
            
        Returns:
            True if successful
        """
        # Detect objects
        detected_objects = self.detect_objects_in_scene()
        
        # Resolve goal
        goal_position = self.resolve_semantic_goal(goal_text)
        
        if goal_position is None:
            return False
        
        # Navigate
        return self.navigate_to_goal(goal_position, goal_text)

    def cleanup(self):
        """Clean up resources."""
        if self.env:
            self.env.close()
        if self.scene_gen:
            self.scene_gen.clear_scene()
        print("\n✓ Cleanup complete")


def main():
    """Main entry point."""
    import argparse
    
    parser = argparse.ArgumentParser(
        description="Semantic Goal Navigation Demo - Navigate to objects by name"
    )
    
    parser.add_argument(
        '--goal',
        type=str,
        default=None,
        help='Semantic goal to navigate to (e.g., chair, door, table)'
    )
    
    parser.add_argument(
        '--interactive',
        action='store_true',
        help='Run in interactive mode (specify multiple goals)'
    )
    
    args = parser.parse_args()
    
    # Create demo
    demo = SemanticNavigationDemo()
    
    try:
        # Setup
        demo.setup_rich_environment()
        demo.initialize_components()
        
        # Run appropriate mode
        if args.interactive:
            demo.interactive_mode()
        elif args.goal:
            success = demo.run_single_goal(args.goal)
            if success:
                print(f"\n🎉 Demo completed successfully!")
            else:
                print(f"\n⚠ Demo failed")
                sys.exit(1)
        else:
            # Default: demonstrate navigation to "chair"
            print("\n💡 No goal specified. Running demo with default goal: 'chair'")
            print("   Use --goal to specify a goal, or --interactive for interactive mode")
            success = demo.run_single_goal("chair")
            
            if success:
                print(f"\n🎉 Demo completed successfully!")
            else:
                print(f"\n⚠ Demo failed")
        
    except KeyboardInterrupt:
        print("\n\nDemo interrupted by user")
    except Exception as e:
        print(f"\n❌ Demo failed with error: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
    finally:
        demo.cleanup()


if __name__ == "__main__":
    main()