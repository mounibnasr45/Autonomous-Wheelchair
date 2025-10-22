"""
Color-Based Goal Navigation Demo

Simple demo where the wheelchair navigates to colored objects.
User specifies a color (red, blue, green, yellow) and the system
finds and navigates to that colored object.

Usage:
    python demo_color_navigation.py --color red
    python demo_color_navigation.py --color blue --interactive
"""

import sys
import os
import time
import numpy as np
from pathlib import Path
from typing import Optional, Tuple, List

sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("COLOR-BASED GOAL NAVIGATION DEMO")
print("=" * 70)
print()

# Import components
try:
    from simulation import WheelchairEnv, RGBDCamera
    from reasoning import WorldModel, StateManager
    from planning import Navigator
    from control import SafetyMonitor, BehaviorController, Behavior, MotionController

    print("[OK] All modules imported successfully")
except ImportError as e:
    print(f"[ERROR] Import error: {e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
os.environ.setdefault('TF_ENABLE_ONEDNN_OPTS', '0')

import pybullet as p


class ColorBasedNavigationDemo:
    """
    Simple navigation demo using color detection.
    
    The wheelchair navigates to colored boxes placed in the environment.
    Color detection is done via simple RGB thresholding - no deep learning needed.
    """

    # Color definitions (RGB tuples for PyBullet)
    COLORS = {
        'red': [1, 0, 0, 1],
        'green': [0, 1, 0, 1],
        'blue': [0, 0, 1, 1],
        'yellow': [1, 1, 0, 1],
        'cyan': [0, 1, 1, 1],
        'magenta': [1, 0, 1, 1],
        'orange': [1, 0.5, 0, 1],
        'purple': [0.5, 0, 0.5, 1]
    }

    def __init__(self):
        self.env = None
        self.camera = None
        self.state_manager = None
        self.world_model = None
        self.navigator = None
        self.safety_monitor = None
        self.behavior_controller = None
        self.motion_controller = None
        
        # Store colored object positions
        self.colored_objects = {}  # {color: [x, y]}

    def setup_environment(self):
        """Create environment with colored target objects."""
        print("\n[1/6] Setting up environment with colored objects...")
        
        # Create environment
        self.env = WheelchairEnv(gui=True)
        print("  ✓ WheelchairEnv created")
        
        # Configure PyBullet view
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        p.resetDebugVisualizerCamera(
            cameraDistance=25.0,
            cameraYaw=45,
            cameraPitch=-35,
            cameraTargetPosition=[10, 10, 0]
        )
        print("  ✓ Camera configured")
        
        # Create room boundaries (20x20m)
        room_size = 20.0
        wall_height = 2.0
        wall_thickness = 0.3
        
        # Add walls (gray)
        wall_color = [0.5, 0.5, 0.5, 1]
        
        # North wall
        wall_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[room_size/2, wall_thickness/2, wall_height/2]
            ),
            baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_BOX, halfExtents=[room_size/2, wall_thickness/2, wall_height/2],
                rgbaColor=wall_color
            ),
            basePosition=[room_size/2, room_size - wall_thickness/2, wall_height/2]
        )
        
        # South wall
        wall_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[room_size/2, wall_thickness/2, wall_height/2]
            ),
            baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_BOX, halfExtents=[room_size/2, wall_thickness/2, wall_height/2],
                rgbaColor=wall_color
            ),
            basePosition=[room_size/2, wall_thickness/2, wall_height/2]
        )
        
        # East wall
        wall_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[wall_thickness/2, room_size/2, wall_height/2]
            ),
            baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_BOX, halfExtents=[wall_thickness/2, room_size/2, wall_height/2],
                rgbaColor=wall_color
            ),
            basePosition=[room_size - wall_thickness/2, room_size/2, wall_height/2]
        )
        
        # West wall
        wall_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[wall_thickness/2, room_size/2, wall_height/2]
            ),
            baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_BOX, halfExtents=[wall_thickness/2, room_size/2, wall_height/2],
                rgbaColor=wall_color
            ),
            basePosition=[wall_thickness/2, room_size/2, wall_height/2]
        )
        
        print("  ✓ Room created (20m x 20m)")
        
        # Add colored target boxes (larger and taller for visibility)
        print("  Adding colored target objects:")
        box_size = [0.6, 0.6, 0.8]  # Wider and taller boxes
        
        targets = [
            ('red', [5, 5]),
            ('green', [15, 5]),
            ('blue', [5, 15]),
            ('yellow', [15, 15]),
            ('cyan', [10, 5]),
            ('magenta', [5, 10]),
            ('orange', [15, 10]),
            ('purple', [10, 15])
        ]
        
        for color_name, position in targets:
            color_rgba = self.COLORS[color_name]
            
            box_id = p.createMultiBody(
                baseMass=0,
                baseCollisionShapeIndex=p.createCollisionShape(
                    p.GEOM_BOX, halfExtents=[box_size[0]/2, box_size[1]/2, box_size[2]/2]
                ),
                baseVisualShapeIndex=p.createVisualShape(
                    p.GEOM_BOX, halfExtents=[box_size[0]/2, box_size[1]/2, box_size[2]/2],
                    rgbaColor=color_rgba
                ),
                basePosition=[position[0], position[1], box_size[2]/2]
            )
            
            self.colored_objects[color_name] = position
            print(f"    - {color_name.upper()} box at ({position[0]}, {position[1]})")
        
        # Set wheelchair start position (center of room)
        start_pos = [10.0, 10.0, 0.15]
        self.env.reset(position=start_pos, heading=0.0)
        print(f"  ✓ Wheelchair start: ({start_pos[0]}, {start_pos[1]})")
        
        print(f"  ✓ Environment ready with {len(self.colored_objects)} colored targets")

    def initialize_components(self):
        """Initialize navigation components."""
        print("\n[2/6] Initializing components...")
        
        # Camera
        self.camera = RGBDCamera(self.env.wheelchair_id)
        print("  ✓ Camera ready")
        
        # State management
        self.state_manager = StateManager()
        print("  ✓ State manager ready")
        
        # World model
        self.world_model = WorldModel(resolution=0.2, size=40.0)
        print("  ✓ World model ready")
        
        # Navigator
        self.navigator = Navigator(self.world_model)
        print("  ✓ Navigator ready")
        
        # Control
        self.safety_monitor = SafetyMonitor()
        self.behavior_controller = BehaviorController()
        self.motion_controller = MotionController()
        print("  ✓ Control systems ready")

    def detect_color_in_image(self, rgb_image: np.ndarray, target_color: str) -> Optional[Tuple[float, float]]:
        """
        Detect target color in RGB image and return direction to it.
        
        Args:
            rgb_image: RGB image (H, W, 3)
            target_color: Color name to detect
            
        Returns:
            (horizontal_angle, distance) or None if not found
        """
        if target_color not in self.COLORS:
            return None
        
        # Get target color (RGB, 0-1 range)
        target_rgb = np.array(self.COLORS[target_color][:3])
        
        # Convert image to float 0-1 range
        img_float = rgb_image.astype(np.float32) / 255.0
        
        # Calculate color distance for each pixel
        color_diff = np.linalg.norm(img_float - target_rgb, axis=2)
        
        # Threshold to find matching pixels (generous threshold)
        threshold = 0.3
        color_mask = color_diff < threshold
        
        # Find pixels of target color
        y_coords, x_coords = np.where(color_mask)
        
        if len(x_coords) == 0:
            return None
        
        # Calculate centroid of detected color
        centroid_x = np.mean(x_coords)
        centroid_y = np.mean(y_coords)
        
        # Calculate horizontal angle (assuming 69° FOV, 640 pixel width)
        image_width = rgb_image.shape[1]
        image_center_x = image_width / 2
        
        # Pixel offset from center
        pixel_offset = centroid_x - image_center_x
        
        # Convert to angle (69° FOV)
        fov_horizontal = 69.0  # degrees
        horizontal_angle = (pixel_offset / image_width) * fov_horizontal
        
        # Estimate distance from size of detection
        detection_area = np.sum(color_mask)
        # Rough inverse relationship: larger area = closer
        # This is a simplified heuristic
        if detection_area > 1000:
            distance = 2.0
        elif detection_area > 500:
            distance = 3.0
        elif detection_area > 100:
            distance = 5.0
        else:
            distance = 8.0
        
        return (horizontal_angle, distance)

    def find_colored_target(self, color: str) -> Optional[np.ndarray]:
        """
        Find position of colored target using camera.
        
        Args:
            color: Color name to find
            
        Returns:
            Target position [x, y] or None if not found
        """
        print(f"\n[3/6] Searching for {color.upper()} target...")
        
        # We know the position from setup, but let's verify with vision
        if color not in self.colored_objects:
            print(f"  ✗ Color '{color}' not available")
            print(f"  Available colors: {', '.join(self.colored_objects.keys())}")
            return None
        
        # Get known position
        target_pos = self.colored_objects[color]
        print(f"  ✓ {color.upper()} target located at ({target_pos[0]}, {target_pos[1]})")
        
        # Verify with camera
        rgb, depth = self.camera.capture()
        detection = self.detect_color_in_image(rgb, color)
        
        if detection:
            angle, distance = detection
            print(f"  ✓ Visual confirmation: {angle:.1f}° offset, ~{distance:.1f}m away")
        else:
            print(f"  ℹ Target not in current field of view")
        
        return np.array(target_pos)

    def update_occupancy_from_camera(self):
        """Update occupancy grid from depth camera."""
        wheelchair_state = self.env.get_state()
        position = wheelchair_state['position']
        heading = wheelchair_state['heading']
        
        # Capture depth
        rgb, depth = self.camera.capture()
        
        # Update world model (simplified - mark obstacles)
        # In real system, would process depth image properly
        # Here we just mark known wall positions as occupied
        
        # Mark room boundaries as occupied
        room_size = 20.0
        resolution = self.world_model.occupancy_grid.resolution
        
        # This is simplified - just mark outer walls
        for x in np.arange(0, room_size, resolution):
            grid_pos = self.world_model.occupancy_grid.world_to_grid(np.array([x, 0.0]))
            self.world_model.occupancy_grid.set_occupied(grid_pos, confidence=0.9)
            
            grid_pos = self.world_model.occupancy_grid.world_to_grid(np.array([x, room_size]))
            self.world_model.occupancy_grid.set_occupied(grid_pos, confidence=0.9)
        
        for y in np.arange(0, room_size, resolution):
            grid_pos = self.world_model.occupancy_grid.world_to_grid(np.array([0.0, y]))
            self.world_model.occupancy_grid.set_occupied(grid_pos, confidence=0.9)
            
            grid_pos = self.world_model.occupancy_grid.world_to_grid(np.array([room_size, y]))
            self.world_model.occupancy_grid.set_occupied(grid_pos, confidence=0.9)

    def navigate_to_target(self, target_position: np.ndarray, color_name: str) -> bool:
        """
        Navigate to the target position.
        
        Args:
            target_position: Target [x, y] coordinates
            color_name: Name of color for display
            
        Returns:
            True if successfully reached target
        """
        print(f"\n[4/6] Planning path to {color_name.upper()} target...")
        
        # Set goal
        self.state_manager.set_goal(target_position)
        self.navigator.set_goal(target_position)
        
        # Update occupancy map
        self.update_occupancy_from_camera()
        
        # Plan initial path
        wheelchair_state = self.env.get_state()
        path = self.world_model.plan_path(
            wheelchair_state['position'][:2],
            target_position
        )
        
        if path is None or len(path) < 2:
            print("  ✗ No valid path found!")
            return False
        
        print(f"  ✓ Path planned with {len(path)} waypoints")
        
        print(f"\n[5/6] Navigating to {color_name.upper()} target...")
        print("="*70)
        print("  Press Ctrl+C to stop\n")
        
        # Navigation loop
        max_steps = 2000
        step_count = 0
        dt = 0.05
        last_status_time = time.time()
        
        try:
            while step_count < max_steps:
                step_count += 1
                current_time = time.time()
                
                # Get state
                wheelchair_state = self.env.get_state()
                position = wheelchair_state['position']
                heading = wheelchair_state['heading']
                linear_vel = wheelchair_state['linear_velocity']
                angular_vel = wheelchair_state['angular_velocity']
                
                # Update state manager
                self.state_manager.update_pose(position, heading)
                self.state_manager.update_velocity(linear_vel, angular_vel[2])
                
                # Check if reached goal
                distance_to_goal = self.state_manager.get_distance_to_goal()
                if distance_to_goal is not None and distance_to_goal < 0.8:
                    print(f"\n  🎯 SUCCESS! Reached {color_name.upper()} target!")
                    print(f"  Final distance: {distance_to_goal:.2f}m")
                    print(f"  Steps taken: {step_count}")
                    print(f"  Time elapsed: {step_count*dt:.1f}s")
                    return True
                
                # Simple safety check (from camera depth)
                rgb, depth = self.camera.capture()
                min_depth = np.min(depth[depth > 0.1])  # Ignore zero values
                
                safety_status = {
                    'safety_level': 'SAFE' if min_depth > 2.0 else 'CAUTION' if min_depth > 1.0 else 'DANGER',
                    'min_obstacle_distance': float(min_depth),
                    'max_speed': 2.0 if min_depth > 2.0 else 1.0 if min_depth > 1.0 else 0.5
                }
                
                # Replan periodically
                if step_count % 20 == 0:
                    self.update_occupancy_from_camera()
                    path = self.world_model.plan_path(
                        wheelchair_state['position'][:2],
                        target_position
                    )
                
                # Behavior decision
                if path is None or len(path) < 2:
                    behavior = Behavior.STOP
                elif distance_to_goal < 0.8:
                    behavior = Behavior.GOAL_REACHED
                else:
                    behavior = Behavior.FOLLOW_PATH
                
                # Motion control
                if behavior == Behavior.STOP:
                    motion_output = self.motion_controller.stop()
                elif behavior == Behavior.GOAL_REACHED:
                    print(f"\n  🎯 Reached {color_name.upper()} target!")
                    return True
                elif behavior == Behavior.FOLLOW_PATH:
                    motion_output = self.motion_controller.follow_path(
                        path, wheelchair_state,
                        safety_status['max_speed'], dt
                    )
                else:
                    motion_output = self.motion_controller.stop()
                
                # Execute
                self.env.step(motion_output)
                
                # Status update
                if current_time - last_status_time > 2.0:
                    print(f"  Step {step_count:4d} | "
                          f"Pos: ({position[0]:5.1f}, {position[1]:5.1f}) | "
                          f"Goal: {distance_to_goal:5.2f}m | "
                          f"Safety: {safety_status['safety_level']:8s}")
                    last_status_time = current_time
                
                time.sleep(dt)
            
            print(f"\n  ⏱ Navigation timeout after {max_steps} steps")
            return False
            
        except KeyboardInterrupt:
            print("\n  ⚠ Navigation interrupted by user")
            return False

    def run_single_goal(self, color: str) -> bool:
        """Run navigation to single colored target."""
        # Find target
        target_pos = self.find_colored_target(color)
        if target_pos is None:
            return False
        
        # Navigate
        return self.navigate_to_target(target_pos, color)

    def interactive_mode(self):
        """Interactive mode for multiple goals."""
        print("\n" + "="*70)
        print("INTERACTIVE COLOR NAVIGATION MODE")
        print("="*70)
        print("\nAvailable colors:")
        for color in self.colored_objects.keys():
            print(f"  - {color}")
        print("\nCommands:")
        print("  - Type color name (e.g., 'red', 'blue')")
        print("  - 'list' - Show available colors")
        print("  - 'quit' - Exit")
        print()
        
        while True:
            try:
                color = input("\n🎨 Enter color (or 'quit'): ").strip().lower()
                
                if not color:
                    continue
                
                if color in ['quit', 'exit', 'q']:
                    print("Exiting...")
                    break
                
                if color in ['list', 'show']:
                    print("\nAvailable colors:")
                    for c in self.colored_objects.keys():
                        pos = self.colored_objects[c]
                        print(f"  - {c.upper()} at ({pos[0]}, {pos[1]})")
                    continue
                
                # Navigate
                success = self.run_single_goal(color)
                
                if success:
                    print(f"\n✅ Successfully reached {color.upper()}!")
                else:
                    print(f"\n⚠ Failed to reach {color.upper()}")
                
                print("\n" + "-"*70)
                
            except KeyboardInterrupt:
                print("\n\nExiting...")
                break
            except Exception as e:
                print(f"\n❌ Error: {e}")
                import traceback
                traceback.print_exc()

    def cleanup(self):
        """Clean up resources."""
        if self.env:
            self.env.close()
        print("\n[6/6] Cleanup complete")


def main():
    """Main entry point."""
    import argparse
    
    parser = argparse.ArgumentParser(
        description="Color-Based Navigation Demo - Navigate to colored targets"
    )
    
    parser.add_argument(
        '--color',
        type=str,
        default=None,
        help='Target color (red, green, blue, yellow, cyan, magenta, orange, purple)'
    )
    
    parser.add_argument(
        '--interactive',
        action='store_true',
        help='Run in interactive mode (multiple goals)'
    )
    
    args = parser.parse_args()
    
    # Create demo
    demo = ColorBasedNavigationDemo()
    
    try:
        # Setup
        demo.setup_environment()
        demo.initialize_components()
        
        # Run
        if args.interactive:
            demo.interactive_mode()
        elif args.color:
            success = demo.run_single_goal(args.color)
            if success:
                print(f"\n🎉 Demo completed successfully!")
            else:
                print(f"\n⚠ Demo failed")
                sys.exit(1)
        else:
            # Default: red
            print("\n💡 No color specified. Running demo with default color: RED")
            print("   Use --color <color> to specify a color")
            print("   Use --interactive for interactive mode")
            success = demo.run_single_goal("red")
            
            if success:
                print(f"\n🎉 Demo completed successfully!")
            else:
                print(f"\n⚠ Demo failed")
        
    except KeyboardInterrupt:
        print("\n\nDemo interrupted by user")
    except Exception as e:
        print(f"\n❌ Demo failed: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
    finally:
        demo.cleanup()


if __name__ == "__main__":
    main()