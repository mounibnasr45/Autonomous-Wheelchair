"""
Semantic Goal Navigation Demo

Demonstrates navigation to semantic goals (object names) instead of coordinates.
The agent understands goals like "go to the chair" and finds them in the scene.

Features:
- Semantic goal specification ("chair", "table", "sofa", "door")
- Scene understanding with object detection
- Goal resolution from names to coordinates
- Autonomous navigation to found objects
"""

import sys
import os
import time
import numpy as np
from pathlib import Path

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


class SemanticGoalDemo:
    """
    Demo for semantic goal navigation.

    Shows how the agent can navigate to objects by name rather than coordinates.
    """

    def __init__(self):
        self.env = None
        self.scene_gen = None
        self.camera = None
        self.scene_understanding = None
        self.state_manager = None
        self.navigator = None
        self.goal_resolver = None
        self.safety_monitor = None
        self.behavior_controller = None
        self.motion_controller = None

    def setup_environment(self):
        """Set up the simulation environment with furniture."""
        print("\n[1/8] Setting up environment...")
        print("  Creating WheelchairEnv...")

        # Create environment
        self.env = WheelchairEnv(gui=True)  # Enable GUI for visualization
        print("  ✓ WheelchairEnv created")

        # Configure PyBullet GUI
        import pybullet as p
        print("  Configuring PyBullet...")
        # Keep GUI enabled for visualization
        p.resetDebugVisualizerCamera(
            cameraDistance=25.0,
            cameraYaw=45,
            cameraPitch=-30,
            cameraTargetPosition=[15, 15, 0]
        )
        print("  ✓ PyBullet configured")

        # Create scene generator
        self.scene_gen = SceneGenerator()

        # Create a room with furniture
        print("  Creating furnished room...")
        scenario = self.scene_gen.create_test_scenario("furniture")

        # Set start position (near center of room)
        start_position = np.array([15.0, 15.0, 0.15])
        self.env.reset(position=start_position, heading=0.0)
        print(f"  Start: {start_position[:2]}")

        # Initialize camera
        print("\n[2/8] Initializing camera...")
        self.camera = RGBDCamera(self.env.wheelchair_id)

        # Initialize perception
        print("\n[3/8] Initializing perception...")
        self.scene_understanding = SceneUnderstanding(self.camera)

        # Initialize reasoning
        print("\n[4/8] Initializing reasoning...")
        self.state_manager = StateManager()
        world_model = WorldModel()

        # Initialize planning
        print("\n[5/8] Initializing planning...")
        self.navigator = Navigator()
        self.goal_resolver = GoalResolver()

        # Initialize control
        print("\n[6/8] Initializing control...")
        self.safety_monitor = SafetyMonitor()
        self.behavior_controller = BehaviorController()
        self.motion_controller = MotionController()

        print("\n[7/8] Setting up navigation pipeline...")

        # Components are used independently - no setter connections needed
        # Each component receives inputs as method parameters

        print("\n[8/8] ✓ Setup complete!")

    def demonstrate_semantic_navigation(self, semantic_goal: str):
        """
        Demonstrate navigation to a semantic goal.

        Args:
            semantic_goal: Object name like "chair", "table", "sofa"
        """
        print(f"\n" + "="*70)
        print(f"DEMO: Navigating to '{semantic_goal}'")
        print("="*70)

        # Get initial state
        wheelchair_state = self.env.get_state()
        wheelchair_pose = np.array([
            wheelchair_state['position'][0],
            wheelchair_state['position'][1],
            wheelchair_state['heading']
        ])

        print(f"Current position: ({wheelchair_pose[0]:.2f}, {wheelchair_pose[1]:.2f})")

        # Step 1: Capture scene
        print("\n[1/4] Capturing scene...")
        rgb, depth = self.camera.capture()

        # Step 2: Analyze scene (with mock objects for demo)
        print("[2/4] Analyzing scene...")
        scene_analysis = self._mock_scene_analysis(rgb, depth, semantic_goal)

        # Display detected objects
        objects = scene_analysis.get('objects', [])
        print(f"  Detected {len(objects)} objects:")
        for obj in objects:
            print(f"    - {obj['name']} at {obj.get('distance', 0):.2f}m")

        # Step 3: Resolve semantic goal
        print(f"\n[3/4] Resolving goal '{semantic_goal}'...")
        goal_position = self.goal_resolver.resolve(
            semantic_goal,
            scene_analysis,
            wheelchair_pose
        )

        if goal_position is None:
            print(f"❌ Could not find '{semantic_goal}' in the scene!")
            return False

        print(f"✓ Goal resolved to: ({goal_position[0]:.2f}, {goal_position[1]:.2f})")

        # Step 4: Navigate to goal
        print("\n[4/4] Navigating to goal...")
        success = self._navigate_to_goal(goal_position, wheelchair_pose)

        if success:
            print(f"✓ Successfully reached the {semantic_goal}!")
        else:
            print(f"❌ Failed to reach the {semantic_goal}")

        return success

    def _mock_scene_analysis(self, rgb: np.ndarray, depth: np.ndarray, target_object: str):
        """
        Create mock scene analysis with objects for demo purposes.

        In a real system, this would come from SceneUnderstanding.analyze_scene()
        """
        # Get real segmentation and safety analysis
        segmentation = self.scene_understanding.segmenter.segment(rgb)
        navigable_mask = self.scene_understanding.segmenter.get_navigable_mask(segmentation)
        free_space = self.scene_understanding.compute_free_space(navigable_mask, depth)
        safety = self.scene_understanding.assess_safety(depth, navigable_mask)

        # Mock objects based on the scene generator's furniture placement
        # In a real system, these would be detected from the camera images
        mock_objects = []

        # Add mock objects that match the furniture scenario
        if target_object.lower() in ['chair', 'any']:
            mock_objects.extend([
                {
                    'name': 'chair',
                    'class_id': 19,
                    'distance': 8.5,
                    'horizontal_angle': -15.0,
                    'vertical_angle': 5.0,
                    'pixel_center': (240, 320),
                    'size': 1500,
                    'bbox': (200, 280, 280, 360)
                },
                {
                    'name': 'chair',
                    'class_id': 19,
                    'distance': 12.0,
                    'horizontal_angle': 20.0,
                    'vertical_angle': -2.0,
                    'pixel_center': (240, 400),
                    'size': 1400,
                    'bbox': (210, 360, 270, 440)
                }
            ])

        if target_object.lower() in ['table', 'any']:
            mock_objects.append({
                'name': 'table',
                'class_id': 15,
                'distance': 6.2,
                'horizontal_angle': 5.0,
                'vertical_angle': 8.0,
                'pixel_center': (220, 320),
                'size': 2800,
                'bbox': (180, 260, 260, 380)
            })

        if target_object.lower() in ['sofa', 'any']:
            mock_objects.append({
                'name': 'sofa',
                'class_id': 17,
                'distance': 10.8,
                'horizontal_angle': -25.0,
                'vertical_angle': 3.0,
                'pixel_center': (250, 280),
                'size': 3200,
                'bbox': (200, 220, 300, 340)
            })

        if target_object.lower() in ['door', 'any']:
            mock_objects.append({
                'name': 'door',
                'class_id': 7,
                'distance': 15.0,
                'horizontal_angle': 0.0,
                'vertical_angle': -5.0,
                'pixel_center': (240, 320),
                'size': 1800,
                'bbox': (200, 280, 280, 360)
            })

        return {
            'segmentation': segmentation,
            'navigable_mask': navigable_mask,
            'objects': mock_objects,
            'free_space': free_space,
            'safety': safety,
            'raw_rgb': rgb,
            'raw_depth': depth
        }

    def _navigate_to_goal(self, goal_position: np.ndarray, start_pose: np.ndarray) -> bool:
        """
        Navigate from current position to goal using the navigation pipeline.

        Args:
            goal_position: [x, y] goal coordinates
            start_pose: [x, y, heading] current pose

        Returns:
            True if navigation successful
        """
        # Set goal in navigator
        self.navigator.set_goal(goal_position)
        
        # Get initial path by calling update with mock scene analysis
        rgb, depth = self.camera.capture()
        scene_analysis = self._mock_scene_analysis(rgb, depth, "any")
        wheelchair_state = self.env.get_state()
        
        path = self.navigator.update(scene_analysis, wheelchair_state)

        if path is None or len(path) < 2:
            print("  No valid path found!")
            return False

        print(f"  Planned path with {len(path)} waypoints")

        # Execute navigation
        max_steps = 500  # Prevent infinite loops
        step_count = 0

        while step_count < max_steps:
            # Get current state
            wheelchair_state = self.env.get_state()
            current_pose = np.array([
                wheelchair_state['position'][0],
                wheelchair_state['position'][1],
                wheelchair_state['heading']
            ])

            # Check if reached goal
            distance_to_goal = np.linalg.norm(current_pose[:2] - goal_position)
            if distance_to_goal < 0.5:  # Within 50cm of goal
                print(f"  ✓ Reached goal! Distance: {distance_to_goal:.2f}m")
                return True

            # Capture fresh scene analysis each step
            rgb, depth = self.camera.capture()
            scene_analysis = self._mock_scene_analysis(rgb, depth, "any")
            
            # Show camera output occasionally
            if step_count % 100 == 0:
                print(f"  📷 Camera: RGB shape {rgb.shape}, Depth shape {depth.shape}")
                print(f"  👁️  Safety: {scene_analysis['safety']}")

            # Update navigator and get current path
            path = self.navigator.update(scene_analysis, wheelchair_state)
            
            if path is None:
                print("  Lost path to goal!")
                return False

            # Safety check
            safety_status = self.safety_monitor.check(scene_analysis)

            if safety_status['emergency_stop']:
                print(f"  🛑 Emergency stop: {safety_status['reason']}")
                return False

            # Update state manager
            self.state_manager.update_pose(current_pose[:2], current_pose[2])
            self.state_manager.update_velocity(np.array([0, 0, 0]), 0)  # Mock velocity

            # Get behavior decision
            behavior = self.behavior_controller.decide(
                self.state_manager,
                path,
                safety_status
            )

            # Convert behavior to motion command using MotionController
            if behavior == Behavior.EMERGENCY or behavior == Behavior.STOP:
                wheel_speeds = (0.0, 0.0)
            elif behavior == Behavior.GOAL_REACHED:
                wheel_speeds = (0.0, 0.0)
                print(f"  ✓ Reached goal! Distance: {distance_to_goal:.2f}m")
                return True
            elif behavior == Behavior.RECOVERY:
                # Use recovery behavior from MotionController
                wheel_speeds = self.motion_controller.recovery_behavior(wheelchair_state, 0.05)
            elif behavior == Behavior.FOLLOW_PATH:
                if path is not None and len(path) > 1:
                    # Use MotionController for path following
                    wheel_speeds = self.motion_controller.follow_path(
                        path, wheelchair_state, 
                        safety_status.get('max_speed_factor', 1.0), 0.05
                    )
                else:
                    wheel_speeds = (0.0, 0.0)
            else:
                wheel_speeds = (0.0, 0.0)

            left_speed, right_speed = wheel_speeds

            # Debug output
            if step_count % 50 == 0:
                print(f"  Step {step_count}: Pos ({current_pose[0]:.2f}, {current_pose[1]:.2f}) | Goal dist {distance_to_goal:.2f}m")
                print(f"    Behavior: {behavior.value} | Wheels: L={left_speed:.2f}, R={right_speed:.2f}")
                if path and len(path) > 1:
                    print(f"    Next waypoint: ({path[1][0]:.2f}, {path[1][1]:.2f})")

            # Step simulation
            self.env.step((left_speed, right_speed))

            step_count += 1

            # Small delay for visualization
            time.sleep(0.05)

        print(f"  Navigation timed out after {max_steps} steps")
        return False

    def run_demo_sequence(self):
        """Run a sequence of semantic navigation tasks."""
        print("\n" + "="*70)
        print("SEMANTIC GOAL NAVIGATION SEQUENCE")
        print("="*70)

        # Define semantic goals to demonstrate
        goals = ["chair", "table", "sofa"]

        results = []

        for goal in goals:
            success = self.demonstrate_semantic_navigation(goal)
            results.append((goal, success))

            # Reset position between goals
            if goal != goals[-1]:
                print(f"\nReturning to start position...")
                start_position = np.array([15.0, 15.0, 0.15])
                self.env.reset(position=start_position, heading=0.0)
                time.sleep(1.0)  # Let simulation settle

        # Summary
        print("\n" + "="*70)
        print("DEMO SUMMARY")
        print("="*70)

        successful = sum(1 for _, success in results if success)
        total = len(results)

        print(f"Navigation tasks completed: {successful}/{total}")

        for goal, success in results:
            status = "✓" if success else "❌"
            print(f"  {status} Navigate to {goal}")

        if successful == total:
            print("\n🎉 All semantic navigation tasks successful!")
        else:
            print(f"\n⚠️  {total - successful} tasks failed")

    def cleanup(self):
        """Clean up resources."""
        if self.env:
            self.env.close()
        if self.scene_gen:
            self.scene_gen.clear_scene()


def main():
    """Main demo function."""
    import argparse
    
    parser = argparse.ArgumentParser(description="Semantic Goal Navigation Demo")
    parser.add_argument(
        '--goal',
        type=str,
        default='chair',
        help='Semantic goal to navigate to (e.g., chair, table, sofa, door)'
    )
    parser.add_argument(
        '--sequence',
        action='store_true',
        help='Run sequence of all goals instead of single goal'
    )
    
    args = parser.parse_args()
    
    demo = SemanticGoalDemo()

    try:
        demo.setup_environment()
        
        if args.sequence:
            demo.run_demo_sequence()
        else:
            success = demo.demonstrate_semantic_navigation(args.goal)
            if success:
                print(f"\n🎉 Successfully navigated to {args.goal}!")
            else:
                print(f"\n❌ Failed to navigate to {args.goal}")

    except KeyboardInterrupt:
        print("\nDemo interrupted by user")
    except Exception as e:
        print(f"\nDemo failed with error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        demo.cleanup()


if __name__ == "__main__":
    main()