"""
Dynamic Color-Based Navigation Demo with Moving Targets

Enhanced demo where colored objects move randomly, testing the robot's
ability to track and navigate to moving targets in real-time.

Features:
- Moving colored targets with random walk behavior
- Real-time target tracking and re-planning
- Collision avoidance with dynamic obstacles
- Visual prediction of target trajectories

Usage:
    python demo_dynamic_color.py --color red
    python demo_dynamic_color.py --interactive
    python demo_dynamic_color.py --color blue --speed fast
"""

import sys
import os
import time
import numpy as np
from pathlib import Path
from typing import Optional, Tuple, List, Dict
from dataclasses import dataclass
from enum import Enum

sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("DYNAMIC COLOR NAVIGATION DEMO - Moving Targets")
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


class MovementSpeed(Enum):
    """Movement speed presets for targets"""
    SLOW = 0.5      # 0.5 m/s
    MEDIUM = 1.0    # 1.0 m/s
    FAST = 2.0      # 2.0 m/s


@dataclass
class MovingTarget:
    """Represents a moving colored target"""
    color: str
    body_id: int
    position: np.ndarray  # [x, y]
    velocity: np.ndarray  # [vx, vy]
    target_position: np.ndarray  # Where it's heading
    speed: float
    
    # Movement parameters
    direction_change_interval: float = 3.0  # Change direction every N seconds
    last_direction_change: float = 0.0
    boundary_min: float = 1.0  # Stay away from walls
    boundary_max: float = 19.0
    
    # Trajectory history for prediction
    history: List[np.ndarray] = None
    max_history: int = 10
    
    def __post_init__(self):
        if self.history is None:
            self.history = []
    
    def update_position(self, dt: float, current_time: float):
        """Update target position with random walk behavior"""
        
        # Check if time to change direction
        if current_time - self.last_direction_change > self.direction_change_interval:
            self.choose_new_direction()
            self.last_direction_change = current_time
        
        # Move toward target position
        direction = self.target_position - self.position
        distance = np.linalg.norm(direction)
        
        if distance > 0.1:
            direction = direction / distance
            self.velocity = direction * self.speed
        else:
            # Reached target, choose new one
            self.choose_new_direction()
        
        # Update position
        new_position = self.position + self.velocity * dt
        
        # Boundary checking with reflection
        if new_position[0] < self.boundary_min or new_position[0] > self.boundary_max:
            self.velocity[0] *= -1
            new_position[0] = np.clip(new_position[0], self.boundary_min, self.boundary_max)
            self.choose_new_direction()
        
        if new_position[1] < self.boundary_min or new_position[1] > self.boundary_max:
            self.velocity[1] *= -1
            new_position[1] = np.clip(new_position[1], self.boundary_min, self.boundary_max)
            self.choose_new_direction()
        
        self.position = new_position
        
        # Update history for prediction
        self.history.append(self.position.copy())
        if len(self.history) > self.max_history:
            self.history.pop(0)
        
        # Update PyBullet position
        current_pos, current_orn = p.getBasePositionAndOrientation(self.body_id)
        p.resetBasePositionAndOrientation(
            self.body_id,
            [self.position[0], self.position[1], current_pos[2]],
            current_orn
        )
    
    def choose_new_direction(self):
        """Choose a new random target position to move toward"""
        # Random position within boundaries
        self.target_position = np.array([
            np.random.uniform(self.boundary_min + 2, self.boundary_max - 2),
            np.random.uniform(self.boundary_min + 2, self.boundary_max - 2)
        ])
    
    def predict_position(self, time_ahead: float) -> np.ndarray:
        """Predict where target will be in the future"""
        if len(self.history) < 2:
            return self.position
        
        # Simple linear extrapolation
        predicted = self.position + self.velocity * time_ahead
        
        # Clamp to boundaries
        predicted = np.clip(predicted, self.boundary_min, self.boundary_max)
        
        return predicted


class DynamicColorNavigationDemo:
    """
    Enhanced navigation demo with moving colored targets.
    
    Tests robot's ability to:
    - Track moving targets
    - Predict target motion
    - Re-plan paths dynamically
    - Avoid moving obstacles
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

    def __init__(self, movement_speed: MovementSpeed = MovementSpeed.MEDIUM):
        self.env = None
        self.camera = None
        self.state_manager = None
        self.world_model = None
        self.navigator = None
        self.safety_monitor = None
        self.behavior_controller = None
        self.motion_controller = None
        
        # Moving targets
        self.moving_targets: Dict[str, MovingTarget] = {}
        self.movement_speed = movement_speed
        self.simulation_time = 0.0

    def setup_environment(self):
        """Create environment with moving colored targets."""
        print("\n[1/6] Setting up environment with MOVING colored objects...")
        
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
        wall_color = [0.5, 0.5, 0.5, 1]
        
        # Add walls
        walls = [
            # North wall
            ([room_size/2, room_size - wall_thickness/2, wall_height/2],
             [room_size/2, wall_thickness/2, wall_height/2]),
            # South wall
            ([room_size/2, wall_thickness/2, wall_height/2],
             [room_size/2, wall_thickness/2, wall_height/2]),
            # East wall
            ([room_size - wall_thickness/2, room_size/2, wall_height/2],
             [wall_thickness/2, room_size/2, wall_height/2]),
            # West wall
            ([wall_thickness/2, room_size/2, wall_height/2],
             [wall_thickness/2, room_size/2, wall_height/2])
        ]
        
        for position, half_extents in walls:
            p.createMultiBody(
                baseMass=0,
                baseCollisionShapeIndex=p.createCollisionShape(
                    p.GEOM_BOX, halfExtents=half_extents
                ),
                baseVisualShapeIndex=p.createVisualShape(
                    p.GEOM_BOX, halfExtents=half_extents, rgbaColor=wall_color
                ),
                basePosition=position
            )
        
        print("  ✓ Room created (20m x 20m)")
        
        # Add MOVING colored targets
        print(f"  Adding MOVING colored targets (Speed: {self.movement_speed.name}):")
        box_size = [0.6, 0.6, 0.8]
        
        initial_positions = [
            ('red', [5, 5]),
            ('green', [15, 5]),
            ('blue', [5, 15]),
            ('yellow', [15, 15]),
            ('cyan', [10, 5]),
            ('magenta', [5, 10]),
            ('orange', [15, 10]),
            ('purple', [10, 15])
        ]
        
        for color_name, start_pos in initial_positions:
            color_rgba = self.COLORS[color_name]
            
            # Create visual box with motion trail effect
            box_id = p.createMultiBody(
                baseMass=0,  # Kinematic (controlled manually)
                baseCollisionShapeIndex=p.createCollisionShape(
                    p.GEOM_BOX, halfExtents=[box_size[0]/2, box_size[1]/2, box_size[2]/2]
                ),
                baseVisualShapeIndex=p.createVisualShape(
                    p.GEOM_BOX, halfExtents=[box_size[0]/2, box_size[1]/2, box_size[2]/2],
                    rgbaColor=color_rgba
                ),
                basePosition=[start_pos[0], start_pos[1], box_size[2]/2]
            )
            
            # Create moving target
            target = MovingTarget(
                color=color_name,
                body_id=box_id,
                position=np.array(start_pos, dtype=float),
                velocity=np.zeros(2),
                target_position=np.array(start_pos, dtype=float),
                speed=self.movement_speed.value,
                direction_change_interval=np.random.uniform(2.0, 5.0)
            )
            target.choose_new_direction()
            
            self.moving_targets[color_name] = target
            print(f"    - {color_name.upper()} box (moving at {self.movement_speed.value} m/s)")
        
        # Set wheelchair start position
        start_pos = [10.0, 10.0, 0.15]
        self.env.reset(position=start_pos, heading=0.0)
        print(f"  ✓ Wheelchair start: ({start_pos[0]}, {start_pos[1]})")
        print(f"  ✓ Environment ready with {len(self.moving_targets)} MOVING targets")

    def initialize_components(self):
        """Initialize navigation components."""
        print("\n[2/6] Initializing components...")
        
        self.camera = RGBDCamera(self.env.wheelchair_id)
        self.state_manager = StateManager()
        self.world_model = WorldModel(resolution=0.2, size=40.0)
        self.navigator = Navigator(self.world_model)
        self.safety_monitor = SafetyMonitor()
        self.behavior_controller = BehaviorController()
        self.motion_controller = MotionController()
        
        print("  ✓ All components initialized")

    def update_moving_targets(self, dt: float):
        """Update positions of all moving targets"""
        self.simulation_time += dt
        
        for target in self.moving_targets.values():
            target.update_position(dt, self.simulation_time)

    def detect_color_in_image(self, rgb_image: np.ndarray, target_color: str) -> Optional[Tuple[float, float, np.ndarray]]:
        """
        Detect target color and estimate its world position.
        
        Returns:
            (horizontal_angle, distance, estimated_position) or None
        """
        if target_color not in self.COLORS:
            return None
        
        target_rgb = np.array(self.COLORS[target_color][:3])
        img_float = rgb_image.astype(np.float32) / 255.0
        
        color_diff = np.linalg.norm(img_float - target_rgb, axis=2)
        threshold = 0.3
        color_mask = color_diff < threshold
        
        y_coords, x_coords = np.where(color_mask)
        
        if len(x_coords) == 0:
            return None
        
        centroid_x = np.mean(x_coords)
        image_width = rgb_image.shape[1]
        image_center_x = image_width / 2
        pixel_offset = centroid_x - image_center_x
        fov_horizontal = 69.0
        horizontal_angle = (pixel_offset / image_width) * fov_horizontal
        
        # Estimate distance from detection area
        detection_area = np.sum(color_mask)
        if detection_area > 1000:
            distance = 2.0
        elif detection_area > 500:
            distance = 3.0
        elif detection_area > 100:
            distance = 5.0
        else:
            distance = 8.0
        
        # Estimate world position from angle and distance
        wheelchair_state = self.env.get_state()
        wheelchair_pos = wheelchair_state['position'][:2]
        wheelchair_heading = wheelchair_state['heading']
        
        # Convert angle to world frame
        angle_rad = np.deg2rad(horizontal_angle)
        world_angle = wheelchair_heading + angle_rad
        
        # Estimate position
        estimated_pos = wheelchair_pos + distance * np.array([
            np.cos(world_angle),
            np.sin(world_angle)
        ])
        
        return (horizontal_angle, distance, estimated_pos)

    def track_moving_target(self, color: str) -> Optional[np.ndarray]:
        """
        Track moving target and predict its future position.
        
        Args:
            color: Color name to track
            
        Returns:
            Predicted target position or None
        """
        if color not in self.moving_targets:
            return None
        
        target = self.moving_targets[color]
        
        # Get actual position (ground truth)
        actual_pos = target.position.copy()
        
        # Try visual detection
        rgb, depth = self.camera.capture()
        detection = self.detect_color_in_image(rgb, color)
        
        if detection:
            angle, distance, estimated_pos = detection
            # Use visual estimate with some blending
            blended_pos = 0.7 * actual_pos + 0.3 * estimated_pos
        else:
            # Use last known position
            blended_pos = actual_pos
        
        # Predict future position (lead the target)
        prediction_time = 2.0  # Look 2 seconds ahead
        predicted_pos = target.predict_position(prediction_time)
        
        return predicted_pos

    def update_occupancy_from_camera(self):
        """Update occupancy grid with dynamic obstacles"""
        wheelchair_state = self.env.get_state()
        position = wheelchair_state['position']
        heading = wheelchair_state['heading']
        
        rgb, depth = self.camera.capture()
        
        # Mark room boundaries
        room_size = 20.0
        resolution = self.world_model.occupancy_grid.resolution
        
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
        
        # Mark other moving targets as temporary obstacles
        wheelchair_pos = wheelchair_state['position'][:2]
        for other_color, other_target in self.moving_targets.items():
            # Don't mark our current target as obstacle
            if hasattr(self, 'current_target_color') and other_color == self.current_target_color:
                continue
            
            # Mark position as occupied (with lower confidence since it's moving)
            grid_pos = self.world_model.occupancy_grid.world_to_grid(other_target.position)
            self.world_model.occupancy_grid.set_occupied(grid_pos, confidence=0.5)

    def navigate_to_moving_target(self, color: str) -> bool:
        """Navigate to a moving colored target."""
        print(f"\n[3/6] Tracking and pursuing {color.upper()} target...")
        
        if color not in self.moving_targets:
            print(f"  ✗ Color '{color}' not available")
            return False
        
        self.current_target_color = color
        target = self.moving_targets[color]
        
        print(f"  ✓ Target {color.upper()} is moving at {target.speed} m/s")
        print(f"  ✓ Using predictive tracking")
        
        print(f"\n[4/6] Pursuing MOVING {color.upper()} target...")
        print("="*70)
        print("  Target is moving! Re-planning continuously...")
        print("  Press Ctrl+C to stop\n")
        
        max_steps = 3000
        step_count = 0
        dt = 0.05
        last_status_time = time.time()
        replan_interval = 10  # Replan more frequently for moving targets
        
        success = False
        
        try:
            while step_count < max_steps:
                step_count += 1
                current_time = time.time()
                
                # Update moving targets
                self.update_moving_targets(dt)
                
                # Get wheelchair state
                wheelchair_state = self.env.get_state()
                position = wheelchair_state['position']
                heading = wheelchair_state['heading']
                linear_vel = wheelchair_state['linear_velocity']
                angular_vel = wheelchair_state['angular_velocity']
                
                # Update state manager
                self.state_manager.update_pose(position, heading)
                self.state_manager.update_velocity(linear_vel, angular_vel[2])
                
                # Track moving target (with prediction)
                predicted_target_pos = self.track_moving_target(color)
                
                if predicted_target_pos is None:
                    print(f"\n  ✗ Lost track of {color.upper()} target!")
                    break
                
                # Check if caught the target
                distance_to_target = np.linalg.norm(
                    position[:2] - target.position
                )
                
                if distance_to_target < 1.2:  # Slightly larger catching radius
                    print(f"\n  🎯 SUCCESS! Caught the MOVING {color.upper()} target!")
                    print(f"  Final distance: {distance_to_target:.2f}m")
                    print(f"  Steps taken: {step_count}")
                    print(f"  Time elapsed: {step_count*dt:.1f}s")
                    print(f"  Target moved ~{target.speed * step_count * dt:.1f}m total")
                    success = True
                    break
                
                # Safety check
                rgb, depth = self.camera.capture()
                min_depth = np.min(depth[depth > 0.1])
                
                safety_status = {
                    'safety_level': 'SAFE' if min_depth > 2.0 else 'CAUTION' if min_depth > 1.0 else 'DANGER',
                    'min_obstacle_distance': float(min_depth),
                    'max_speed': 2.5 if min_depth > 2.0 else 1.5 if min_depth > 1.0 else 0.8
                }
                
                # Replan frequently due to moving target
                path = None
                if step_count % replan_interval == 0:
                    self.update_occupancy_from_camera()
                    
                    # Plan to predicted position
                    path = self.world_model.plan_path(
                        wheelchair_state['position'][:2],
                        predicted_target_pos
                    )
                    
                    if path is not None:
                        self.state_manager.set_goal(predicted_target_pos)
                
                # Behavior decision
                if path is None or len(path) < 2:
                    # No path, move directly toward target (reactive)
                    behavior = Behavior.FOLLOW_PATH
                    # Create simple path directly to target
                    path = np.array([
                        wheelchair_state['position'][:2],
                        predicted_target_pos
                    ])
                else:
                    behavior = Behavior.FOLLOW_PATH
                
                # Motion control
                motion_output = self.motion_controller.follow_path(
                    path, wheelchair_state,
                    safety_status['max_speed'], dt
                )
                
                # Execute
                self.env.step(motion_output)
                
                # Status update
                if current_time - last_status_time > 1.0:
                    target_velocity = np.linalg.norm(target.velocity)
                    print(f"  Step {step_count:4d} | "
                          f"Dist: {distance_to_target:5.2f}m | "
                          f"Target @({target.position[0]:5.1f}, {target.position[1]:5.1f}) | "
                          f"TgtSpd: {target_velocity:.1f}m/s | "
                          f"Safety: {safety_status['safety_level']}")
                    last_status_time = current_time
                
                time.sleep(dt)
            
            if not success:
                print(f"\n  ⏱ Navigation timeout after {max_steps} steps")
                print(f"  Final distance to target: {distance_to_target:.2f}m")
            
            return success
            
        except KeyboardInterrupt:
            print("\n  ⚠ Navigation interrupted by user")
            print(f"  Final distance to target: {distance_to_target:.2f}m")
            return False

    def run_single_goal(self, color: str) -> bool:
        """Run navigation to single moving target."""
        return self.navigate_to_moving_target(color)

    def interactive_mode(self):
        """Interactive mode for pursuing multiple moving targets."""
        print("\n" + "="*70)
        print("INTERACTIVE DYNAMIC COLOR NAVIGATION MODE")
        print("="*70)
        print("\n⚠ WARNING: All targets are MOVING! This is challenging!")
        print("\nAvailable moving targets:")
        for color, target in self.moving_targets.items():
            print(f"  - {color.upper()} (moving at {target.speed} m/s)")
        print("\nCommands:")
        print("  - Type color name (e.g., 'red', 'blue')")
        print("  - 'list' - Show target positions")
        print("  - 'stats' - Show pursuit statistics")
        print("  - 'quit' - Exit")
        print()
        
        stats = {'attempts': 0, 'successes': 0, 'failures': 0}
        
        while True:
            try:
                # Update targets even when waiting for input
                self.update_moving_targets(0.05)
                time.sleep(0.05)
                
                # Non-blocking input simulation (simplified for demo)
                color = input("\n🎯 Enter color to pursue (or 'quit'): ").strip().lower()
                
                if not color:
                    continue
                
                if color in ['quit', 'exit', 'q']:
                    print(f"\nFinal Stats: {stats['successes']}/{stats['attempts']} successful pursuits")
                    break
                
                if color in ['list', 'show']:
                    print("\nCurrent target positions:")
                    for c, target in self.moving_targets.items():
                        vel = np.linalg.norm(target.velocity)
                        print(f"  - {c.upper()}: ({target.position[0]:.1f}, {target.position[1]:.1f}) "
                              f"moving at {vel:.2f} m/s toward ({target.target_position[0]:.1f}, {target.target_position[1]:.1f})")
                    continue
                
                if color in ['stats', 'statistics']:
                    print(f"\n📊 Pursuit Statistics:")
                    print(f"  Attempts: {stats['attempts']}")
                    print(f"  Successes: {stats['successes']}")
                    print(f"  Failures: {stats['failures']}")
                    if stats['attempts'] > 0:
                        success_rate = 100 * stats['successes'] / stats['attempts']
                        print(f"  Success Rate: {success_rate:.1f}%")
                    continue
                
                # Pursue target
                stats['attempts'] += 1
                success = self.run_single_goal(color)
                
                if success:
                    stats['successes'] += 1
                    print(f"\n✅ Successfully caught {color.upper()}!")
                else:
                    stats['failures'] += 1
                    print(f"\n⚠ Failed to catch {color.upper()}")
                
                print(f"   Score: {stats['successes']}/{stats['attempts']}")
                print("\n" + "-"*70)
                
            except KeyboardInterrupt:
                print(f"\n\nExiting... Final Score: {stats['successes']}/{stats['attempts']}")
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
        description="Dynamic Color Navigation Demo - Pursue moving colored targets"
    )
    
    parser.add_argument(
        '--color',
        type=str,
        default=None,
        help='Target color to pursue (red, green, blue, yellow, cyan, magenta, orange, purple)'
    )
    
    parser.add_argument(
        '--interactive',
        action='store_true',
        help='Run in interactive mode (pursue multiple moving targets)'
    )
    
    parser.add_argument(
        '--speed',
        type=str,
        default='medium',
        choices=['slow', 'medium', 'fast'],
        help='Movement speed of targets (default: medium)'
    )
    
    args = parser.parse_args()
    
    # Parse speed
    speed_map = {
        'slow': MovementSpeed.SLOW,
        'medium': MovementSpeed.MEDIUM,
        'fast': MovementSpeed.FAST
    }
    movement_speed = speed_map[args.speed]
    
    # Create demo
    demo = DynamicColorNavigationDemo(movement_speed=movement_speed)
    
    try:
        # Setup
        demo.setup_environment()
        demo.initialize_components()
        
        print(f"\n⚡ Challenge Mode: Targets moving at {args.speed.upper()} speed!")
        
        # Run
        if args.interactive:
            demo.interactive_mode()
        elif args.color:
            success = demo.run_single_goal(args.color)
            if success:
                print(f"\n🎉 Successfully caught the moving target!")
            else:
                print(f"\n⚠ Failed to catch the moving target")
                sys.exit(1)
        else:
            # Default: pursue red
            print("\n💡 No color specified. Pursuing default target: RED")
            print("   Use --color <color> to specify a target")
            print("   Use --interactive for challenge mode")
            print("   Use --speed fast for extra difficulty!")
            success = demo.run_single_goal("red")
            
            if success:
                print(f"\n🎉 Demo completed successfully!")
            else:
                print(f"\n⚠ Demo failed - target escaped!")
        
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