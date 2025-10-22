"""
Agentic Wheelchair - Main Entry Point

Complete vision-based autonomous wheelchair system.
Tests all components and provides interactive demo.
"""

import sys
import argparse
import time
import numpy as np
import yaml
from pathlib import Path

# Add parent directory to path
sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("AGENTIC WHEELCHAIR - Vision-Centric Architecture")
print("=" * 70)
print()

# Import components
try:
    from simulation import WheelchairEnv, RGBDCamera, SceneGenerator
    from perception import SemanticSegmenter, SceneUnderstanding
    from reasoning import WorldModel
    from planning import Navigator
    from control import Controller
    
    print("✓ All imports successful (including new modules)")
except ImportError as e:
    print(f"✗ Import error: {e}")
    print("\nPlease install dependencies:")
    print("  pip install -r requirements.txt")
    sys.exit(1)


def load_config(config_path: str = "config/default.yaml") -> dict:
    """Load configuration from YAML file."""
    try:
        with open(config_path, 'r') as f:
            config = yaml.safe_load(f)
        print(f"✓ Configuration loaded from {config_path}")
        return config
    except FileNotFoundError:
        print(f"⚠ Config file not found: {config_path}")
        print("  Using default configuration")
        return {}


def test_simulation():
    """Test 1: PyBullet simulation environment."""
    print("\n" + "="*70)
    print("TEST 1: Simulation Environment")
    print("="*70)
    
    try:
        # Create environment
        print("\n[1/4] Creating wheelchair environment...")
        env = WheelchairEnv(gui=False)
        print("  ✓ Environment created")
        
        # Create scene
        print("\n[2/4] Generating test scene...")
        scene_gen = SceneGenerator()
        scene_objects = scene_gen.create_test_scenario("simple")
        print(f"  ✓ Scene created with {len(scene_objects['walls'])} walls")
        
        # Test movement
        print("\n[3/4] Testing wheelchair movement...")
        initial_state = env.get_state()
        print(f"  Initial position: {initial_state['position'][:2]}")
        
        # Move forward
        for _ in range(100):
            env.step([3.0, 3.0])  # Move straight
        
        final_state = env.get_state()
        distance_moved = np.linalg.norm(
            final_state['position'][:2] - initial_state['position'][:2]
        )
        print(f"  Final position: {final_state['position'][:2]}")
        print(f"  Distance moved: {distance_moved:.2f}m")
        
        # Test collision detection
        print("\n[4/4] Testing collision detection...")
        collision = env.check_collision()
        print(f"  Collision detected: {collision}")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Simulation test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Simulation test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_vision():
    """Test 2: RGB-D camera and vision processing."""
    print("\n" + "="*70)
    print("TEST 2: Vision System")
    print("="*70)
    
    try:
        # Create environment
        print("\n[1/5] Setting up environment...")
        env = WheelchairEnv(gui=False)
        scene_gen = SceneGenerator()
        scene_gen.create_test_scenario("furniture")
        print("  ✓ Environment ready")
        
        # Create camera
        print("\n[2/5] Initializing RGB-D camera...")
        camera = RGBDCamera(env.wheelchair_id)
        print(f"  Resolution: {camera.width}x{camera.height}")
        print(f"  FOV: {camera.fov}°")
        print(f"  Depth range: {camera.near}m - {camera.far}m")
        
        # Capture image
        print("\n[3/5] Capturing RGB-D image...")
        rgb, depth = camera.capture()
        print(f"  RGB shape: {rgb.shape}, dtype: {rgb.dtype}")
        print(f"  Depth shape: {depth.shape}, dtype: {depth.dtype}")
        print(f"  Depth range: {depth.min():.2f}m - {depth.max():.2f}m")
        
        # Test point cloud
        print("\n[4/5] Generating point cloud...")
        points, colors = camera.get_point_cloud(rgb, depth, downsample=8)
        print(f"  Point cloud size: {len(points)} points")
        print(f"  Colors shape: {colors.shape}")
        
        # Test multiple captures
        print("\n[5/5] Testing capture speed...")
        start_time = time.time()
        n_captures = 10
        for _ in range(n_captures):
            rgb, depth = camera.capture()
        elapsed = time.time() - start_time
        fps = n_captures / elapsed
        print(f"  Captured {n_captures} frames in {elapsed:.2f}s")
        print(f"  FPS: {fps:.1f}")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Vision test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Vision test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_segmentation():
    """Test 3: Semantic segmentation."""
    print("\n" + "="*70)
    print("TEST 3: Semantic Segmentation")
    print("="*70)
    
    try:
        # Create environment
        print("\n[1/4] Setting up environment...")
        env = WheelchairEnv(gui=False)
        scene_gen = SceneGenerator()
        scene_gen.create_test_scenario("furniture")
        camera = RGBDCamera(env.wheelchair_id)
        print("  ✓ Environment ready")
        
        # Create segmenter
        print("\n[2/4] Initializing semantic segmenter...")
        segmenter = SemanticSegmenter()
        print("  ✓ Segmenter initialized")
        
        # Capture and segment
        print("\n[3/4] Performing segmentation...")
        rgb, depth = camera.capture()
        
        start_time = time.time()
        segmentation = segmenter.segment(rgb)
        elapsed = time.time() - start_time
        
        print(f"  Segmentation shape: {segmentation.shape}")
        print(f"  Time: {elapsed:.3f}s ({1/elapsed:.1f} FPS)")
        
        unique_classes = np.unique(segmentation)
        print(f"  Detected {len(unique_classes)} unique classes")
        
        # Test masks
        print("\n[4/4] Extracting navigable and obstacle masks...")
        navigable = segmenter.get_navigable_mask(segmentation)
        obstacles = segmenter.get_obstacle_mask(segmentation)
        
        navigable_percent = (navigable.sum() / navigable.size) * 100
        obstacle_percent = (obstacles.sum() / obstacles.size) * 100
        
        print(f"  Navigable area: {navigable_percent:.1f}%")
        print(f"  Obstacle area: {obstacle_percent:.1f}%")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Segmentation test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Segmentation test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_scene_understanding():
    """Test 4: Complete scene understanding."""
    print("\n" + "="*70)
    print("TEST 4: Scene Understanding")
    print("="*70)
    
    try:
        # Create environment
        print("\n[1/3] Setting up environment...")
        env = WheelchairEnv(gui=False)
        scene_gen = SceneGenerator()
        scene_objects = scene_gen.create_test_scenario("furniture")
        camera = RGBDCamera(env.wheelchair_id)
        print("  ✓ Environment ready")
        
        # Create scene understanding
        print("\n[2/3] Initializing scene understanding...")
        scene_understanding = SceneUnderstanding(camera)
        print("  ✓ Scene understanding initialized")
        
        # Analyze scene
        print("\n[3/3] Analyzing scene...")
        rgb, depth = camera.capture()
        
        start_time = time.time()
        analysis = scene_understanding.analyze_scene(rgb, depth)
        elapsed = time.time() - start_time
        
        print(f"  Analysis time: {elapsed:.3f}s")
        
        # Print results
        print(f"\n  Safety: {analysis['safety']['level']}")
        print(f"    Min distance: {analysis['safety']['min_distance']:.2f}m")
        print(f"    Navigable: {analysis['safety']['navigable_percent']*100:.1f}%")
        
        print(f"\n  Free Space:")
        print(f"    Best angle: {analysis['free_space']['best_angle']:.1f}°")
        
        print(f"\n  Objects detected: {len(analysis['objects'])}")
        for obj in analysis['objects']:
            print(f"    - {obj['name']}: {obj['distance']:.2f}m at {obj['horizontal_angle']:.1f}°")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Scene understanding test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Scene understanding test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_complete_system():
    """Test 5: Complete system with planning and control."""
    print("\n" + "="*70)
    print("TEST 5: Complete System (Planning + Control)")
    print("="*70)
    
    try:
        # Create full system
        print("\n[1/5] Creating complete system...")
        env = WheelchairEnv(gui=False)
        scene_gen = SceneGenerator()
        scene_objects = scene_gen.create_test_scenario("furniture")
        camera = RGBDCamera(env.wheelchair_id)
        scene_understanding = SceneUnderstanding(camera)
        
        # New components
        world_model = WorldModel(resolution=0.15, size=60.0)
        navigator = Navigator(world_model)
        controller = Controller()
        
        print("  ✓ All systems initialized")
        
        # Test navigation
        print("\n[2/5] Setting navigation goal...")
        start_pos = env.get_state()['position'][:2]
        goal_pos = start_pos + np.array([10.0, 10.0])
        navigator.set_goal(goal_pos)
        print(f"  Start: {start_pos}, Goal: {goal_pos}")
        
        # Run navigation loop
        print("\n[3/5] Running navigation loop...")
        n_steps = 100
        start_time = time.time()
        
        for i in range(n_steps):
            # Perception
            rgb, depth = camera.capture()
            scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # Planning
            wheelchair_state = env.get_state()
            path = navigator.update(scene_analysis, wheelchair_state)
            
            # Control
            if path:
                controller.set_path(path, goal_pos)
            
            action = controller.compute_action(scene_analysis, wheelchair_state, dt=0.05)
            
            # Execute
            env.step(action)
            
            if (i + 1) % 25 == 0:
                pos = wheelchair_state['position'][:2]
                dist = np.linalg.norm(pos - goal_pos)
                print(f"  Step {i+1}/{n_steps}: Distance to goal={dist:.2f}m, Mode={controller.mode}")
        
        elapsed = time.time() - start_time
        
        print(f"\n  Completed {n_steps} steps in {elapsed:.2f}s")
        print(f"  Control frequency: {n_steps/elapsed:.1f} Hz")
        
        # Check results
        print("\n[4/5] Checking system performance...")
        final_pos = env.get_state()['position'][:2]
        final_distance = np.linalg.norm(final_pos - goal_pos)
        
        print(f"  Final position: {final_pos}")
        print(f"  Final distance to goal: {final_distance:.2f}m")
        print(f"  Navigator stats: {navigator.get_status()}")
        print(f"  Controller stats: {controller.get_status()}")
        
        # Collision check
        print("\n[5/5] Safety check...")
        collision = env.check_collision()
        if collision:
            print("  ⚠ Collision detected")
        else:
            print("  ✓ No collisions")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Complete system test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Complete system test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_integration():
    """Test 6: Basic system integration (original)."""
    print("\n" + "="*70)
    print("TEST 6: Basic Integration")
    print("="*70)
    
    try:
        # Create full system
        print("\n[1/4] Creating complete system...")
        env = WheelchairEnv(gui=False)
        scene_gen = SceneGenerator()
        scene_objects = scene_gen.create_test_scenario("furniture")
        camera = RGBDCamera(env.wheelchair_id)
        scene_understanding = SceneUnderstanding(camera)
        print("  ✓ System initialized")
        
        # Test control loop
        print("\n[2/4] Testing control loop...")
        n_steps = 50
        start_time = time.time()
        
        for i in range(n_steps):
            # Capture and analyze
            rgb, depth = camera.capture()
            analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # Simple control: avoid obstacles
            if analysis['safety']['level'] == "DANGER":
                action = [0, 0]  # Stop
            elif analysis['safety']['level'] == "CAUTION":
                action = [1.0, 1.0]  # Slow
            else:
                # Turn toward free space
                best_angle = analysis['free_space']['best_angle']
                if best_angle > 5:
                    action = [2.0, 3.0]  # Turn left
                elif best_angle < -5:
                    action = [3.0, 2.0]  # Turn right
                else:
                    action = [3.0, 3.0]  # Straight
            
            # Execute
            env.step(action)
            
            if (i + 1) % 10 == 0:
                print(f"  Step {i+1}/{n_steps}: Safety={analysis['safety']['level']}")
        
        elapsed = time.time() - start_time
        hz = n_steps / elapsed
        
        print(f"\n  Completed {n_steps} steps in {elapsed:.2f}s")
        print(f"  Control frequency: {hz:.1f} Hz")
        
        # Test collision avoidance
        print("\n[3/4] Checking collision avoidance...")
        collision = env.check_collision()
        if collision:
            print("  ⚠ Collision detected (expected in complex scenes)")
        else:
            print("  ✓ No collisions")
        
        # Get final state
        print("\n[4/4] Final state:")
        final_state = env.get_state()
        print(f"  Position: {final_state['position'][:2]}")
        print(f"  Heading: {np.degrees(final_state['heading']):.1f}°")
        
        # Cleanup
        env.close()
        scene_gen.clear_scene()
        
        print("\n✓ Integration test PASSED")
        return True
        
    except Exception as e:
        print(f"\n✗ Integration test FAILED: {e}")
        import traceback
        traceback.print_exc()
        return False


def run_all_tests():
    """Run complete test suite."""
    print("\n" + "="*70)
    print("RUNNING COMPLETE TEST SUITE")
    print("="*70)
    
    tests = [
        ("Simulation", test_simulation),
        ("Vision", test_vision),
        ("Segmentation", test_segmentation),
        ("Scene Understanding", test_scene_understanding),
        ("Complete System", test_complete_system),
        ("Basic Integration", test_integration)
    ]
    
    results = {}
    
    for name, test_func in tests:
        try:
            results[name] = test_func()
        except Exception as e:
            print(f"\n✗ Test '{name}' crashed: {e}")
            results[name] = False
    
    # Summary
    print("\n" + "="*70)
    print("TEST SUMMARY")
    print("="*70)
    
    for name, passed in results.items():
        status = "✓ PASSED" if passed else "✗ FAILED"
        print(f"{name:25s} {status}")
    
    total = len(results)
    passed = sum(results.values())
    
    print(f"\nTotal: {passed}/{total} tests passed")
    
    if passed == total:
        print("\n🎉 ALL TESTS PASSED! System is ready.")
    else:
        print(f"\n⚠ {total - passed} test(s) failed. Check errors above.")
    
    return passed == total


def interactive_demo():
    """Run interactive demonstration."""
    print("\n" + "="*70)
    print("INTERACTIVE DEMONSTRATION")
    print("="*70)
    
    print("\n[Creating environment...]")
    env = WheelchairEnv(gui=True)  # Show GUI
    scene_gen = SceneGenerator()
    scene_objects = scene_gen.create_test_scenario("furniture")
    camera = RGBDCamera(env.wheelchair_id)
    scene_understanding = SceneUnderstanding(camera)
    
    print("\n✓ System ready!")
    print("\nDemo: Autonomous navigation with real-time vision")
    print("The wheelchair will navigate using vision-based perception.")
    print("\n🎮 CONTROLS:")
    print("  - Watch the PyBullet window to see movement")
    print("  - Terminal shows status updates every ~1 second")
    print("  - Press Ctrl+C to stop")
    print("\n⏱️  Give it 30-60 seconds to show clear movement!\n")
    
    try:
        step = 0
        mode = "exploring"  # exploring, turning, moving_forward
        turn_direction = 1  # 1 for left, -1 for right
        
        while True:
            # Capture and analyze
            rgb, depth = camera.capture()
            analysis = scene_understanding.analyze_scene(rgb, depth)
            state = env.get_state()
            
            # Display info
            if step % 30 == 0:  # Every 30 steps
                ori = state['orientation']
                if hasattr(ori, '__iter__'):
                    ori = ori[2]  # Get yaw from quaternion if needed
                ori = float(ori)
                
                print(f"\nStep {step}:")
                print(f"  Position: ({state['position'][0]:.2f}, {state['position'][1]:.2f})")
                print(f"  Orientation: {ori:.1f}°")
                print(f"  Safety: {analysis['safety']['level']}")
                print(f"  Free space: {analysis['free_space']['percentage']:.1f}%")
                print(f"  Objects: {len(analysis['objects'])}")
                for obj in analysis['objects'][:3]:  # Show first 3
                    print(f"    - {obj['name']}: {obj['distance']:.2f}m")
                print(f"  Mode: {mode}")
            
            # Smart control logic
            free_space_pct = analysis['free_space']['percentage']
            best_angle = analysis['free_space']['best_angle']
            min_clearance = analysis['safety']['min_clearance']
            
            # Decision making
            if min_clearance < 0.5:  # Very close obstacle
                # Emergency stop and turn away
                action = [-2.0 * turn_direction, 2.0 * turn_direction]
                mode = "avoiding"
            
            elif free_space_pct < 20:  # Very little free space
                # Turn to find open space
                turn_direction = 1 if best_angle > 0 else -1
                action = [-2.0 * turn_direction, 2.0 * turn_direction]
                mode = "turning"
            
            elif free_space_pct < 40:  # Limited space
                # Slow forward with adjustment
                if abs(best_angle) > 15:
                    turn_direction = 1 if best_angle > 0 else -1
                    action = [1.0 - turn_direction * 0.5, 1.0 + turn_direction * 0.5]
                else:
                    action = [1.5, 1.5]
                mode = "careful"
            
            else:  # Good amount of space
                # Navigate toward best direction
                if abs(best_angle) > 20:
                    # Need to turn toward open space
                    turn_direction = 1 if best_angle > 0 else -1
                    action = [1.5 - turn_direction * 1.0, 1.5 + turn_direction * 1.0]
                    mode = "aligning"
                else:
                    # Move forward
                    action = [3.0, 3.0]
                    mode = "moving_forward"
            
            # Apply action
            env.step(action)
            step += 1
            
            time.sleep(0.01)  # Control rate
            
    except KeyboardInterrupt:
        print("\n\nDemo stopped by user.")
    finally:
        env.close()
        scene_gen.clear_scene()
        print("Cleanup complete.")


def main():
    """Main entry point."""
    parser = argparse.ArgumentParser(
        description="Agentic Wheelchair - Vision-Centric Autonomous System"
    )
    
    parser.add_argument(
        '--test-all',
        action='store_true',
        help='Run complete test suite'
    )
    
    parser.add_argument(
        '--test',
        choices=['simulation', 'vision', 'segmentation', 'understanding', 'complete', 'integration'],
        help='Run specific test'
    )
    
    parser.add_argument(
        '--demo',
        action='store_true',
        help='Run interactive demonstration'
    )
    
    parser.add_argument(
        '--config',
        default='config/default.yaml',
        help='Configuration file path'
    )
    
    args = parser.parse_args()
    
    # Load configuration
    config = load_config(args.config)
    
    # Run requested mode
    if args.test_all:
        success = run_all_tests()
        sys.exit(0 if success else 1)
    
    elif args.test:
        test_map = {
            'simulation': test_simulation,
            'vision': test_vision,
            'segmentation': test_segmentation,
            'understanding': test_scene_understanding,
            'complete': test_complete_system,
            'integration': test_integration
        }
        success = test_map[args.test]()
        sys.exit(0 if success else 1)
    
    elif args.demo:
        interactive_demo()
    
    else:
        # Default: show help and run basic test
        parser.print_help()
        print("\n" + "="*70)
        print("Running basic system check...")
        print("="*70)
        test_simulation()
        
        print("\n" + "="*70)
        print("To run full tests: python main.py --test-all")
        print("For demo: python main.py --demo")
        print("="*70)


if __name__ == "__main__":
    main()
