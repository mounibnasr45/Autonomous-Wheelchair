"""
Complete Autonomous Navigation Demo

Demonstrates full system integration:
- Vision-based perception
- Occupancy mapping
- Path planning
- Intelligent control
- Safety monitoring
"""

import sys
import time
import numpy as np
from pathlib import Path

# Add parent directory to path
sys.path.insert(0, str(Path(__file__).parent))

print("=" * 70)
print("AUTONOMOUS WHEELCHAIR - COMPLETE SYSTEM DEMO")
print("=" * 70)
print()

# Import all components
try:
    from simulation import WheelchairEnv, RGBDCamera, SceneGenerator
    from perception import SemanticSegmenter, SceneUnderstanding
    from reasoning import WorldModel
    from planning import Navigator
    from control import Controller
    
    print("[OK] All modules imported successfully")
except ImportError as e:
    print(f"[ERROR] Import error: {e}")
    print("\nPlease ensure all dependencies are installed.")
    sys.exit(1)


def demo_integrated_navigation():
    """
    Complete demonstration of integrated autonomous navigation.
    
    Showcases:
    1. Scene perception (RGB-D + Segmentation)
    2. Occupancy mapping
    3. Path planning (A*)
    4. Intelligent control (PID + reactive)
    5. Safety monitoring
    """
    print("\n" + "="*70)
    print("DEMO: Integrated Autonomous Navigation")
    print("="*70)
    
    # ========== SETUP ==========
    print("\n[1/6] Setting up environment...")
    env = WheelchairEnv(gui=True)
    
    # Configure PyBullet GUI for better visibility
    import pybullet as p
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
    p.resetDebugVisualizerCamera(
        cameraDistance=25.0,
        cameraYaw=45,
        cameraPitch=-40,
        cameraTargetPosition=[15, 15, 0]  # Look at center of 30x30 room
    )
    
    scene_gen = SceneGenerator()
    
    # Create SIMPLE scenario with NO WALLS - just open space with a few obstacles
    print("  Creating simple open space with obstacles...")
    # Don't use pre-made scenarios - create custom simple scene
    # Just add a few obstacles in open space
    env.add_obstacle([10, 10, 0.5], size=1.0)
    env.add_obstacle([15, 15, 0.5], size=1.0)
    env.add_obstacle([20, 10, 0.5], size=1.0)
    
    # Set wheelchair starting position - open space, no walls
    start_position = np.array([5.0, 5.0, 0.15])
    env.reset(position=start_position, heading=0.0)
    print(f"  Start position: {start_position[:2]}")
    
    # Set goal position - not too far, clear path initially
    goal_position = np.array([15.0, 5.0])
    
    # Add visual goal marker
    env.add_goal_pipe(goal_position)
    print(f"  Goal position: {goal_position}")
    
    print("\n[2/6] Initializing perception system...")
    camera = RGBDCamera(env.wheelchair_id)
    scene_understanding = SceneUnderstanding(camera)
    print("  [OK] Camera and scene understanding ready")
    
    print("\n[3/6] Initializing world model and planner...")
    world_model = WorldModel(resolution=0.15, size=60.0)
    navigator = Navigator(world_model)
    print("  [OK] World model and navigator ready")
    
    print("\n[4/6] Initializing controller...")
    controller = Controller(config={
        'max_speed': 2.5,
        'cruise_speed': 2.0,
        'slow_speed': 0.8,
        'danger_distance': 0.8,
        'caution_distance': 2.0,
    })
    print("  [OK] Controller ready")
    
    print("\n[5/6] Planning initial path...")
    navigator.set_goal(goal_position)
    print("  [OK] Goal set")
    
    print("\n[6/6] Starting navigation...")
    print("\n" + "="*70)
    print("NAVIGATION IN PROGRESS")
    print("="*70)
    print("Watch the PyBullet window!")
    print("Press Ctrl+C to stop\n")
    
    # ========== MAIN NAVIGATION LOOP ==========
    try:
        step = 0
        dt = 0.05  # 20 Hz control rate
        last_status_time = time.time()
        
        while True:
            step += 1
            
            # 1. PERCEPTION: Capture and analyze scene
            rgb, depth = camera.capture()
            scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # 2. STATE: Get current wheelchair state
            wheelchair_state = env.get_state()
            position = wheelchair_state['position'][:2]
            
            # 3. PLANNING: Update navigator and get path
            path = navigator.update(scene_analysis, wheelchair_state)
            
            # 4. CONTROL: Compute action based on perception and plan
            if path is not None and len(path) > 0:
                controller.set_path(path, goal_position)
            
            action = controller.compute_action(
                scene_analysis, wheelchair_state, dt
            )
            
            # 5. EXECUTION: Apply action
            env.step(action)
            
            # 6. SAFETY: Check for collisions
            if env.check_collision():
                print("\n[WARNING] COLLISION DETECTED!")
                controller.trigger_emergency_stop("collision")
            
            # Calculate distance to goal (needed for goal check and status)
            distance_to_goal = np.linalg.norm(position - goal_position)
            
            # Display status every 2 seconds
            if time.time() - last_status_time > 2.0:
                print(f"\n{'='*70}")
                print(f"Step {step} | Time: {step*dt:.1f}s")
                print(f"{'='*70}")
                print(f"Position: ({position[0]:.2f}, {position[1]:.2f})")
                print(f"Distance to goal: {distance_to_goal:.2f}m")
                print(f"Safety: {scene_analysis['safety']['level']}")
                print(f"Controller mode: {controller.mode}")
                print(f"Free space: {scene_analysis['free_space'].get('percentage', 0):.1f}%")
                
                if path:
                    print(f"Path waypoints: {len(path)}")
                else:
                    print("Path: None")
                
                # Show objects detected
                objects = scene_analysis['objects']
                if objects:
                    print(f"Objects detected: {len(objects)}")
                    for obj in objects[:3]:
                        print(f"  - {obj['name']}: {obj['distance']:.2f}m")
                
                last_status_time = time.time()
            
            # Check if goal reached
            if distance_to_goal < 1.0:
                print("\n" + "="*70)
                print("[SUCCESS] GOAL REACHED!")
                print("="*70)
                print(f"Final position: {position}")
                print(f"Steps taken: {step}")
                print(f"Time elapsed: {step*dt:.1f}s")
                print(f"Controller stats: {controller.stats}")
                print(f"Navigator stats: {navigator.stats}")
                break
            
            # Safety timeout
            if step > 10000:  # 500 seconds max
                print("\n⏱️  Timeout - Demo ended")
                break
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\n" + "="*70)
        print("Demo stopped by user")
        print("="*70)
    
    finally:
        # Cleanup
        print("\nFinal Statistics:")
        print(f"  Controller: {controller.get_status()}")
        print(f"  Navigator: {navigator.get_status()}")
        
        env.close()
        scene_gen.clear_scene()
        print("\nCleanup complete.")


def demo_reactive_exploration():
    """
    Simpler demo: Reactive exploration without path planning.
    Just uses perception + controller for obstacle avoidance.
    """
    print("\n" + "="*70)
    print("DEMO: Reactive Exploration (No Planning)")
    print("="*70)
    
    print("\n[1/4] Setting up environment...")
    env = WheelchairEnv(gui=True)
    scene_gen = SceneGenerator()
    scene_gen.create_test_scenario("furniture")
    
    print("\n[2/4] Initializing perception...")
    camera = RGBDCamera(env.wheelchair_id)
    scene_understanding = SceneUnderstanding(camera)
    
    print("\n[3/4] Initializing controller...")
    controller = Controller()
    controller.mode = "idle"  # Exploration mode
    
    print("\n[4/4] Starting exploration...")
    print("The wheelchair will explore and avoid obstacles.")
    print("Press Ctrl+C to stop\n")
    
    try:
        step = 0
        dt = 0.05
        
        while True:
            step += 1
            
            # Perception
            rgb, depth = camera.capture()
            scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # State
            wheelchair_state = env.get_state()
            
            # Control (exploration mode)
            action = controller.compute_action(scene_analysis, wheelchair_state, dt)
            
            # Execute
            env.step(action)
            
            # Safety check
            if env.check_collision():
                controller.trigger_emergency_stop("collision")
            
            # Status every 50 steps
            if step % 50 == 0:
                pos = wheelchair_state['position'][:2]
                print(f"Step {step}: Pos=({pos[0]:.2f}, {pos[1]:.2f}), "
                      f"Safety={scene_analysis['safety']['level']}, "
                      f"Mode={controller.mode}")
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\nExploration stopped.")
    
    finally:
        env.close()
        scene_gen.clear_scene()


def demo_safety_features():
    """
    Demonstrate safety features and emergency responses.
    """
    print("\n" + "="*70)
    print("DEMO: Safety Features")
    print("="*70)
    
    print("\n[1/3] Setting up challenging environment...")
    env = WheelchairEnv(gui=True)
    scene_gen = SceneGenerator()
    
    # Create narrow corridor with obstacles
    scene_gen.create_test_scenario("narrow")
    
    print("\n[2/3] Initializing systems...")
    camera = RGBDCamera(env.wheelchair_id)
    scene_understanding = SceneUnderstanding(camera)
    controller = Controller()
    
    print("\n[3/3] Testing safety responses...")
    print("Wheelchair will navigate narrow spaces with aggressive obstacles.")
    print("Watch for emergency stops!\n")
    
    try:
        step = 0
        dt = 0.05
        
        while step < 2000:  # 100 second demo
            step += 1
            
            # Perception
            rgb, depth = camera.capture()
            scene_analysis = scene_understanding.analyze_scene(rgb, depth)
            
            # State
            wheelchair_state = env.get_state()
            
            # Control
            action = controller.compute_action(scene_analysis, wheelchair_state, dt)
            
            # Execute
            env.step(action)
            
            # Check collision
            if env.check_collision():
                print(f"\n[WARNING] Step {step}: COLLISION - Emergency stop activated!")
                controller.trigger_emergency_stop("collision")
            
            # Report safety events
            if scene_analysis['safety']['level'] == "DANGER":
                print(f"Step {step}: [DANGER] - Min distance: "
                      f"{scene_analysis['safety']['min_distance']:.2f}m")
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\nSafety demo stopped.")
    
    finally:
        print(f"\nSafety Statistics:")
        print(f"  Emergency stops: {controller.stats['emergency_stops']}")
        print(f"  Collisions avoided: {controller.stats['collisions_avoided']}")
        
        env.close()
        scene_gen.clear_scene()


def main():
    """Main entry point."""
    import argparse
    
    parser = argparse.ArgumentParser(
        description="Autonomous Wheelchair - Complete System Demos"
    )
    
    parser.add_argument(
        '--demo',
        choices=['full', 'reactive', 'safety'],
        default='full',
        help='Demo to run (default: full)'
    )
    
    args = parser.parse_args()
    
    print("\nAvailable Demos:")
    print("  full     - Complete system with path planning")
    print("  reactive - Simple reactive exploration")
    print("  safety   - Safety features demonstration")
    print()
    
    if args.demo == 'full':
        demo_integrated_navigation()
    elif args.demo == 'reactive':
        demo_reactive_exploration()
    elif args.demo == 'safety':
        demo_safety_features()


if __name__ == "__main__":
    main()
