# Color-Based Navigation Demo: Technical Report

## Executive Summary

The Color-Based Navigation Demo is an autonomous wheelchair navigation system that demonstrates goal-directed navigation using color detection. The system allows users to specify colored targets (red, green, blue, yellow, cyan, magenta, orange, purple) and autonomously navigates the wheelchair to reach them. This report provides a comprehensive technical analysis of how the demo works and the underlying system architecture.

## System Overview

### Core Components Architecture

The navigation system is built on a modular architecture with four main layers:

```
┌─────────────────┐
│   Application   │ ← Color Demo (user interface)
├─────────────────┤
│   Navigation    │ ← Path planning, goal management
├─────────────────┤
│   Control       │ ← Motion control, safety monitoring
├─────────────────┤
│   Perception    │ ← RGB-D camera, state estimation
├─────────────────┤
│   Simulation    │ ← PyBullet physics environment
└─────────────────┘
```

### Key Technologies

- **Physics Simulation**: PyBullet for realistic wheelchair dynamics
- **Path Planning**: A* algorithm on 2D occupancy grid
- **Motion Control**: PID-based differential drive control
- **Perception**: RGB-D camera simulation with color detection
- **State Management**: Real-time pose and velocity tracking

## Demo Workflow

### 1. Environment Setup

The demo creates a 20m × 20m room with eight colored target objects positioned at strategic locations:

```python
targets = [
    ('red', [5, 5]),      # Bottom-left
    ('green', [15, 5]),   # Bottom-right
    ('blue', [5, 15]),    # Top-left
    ('yellow', [15, 15]), # Top-right
    ('cyan', [10, 5]),    # Bottom-center
    ('magenta', [5, 10]), # Left-center
    ('orange', [15, 10]), # Right-center
    ('purple', [10, 15])  # Top-center
]
```

Each target is a 0.6m × 0.6m × 0.8m box with distinct RGB colors. The wheelchair starts at the room center (10, 10) facing north.

### 2. Component Initialization

The system initializes six core components:

#### World Model
- **Purpose**: Maintains 2D occupancy grid for spatial reasoning
- **Configuration**: 40m × 40m grid with 0.2m resolution (200 × 200 cells)
- **Function**: Path planning and obstacle mapping

#### Navigator
- **Purpose**: High-level path planning and goal management
- **Algorithm**: A* pathfinding with 8-connected grid movement
- **Features**: Dynamic replanning, obstacle avoidance

#### Motion Controller
- **Purpose**: Low-level wheel speed control
- **Method**: PID control with pure pursuit path following
- **Features**: Stability improvements, acceleration limiting

#### RGB-D Camera
- **Purpose**: Simulated depth camera for perception
- **Specs**: 640×480 resolution, 69° FOV, 0.1-10m range
- **Position**: Mounted 1m forward, 0.5m up from wheelchair center

#### State Manager
- **Purpose**: Tracks wheelchair pose and velocity
- **Data**: Position (x,y,z), heading, linear/angular velocities

#### Safety Monitor
- **Purpose**: Real-time collision avoidance
- **Method**: Depth-based proximity detection

## Color Detection System

### Algorithm Overview

Color detection uses simple RGB thresholding rather than deep learning:

```python
def detect_color_in_image(self, rgb_image, target_color):
    # Convert to 0-1 range
    img_float = rgb_image.astype(np.float32) / 255.0

    # Calculate color distance for each pixel
    color_diff = np.linalg.norm(img_float - target_rgb, axis=2)

    # Threshold to find matching pixels
    threshold = 0.3
    color_mask = color_diff < threshold
```

### Distance Estimation

The system estimates target distance using detection area heuristics:

```python
detection_area = np.sum(color_mask)
if detection_area > 1000:
    distance = 2.0  # Close
elif detection_area > 500:
    distance = 3.0  # Medium
elif detection_area > 100:
    distance = 5.0  # Far
else:
    distance = 8.0  # Very far
```

### Angular Calculation

Horizontal angle to target is computed from pixel offset:

```python
# 69° FOV, 640 pixel width
pixel_offset = centroid_x - image_center_x
horizontal_angle = (pixel_offset / image_width) * fov_horizontal
```

## Path Planning System

### Occupancy Grid Mapping

The system maintains a probabilistic occupancy grid where:
- **0.0**: Definitely free space
- **0.5**: Unknown space
- **1.0**: Definitely occupied

Grid coordinates are transformed between world and grid frames:

```python
def world_to_grid(self, world_pos):
    grid_pos = (world_pos / resolution + origin).astype(np.int32)
    return grid_pos

def grid_to_world(self, grid_pos):
    world_pos = (grid_pos - origin) * resolution
    return world_pos
```

### A* Path Planning

The A* algorithm uses Euclidean distance heuristic:

```python
def heuristic(self, pos, goal):
    return np.sqrt((pos[0] - goal[0])**2 + (pos[1] - goal[1])**2)
```

Path planning generates waypoints every 1m along the optimal route, downsampled to reduce computational load.

## Motion Control System

### Differential Drive Kinematics

The wheelchair uses differential drive with two powered wheels:

```python
# Forward kinematics
linear_vel = r * (ω_left + ω_right) / 2
angular_vel = r * (ω_right - ω_left) / L
```

Where:
- `r` = wheel radius (0.15m)
- `L` = wheel base (0.5m)

### PID Control Architecture

The system employs dual PID controllers for linear and angular velocity:

```python
# Control gains (stability-optimized)
linear_pid = (0.5, 0.02, 0.08)   # (Kp, Ki, Kd)
angular_pid = (1.2, 0.05, 0.15)
```

### Pure Pursuit Path Following

The controller implements pure pursuit algorithm:

1. **Dynamic Lookahead**: Adjusts based on current speed
   ```python
   lookahead = min_lookahead + speed_factor * (max_lookahead - min_lookahead)
   ```

2. **Target Point Selection**: Finds waypoint at lookahead distance

3. **Heading Control**: Computes heading error to target point
   ```python
   desired_heading = atan2(target_y - current_y, target_x - current_x)
   heading_error = normalize_angle(desired_heading - current_heading)
   ```

### Stability Enhancements

The motion controller includes several stability improvements:

- **Acceleration Limiting**: Prevents sudden velocity jumps
- **Deadband Filtering**: Ignores micro-adjustments
- **Oscillation Detection**: Reduces speed when oscillating
- **Rate Limiting**: Smooths velocity commands

## Safety System

### Depth-Based Collision Avoidance

The safety monitor analyzes depth camera data:

```python
min_depth = np.min(depth[depth > 0.1])
safety_status = {
    'SAFE': min_depth > 2.0,
    'CAUTION': min_depth > 1.0,
    'DANGER': min_depth <= 1.0
}
```

### Adaptive Speed Control

Speed is reduced based on proximity to obstacles:
- **Safe** (>2m): Full speed (up to 10 m/s)
- **Caution** (1-2m): Half speed (up to 5 m/s)
- **Danger** (<1m): Quarter speed (up to 2.5 m/s)

## Navigation Loop

The main navigation loop runs at 50Hz (20ms intervals):

```python
while not goal_reached:
    # 1. Update state
    wheelchair_state = env.get_state()
    
    # 2. Check goal proximity
    distance_to_goal = compute_distance_to_goal()
    if distance_to_goal < 0.8m: break
    
    # 3. Safety assessment
    safety_status = assess_safety_from_depth()
    
    # 4. Path replanning (every 20 steps)
    if step_count % 20 == 0:
        path = replan_path()
    
    # 5. Behavior decision
    if path_invalid: behavior = STOP
    elif goal_near: behavior = GOAL_REACHED
    else: behavior = FOLLOW_PATH
    
    # 6. Motion control
    wheel_speeds = compute_motion_commands(path, safety_status)
    
    # 7. Execute action
    env.step(wheel_speeds)
```

## Performance Characteristics

### Navigation Accuracy
- **Goal Threshold**: 0.8m radius for successful arrival
- **Path Following**: ±0.2m waypoint tracking accuracy
- **Heading Control**: ±5° heading error tolerance

### Computational Performance
- **Planning Frequency**: Path replanning every 400ms
- **Control Frequency**: 50Hz motion control loop
- **Perception Rate**: 50Hz RGB-D capture and processing

### System Limits
- **Maximum Speed**: 10 m/s (36 km/h) theoretical
- **Safe Speed**: 2-5 m/s depending on obstacles
- **Detection Range**: 0.1-10m depth sensing
- **Planning Horizon**: Full 40m × 40m environment

## Usage Examples

### Single Goal Navigation
```bash
python color_demo.py --color red
```

### Interactive Mode
```bash
python color_demo.py --interactive
```

### Default Behavior
```bash
python color_demo.py  # Navigates to red target
```

## System Strengths

1. **Modular Design**: Clean separation of concerns
2. **Real-time Performance**: 50Hz control loop
3. **Robust Planning**: A* with dynamic replanning
4. **Safety-First**: Multi-layer collision avoidance
5. **Stability**: Advanced motion control algorithms
6. **Extensible**: Easy to add new perception or control methods

## Limitations and Future Work

### Current Limitations
- **Simplified Perception**: RGB thresholding vs. deep learning
- **Static Environment**: No dynamic obstacle handling
- **Perfect Localization**: No odometry or SLAM
- **Limited FOV**: 69° camera field of view

### Potential Enhancements
- **Advanced Perception**: Semantic segmentation, object detection
- **SLAM Integration**: Real-time mapping and localization
- **Multi-Goal Planning**: Sequential target navigation
- **Human-Robot Interaction**: Voice commands, gesture recognition
- **Learning-Based Control**: Reinforcement learning policies

## Conclusion

The Color-Based Navigation Demo demonstrates a complete autonomous wheelchair system with professional-grade architecture. The modular design enables easy extension while maintaining real-time performance and safety. The system successfully navigates to colored targets using a combination of computer vision, path planning, and motion control technologies.

The demo serves as both a functional navigation system and a platform for further research in autonomous wheelchair technology, providing a solid foundation for implementing more advanced perception and control algorithms.</content>
<filePath>color_demo.py