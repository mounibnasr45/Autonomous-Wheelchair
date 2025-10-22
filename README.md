# 🦽 Autonomous Wheelchair Navigation System

A complete vision-based autonomous navigation system for wheelchairs using deep learning perception, occupancy mapping, path planning, and intelligent control.

## 🎯 Features

### ✅ **Complete System Integration**
- **Vision-Based Perception**: RGB-D camera simulation with semantic segmentation (SegFormer)
- **World Modeling**: Real-time occupancy grid mapping
- **Path Planning**: A* algorithm for optimal path finding
- **Intelligent Control**: PID-based smooth motion control with reactive obstacle avoidance
- **Safety Monitoring**: Multi-level safety system with emergency stop

### 🏗️ **Architecture**

```
┌─────────────────────────────────────────────────────────────┐
│                    AUTONOMOUS WHEELCHAIR                     │
└─────────────────────────────────────────────────────────────┘
                              │
        ┌─────────────────────┼─────────────────────┐
        │                     │                     │
    ┌───▼───┐           ┌─────▼─────┐         ┌────▼────┐
    │Percep-│           │  Planning  │         │ Control │
    │ tion  │──────────▶│ Navigator  │────────▶│   PID   │
    └───────┘           └───────────┘         └─────────┘
        │                     │                     │
        │                     ▼                     │
        │              ┌─────────────┐              │
        └─────────────▶│World Model  │              │
                       │ Occupancy   │              │
                       └─────────────┘              │
                                                    │
                                    ┌───────────────▼────────────┐
                                    │    PyBullet Simulation     │
                                    │  Wheelchair Environment    │
                                    └────────────────────────────┘
```

## 📦 Installation

### 1. Clone or Download
```bash
cd new_wheelchair
```

### 2. Create Virtual Environment (Recommended)
```bash
python -m venv venv

# Windows
venv\Scripts\activate

# Linux/Mac
source venv/bin/activate
```

### 3. Install Dependencies
```bash
pip install -r requirements.txt
```

**Note**: First run will download the SegFormer model (~100MB) automatically.

## 🚀 Quick Start

### Run Complete System Demo
```bash
python demo_complete.py --demo full
```

This demonstrates:
- ✅ Vision-based perception
- ✅ Occupancy mapping
- ✅ Path planning (A*)
- ✅ PID control
- ✅ Safety monitoring
- ✅ Goal-directed navigation

### Other Demos

**Reactive Exploration** (no path planning):
```bash
python demo_complete.py --demo reactive
```

**Safety Features**:
```bash
python demo_complete.py --demo safety
```

**Original Tests**:
```bash
# Run all tests
python main.py --test-all

# Run specific test
python main.py --test vision

# Interactive demo
python main.py --demo
```

## 🧩 Components

### 1. **Simulation** (`simulation/`)
- `wheelchair_env.py`: PyBullet physics simulation
- `camera_simulator.py`: RGB-D camera (RealSense-like)
- `scene_generator.py`: Procedural environment generation

### 2. **Perception** (`perception/`)
- `semantic_segmentation.py`: SegFormer-based pixel-wise classification
- `scene_understanding.py`: Multi-modal scene analysis (RGB+Depth+Semantic)

### 3. **Reasoning** (`reasoning/`)
- `world_model.py`: Occupancy grid mapping and A* path planning

### 4. **Planning** (`planning/`)
- `navigator.py`: High-level navigation system integrating perception and planning

### 5. **Control** (`control/`)
- `controller.py`: High-level decision-making and action selection
- `pid_controller.py`: PID-based smooth motion control

## 🎮 Usage Examples

### Basic Usage

```python
from simulation import WheelchairEnv, RGBDCamera, SceneGenerator
from perception import SceneUnderstanding
from planning import Navigator
from control import Controller

# Setup
env = WheelchairEnv(gui=True)
camera = RGBDCamera(env.wheelchair_id)
scene_understanding = SceneUnderstanding(camera)
navigator = Navigator()
controller = Controller()

# Set goal
goal = np.array([10.0, 10.0])
navigator.set_goal(goal)

# Main loop
while True:
    # Perception
    rgb, depth = camera.capture()
    scene_analysis = scene_understanding.analyze_scene(rgb, depth)
    
    # Planning
    wheelchair_state = env.get_state()
    path = navigator.update(scene_analysis, wheelchair_state)
    
    # Control
    if path:
        controller.set_path(path, goal)
    action = controller.compute_action(scene_analysis, wheelchair_state, dt=0.05)
    
    # Execute
    env.step(action)
```

### Custom Configuration

```python
# Custom controller settings
controller = Controller(config={
    'max_speed': 3.0,
    'danger_distance': 0.8,
    'cruise_speed': 2.0,
    'linear_pid': (1.5, 0.2, 0.1),  # More aggressive
})

# Custom navigator settings
navigator = Navigator(config={
    'map_resolution': 0.1,
    'map_size': 100.0,  # Larger map
    'replan_threshold': 3.0,
})
```

## 🛡️ Safety Features

1. **Multi-Level Safety**:
   - `SAFE`: Normal operation
   - `LIMITED`: Reduced navigable space
   - `CAUTION`: Close obstacles (< 1.5m)
   - `DANGER`: Immediate threat (< 0.5m)

2. **Emergency Stop**:
   - Automatic trigger on collision
   - Configurable stop duration
   - Safe recovery

3. **Reactive Avoidance**:
   - Real-time obstacle detection
   - Dynamic speed adjustment
   - Evasive maneuvers

## 📊 Performance

- **Perception**: ~10-20 Hz (depends on GPU)
- **Control Loop**: 20 Hz
- **Path Planning**: ~100ms per plan
- **Map Update**: Every 5 frames

## 🧪 Testing

Run comprehensive tests:
```bash
python main.py --test-all
```

Individual tests:
```bash
python main.py --test simulation
python main.py --test vision
python main.py --test segmentation
python main.py --test understanding
python main.py --test integration
```

## 🔧 Configuration

Create `config/default.yaml`:
```yaml
perception:
  model: "nvidia/segformer-b0-finetuned-ade-512-512"
  device: "auto"  # cuda, cpu, or auto

control:
  max_speed: 2.5
  cruise_speed: 2.0
  danger_distance: 0.8

planning:
  map_resolution: 0.15
  map_size: 60.0
```

## 📈 Future Enhancements

- [ ] Dynamic obstacle prediction
- [ ] Object tracking
- [ ] Multi-goal task planning
- [ ] ROS/ROS2 integration
- [ ] Real hardware interface (RealSense D435)
- [ ] Learning-based control
- [ ] Human-aware navigation

## 🤝 Contributing

This is a research/educational project. Contributions welcome!

## 📝 License

MIT License - See LICENSE file for details

## 🙏 Acknowledgments

- **SegFormer**: Semantic segmentation model by NVIDIA
- **PyBullet**: Physics simulation
- **HuggingFace**: Model hosting and transformers library

## 📞 Support

For issues, questions, or suggestions:
- Create an issue in the repository
- Review the code documentation
- Check the demo files for examples

---

**Built with ❤️ for autonomous mobility research**
