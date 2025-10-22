# 📁 Project Structure

```
new_wheelchair/
│
├── 📄 main.py                    # Main test suite (updated)
├── 📄 demo_complete.py           # Complete system demos (NEW)
├── 📄 requirements.txt           # Dependencies (NEW)
├── 📄 README.md                  # Documentation (NEW)
├── 📄 QUICKSTART.md             # Quick start guide (NEW)
├── 📄 COMPLETION.md             # Implementation summary (NEW)
├── 📄 PROJECT_STRUCTURE.md      # This file (NEW)
│
├── 📂 simulation/               # Physics simulation
│   ├── __init__.py
│   ├── wheelchair_env.py        # PyBullet environment (RL removed)
│   ├── camera_simulator.py     # RGB-D camera
│   └── scene_generator.py      # Procedural environments
│
├── 📂 perception/               # Vision and understanding
│   ├── __init__.py
│   ├── semantic_segmentation.py  # SegFormer segmentation
│   └── scene_understanding.py    # Multi-modal analysis
│
├── 📂 reasoning/                # World modeling
│   ├── __init__.py
│   └── world_model.py           # Occupancy grid + A* planner
│
├── 📂 planning/                 # Navigation planning (NEW)
│   ├── __init__.py
│   └── navigator.py             # High-level navigation
│
└── 📂 control/                  # Motion control (NEW)
    ├── __init__.py
    ├── controller.py            # Decision-making controller
    └── pid_controller.py        # PID motion control

```

## 🔄 Data Flow

```
┌─────────────────────────────────────────────────────────────┐
│                     MAIN CONTROL LOOP                        │
│                    (demo_complete.py)                        │
└──────────────┬──────────────────────────────────────────────┘
               │
               ▼
    ┌──────────────────┐
    │  1. PERCEPTION   │  RGB-D Camera → Segmentation → Scene Analysis
    │  (perception/)   │
    └────────┬─────────┘
             │ scene_analysis
             ▼
    ┌──────────────────┐
    │  2. PLANNING     │  Update Map → Plan Path → Get Waypoints
    │  (planning/)     │
    └────────┬─────────┘
             │ path
             ▼
    ┌──────────────────┐
    │  3. CONTROL      │  Compute Actions → PID Smoothing
    │  (control/)      │
    └────────┬─────────┘
             │ wheel_speeds
             ▼
    ┌──────────────────┐
    │  4. EXECUTION    │  Apply Forces → Step Simulation
    │  (simulation/)   │
    └──────────────────┘
```

## 📦 Module Dependencies

```
simulation/
  ├─ pybullet
  ├─ numpy
  └─ pybullet_data

perception/
  ├─ torch
  ├─ transformers (SegFormer)
  ├─ numpy
  └─ opencv (cv2)

reasoning/
  ├─ numpy
  └─ (no external deps)

planning/
  ├─ numpy
  ├─ reasoning (WorldModel)
  └─ perception (scene_analysis)

control/
  ├─ numpy
  └─ (no external deps)

demos/
  ├─ All above modules
  └─ time, sys, pathlib
```

## 🎯 Entry Points

### For Users:
1. **`demo_complete.py`** - Start here! Complete demos
2. **`main.py`** - Run tests and validation

### For Developers:
1. **`control/controller.py`** - Modify control logic
2. **`planning/navigator.py`** - Tune planning parameters
3. **`simulation/scene_generator.py`** - Create new scenarios

## 📊 File Sizes (approx)

| File | Lines | Purpose |
|------|-------|---------|
| `demo_complete.py` | 445 | Main demos |
| `main.py` | 630 | Test suite |
| `control/controller.py` | 370 | High-level control |
| `control/pid_controller.py` | 180 | PID control |
| `planning/navigator.py` | 215 | Navigation |
| `perception/scene_understanding.py` | 310 | Scene analysis |
| `perception/semantic_segmentation.py` | 260 | Segmentation |
| `reasoning/world_model.py` | 370 | Mapping + A* |
| `simulation/wheelchair_env.py` | 310 | Environment |
| `simulation/camera_simulator.py` | 210 | Camera |
| `simulation/scene_generator.py` | 310 | Scenes |

**Total: ~3,600 lines of code**

## 🔑 Key Classes

### Simulation Layer:
- `WheelchairEnv` - Main simulation environment
- `RGBDCamera` - Virtual depth camera
- `SceneGenerator` - Procedural environment generation

### Perception Layer:
- `SemanticSegmenter` - Pixel-wise classification
- `SceneUnderstanding` - Multi-modal scene analysis

### Reasoning Layer:
- `OccupancyGrid` - 2D spatial representation
- `AStarPlanner` - Path planning algorithm
- `WorldModel` - Combined mapping + planning

### Planning Layer:
- `Navigator` - High-level navigation manager

### Control Layer:
- `Controller` - Decision-making and action selection
- `PIDController` - Low-level motion control
- `DualPIDController` - Differential drive control

## 🔍 Function Call Flow (Typical)

```python
# 1. Setup
env = WheelchairEnv(gui=True)
camera = RGBDCamera(env.wheelchair_id)
scene_understanding = SceneUnderstanding(camera)
navigator = Navigator()
controller = Controller()

# 2. Set goal
navigator.set_goal([10.0, 10.0])

# 3. Main loop
while not done:
    # Sense
    rgb, depth = camera.capture()
    scene_analysis = scene_understanding.analyze_scene(rgb, depth)
    
    # Think
    wheelchair_state = env.get_state()
    path = navigator.update(scene_analysis, wheelchair_state)
    
    # Act
    if path:
        controller.set_path(path)
    action = controller.compute_action(scene_analysis, wheelchair_state, dt)
    
    # Execute
    env.step(action)
```

## 🎨 Code Style

- **Python 3.8+** compatible
- **Type hints** for function signatures
- **Docstrings** for all classes and functions
- **Comments** for complex logic
- **Numpy-style** array handling
- **Clean imports** organized by standard/external/local

## 📚 Documentation Files

| File | Purpose |
|------|---------|
| `README.md` | Complete documentation |
| `QUICKSTART.md` | 5-minute setup guide |
| `COMPLETION.md` | Implementation summary |
| `PROJECT_STRUCTURE.md` | This file |

## 🧪 Test Files

All tests in `main.py`:
1. `test_simulation()` - PyBullet environment
2. `test_vision()` - RGB-D camera
3. `test_segmentation()` - SegFormer
4. `test_scene_understanding()` - Scene analysis
5. `test_complete_system()` - Full integration
6. `test_integration()` - Basic reactive control

Run with:
```bash
python main.py --test-all
```

---

**Navigation tip:** Start with `QUICKSTART.md`, then explore the code!
