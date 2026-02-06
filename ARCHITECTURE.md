# MPC AUTONOMOUS NAVIGATION - ARCHITECTURE

## 📐 System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                         MAIN APPLICATION                         │
│                          (main.cpp)                              │
├──────────────────────────────────────────────────────────────────┤
│                                                                  │
│  ┌─────────────┐      ┌──────────────┐      ┌──────────────┐     │
│  │   GLUT      │─────▶│ TIMER        │─────▶│  DISPLAY     │     │
│  │   INIT      │      │ CALLBACK     │      │  CALLBACK    │     │
│  └─────────────┘      └──────┬───────┘      └──────┬───────┘     │
│                              │                      │            │
│                              ▼                      ▼            │
│                      ┌───────────────┐     ┌──────────────┐      │
│                      │ CONTROL LOOP  │     │ RENDERING    │      │
│                      └───────┬───────┘     └──────────────┘      │
│                              │                                   │
└──────────────────────────────┼───────────────────────────────────┘
                               │
                               ▼
        ┌──────────────────────────────────────────────┐
        │         MPC CONTROLLER MODULE                │
        │         (MPCController.h/cpp)                │
        ├──────────────────────────────────────────────┤
        │                                              │
        │  1. Get current state                        │
        │  2. Generate control candidates              │
        │  3. For each candidate:                      │
        │     ┌────────────────────────────┐           │
        │     │  PREDICTION LOOP (N steps) │           │
        │     │  ┌──────────────────────┐  │           │
        │     │  │  Call dynamics()     │  │           │
        │     │  │  Calculate cost      │  │           │
        │     │  └──────────────────────┘  │           │
        │     └────────────────────────────┘           │
        │  4. Select best control                      │
        │  5. Return optimal wheel speeds              │
        │                                              │
        └────────────────┬─────────────────────────────┘
                         │
                         ▼
        ┌──────────────────────────────────────────────┐
        │      DIFFERENTIAL DRIVE MODEL                │
        │       (DiffDriveModel.h/cpp)                 │
        ├──────────────────────────────────────────────┤
        │                                              │
        │  dynamics(state, control, dt):               │
        │    Input:  [x, y, θ, v_L, v_R]               │
        │    Physics:                                  │
        │      v = (v_L + v_R) / 2                     │
        │      ω = (v_R - v_L) / L                     │
        │      x += v·cos(θ)·dt                        │
        │      y += v·sin(θ)·dt                        │
        │      θ += ω·dt                               │
        │    Output: [x', y', θ']                      │
        │                                              │
        └────────────────┬─────────────────────────────┘
                         │
                         │ inherits from
                         ▼
        ┌──────────────────────────────────────────────┐
        │         SYSTEM MODEL (Abstract)              │
        │           (SystemModel.h)                    │
        ├──────────────────────────────────────────────┤
        │                                              │
        │  Pure virtual methods:                       │
        │  - get_state_size()                          │
        │  - get_control_size()                        │
        │  - dynamics()                                │
        │  - get_control_bounds()                      │
        │  - get_state_bounds()                        │
        │                                              │
        └──────────────────────────────────────────────┘
```

## 🔄 Data Flow

```
1. TIMER CALLBACK (20 Hz)
   │
   ├──▶ Get Robot State: [x, y, θ]
   │
   ├──▶ MPC Controller
   │    │
   │    ├──▶ Generate Candidates: [(v_L, v_R), ...]
   │    │
   │    ├──▶ For each candidate:
   │    │    │
   │    │    ├──▶ PREDICTION (N=15 steps)
   │    │    │    │
   │    │    │    └──▶ DiffDriveModel.dynamics()
   │    │    │         ├──▶ Predict position
   │    │    │         ├──▶ Calculate cost
   │    │    │         └──▶ Add constraints
   │    │    │
   │    │    └──▶ Track best control
   │    │
   │    └──▶ Return: [v_L*, v_R*] (optimal)
   │
   ├──▶ Apply to Robot
   │    │
   │    └──▶ Robot.update(v_L*, v_R*)
   │         ├──▶ Update position
   │         ├──▶ Update heading
   │         └──▶ Store trajectory
   │
   └──▶ Check if target reached
        │
        └──▶ If yes: Generate new target
```

## 🎨 Visualization Pipeline

```
DISPLAY CALLBACK (triggered by glutPostRedisplay)
│
├──▶ Clear screen
│
├──▶ Draw grid (background)
│
├──▶ Draw trajectory (gray line)
│    └──▶ Visualization::drawTrajectory()
│
├──▶ Draw MPC prediction (yellow)
│    └──▶ Visualization::drawPrediction()
│         ├──▶ Get current state
│         ├──▶ Get current control
│         ├──▶ Predict N steps
│         └──▶ Draw predicted path
│
├──▶ Draw target (red/green circle)
│    └──▶ Visualization::drawTarget()
│
├──▶ Draw robot (blue circle + wheels)
│    └──▶ Visualization::drawRobot()
│
├──▶ Draw info panel (text overlay)
│    └──▶ Visualization::drawInfo()
│
└──▶ Swap buffers
```

## 📊 MPC Cost Function Breakdown

```
COST = Σ(i=0 to N) [
    Q_pos × distance_to_target²
  + Q_heading × heading_error²
  + R × control_effort²
  + penalties × constraint_violations²
]

Where:
  distance_to_target = √[(x - x_target)² + (y - y_target)²]
  heading_error = normalize(atan2(Δy, Δx) - θ)
  control_effort = v_left² + v_right²
  constraint_violations = out_of_bounds, speed_limits, etc.
```

## 🗂️ Module Dependencies

```
main.cpp
  ├── depends on ──▶ Robot.h
  ├── depends on ──▶ MPCController.h
  ├── depends on ──▶ DiffDriveModel.h
  ├── depends on ──▶ Visualization.h
  └── uses ────────▶ GLUT/OpenGL

MPCController.cpp
  └── depends on ──▶ SystemModel.h (interface)

DiffDriveModel.cpp
  └── implements ──▶ SystemModel.h

Robot.cpp
  └── standalone (no dependencies)

Visualization.cpp
  └── uses ────────▶ GLUT/OpenGL
```

## 🔢 Key Constants

```cpp
// Timing
CONTROL_FREQUENCY = 20 Hz         (dt = 0.05s)
DISPLAY_FREQUENCY = ~60 Hz        (GLUT driven)

// MPC
PREDICTION_HORIZON = 15 steps     (0.75 seconds lookahead)
CONTROL_SAMPLES = 15 × 15 = 225   (grid search)

// Robot
WHEELBASE = 0.35 m
MAX_WHEEL_SPEED = 2.0 m/s
WHEEL_RADIUS = 0.05 m

// Weights
Q_POS = 100.0      (position tracking)
Q_HEADING = 20.0   (heading alignment)
R = 0.5            (control smoothness)

// World
WORLD_SIZE = 10m × 10m  (-5 to +5 in each axis)
TARGET_THRESHOLD = 0.2m
```

## 🎯 Control Flow Summary

```
┌─────────────────────────────────────────────────────────┐
│                    CONTROL CYCLE                        │
├─────────────────────────────────────────────────────────┤
│                                                         │
│  Every 50ms (20 Hz):                                    │
│                                                         │
│  1. Read robot state          ──────┐                   │
│                                     │                   │
│  2. MPC computes optimal control ◀──┘                   │
│     ├─ Test 225 candidates                              │
│     ├─ Predict 15 steps each                            │
│     ├─ Calculate costs                                  │
│     └─ Select minimum                                   │
│                                     │                   │
│  3. Apply to robot wheels    ◀──────┘                   │
│     ├─ v_left  = optimal[0]                             │
│     └─ v_right = optimal[1]                             │
│                                     │                   │
│  4. Update robot state       ◀──────┘                   │
│     ├─ x, y, θ updated                                  │
│     └─ Trajectory recorded                              │
│                                     │                   │
│  5. Check target reached     ◀──────┘                   │
│     └─ If yes: new random target                        │
│                                                         │
└─────────────────────────────────────────────────────────┘
```

## 🧮 Computational Complexity

```
Per MPC cycle:
  Candidates: 15 × 15 = 225
  Prediction steps: 15
  Total dynamics calls: 225 × 15 = 3,375 per cycle
  
  At 20 Hz: 67,500 dynamics evaluations per second
  
Typical timing:
  MPC computation: 5-10 ms
  Rendering: 1-2 ms
  Total cycle: < 50 ms (within 20 Hz budget)
```

## 🎓 Key Algorithms

### MPC Optimization (Simplified)

```python
def compute_control(state, target):
    best_cost = ∞
    best_control = [0, 0]
    
    for v_left in linspace(-2, 2, 15):
        for v_right in linspace(-2, 2, 15):
            cost = 0
            predicted_state = state
            
            for step in range(15):  # Horizon
                predicted_state = dynamics(predicted_state, 
                                          [v_left, v_right])
                cost += calculate_cost(predicted_state, target)
            
            if cost < best_cost:
                best_cost = cost
                best_control = [v_left, v_right]
    
    return best_control
```

### Differential Drive Dynamics

```python
def dynamics(state, control, dt):
    x, y, theta = state
    v_left, v_right = control
    
    # Robot velocities
    v = (v_left + v_right) / 2
    omega = (v_right - v_left) / wheelbase
    
    # State update
    x_new = x + v * cos(theta) * dt
    y_new = y + v * sin(theta) * dt
    theta_new = theta + omega * dt
    
    return [x_new, y_new, theta_new]
```

---

**This architecture enables:**
- ✅ Real-time MPC control at 20 Hz
- ✅ Smooth autonomous navigation
- ✅ Visual feedback with predictions
- ✅ Modular, maintainable code
- ✅ Easy parameter tuning
