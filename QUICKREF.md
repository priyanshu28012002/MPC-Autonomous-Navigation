# QUICK REFERENCE - MPC Autonomous Navigation

## 🚀 Super Quick Start

```bash
cd autonomous_nav
./setup.sh
```

That's it! The script handles everything.

---

## 📋 Manual Build

```bash
# Install dependencies (Ubuntu)
sudo apt-get install -y freeglut3-dev libglu1-mesa-dev g++

# Build
make

# Run
./autonomous_nav
```

---

## 🎮 Essential Controls

```
A - Start/Stop autonomous navigation
P - Show/Hide MPC prediction
N - New target
R - Reset
Q - Quit
```

---

## ⚙️ Quick Tuning

**In main.cpp, line ~230:**

```cpp
// More aggressive
mpc->set_weights(200.0, 50.0, 0.1);

// More smooth
mpc->set_weights(50.0, 10.0, 2.0);

// Balanced (default)
mpc->set_weights(100.0, 20.0, 0.5);
```

---

## 📁 File Guide

| File | What It Does |
|------|--------------|
| `main.cpp` | Application + GLUT |
| `MPCController.*` | MPC algorithm |
| `DiffDriveModel.*` | Robot physics |
| `Robot.*` | State management |
| `Visualization.*` | OpenGL rendering |
| `SystemModel.h` | Base interface |

---

## 🎯 How MPC Works Here

```
1. Robot at (x, y, θ)
2. Target at (x_t, y_t)
3. MPC tries 225 different wheel speed combinations
4. For each: predicts 15 steps (0.75s) into future
5. Picks the one that gets closest to target
6. Applies first step only
7. Repeats every 50ms
```

---

## 🔧 Common Issues

**Doesn't compile:**
```bash
make install-deps
make rebuild
```

**Robot doesn't move:**
- Press 'A' to enable autonomous mode
- Check target is visible (red/green circle)

**Jerky motion:**
- Increase R in `mpc->set_weights(..., ..., R)`
- Rebuild: `make rebuild`

**Too slow to reach target:**
- Increase Q_pos (first parameter)
- Rebuild: `make rebuild`

---

## 📊 What You See

- **Blue circle with red line** = Robot
- **Red circle** = Target (not reached)
- **Green circle** = Target (reached)  
- **Gray trail** = Past trajectory
- **Yellow path** = MPC prediction (toggle with P)
- **Top-left text** = Status info

---

## 🎓 Key Concepts

**MPC = Model Predictive Control**
- Predicts future using robot model
- Optimizes over prediction horizon
- Applies best control
- Repeats (receding horizon)

**Differential Drive**
- Two wheels, independently controlled
- Left wheel: v_left
- Right wheel: v_right
- Both forward = straight
- Different speeds = turn

**Cost Function**
```
Cost = How far from target + 
       How wrong is heading +
       How much control effort
```

---

## 📈 Performance

- Control rate: **20 Hz**
- Prediction: **0.75 seconds**
- Candidates: **225 per cycle**
- Typical computation: **5-10 ms**

---

## 🎨 Customization Points

### Change Robot Size
`Visualization.cpp`, line ~15
```cpp
void drawRobot(const Pose& pose, double radius) {
    // Change 'radius' default from 0.2 to 0.3
```

### Change World Size
`main.cpp`, lines ~18-21
```cpp
constexpr double WORLD_X_MIN = -10.0;  // Make world bigger
constexpr double WORLD_X_MAX = 10.0;
```

### Change Prediction Horizon
`main.cpp`, line ~228
```cpp
mpc = std::make_unique<MPCController>(drive_model, 0.05, 20);
                                                          // ↑ was 15
```

### Change Control Frequency
`main.cpp`, line ~447
```cpp
glutTimerFunc(50, timer, 0);  // 50ms = 20Hz
                              // 100ms = 10Hz
                              // 33ms = 30Hz
```

---

## 🧪 Testing Checklist

- [ ] Build succeeds
- [ ] Window opens
- [ ] Robot visible (blue circle)
- [ ] Target visible (red circle)
- [ ] Press 'A' → robot moves
- [ ] Robot reaches target → turns green
- [ ] New target appears
- [ ] Press 'P' → yellow prediction shows
- [ ] Press 'R' → robot resets to origin
- [ ] Press 'N' → new random target
- [ ] Press 'Q' → exits cleanly

---

## 💡 Cool Things to Try

1. **Watch prediction**: Press 'P' to see MPC planning ahead
2. **Multiple targets**: Press 'N' rapidly, robot queues them
3. **Parameter sweep**: Try different Q_pos values (50, 100, 200)
4. **Trajectory art**: Let it run for a while, observe patterns

---

## 📚 Learn More

- `README.md` - Full documentation
- `ARCHITECTURE.md` - System design
- `MPC_INTERVIEW_QA.md` - Theory deep dive

---

## 🆘 Get Help

**Check these first:**
1. Did `make` succeed?
2. Is autonomous mode ON? (press 'A')
3. Are OpenGL libraries installed?
4. Is target within world bounds?

**Still stuck?**
- Read the error message carefully
- Check `README.md` troubleshooting section
- Verify all `.cpp` and `.h` files are present

---

## ✅ Success Criteria

You know it's working when:
- Robot smoothly navigates to target
- Turns green when reached
- Automatically gets new targets
- Yellow prediction shows where it's going
- No crashes or errors

---

**That's all you need to know to get started!** 🎉

For details, read the full README.md
