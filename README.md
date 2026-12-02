# 🤖 Survivor Robot – 10-Layer Subsumption Architecture in Webots

A simulated **e-puck** robot that keeps itself alive in an arena: it gets **hungry, thirsty and tired**, and has to find food and water, eat, drink and sleep on its own – while never crashing into obstacles.
The controller is a **10-layer subsumption architecture** (Brooks, 1986) written in Python for **Webots R2023b**.

![Demo](media/demo.gif)

▶️ **Full demo video (captions, 2 min):** [media/demo.mp4](media/demo.mp4)

---

## ✨ Highlights
- **10 behaviour layers**, arbitrated top-down every 32 ms – the first triggered layer controls the wheels and suppresses all layers below it.
- **Internal drives:** hunger `H`, thirst `T` and tiredness `E` (0–100) rise over time and create the robot's needs.
- **Perception:** 8 IR proximity sensors, a front colour camera (52×39), a downward ground camera (8×8), GPS and compass.
- **Emergent behaviour:** the robot develops a "favourite" drinking spot and smooth obstacle-shaped routes that were never explicitly programmed.
- **Results:** all 10 behaviours shown in **4 min 23 s** in one continuous real-time run, **0 collisions** across 12 test runs.

## 🧱 Behaviour layers

| Layer | ID | Behaviour | Trigger | Group |
|---|---|---|---|---|
| L10 | B8 | Emergency Wake-Up | asleep and H or T > 95 – **inhibits Sleep** | extra |
| L9 | B10 | Sleepy Wobble to Nest | E > 70, not at nest | extra |
| L8 | B9 | Happy Dance & Exit | just finished eating / drinking | extra |
| L7 | B7 | Go to Remembered Resource | need + stored location, target not in view | extra |
| L6 | B6 | Approach Target | need + target colour seen by front camera | extra |
| L5 | B2 | Avoid Obstacles | front IR > 100 | core |
| L4 | B5 | Sleep | E > 70 and at nest | core |
| L3 | B3a / B4a | Eat / Drink | standing on the needed colour | core |
| L2 | B3 / B4 | Search Food / Water | H > 60 or T > 60 | core |
| L1 | B1 | Wander | always (default) | core |

The five **core** survival behaviours form the base (L1–L5) and already make a complete, working survivor on their own.
The five **extra** layers are added on top. Every moving extra layer has a *stand-down guard*: it refuses to trigger while an obstacle is ahead, so **Avoid (L5) always gets control when it is needed**.

## 📐 Design

### Subsumption architecture
![Subsumption architecture](media/diagrams/subsumption_architecture.png)

### State diagram (FSM)
![State diagram](media/diagrams/state_diagram_fsm.png)

### System block diagram
![System block diagram](media/diagrams/system_block_diagram.png)

### Control loop and arbitration
![Arbitration flowchart](media/diagrams/arbitration_flowchart.png)

### Behaviour flowcharts

| Avoid Obstacles | Eat / Drink |
|---|---|
| ![](media/diagrams/avoid_flowchart.png) | ![](media/diagrams/eat_drink_flowchart.png) |
| **Search Food / Water** | **Colour classification** |
| ![](media/diagrams/search_flowchart.png) | ![](media/diagrams/colour_classification.png) |

### Emergency Wake-Up inhibiting Sleep
![Emergency inhibition sequence](media/diagrams/emergency_inhibition_sequence.png)

### e-puck sensors
<img src="media/diagrams/epuck_sensors.png" width="500">

## 🎬 Screenshots

| Wander | Drink | Eat |
|---|---|---|
| ![](media/wander.png) | ![](media/drink.png) | ![](media/eat.png) |
| **Sleep** | **Emergency Wake-Up** | **10/10 behaviours** |
| ![](media/sleep.png) | ![](media/emergency.png) | ![](media/final.png) |

## 🚀 How to run
1. Install [Webots R2023b](https://cyberbotics.com/) (with Python).
2. Clone this repository (or download and **extract** the ZIP – do not open the world from inside the ZIP).
3. Open `worlds/survival_arena.wbt` in Webots and press ▶ (Run real-time).
4. The overlay shows the active layer, the three drives and a behaviour counter; the console prints every layer change.
   Each run also writes `controllers/survival_controller/behaviour_log.csv` (time, layer, H, T, E, x, y every 0.5 s).

## 📁 Project structure
```
worlds/
  survival_arena.wbt          # arena, e-puck "survivor", obstacles, nest, decorations
  apple_tree.wbo
  textures/floor2.jpg         # floor with green food and blue water zones
controllers/survival_controller/
  survival_controller.py      # 10-layer subsumption controller
  behaviour_log.csv           # log of the recorded demo run
media/                        # demo video, GIF, diagrams, screenshots
```

## 🔧 Possible improvement
Replacing the fixed priority between drives with **motivation-based arbitration** (the most urgent drive wins, with hysteresis) reduced the time spent with a critical drive by about **95%** in simulation tests, at the cost of a more "restless" robot.

| Mean of 12 runs | Most urgent drive over time |
|---|---|
| ![](media/diagrams/improvement_results.png) | ![](media/diagrams/improvement_drive_trace.png) |

## 📚 References
- R. A. Brooks, "A robust layered control system for a mobile robot", *IEEE Journal of Robotics and Automation*, 1986.
- R. C. Arkin, *Behavior-Based Robotics*, MIT Press, 1998.
- Cyberbotics, *Webots Reference Manual R2023b*.

---
Built by **Krishnan Gokulakannan** – Behavioural Robotics module, University of Hertfordshire (PSB Academy), 2026.
