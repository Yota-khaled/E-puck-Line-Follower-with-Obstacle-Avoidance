# 🤖 E-puck Line Follower with Obstacle Avoidance — Webots Simulation

A Webots robotics simulation featuring an **E-puck robot** that follows an oval line track while autonomously detecting and navigating around obstacles using infrared proximity sensors, ground sensors, and a live camera feed.

---

## 📸 Demo

> Simulation built in **Webots R2025a** with a custom oval track arena, 5 cylindrical obstacles, and 2 cereal-box objects placed at various positions.

---

## ✨ Features

- **Proportional line following** — 3 ground sensors drive a PD-style controller that keeps the robot centered on the track.
- **On-line obstacle avoidance (Track A)** — 3-phase state machine: `AVOID → AROUND → RECOVERY` that steers the robot around an obstacle and returns it to the line.
- **Lost-line search behaviour (Track B)** — When the line is fully lost, the robot sweeps back and forth in expanding arcs until the line is re-acquired.
- **Obstacle dodging during search** — If a wall or object is detected while searching, the robot executes a mini-dodge routine and resumes sweeping.
- **Camera feed** — The E-puck's onboard camera (160×120) is enabled and streamed live in the Webots viewport every time step.

---

## 🗂️ Project Structure

```
.
├── worlds/
│   └── e-puck_with_floor_sensors.wbt   # Webots world file
├── controllers/
│   └── obstacle_avoider/
│       └── obstacle_avoider.py                    # Python controller
├── oval_line.png                                  # Track texture (floor image)
└── README.md
```

> **Note:** `oval_line.png` must be placed one level above the `worlds/` folder (i.e., at the project root) because the world file references it as `../oval_line.png`.

---

## 🧠 State Machine Overview

```
                ┌─────────────────────────────────────────────┐
                │                  ONTRACK                    │
                │         (Proportional line follow)          │
                └─┬─────────────────────────────┬─────────────┘
                  │   Obstacle                  │ Line lost ≥ 50 steps
                  ▼   detected                  ▼
             ┌──────────┐            ┌──────────────────────┐
             │  AVOID   │            │      SEARCHING       │
             │ (pivot)  │            │  (arc sweep + dodge) │
             └────┬─────┘            └──────────┬───────────┘
                  │ Forward clear               │ Line found
                  ▼                             ▼
             ┌──────────┐            ┌──────────────────────┐
             │  AROUND  │            │       ONTRACK        │
             │ (hug obj)│            │  (resume following)  │
             └────┬─────┘            └──────────────────────┘
                  │ Line detected
                  ▼
             ┌──────────┐
             │ RECOVERY │
             │re-centre │
             └────┬─────┘
                  │ Centred + sides clear
                  ▼
             ┌──────────┐
             │ ONTRACK  │
             └──────────┘
```

---

## ⚙️ Sensor Configuration

| Sensor Group | Device Names | Count | Purpose |
|---|---|---|---|
| Proximity (IR) | `ps0` – `ps7` | 8 | Obstacle detection |
| Ground | `gs0` – `gs2` | 3 | Line detection |
| Camera | `camera` | 1 | Live 160×120 feed |
| Motors | `left/right wheel motor` | 2 | Drive wheels |

### Proximity Sensor Layout (top view)
```
   ps7 (front-left)     ps0 (front-right)
   ps6 (near-left)      ps1 (near-right)
   ps5 (side-left)      ps2 (side-right)
   ps4 (rear-left)      ps3 (rear-right)
```

---

## 🔧 Key Parameters

| Constant | Value | Description |
|---|---|---|
| `TIME_STEP` | 32 ms | Simulation time step |
| `PS_OFFSET_SIMULATION` | 300 | Ambient IR noise offset |
| `PS_A` | 300 | Obstacle-ahead trigger threshold |
| `PS_B` | 100 | Side-clear check threshold |
| `PS_C` | 80 | Recovery-complete side threshold |
| `GS_LINE_THRESHOLD` | 400 | Ground sensor line detection value |
| `LOST_LIMIT` | 50 | Steps off-line before entering search |
| `SEARCH_ARC_STEPS` | 60 | Steps per search arc sweep |

---

## 🚀 Getting Started

### Prerequisites

- [Webots R2025a](https://cyberbotics.com/) (or R2023a+)
- Python 3.x (bundled with Webots)

### Installation

1. **Clone the repository**
   ```bash
   git clone https://github.com/Yota-khaled/E-puck-Line-Follower-with-Obstacle-Avoidance
   cd E-puck-Line-Follower-with-Obstacle-Avoidance
   ```

2. **Open the world in Webots**
   - Launch Webots
   - Go to `File → Open World`
   - Select `worlds/e-puck_botstudio_with_floor_sensors.wbt`

3. **Verify the controller is linked**
   - In the scene tree, click the `E-puck` node
   - Confirm the `controller` field is set to `obstacle_avoider`

4. **Run the simulation**
   - Press the **Play** button ▶️ in Webots
   - Watch the console for real-time sensor and state output

---

## 🖥️ Console Output

Every time step the controller prints a live sensor snapshot:

```
GS  512/ 320/ 498 on=True | PS fl=  12 fr=  10 sl=   5 sr=   7 nl=   8 nr=   9
  [A] ontrack=True avoid=False dir=1 around=False recov=False | [B] search=False dodge=False ph=0 | just_found=False
  *** OBSTACLE AHEAD → AVOID dir=-1 ***
  *** AVOID → AROUND (left turn complete) ***
  *** AROUND → RECOVERY (line detected) ***
  *** RECOVERY DONE → BACK ON TRACK ***
```

---

## 🌍 World Details

| Property | Value |
|---|---|
| Simulator | Webots R2025a |
| Arena size | 1.2 m × 1.8 m |
| Track | Oval line (PNG texture) |
| Robot | E-puck with ground sensor extension |
| Obstacles | 5 × `Obstacle` cylinders + 2 × `CerealBox` objects |

---

## 📖 How It Works

### Line Following
The three ground sensors (`gs0`–`gs2`) read reflected light. A low reading (<400) means the sensor is over the dark line. The error signal is the difference between the right and left sensor values, which feeds a proportional controller adjusting left/right wheel speeds.

### Obstacle Avoidance
When the front proximity sensors exceed threshold `PS_A = 300`, the robot:
1. **AVOID** — pivots away from the heavier side of the obstacle.
2. **AROUND** — drives alongside the obstacle, hugging its edge.
3. **RECOVERY** — once the line is re-detected, gently re-centres using the ground sensors before resuming normal following.

### Search Behaviour
If the line is lost for 50+ consecutive steps, the robot enters a sweep pattern — alternating forward arcs to the left and right, with a short reverse between each — until a ground sensor hits the line again.

---

## 🎨 Presentation

View the full project presentation here:
👉 [**Open Presentation on Canva**](https://canva.link/bbtw9heis1lohw4)

---

## 👥 Team

| Name | 
|---|
| Mahmoud Osama |
| Abdelrahman Emam |
| Rehab Hamdy |
| Aya Mohamed |
| Aya Khaled |
| Shahd Elsayed |
| Kerollos Emad |

---

## 🤝 Contributing

Pull requests are welcome! For major changes, please open an issue first to discuss what you'd like to change.

---

## 📄 License

[MIT](LICENSE)
