<div align="center">

# 🤖 Line Follower & Maze Solver Robot

**An autonomous Arduino robot that follows a line at full speed with a PID controller, then explores a maze, learns the shortest route, and replays it.**

![Arduino](https://img.shields.io/badge/Arduino-ATmega328P-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/Language-C%2B%2B-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![PID](https://img.shields.io/badge/Control-PID-orange?style=for-the-badge)
![Sensors](https://img.shields.io/badge/Sensors-7%C3%97%20IR%20Reflectance-red?style=for-the-badge)
![Status](https://img.shields.io/badge/Status-Working-brightgreen?style=for-the-badge)

[Overview](#-overview) •
[How It Works](#-how-it-works) •
[Hardware](#-hardware) •
[Getting Started](#-getting-started) •
[Tuning](#-tuning-guide) •
[Roadmap](#-roadmap)

</div>

<!--
  Add a photo or GIF of your robot here, for example:
  ![Robot](images/robot.jpg)
-->

---

## 📖 Overview

This project is a two-in-one autonomous robot built around an Arduino and a 7-channel infrared reflectance sensor array.

1. **Line following:** a PID controller reads the sensor array and steers the two drive motors to hold the robot on a black line at high speed.
2. **Maze solving:** at every junction the robot applies the **left-hand-on-the-wall** rule, records each decision, and continuously **simplifies the recorded path** by removing dead-end detours.
3. **Optimised replay:** once the maze end is found, the robot replays the simplified path and drives straight to the exit without exploring any dead ends.

### ✨ Features

| | Feature | Details |
|---|---|---|
| 🎯 | **PID line following** | Proportional, integral and derivative terms for smooth, fast tracking |
| 🧭 | **Self-calibration** | Robot spins in place at start-up and learns the black and white levels of the surface |
| 🧠 | **Left-hand-rule exploration** | Guaranteed to solve any simply connected maze |
| ✂️ | **Live path simplification** | Dead ends are cut out the moment they are detected (`LBL → S`, `LBS → R`, ...) |
| ⚡ | **Fast pin access** | Direct port-register macros instead of `digitalWrite()` |
| 🚦 | **LED status** | Onboard LED blinks when the exploration run ends |
| 📦 | **Single sketch** | The QTR sensor library is embedded, so there are no external dependencies |

---

## 🧩 How It Works

### 1. System architecture

```mermaid
flowchart LR
    subgraph SENSE["Sensing"]
        QTR["7-channel IR reflectance array<br/>QTR-RC type, pins D8 to D2"]
    end
    subgraph THINK["Control: Arduino ATmega328P"]
        PID["PID line follower<br/>follow_line"]
        MAZE["Maze logic<br/>select_turn and simplify_path"]
        TURN["Turn routine<br/>turn"]
    end
    subgraph ACT["Actuation"]
        DRV["Dual H-bridge<br/>motor driver"]
        ML["Left motor"]
        MR["Right motor"]
    end
    QTR -->|"7 reflectance values"| PID
    QTR -->|"junction pattern"| MAZE
    MAZE --> TURN
    PID -->|"PWM + direction"| DRV
    TURN -->|"PWM + direction"| DRV
    DRV --> ML
    DRV --> MR
```

### 2. Program lifecycle

```mermaid
stateDiagram-v2
    [*] --> Boot
    Boot --> Calibrate: wait 3 s
    Calibrate --> Ready: 201 sweeps while spinning in place
    Ready --> Explore: wait 3 s
    Explore --> Explore: junction found, turn and record
    Explore --> Finished: all 7 sensors on black
    Finished --> Replay: blink LED 10 times
    Replay --> Replay: follow simplified path
```

| Phase | What the robot does |
|---|---|
| **Boot** | Configures pins, switches the motor driver on, waits 3 seconds |
| **Calibrate** | Spins in place for 201 sensor reads so every sensor sees both the line and the background, then stops for 3 seconds |
| **Explore** | Follows the line, and at every junction picks a direction by the left-hand rule and stores it |
| **Finished** | A solid black area (all seven sensors on the line) marks the maze end |
| **Replay** | Drives the shortened path, taking each stored turn in order |

### 3. Sensor array and line position

Seven sensors are mounted in a row at the front of the robot. The library returns a weighted-average position of the line from **0 to 6000**, so a perfectly centred robot reads **3000**.

```
        Left                                   Right
       ┌─────┬─────┬─────┬─────┬─────┬─────┬─────┐
       │ S0  │ S1  │ S2  │ S3  │ S4  │ S5  │ S6  │
       │ D8  │ D7  │ D6  │ D5  │ D4  │ D3  │ D2  │
       └─────┴─────┴─────┴─────┴─────┴─────┴─────┘
position:  0    1000  2000  3000  4000  5000  6000
                           ▲
                     target = 3000
```

A sensor counts as "on the line" when its calibrated reading is above `threshold` (700 out of 1000).

### 4. PID control loop

```mermaid
flowchart LR
    A["readLine<br/>position 0 to 6000"] --> B["error = position - 3000"]
    B --> P["P term<br/>Kp x error"]
    B --> D["D term<br/>Kd x change in error"]
    B --> I["I term<br/>Ki x accumulated error"]
    P --> S(("sum"))
    D --> S
    I --> S
    S --> C["correction"]
    C --> R["right speed = Base - correction"]
    C --> L["left speed = Base + correction"]
    R --> M["clamp to 0..255<br/>analogWrite PWM"]
    L --> M
    M -.->|"robot moves, sensors re-read"| A
```

```text
error        = line_position - 3000
derivative   = error - lastError
motorSpeed   = Kp·error + Kd·derivative + Ki·integral
rightSpeed   = BaseSpeed - motorSpeed
leftSpeed    = BaseSpeed + motorSpeed
```

If the line drifts to the left of centre, `error` becomes negative, so the left motor slows and the right motor keeps full speed, which steers the robot back toward the line. Because `BaseSpeed` equals `MaxSpeed` (255), only the inside wheel is ever slowed down.

### 5. Junction detection and decision making

`follow_line()` runs until either **an outer sensor touches the line** (a junction or turn) or **no sensor sees the line** (a dead end). Control then returns to `MazeSolve()`, which classifies the junction.

```mermaid
flowchart TD
    A(["follow_line returns"]) --> B{"Left sensor S0<br/>on the line?"}
    B -- Yes --> L["found_left = 1<br/>drive forward 320 ms"]
    B -- No --> C{"Right sensor S6<br/>on the line?"}
    C -- Yes --> D["Poll up to 100 reads<br/>watching S0"]
    C -- No --> E
    D -- "S0 triggers" --> L2["found_left = 1<br/>drive forward 310 ms"]
    D -- "S0 never triggers" --> R["found_right = 1"]
    L --> E
    L2 --> E
    R --> E
    E{"Centre sensors S2, S3<br/>or S4 on the line?"} -- Yes --> F["found_straight = 1"]
    E -- No --> H
    F --> H{"All 7 sensors<br/>on the line?"}
    H -- Yes --> Z(["Maze finished<br/>start replay"])
    H -- No --> S["select_turn<br/>priority: L, S, R, B"]
    S --> T["turn, store move in path,<br/>simplify_path"]
    T --> A
```

**Reading the sensors at a glance**

| Pattern seen | Meaning | Decision |
|---|---|---|
| S0 on the line | Left turn, T-junction or 4-way crossing | Turn **Left** |
| S6 on the line, S0 never | Right-only turn, or a branch to the right | **Straight** if the line continues, otherwise **Right** |
| Nothing on the line | Dead end | **Back** (U-turn) |
| All seven on the line | Finish area | **Stop exploring** |

**Turn priority (left-hand rule):** `Left → Straight → Right → Back`

### 6. Turning

`turn()` spins the robot on the spot, with one wheel forward and the other in reverse, and uses the sensors as feedback instead of timing.

1. Spin toward the requested side until the **outermost sensor on that side** reaches the line.
2. Keep spinning until the **centre sensors (S2/S3 for left, S3/S4 for right)** re-acquire the line.
3. Switch the motors back to forward drive and hand control back to the PID loop.

| Command | Meaning | Rotation |
|---|---|---|
| `L` | Turn left 90° | Spin left |
| `R` | Turn right 90° | Spin right |
| `B` | U-turn (180°) | Spin right until the line is found again |
| `S` | Go straight | No turn |

### 7. Path simplification: the clever part

During exploration every dead end produces a `B` (back) in the recorded path. Whenever the second-to-last move is a `B`, the last three moves are collapsed into one by adding up their angles (`R` = 90°, `S` = 0°, `B` = 180°, `L` = 270°) modulo 360°.

| Recorded | Angle sum | Replaced by |
|---|---|---|
| `L B L` | 720° → 0° | **S** |
| `L B S` | 450° → 90° | **R** |
| `S B L` | 450° → 90° | **R** |
| `L B R` | 540° → 180° | **B** |
| `R B L` | 540° → 180° | **B** |
| `S B S` | 180° | **B** |

**Worked example**

```text
Robot takes:        L  → path = [L]
Robot takes:        L  → path = [L, L]
Dead end, takes:    B  → path = [L, L, B]
Robot takes:        L  → path = [L, L, B, L]   ← pattern "L B L" found
                          simplify → "L B L" becomes "S"
                          path = [L, S]
```

When the maze end is reached, the path holds only the junction decisions that lead directly to the exit.

### 8. Two-run strategy

```mermaid
sequenceDiagram
    autonumber
    participant R as Robot
    participant M as Maze
    participant P as Path memory
    Note over R,M: Run 1: Exploration
    loop Until finish area
        R->>M: follow_line to next junction
        M-->>R: junction type
        R->>R: select_turn using left-hand rule
        R->>P: store move
        R->>P: simplify_path
    end
    R->>M: Finish area detected
    R->>R: Stop motors and blink LED 10 times
    Note over R,M: Run 2: Optimised replay
    loop For every stored move
        R->>M: follow_line to junction
        R->>R: short delay, then turn(path i)
    end
    R->>M: follow_line to the finish
```

---

## 🔧 Hardware

> The component list below is derived from the pin mapping and libraries used in the code. Update it with your exact parts.

| Component | Description |
|---|---|
| **Microcontroller** | ATmega328P based Arduino (Uno, Nano or Pro Mini) |
| **Line sensor** | 7-channel IR reflectance array, RC (digital timing) type, driven through the QTRSensorsRC code |
| **Motor driver** | Dual H-bridge with two direction inputs and one PWM input per motor, plus a power-enable line |
| **Motors** | 2 × DC gear motors, differential drive |
| **Power** | Battery pack suitable for your motors and driver |
| **Chassis** | Two drive wheels plus a caster or skid |

### Block wiring

```mermaid
flowchart LR
    subgraph ARD["Arduino"]
        D8["D8"]
        D7["D7"]
        D6["D6"]
        D5["D5"]
        D4["D4"]
        D3["D3"]
        D2["D2"]
        D9["D9 PWM"]
        D10["D10 PWM"]
        A4["A4"]
        A3["A3"]
        A0["A0"]
        A1["A1"]
        A2["A2"]
        D13["D13"]
    end
    D8 --- S0["Sensor 0"]
    D7 --- S1["Sensor 1"]
    D6 --- S2["Sensor 2"]
    D5 --- S3["Sensor 3"]
    D4 --- S4["Sensor 4"]
    D3 --- S5["Sensor 5"]
    D2 --- S6["Sensor 6"]
    D9 --> RP["Right motor PWM"]
    A4 --> R1["Right IN1"]
    A3 --> R2["Right IN2"]
    D10 --> LP["Left motor PWM"]
    A0 --> L1["Left IN1"]
    A1 --> L2["Left IN2"]
    A2 --> EN["Driver power enable"]
    D13 --> LED["Status LED"]
```

### Pin map

| Function | Arduino pin | Direction |
|---|---|---|
| Sensor S0 (leftmost) | D8 | I/O (RC timing) |
| Sensor S1 | D7 | I/O (RC timing) |
| Sensor S2 | D6 | I/O (RC timing) |
| Sensor S3 (centre) | D5 | I/O (RC timing) |
| Sensor S4 | D4 | I/O (RC timing) |
| Sensor S5 | D3 | I/O (RC timing) |
| Sensor S6 (rightmost) | D2 | I/O (RC timing) |
| Right motor IN1 | A4 | Output |
| Right motor IN2 | A3 | Output |
| Right motor PWM | D9 | Output (PWM) |
| Left motor IN1 | A0 | Output |
| Left motor IN2 | A1 | Output |
| Left motor PWM | D10 | Output (PWM) |
| Motor driver power / enable | A2 | Output (held HIGH) |
| Status LED | D13 | Output |

### Motor direction logic

| Motion | Right IN1 / IN2 | Left IN1 / IN2 |
|---|---|---|
| Forward | HIGH / LOW | LOW / HIGH |
| Spin left (L) | HIGH / LOW | HIGH / LOW |
| Spin right (R, B, calibration) | LOW / HIGH | LOW / HIGH |

---

## 🚀 Getting Started

### Repository layout

```text
Line-follower-Robot/
├── README.md
└── youtube_maze_solver/
    └── youtube_maze_solver.ino    # complete firmware (sensor library embedded)
```

> The Arduino IDE requires the sketch folder name to match the `.ino` file name, so keep both as `youtube_maze_solver`.

### Upload the firmware

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Open `youtube_maze_solver/youtube_maze_solver.ino`.
3. Select your board (**Tools → Board**) and port (**Tools → Port**).
4. Click **Upload**. No extra libraries are needed.

### Run the robot

1. Build the track or maze with a **black line (about 2 cm wide) on a white surface**.
2. Place the robot at the start of the line, with the sensor array over the line.
3. Power on. The robot waits **3 s**, then **spins in place** to calibrate. Make sure it can sweep across both the line and the white surface.
4. After another **3 s** pause it starts the **exploration run**.
5. At the finish area it stops and the LED blinks 10 times. Pick it up and place it at the start again.
6. It then drives the **optimised path** from start to finish.

---

## 🎛 Tuning Guide

All tunable values are defined at the top of the control section of the sketch.

| Parameter | Value | Effect |
|---|---|---|
| `Kp` | `0.1` | Higher gives a sharper response but can wobble |
| `Ki` | `0.01` | Corrects steady drift on long curves |
| `Kd` | `2` | Damps oscillation and smooths corners |
| `BaseSpeed` | `255` | Cruising PWM speed on straights |
| `MaxSpeed` | `255` | Upper PWM limit |
| `speedturn` | `255` | PWM used while spinning through turns |
| `threshold` | `700` | Calibrated level (0 to 1000) above which a sensor counts as on the line |
| `TIMEOUT` | `2500` | Sensor RC timeout in µs |
| `delay(320)` / `delay(310)` | ms | Forward creep before a left turn during exploration |
| `delay(130)` | ms | Forward creep through a straight junction during replay |
| `delay(120)` | ms | Forward creep before a left or right turn during replay |

**Tuning order:** set `Ki = 0`, raise `Kp` until the robot starts to wobble and back it off a little, then raise `Kd` until the wobble disappears, and finally add a small `Ki` if needed. Adjust the junction delays so the robot's wheels sit on the junction centre when the turn begins.

### Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Robot wobbles on straights | `Kp` too high or `Kd` too low | Lower `Kp`, raise `Kd` |
| Overshoots corners | Speed too high | Reduce `BaseSpeed` and `speedturn` |
| Turns too early or too late | Junction delays are off | Adjust the `delay()` values |
| Misreads junctions | Poor calibration or ambient light | Recalibrate on the real surface, adjust `threshold` |
| Wheels run backwards | Motor wires swapped | Swap the IN1 and IN2 lines for that motor |
| Gets lost after calibration | Spin did not cross the line | Start with the sensor array over the line |

---

## 🗺 Roadmap

- [ ] Accumulate the integral term across loop iterations (currently recomputed each pass)
- [ ] Add speed scaling based on how sharp the curve is
- [ ] Store the learned path in EEPROM so it survives a power cycle
- [ ] Add a start button instead of fixed start-up delays
- [ ] Bluetooth tuning of PID values and live debugging

---

## 🙏 Acknowledgements

- Embedded sensor code is based on the **QTRSensors** library by [Pololu](https://www.pololu.com/).
- The left-hand-rule exploration and path-simplification technique follows the classic approach popularised by Pololu's 3pi maze solver.

---

## 👤 Author

**Rajdeep Bose**
GitHub: [@RajdeepBose1](https://github.com/RajdeepBose1)

<div align="center">

⭐ If you found this project useful, consider giving the repository a star.

</div>
