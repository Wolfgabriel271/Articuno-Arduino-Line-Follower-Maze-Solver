# Articuno — Arduino Line Follower & Maze Solver

> A PID line-following robot that also solves line mazes: left-hand-rule exploration, dead-end removal with a path stack, and a second run that replays the shortened route.

Built on an **Arduino Uno**, an **L298N** motor driver and **six IR sensors**. The project is split into three sketches, one per challenge level, so each can be tuned on its own.

![Wiring diagram](hardware/line_follower_diagram.png)

**Demo video:** [Line Follower and Maze Solver Robot on YouTube](https://youtu.be/i6WbaZhUcss)

---

## Levels

| Level | Sketch | Goal | Behaviour |
|-------|--------|------|-----------|
| **1** | `Articuno_Level1_LineFollower` | Follow the line from the Start Node to the black Stop Node | PID line following, stops when it sees the Stop Node and prints its run time |
| **2** | `Articuno_Level2_SimpleMaze` | Solve a simple maze, Start Node to Finish Node | Left-hand rule + path stack. Run 1 explores, run 2 replays the shortened route |
| **3** | `Articuno_Level3_LongMaze` | Solve a long maze with many dead ends, T and cross junctions | Same engine as Level 2, tuned for longer tracks (64-move path memory) |

## Features

- **PID steering** on a smooth weighted-average line position (P + I + D, with a filtered derivative and anti-windup)
- **Automatic speed reduction in curves** so the robot stays on the line
- **Glare-tolerant sensing**: two samples averaged per reading plus hysteresis (Schmitt trigger) on every sensor
- **Line-lost recovery**: pivots back toward the side where the line was last seen
- **Junction handling**: rolls to the junction centre, probes ahead, then applies the left-hand rule
- **Dead-end removal** with a path stack, so run 2 skips every dead end
- **Fail-safes**: stops if the line is not found in a full search, or at the run time limit (175 s, to stay under a 180 s limit)
- **Serial debug output** at 115200 baud: live sensor values, every junction decision, run time and the final path

## How it works

### 1. Reading the line
Each sensor value is normalised between a *white* and a *black* reference into a "blackness" from 0 to 1. A sensor turns black above 0.55 and white below 0.35 (hysteresis), which filters out glare flicker. The black line is expected to give the **higher** analog value (`BLACK_IS_HIGH = true`).

### 2. PID steering
The six sensors are weighted `{-5, -3, -1, 1, 3, 5}` (far left to far right). The weighted average of their blackness gives the line position error. The correction is `KP·error + KI·∫error + KD·d(error)/dt`, applied as `left = v + correction` and `right = v − correction`, where `v = BASE_SPEED − CURVE_SLOW·|error|` (never below `MIN_SPEED`). The PID runs every 5 ms.

### 3. Junctions and the left-hand rule (Levels 2 and 3)
A junction is detected when **4 or more sensors are black and an outer sensor (A0 or A5) is among them**, confirmed on two reads in a row. The robot then:

1. rolls forward to the junction centre, remembering whether a line existed on the left and right,
2. probes slightly ahead to check for a line straight on (or for the Finish Node, which is 5+ sensors black),
3. backs up and picks a move with the **left-hand rule**:

```
Left open?      -> turn LEFT 90°
else Straight?  -> go STRAIGHT
else Right?     -> turn RIGHT 90°
else (dead end) -> U-TURN 180°
```

Turns are timed pivots that keep spinning until the centre sensors find a line again (up to about 1.25 full turns before the fail-safe stops the robot). "False junctions" on curves, where nothing exists on the sides, are ignored.

### 4. Path stack and replay
Every move (`L`, `S`, `R`, `B` for back/U-turn) is pushed onto a 64-entry stack. Whenever the top three entries are `x B y`, they are replaced by a single move:

| Sequence | Becomes |
|----------|---------|
| `L B L` | `S` |
| `L B S` | `R` |
| `L B R` | `B` |
| `S B L` | `R` |
| `S B S` | `B` |
| `R B L` | `B` |

At the Finish Node the stack holds the route with the dead ends removed. **Run 1** explores; **run 2** replays the stack (falling back to the left-hand rule if a stored move is impossible at a junction).

---

## Hardware

| Part | Notes |
|------|-------|
| Arduino Uno + Sensor Shield | Main controller |
| L298N dual H-bridge | Motor driver |
| 2× yellow TT gear motors | Left and right drive |
| 6× IR reflective sensors | On two HW-096 4-channel sensor boards |
| 2× 18650 cells, 2600 mAh, in series | 7.4 V nominal. The AA holder in the Fritzing file is a library substitute |
| Push button | START button |
| Power switch | |

Wiring diagram: [`hardware/line_follower_diagram.png`](hardware/line_follower_diagram.png). The editable Fritzing project is [`hardware/Line_follower.fzz`](hardware/Line_follower.fzz).

### Pin map (from the sketches)

| Function | Arduino pin |
|----------|-------------|
| IR sensors, far left to far right | `A0` `A1` `A2` `A3` `A4` `A5` |
| START button (`INPUT_PULLUP`, pressed = LOW) | `D2` |
| Left motor direction `IN1` / `IN2` | `D8` / `D7` |
| Right motor direction `IN3` / `IN4` | `D6` / `D5` |
| Left motor PWM `ENA` | `D9` |
| Right motor PWM `ENB` | `D10` |

---

## Getting started

1. **Wire** the robot as shown in the diagram.
2. **Open a sketch** in the Arduino IDE. Each `.ino` lives in a folder of the same name (an Arduino IDE requirement). Select **Arduino Uno** and upload.
3. **Check the sensors.** Open the Serial Monitor at **115200 baud**. While waiting for the button, the six raw sensor values print every 250 ms. Hold the robot over white, then black, and check that black reads higher. Adjust `DEFAULT_WHITE` / `DEFAULT_BLACK`, or enable `USE_AUTO_CAL`.
4. **Calibrate the turns.** Set `TURN_TEST_MODE = true`, upload, and press the button. The robot does a 90° left, 90° right, 180°, and 360° left and right. The 360° turns must end at the starting heading. If they do not, change `TURN_90_MS`. Tune `INCH_MS` and `PROBE_MS` the same way, then set `TURN_TEST_MODE` back to `false`.
5. **Run.** Put the robot on the Start Node and press the button.
   - **Level 1:** the robot stops at the Stop Node and prints its time.
   - **Levels 2 and 3:** after run 1, carry the robot back to the start and press the button again for the optimised replay. **Do not press the Arduino RESET button between runs**, because it erases the stored path.

### Per-level settings

| Setting | Level 1 | Level 2 | Level 3 |
|---------|:-------:|:-------:|:-------:|
| `BASE_SPEED` | 150 | 105 | 115 |
| `KP` | 22 | 20 | 22 |
| `KD` | 215 | 215 | 205 |
| `D_FILTER` | 0.35 | 0.30 | 0.35 |
| `CURVE_SLOW` | 17 | 16 | 16 |
| `USE_AUTO_CAL` | false | true | false |
| `DEFAULT_WHITE` / `DEFAULT_BLACK` | 100 / 900 | 200 / 800 | 100 / 900 |
| `FINISH_CONFIRM_MS` | 20 | 40 | 40 |

Shared across all levels: `MIN_SPEED = 70`, `TURN_SPEED = 105`, `INCH_SPEED = 100`, `KI = 0.01`, `TURN_90_MS = 300`, `INCH_MS = 180`, `PROBE_MS = 120`.

### Tuning tips

- Robot wobbles on straights: raise `KD` or lower `KP`.
- Robot is too slow to turn into curves: raise `KP`, or increase `CURVE_SLOW`.
- Robot drifts to one side on straights: adjust `LEFT_TRIM` / `RIGHT_TRIM` (for example `0.95` on the stronger motor).
- Turns overshoot or undershoot: recalibrate `TURN_90_MS` with `TURN_TEST_MODE`.

## Serial Monitor output

Example messages at 115200 baud:

```
RUN START - LEVEL 2 - EXPLORE (left-hand + stack)
Junction L=1 S=1 R=0 -> L
Dead end -> U-turn 180
FINISH - run time (s): 41.37
Path stack: LSRL
```

## Known limitations

- The **left-hand rule can circle forever in mazes that contain closed loops**. It works when the start and finish are both on the outside of the maze, as on the Level 3 track.
- Turns are **timed pivots**, so `TURN_90_MS` depends on battery level, floor friction and motor wear. Recalibrate when conditions change.
- The path stack holds **64 moves**.

## Repository structure

```
articuno-line-follower/
├── README.md
├── Articuno_Level1_LineFollower/
│   └── Articuno_Level1_LineFollower.ino
├── Articuno_Level2_SimpleMaze/
│   └── Articuno_Level2_SimpleMaze.ino
├── Articuno_Level3_LongMaze/
│   └── Articuno_Level3_LongMaze.ino
└── hardware/
    ├── line_follower_diagram.png
    └── Line_follower.fzz
```

## Author

**Jazen Gabriel M. Digamon** — BS Computer Engineering, University of Bohol
GitHub: [@Wolfgabriel271](https://github.com/Wolfgabriel271)
