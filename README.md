# MusiGlove: finger tracking with motion sensors

![Board](https://img.shields.io/badge/board-ESP32-c51a4a) ![Language](https://img.shields.io/badge/firmware-Arduino%20C%2B%2B-257de0) ![Sensors](https://img.shields.io/badge/sensors-3%20IMUs-008a80) ![Tests](https://img.shields.io/badge/tests-42%20passing-191919)

MusiGlove is a glove I'm building that lets you play an instrument on any surface. Knowing **when** a finger taps is easy. Knowing **where** it is, closely enough to pick the right piano key, is the hard part.

This repository is my first full attempt at the where: three motion sensors on the arm, and some geometry. **The geometry works. The sensors turn a little on their own, and that is enough to play the wrong note.** The maths, the code and the numbers behind that are all here.

<table>
<tr>
<td width="50%"><img src="images/simulated_clean.gif" alt="A 3D arm playing the right keys on a small piano"><br><sub><b>Simulated.</b> With perfect angles, the arm model hits the right key every time.</sub></td>
<td width="50%"><img src="images/simulated_drift.gif" alt="The same arm slowly turning away and missing the keys"><br><sub><b>Simulated.</b> The same tune, with the hand drifting at 1.9° a second. I measured that rate on the real sensor before fixing it.</sub></td>
</tr>
<tr>
<td><a href="videos/prototype_live.mp4"><img src="images/prototype_live.gif" width="240" alt="An arm with sensors strapped on, moving a 3D arm on a laptop"></a><br><sub><b>Real.</b> An early two-sensor version on my arm, moving the 3D arm on the laptop. 2× speed. <a href="videos/prototype_live.mp4">Real-time video</a></sub></td>
<td><img src="images/prototype_on_arm.jpg" alt="The sensors and ESP32 strapped to an arm"><br><sub>The same prototype: one sensor on the forearm, one on the upper arm.</sub></td>
</tr>
</table>

## Contents

1. [The problem](#the-problem)
2. [Why not just measure movement?](#why-not-just-measure-movement)
3. [The idea: follow the arm](#the-idea-follow-the-arm)
4. [How accurate it has to be](#how-accurate-it-has-to-be)
5. [Hardware](#hardware)
6. [From sensor to angle](#from-sensor-to-angle)
7. [Drift](#drift)
8. [Finding the piano](#finding-the-piano)
9. [What went wrong and what fixed it](#what-went-wrong-and-what-fixed-it)
10. [Limits](#limits)
11. [What's next](#whats-next)
12. [Run it yourself](#run-it-yourself)
13. [What is in this repository](#what-is-in-this-repository)

## The problem

A white piano key is 23.4 mm wide. Aim for the middle, and the fingertip can be at most 11.7 mm out before it plays the note next door. The glove has to manage that with nothing on the table: no camera, no mat and no real keys.

## Why not just measure movement?

A motion sensor (IMU) measures acceleration. Add acceleration up once and you get speed. Add it up again and you get distance. I tried this first, in [`2_move_test`](early_versions/2_move_test) and [`3_slide_to_note`](early_versions/3_slide_to_note).

The trouble is gravity. The sensor can't tell gravity from movement, so the code has to subtract it, and that needs the exact tilt. If the tilt is wrong by a small angle ε, a little gravity is left over, and it gets added up twice:

```math
\text{error} = \tfrac{1}{2}\, g \sin(\varepsilon)\, t^2
```

<p align="center"><img src="images/double_integration.png" width="560" alt="Position error growing with time for three small tilt errors"><br><sub>Calculated from the formula. With only 0.1° of tilt error, the position is a whole key out in under two seconds.</sub></p>

Resetting the speed to zero whenever the hand is still helps, but the error starts growing again with the next movement.

## The idea: follow the arm

Bones don't change length. If I know how long each part of the arm is (*r*) and which way it points (*θ*), I can walk from the shoulder to the fingertip. Nothing is added up over time, so that growing error disappears.

<p align="center"><img src="images/arm_chain.png" width="760" alt="The arm as four straight parts, each with a length and an angle"></p>

In two dimensions, with every angle measured from the horizontal:

```math
x = \sum_i r_i \cos\theta_i \qquad y = \sum_i r_i \sin\theta_i
```

In three dimensions each angle becomes a rotation matrix *R*, and each part of the arm is a step of length *r* along its own direction:

```math
\mathbf{p}_{\text{fingertip}} = \sum_{i=1}^{4} R_i \begin{pmatrix} r_i \\ 0 \\ 0 \end{pmatrix}
```

Each sensor reports its angle relative to the room, not to the part of the arm before it. So the steps are simply added, as in [`fk.js`](visualizer/fk.js):

```js
R = rotations[s.src];                 // which way this part points
p = add(p, mV(R, [s.len, 0, 0]));     // step along it
```

The finger has no sensor of its own. It is treated as bent at a fixed 35° below the hand.

## How accurate it has to be

An angle error matters more the further away the fingertip is:

```math
\text{miss} = \text{reach} \times \text{error in radians}
```

With the fingertip 500 mm from the shoulder, **1° moves it 8.7 mm**. So a shoulder error of only 1.3° is half a key, which is enough to play the wrong note.

Three sensors can each be wrong, so I simulated taps with a random heading error on every one:

<table>
<tr>
<td width="42%"><img src="images/right_key.png" alt="Share of taps on the right key against heading error"><br><sub>Simulated, 4,000 taps for each point.</sub></td>
<td width="58%"><img src="images/tap_scatter.png" alt="Simulated taps on a keyboard at half a degree and two degrees of error"><br><sub>150 simulated taps, all aimed at F.</sub></td>
</tr>
</table>

| Typical error on each sensor | Taps on the right key |
|---|---|
| 0.5° | 100% |
| 1° | 98% |
| 2° | 77% |
| 4° | 44% |

So the target is about **1° on every sensor, all the time**.

## Hardware

| Part | What it does |
|---|---|
| ESP32 DevKit V1 | Reads the sensors 100 times a second and sends the angles over USB |
| BNO08x | Upper arm. Works out its own orientation |
| MPU6500 | Forearm |
| BMI323 | Hand. The smallest of the three, so it could later move to a finger |

<table>
<tr>
<td width="60%"><img src="images/wiring.png" alt="Wiring of the three sensors to the ESP32"></td>
<td width="40%"><img src="images/sensor_circuit.jpg" alt="The ESP32 and sensors on breadboards"></td>
</tr>
</table>

The BNO08x later stopped working, so the final firmware uses a spare MPU6050 in its place.

Pins, libraries and two chips that weren't what their labels said are in [hardware/README.md](hardware/README.md).

## From sensor to angle

Each sensor has a gyroscope, which measures how fast it turns, and an accelerometer, which feels gravity.

**Roll and pitch are easy.** Gravity always points down, so the accelerometer gives a true reading of tilt:

```math
\text{roll} = \text{atan2}(a_y, a_z) \qquad \text{pitch} = \text{atan2}\!\left(-a_x, \sqrt{a_y^2 + a_z^2}\right)
```

That reading is jittery and the gyroscope is smooth, so a [Kalman filter](firmware/arm_tracker/arm_tracker.ino) blends the two.

**Heading is the hard one.** Turning flat on a table doesn't change which way is down, so gravity can't help. All that's left is to add up the gyroscope. And heading is exactly what decides which key you're over.

### The elbow bug

At first I added up the gyroscope's z reading. When I kept my hand still and only swung my elbow, the hand on screen moved anyway.

The z axis points up only when the arm is level. Once the forearm rolls, some of its *pitching* leaks into z:

```math
g_y = \dot\theta \cos\phi + \dot\psi \cos\theta \sin\phi \qquad g_z = -\dot\theta \sin\phi + \dot\psi \cos\theta \cos\phi
```

Here φ is roll, θ is pitch and ψ is heading. Solving the pair for heading removes the leak:

```math
\dot\psi = \frac{g_y \sin\phi + g_z \cos\phi}{\cos\theta}
```

<p align="center"><img src="images/elbow_swivel.png" width="560" alt="Raw heading climbing to 40 degrees while the corrected heading stays at zero"><br><sub>Simulated swivel with 30° of roll. The raw sum invents 40° of turning in three seconds. With 60° of roll it invents 71°.</sub></p>

## Drift

A gyroscope never reads exactly zero. Lying still, my forearm sensor claimed to be turning at **5.4° a second** around one axis. That offset, called bias, gets added up with everything else.

The fix is to notice when the arm is at rest, and use that moment to measure the bias again. It took three tries:

| Version | How it decided the arm was still | What happened |
|---|---|---|
| 1 | The corrected speed is under 1.5° a second | A sensor with a bias of 5.4 never looks still, so its bias never gets fixed |
| 2 | The reading barely changes from one sample to the next | The hand sensor sometimes repeats an old sample, which looked like a jump. It **drifted 81° in 42 seconds** |
| 3 | The average of 20 samples barely changes from the 20 before | **0.00° of drift in 48 seconds**, on both the hand and the forearm |

While the arm is at rest, the code also stops adding up heading altogether, because the true turning speed is zero.

![Drift before and after, and the bias of each gyroscope](images/drift.png)

Those numbers were measured with the sensors lying still. They are in [data/measured_drift.csv](data/measured_drift.csv) and [data/measured_gyro_bias.csv](data/measured_gyro_bias.csv).

**This fixes drift at rest, but not drift while playing.** When the arm moves, small errors still add up, and nothing in the system knows which way is really forward. Playing means moving, so this is where the approach runs out.

## Finding the piano

To check the model, it has to know where the piano is. I made a [true-size octave](visualizer/piano_sheet.html) to print, with four numbered dots around it. You touch each dot, and the code finds the turn and shift that best line up the four touches with the paper:

```math
\psi = \text{atan2}\!\left(\sum (a_z b_x - a_x b_z),\ \sum (a_x b_x + a_z b_z)\right)
```

Here *a* is a dot on the paper and *b* is where the model thought the finger was, both measured from their averages. The paper lies flat on a table, so only one turn is allowed. Letting it tilt as well would hide real mistakes in the arm model.

The code also reports how badly the four points fit. It never corrects for that, because a measuring tool shouldn't hide its own error.

## What went wrong and what fixed it

| Problem | Cause | Fix |
|---|---|---|
| The BNO08x sent data briefly, then went silent | It pauses the clock line, which upset the bus it shared | Its own bus |
| The ESP32 kept restarting | A 2 second watchdog started before 2 seconds of calibration | Start the watchdog after calibration |
| Swinging the elbow moved the hand on screen | Pitching leaked into heading when the arm was rolled | The corrected heading formula |
| Heading crept while the arm rested | Gyroscope bias, never measured again | Rest detection, third version |
| Two sensors nearly clashed | One board's address didn't match its instructions | Read the address from the real board |
| The page went blank | A variable was used before it was created | Fixed, with a test that runs the whole page |

## Limits

- **There are no logged taps from a real arm.** The page can record them and export a CSV, but I have no saved run. The accuracy figures here are simulated and labelled that way. The drift and bias figures are measured.
- The simulation puts errors only on heading. Real arms add more: skin moves, straps slip, and shoulders aren't fixed points.
- Drift while moving isn't fixed. A magnetometer gives a true heading, but magnets and metal nearby disturb it.
- Better sensors drift less, but this glove is meant to be affordable.
- The arm lengths are mine. Change them in [`fk.js`](visualizer/fk.js).

## What's next

I'm still building MusiGlove, and I'm now looking for a solution from a different approach.

## Run it yourself

**Without any hardware**, clone the repository and open `visualizer/arm.html?demo` in a browser. Use `?demo=drift` to watch it go wrong. On a Mac:

```bash
open "file://$PWD/visualizer/arm.html?demo"
```

**With the sensors:**

1. Wire them from [hardware/README.md](hardware/README.md).
2. Install the ESP32 boards and the libraries listed there.
3. Upload the firmware, then start the bridge:

```bash
arduino-cli compile --upload -p <port> --fqbn esp32:esp32:esp32 firmware/arm_tracker
pip install pyserial websockets
python3 visualizer/bridge.py
```

4. Open http://localhost:8080. Keep your arm still for the first few seconds.
5. Hold your arm out level and press R to set that as the starting pose.
6. To line it up with the printed octave, touch the four dots in order and press the spacebar at each one. The tap sensor is switched off in this firmware (`PIEZO_ENABLED`).

Run the tests and rebuild every number and graph (needs Node, Python and matplotlib):

```bash
node --test visualizer/tests/*.test.js
node analysis/simulate.js && python3 analysis/make_figures.py
```

## What is in this repository

```
firmware/arm_tracker/  reads the three sensors and sends their angles
visualizer/            the 3D arm, the maths, the printable octave and 42 tests
bench_tests/           one sketch each to test the BMI323 and BNO08x alone
early_versions/        six earlier sketches, from one sensor to a two-sensor arm
hardware/              wiring, parts and libraries
data/                  measured_ files come from the sensors, calc_ files from the simulation
analysis/              scripts that make the simulated data and draw every graph
images/                photos, graphs and diagrams
videos/                one clip of the prototype and two of the simulation, without sound
```
