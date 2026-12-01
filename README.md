<h1 align="center">🎯 Keep It Level</h1>
<h4 align="center">A compact stabilized platform for a drone's anti-jamming GNSS antenna · European Defense Tech Hackathon — Paris 2026</h4>

<p align="center">
  <b>🏅 Honorable mention</b> — Challenge 02 "Keep It Level", set by <b>Fire Point</b><br>
  Team <b>Proteus Group</b> · 20–22 November 2026
</p>

<p align="center">
  <img width="340" alt="Prototype of the stabilized platform" src="https://github.com/user-attachments/assets/b3c7e95f-c310-4a91-ad3c-224bf3fd9274" />
  <br><sub><em>The prototype in operation</em></sub>
</p>

---

## 🎯 The challenge

When a drone manoeuvres, its airframe tilts in roll and pitch, and everything mounted on it tilts along. For a controlled-reception-pattern anti-jamming GNSS antenna (**CRPA**), that is a problem: it has to stay aligned with the local vertical to receive the signal properly — precisely during the flight phases where the drone manoeuvres the most. Existing gyro-stabilized platforms are too big, too heavy and too expensive for small drones.

**Goal:** design a compact, low-cost stabilized platform that keeps the antenna level, driven by the attitude data of the **Cube Orange** flight controller (ArduPilot).

| Requirement | Value |
|---|---|
| Airframe tilt (roll and pitch) | up to 45° |
| Angular rate, turbulence included | 1.5 to 25 °/s |
| Disturbance frequency | 0.1 to 1.2 Hz |
| Levelling error | ≤ 2° |
| Antenna mass | 2 kg (minimum), 4 kg (option) |
| Antenna dimensions | 400 × 400 mm — the platform must not exceed it |

**Expected deliverables:** the concept (functional and electronic diagrams, 3D model, justified bill of materials), a mathematical model of the control law (source code), and a simulation on real Cube Orange data.

## 💡 Our solution

A **2-axis gimbal** (roll on the outside, pitch on the inside), with **one servo on one side and a pivot on the other** for each axis, driven by **direct compensation** of the drone's attitude.

```
 Drone attitude (IMU / Cube Orange)
            │
            ▼
 Complementary filter (gyro 98 % + accelerometer 2 %)
            │  roll φ, pitch θ
            ▼
 Setpoint-tracking PID (per axis)  ──►  setpoints  q_roll = −φ ,  q_pitch = −θ
            │
            ▼
 Digital servos (internal position PID)
            │
            ▼
 2-axis gimbal  ──►  antenna kept level
```

**Why roll on the outside and pitch on the inside?** With ArduPilot's angle convention (yaw, pitch, roll), this order decouples the two axes exactly: each servo simply receives the opposite of the measured angle, with no small-angle approximation.

### Choosing the stabilization principle

| Principle | Verdict |
|---|---|
| 2-axis gimbal with brushless motors (camera-gimbal style) | Best industrial solution, too long to tune in 48 h → **version 2** |
| **2-axis gimbal with servos** | **Selected**: built-in position control, quick to design, simulate and build |
| Parallel mechanism under the antenna | Coupled kinematics, strokes too long for 45° |
| Passive damped pendulum | Ruled out: in a coordinated turn it aligns with apparent gravity and tilts with the drone |

## 🔧 Mechanics

Parts designed in **SolidWorks** and 3D-printed (Bambu Lab), shaped for printing: pillars as straight prisms with no overhang, teardrop trunnions printable without support, fillets at every junction.

| Part | Role | Footprint |
|---|---|---|
| Transition platform | Frame rotating about the X axis (roll); carries the pitch servo, the plate pivot and a counterweight box | 98.5 × 151 × 18.5 mm |
| Inner plate | Antenna support, rotates about the Y axis (pitch) | 70 × 70 mm |
| Servo pillar | Holds the roll servo, fixed by its tabs | 60 × 60 base, axis 70 mm above ground |
| Pivot pillar | Ø6 teardrop trunnion, in line with the servo axis | 60 × 60 base, axis 70 mm above ground |

- **Prototype actuators:** 2 × EMAX ES09MD digital servos (metal gears), double-arm horn on the X axis, single-arm on the Y axis.
- **Pivots:** Ø6 trunnions in Ø6.4 bores.
- **Balancing:** a counterweight box (about 12.6 g) brings the centre of gravity of the moving assembly back onto the roll axis.

### Checks carried out on the CAD model

| Check | Result |
|---|---|
| Collisions over the full travel | none over ±50° in roll × ±50° in pitch (spec: 45°) |
| Torque demanded from the servo (150 g load on the plate) | 0.028 N·m, against about 0.075 N·m held continuously by the ES09MD |
| Fit of servos, horns and trunnions | no interference |
| Printability | pillars need no support; watertight STL meshes |

## ⚡ Electronics and control

- **Attitude sensing:** an IMU (accelerometer + gyroscope) mounted on the base, standing in for the Cube Orange that provides the drone's attitude.
- **Complementary filter:** 98 % gyroscope (immune to the accelerations of manoeuvres) and 2 % accelerometer (corrects drift). During fast motion the gyroscope carries the angle, which removes the vibration caused by accelerations.
- **PID per axis:** makes the servo track the compensation setpoint without overshoot, with a rate limit, software end stops and a 0.3° dead band.
- **Servo commands** in microseconds (fine resolution), 100 Hz loop.

Code: [`stabilisation_EDTH_PID.cpp`](stabilisation_EDTH_PID.cpp)

### Main settings

| Parameter | Role | Starting value |
|---|---|---|
| `Factor` | Weight of the gyroscope in the filter | 0.98 |
| `KP`, `KI`, `KD` | Setpoint-tracking PID | 8 ; 0.5 ; 0.15 |
| `GAIN` | Compensation amplitude | 1.0 (lower it if the plate overcompensates) |
| `US_PAR_DEGRE` | Servo calibration (µs per degree) | to be measured with a protractor |

## 📈 Validation through simulation

Alongside the mechanical design, we simulated the full chain on **real attitude logs** (ArduPlane flights) and on synthetic flights, against the ≤ 2° error criterion.

| Scenario | Max error | Without predictor |
|---|:---:|:---:|
| Synthetic nominal flight (125 s) | 1.20° ✅ | 2.73° ✗ |
| Synthetic stress flight, 45° on both axes (50 s) | 1.27° ✅ | 3.51° ✗ |
| Real flight 1 (ArduPlane, 120 s window) | 1.62° ✅ | 4.25° ✗ |
| Real flight 2 (ArduPlane, 120 s window) | 1.88° ✅ | 8.61° ✗ |

Three notable takeaways:

- **Prediction is essential.** Without compensating the 40 ms link delay, the 2° criterion fails in every scenario.
- **Mechanical travel must reach ±55° per axis.** At ±50°, real flight 1 (roll up to 54.4°) gives 4.29° of error; at ±45°, 9.08°.
- **Mass centring is critical.** With 4 kg and a centre of gravity offset by 10 mm, the imbalance alone exceeds the estimated continuous torque: centring within ±3 mm is required.

## 🚀 From prototype to the real antenna

The prototype is a **reduced-scale mock-up** (70 × 70 mm plate). Sizing for the real 400 × 400 mm antenna was carried out in parallel:

| Quantity | 2 kg antenna | 4 kg antenna |
|---|---|---|
| Inertia about one axis | ≈ 0.04 kg·m² | ≈ 0.08 kg·m² |
| Continuous torque required | ≈ 0.8 N·m | ≈ 1.5 N·m |

- **Bandwidth:** at least 2 Hz closed-loop to track 25 °/s within 2° of error; 5 Hz is the target.
- **Total latency:** under 40 ms between measurement and correction.
- **Recommended actuators:** smart servos of 4 to 10 N·m (Dynamixel XM430 / XM540 class) for a full-scale prototype, then direct-drive brushless motors for the industrial version.
- **Key point:** balancing the antenna on its axes halves the torque required.

## 📁 Repository layout

```
├── cad/          # SolidWorks parts, STEP and print-ready STL files
├── firmware/     # Stabilization code (complementary filter + PID)
└── media/        # Photos and videos of the prototype
```

### Printing

- Material: PETG or PLA+
- 0.2 mm layers, 4 walls, 40 % gyroid infill
- Pillars printed upright without support; platform and plate flat, with tree supports touching the build plate only
- Fasteners: M2 × 8 self-tapping screws for the servo tabs

## 🙏 Acknowledgements

Thanks to **Fire Point** for a refreshingly concrete challenge, to the mentors, and to the organisers and partners of the **European Defense Tech Hackathon — Paris 2026**.

---

<p align="center"><a href="https://github.com/Jiboti">⬅️ Back to profile</a></p>
