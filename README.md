# Cycloidal FOC Actuator

A 10:1 cycloidal-drive BLDC actuator built end to end: 3D-printed gearbox, custom 4-layer driver PCB, and my own field-oriented control firmware in C++ on an STM32G4, commanded over CAN from Python.

![Position control over CAN: moves to 0°, ±45° and ±90° (1.6× speed)](docs/img/position_demo.gif)

**Highlights**
- **0.54 N·m** peak static torque at 1.2 A; lifts **480 g at 80 mm**
- **0.16–0.53° backlash** (≈ 10–32 arcmin, depending on output angle) from a printed PETG cycloidal stage
- **20 kHz FOC** in the ADC interrupt: 34 µs worst case of a 50 µs period
- Current, velocity and position loops in cascade, controlled over **CAN at 1 Mbit/s** with a 250 ms dead-man timeout
- **Impedance control** (virtual spring-damper, stiffness and damping set over CAN) with friction compensation: return error after a push down from 2.7° to 0.2°, measured at the motor encoder
- Custom STM32G431 + DRV8316 board, from first power-up to closed-loop motor control in 4 days

---

## Specs (measured)

| | Value | How it was measured |
|---|---|---|
| Gear ratio | 10:1, two-disc cycloidal | design |
| Mass | 299 g (motor, gearbox, board; arm off) | kitchen scale |
| Torque density | 1.8 N·m/kg (peak) | 0.54 N·m / 0.299 kg |
| Peak static torque | 0.54 N·m at 1.2 A | arm pushing on a kitchen scale, r ≈ 84 mm |
| Continuous static torque | ≈ 0.24 N·m at 0.6 A | linear fit |
| Peak lift | 480 g at 80 mm ≈ 0.38 N·m | hanging mass, 1.2 A limit |
| Torque vs current | linear from 0.3 to 1.2 A (within 3 %) | 5 scale points |
| Output torque constant | 0.47–0.49 N·m/A | fit |
| Motor torque constant | 0.067 N·m/A | back-EMF |
| Gearbox efficiency | 65–70 % at working loads | $K_{out} / (10 K_t)$ |
| Backlash | 0.16–0.53° (typically 0.3–0.4°), varies with output angle | motor holding, rod tip pushed each way at 525 mm, calipers |
| Repeatability | ≈ 0.1° | 10 returns, pencil marks at 525 mm |
| Backdrive torque | ≈ 0.06 N·m (0.09 N·m at tight spots) | weights on the 80 mm arm, motor unpowered |
| Max output speed | ≈ 52 rpm | limited by the 3 V voltage clamp |
| Velocity step response | ~4 ms rise, 13 % first overshoot | RAM capture at 1 kHz |
| No-load drag | 57 mA at 10 rad/s (motor) | Iq |
| Heating | +8 °C after 5 min stalled at 0.6 A | winding resistance |
| FOC rate / ISR time | 20 kHz / 34 µs worst case | DWT cycle counter, -O2, current PIs included |
| Impedance mode return error | 0.2° average (2.7° without friction compensation) | pushed ~10° and released, motor encoder ÷ 10 |
| Impedance mode tracking | 2.2° mean error on a ±30°, 4 s sine | angle telemetry, before friction compensation |
| Comms | CAN 2.0, 1 Mbit/s, 10 Hz status and 50 Hz angle telemetry | |


---

## System overview

![System block diagram](docs/img/block_diagram.png)

Control is a cascade: **position (output) → velocity (motor) → Id/Iq current (20 kHz)**.

![Control loops](docs/img/control_loops.png)

---

## Mechanical

![Exploded view of the actuator](docs/img/exploded.png)

- Two-disc cycloidal stage, 10:1: 11 ring pins on a Ø54 mm circle, 10-lobe discs, 1.5 mm eccentricity. The two cams sit 180° apart so the discs balance each other's radial load. 6 output pins drive the carrier on a 6806 bearing. The discs, cams, carrier and housing are printed in PETG.
- Modelled in SolidWorks with linked global variables, so the ratio, eccentricity and pin sizes drive every part.
- GM3506 gimbal motor: chosen for low cost, smooth low-speed FOC and a hollow shaft that holds the encoder magnet.
- The driver PCB mounts on the back of the motor.

![Print iterations](docs/img/iterations.jpg)

*Print iterations behind the final build: disc profiles and clearances, cams, the register bands I tested and dropped, and an earlier rear housing.*

---

## Electronics

![Driver board, labelled](docs/img/pcb.jpg)

- 4-layer board, designed in Altium, factory-assembled by JLCPCB.
- **STM32G431** (170 MHz, FPU) · **DRV8316** 3-phase driver with integrated FETs and current-sense amplifiers · **MT6701** magnetic encoder over SSI · CAN transceiver.
- 8–20 V input (15 V from a USB-PD trigger or a bench supply).
- Current sensing at 0.6 V/A (±2.17 A range, 1.32 mA/count).
- Brought up stage by stage with a current-limited supply: rails, SWD, driver SPI, encoder, ADC, motor, current sensing, CAN. Idle draw 31 mA at 170 MHz with the driver enabled.

---

## Firmware

C++ on ST HAL, written from scratch (`firmware/board_fw`).

**Current loop (20 kHz).** The ADC samples the three phase currents at a fixed point in the PWM period; its end-of-sequence interrupt runs the whole FOC update: encoder read → electrical angle → phase currents (common-mode noise removed) → Clarke/Park → Id/Iq PI → inverse Park → duties. Worst case 34 µs (5821 cycles at 170 MHz) of the 50 µs period at -O2, measured with the DWT cycle counter; the same interrupt took 47.7 µs at -O0, before the current PIs were added.

**Gains from measurement.** The GM3506 has no published inductance, so I measured it in-system: freeze the electrical angle, step the d-axis voltage, capture the current every 50 µs and fit the exponential (τ = 85 µs → L = 0.24 mH, R = 2.8 Ω). The current PI then cancels the motor pole:

$$K_p = L \omega_c, \qquad K_i = R \omega_c, \qquad \omega_c = 2\pi \cdot 300\ \text{Hz}$$

Result: Iq holds a 50 mA target at 50.5 mA, both free-running and stalled.

![Inductance step and fit](docs/img/inductance_step_fit.png)

**Outer loops (1 kHz).** A velocity PI sets the Iq target. In position mode, a P loop on the output angle sets the velocity target, clamped to a commanded max speed:

$$\omega_{target} = \text{clamp}\big(K_{pos} (N \theta_{out,target} - \theta_{motor}),\ \pm\omega_{max}\big), \qquad K_{pos} = 10\ \text{s}^{-1},\ N = 10$$

The velocity PI's integrator holds a steady load, so the cascade has no steady-state position error. The output angle comes from the encoder's multi-turn count divided by the ratio (the output turns opposite to the motor).

**Torque mode.** The host commands Iq directly, along with a speed limit, because with nothing to push against the motor would keep speeding up. The allowed current shrinks as the motor gets close to the limit.

**Impedance mode.** The output acts like a spring and damper around a target angle. Push it away and it pushes back, let go and it returns:

$$\tau = K (\theta_{target} - \theta_{out}) - D \omega_{out}, \qquad I_q = \frac{\tau}{K_{out}} + I_{comp} \cdot \text{clamp}\left(\frac{\theta_{target} - \theta_{out}}{0.5°},\ \pm 1\right)$$

K, D and the target come over CAN. The second current term is friction compensation: near the target the spring torque is smaller than the gearbox friction, so the output would stop early. A fixed 80 mA in the spring's direction cancels most of that friction. It ramps to zero over the last 0.5° so it doesn't chatter around the target, and its direction comes from the angle error, because the sign of the speed is only noise when the output is stuck.

**Safety**
| Condition | Response |
|---|---|
| Any phase > 1.5 A | driver off within one 50 µs cycle (the DRV8316's own OCP can't go below 16 A) |
| Bus > 22 V | DRV8316 OVP → nFAULT → latched stop |
| Driver fault (nFAULT) | latched stop in the interrupt |
| Encoder read fails 20× in a row | driver off |
| Supply outside 8–20 V at boot | motor never starts (waits for USB-PD to settle first) |
| Calibration offset more than 0.5 rad from the known-good value at boot | motor never starts |
| Speed more than 10 rad/s over the target for 100 ms (runaway) | driver off |
| No valid CAN command for 250 ms | coast to zero current |
| Firmware hang | independent watchdog |

Every stop blinks its own code on the status LED, so the cause is visible without a debugger.

**Seeing inside the 20 kHz loop.** A 200-row RAM capture buffer, filled from the interrupt and dumped with GDB, works as an oscilloscope for in-loop signals (phase currents, Id/Iq, angle). The step responses and current plots come from it.

![Phase currents with common-mode noise removed](docs/img/current_capture_with_common_mode_noise_removed.png)

---

## CAN protocol and host tools

| ID | Bytes | Content |
|---|---|---|
| `0x201` host → actuator | [0] | mode: 0 stop, 1 velocity, 2 position, 3 torque, 4 impedance |
| | [1–2] | mode 1: motor velocity, int16, 0.01 rad/s · modes 2 and 4: output angle, int16, 0.01° (±180°) · mode 3: Iq, int16, 1 mA (±0.6 A) |
| | [3–4] | modes 2 and 3: max motor speed, int16, 0.01 rad/s · mode 4: stiffness K, int16, 0.001 N·m/rad (max 5) |
| | [5–6] | mode 4: damping D, int16, 0.0001 N·m·s/rad (max 0.15) |
| `0x701` actuator → host, every 100 ms | | counter, state (stopped / running / timeout), velocity, velocity target, Iq (mA) |
| `0x702` actuator → host, every 20 ms | [0] | counter |
| | [1] | mode |
| | [2–5] | output angle, int32, 0.01° (an int16 would overflow after about one turn) |
| | [6–7] | Iq, int16, mA |

Multi-byte fields are little-endian. Speeds are clamped to ±30 rad/s in firmware; a position or torque frame with zero speed, or an impedance frame with negative K or D, is ignored.

- `host/velocity_cmd.py` runs a scripted speed sequence: 10.17 ± 0.38 rad/s on a 10 rad/s command, new target reached within one heartbeat, 0 frames lost.
- `host/position_cmd.py` takes angles at a prompt. A background thread keeps re-sending the current command every 50 ms, so the board never times out while the script waits for input.
- `host/torque_cmd.py` takes a current in mA, and `host/impedance_cmd.py` takes a target angle, K and D.
- All of them send a stop from a `finally` block (quit, Ctrl+C or a crash); a pulled cable trips the 250 ms timeout.

---

## Test results

**Torque vs current.** Arm pushes into a kitchen scale at a slow velocity command until Iq plateaus at the current limit; points read only while Iq is flat.

![Torque vs current](docs/img/torque_vs_current.png)

$$\tau_{out} \approx 0.49 (I_q - 0.11\ \text{A})\ \text{N}\cdot\text{m}$$

All five points sit within 3 % of one line, and a line fitted to the 0.3–0.6 A points alone predicts the later 1.0 A and 1.2 A points within 1 %. The current offset is gearbox friction.

**Lift test.** Hanging masses at 80 mm, ±23° sweeps: 210 g at the 0.6 A continuous limit, 480 g at 1.2 A. At the same current, lifting gives only 60–70 % of the static push torque, because friction grows with load (~0.06 A unloaded → ~0.3 A at 330 g).

<img src="docs/img/lift_demo.gif" width="300" alt="Lifting a hanging mass at 80 mm">

*Lifting near the torque limit (1.5× speed). The jerky motion is stick-slip: printed-gear friction grows with load, so the output sticks, the velocity loop winds up, and it breaks free.*

**Velocity step.** 0 → 10 rad/s with the gearbox on: ~4 ms to reach 9 rad/s and 13 % first overshoot, then 9.7 ± 0.8 rad/s. The remaining ±1.5 rad/s wobble is not explained yet: its frequency content (about 30 and 60–70 Hz) is close to both the motor's 22-pole rate and the loop's own ringing frequency.

![Velocity step](docs/img/velocity_step.png)

**Backlash and repeatability.** A 525 mm rod on the output, pencil marks measured with calipers. Backlash, with the motor holding position and the rod tip pushed gently each way: 1.5 mm at the best spot (0.16°), 2.8–3.5 mm at most positions (0.31–0.38°) and 4.9 mm at the worst (0.53°). Commanding the same target from either side gives the same gaps, so the play is in the gearbox, not the position loop. Backlash that changes with output angle points to runout in the output stage (pin circle or output pins not quite concentric). Repeatability, same-direction returns: 10 returns to the same target all land within one 0.94 mm mark (≈ 0.1°).

<img src="docs/img/repeatability.gif" width="300" alt="Rod tip returning to the same pencil mark (3× speed)"> <img src="docs/img/test_rig.jpg" width="520" alt="Test rig: actuator clamped, 525 mm rod reaching a marking station">

*Left: 0 → −5° → 0 returns, filmed from above (3× speed). Right: the rig, with the 525 mm rod running from the clamped actuator to the marking station.*

**Backdrive.** Motor unpowered, weights hung on the arm at 80 mm until the output turned. It is backdrivable in both directions at about 0.06 N·m (75 g), 11 % of peak torque. Once per motor turn (10 times per output turn) there is a tight spot that needs about 0.09 N·m (115 g) to pass, so the extra friction comes from a part turning with the motor (cams or their bearings), not the output side. For comparison, a machined 10:1 cycloidal quasi-direct drive with a much stronger motor backdrives at about 2 % of peak; the gap here is mostly the gimbal motor's low peak torque, printed-gear friction and motor cogging.

<img src="docs/img/impedance_demo.gif" width="300" alt="Arm pushed away by hand in impedance mode, springing back to its target when released">

*Impedance mode: pushed away by hand and released, it springs back to the target from both sides (real time).*

**Impedance mode: return error.** Output pushed about 10° away from the target by hand and released. The table shows the average angle where it stops, with 4–6 separate releases per side:

| K (N·m/rad) | D (N·m·s/rad) | No compensation, + / − side | 80 mA compensation, + / − side |
|---|---|---|---|
| 0.5 | 0.03 | 3.50° / 4.77° | 0.21° / 0.11° |
| 1 | 0.05 | 2.25° / 3.07° | 0.21° / 0.21° |
| 2 | 0.07 | 1.37° / 1.49° | 0.22° / 0.17° |

The average error drops from 2.7° to 0.2°, with no chatter, and it also settled cleanly around targets of 20°, 45° and −30°. Angles come from the motor encoder ÷ 10, so gearbox backlash isn't included.

**Impedance mode: tracking.** Following a ±30° sine with a 4 s period, sent over CAN at K = 2, D = 0.07, before friction compensation was added: 2.2° mean error, 3.8° worst, and the output lags the target by about 70 ms.

![Impedance mode following a moving target](docs/img/impedance_tracking_plot.jpg)

Both tests were done after loosening the front housing slightly, where no-load drag is 69 ± 20 mA at 10 rad/s instead of the 57 mA in the specs.

**Heating.** The motor is fully enclosed, so temperature comes from winding resistance (copper +0.39 %/°C, from the drift in Vq at constant Iq): +8 °C after 5 min stalled at 0.6 A, τ ≈ 13 min, steady state ≈ +25 °C.

![Motor heating](docs/img/heating.png)

**Back-EMF.** Averaged Vq/Iq from the telemetry fits $V_q = 0.23\ \text{V} + R I_q + K_e \omega$ with $K_e = 0.0446$ V·s/rad → $K_t = 0.067$ N·m/A, so gearbox efficiency is

$$\eta = \frac{K_{out}}{10 K_t} \approx 0.65\text{–}0.70$$

**Compared with other printed cycloidals:** backlash, even at its worst spot, is better than typical hobby prints (~0.8–2.5°), efficiency is typical, and torque is lower because of the gimbal motor, not the gearbox.

---

## What broke and how I fixed it

- **The encoder "passed" once, then froze.** Captured the raw SPI bytes at a breakpoint and tested bit shifts against my CRC function: the MT6701 sends one extra bit before the angle (25 clocks for a 24-bit frame). Fixed with a 4-byte read, then a second off-by-one caused by HAL enabling SPI after chip-select was already low.
- **"Unable to get core ID" on a brand-new board.** Ruled out the board pin by pin, reproduced the fault on a known-good dev board, then measured the tool: the clone ST-Link's 3.3 V regulator was putting out 2.05 V.
- **Motor mode dead on USB-PD, fine on the bench supply.** The PD trigger outputs ~5 V before it negotiates 15 V; the one-time boot voltage check caught the 5 V step and stopped silently. Fix: wait until the bus stays above 8 V for 200 ms. Started on its own 3/3 power-ups after.
- **"The three phase currents don't add to zero."** The debugger reads globals one at a time, so the values on screen came from different loop passes. A RAM capture of complete sets showed the real problem: common-mode noise on all three channels, larger than the signal. Subtracting the three-phase average left clean waves 120° apart with a ±10 mA floor.
- **Velocity loop rang at +74 % overshoot, and lowering the gain only made it slower.** The 20 ms velocity filter was the delay. With the encoder now read at 20 kHz, a 5 ms filter still averages ~100 reads; overshoot dropped to 14 % with the same gains.
- **Gearbox drag depended on how hard four screws were tightened.** (chart below) Using motor current as a friction meter, I added parts one at a time, then tested each screw alone and in diagonal pairs (one tight diagonal pair alone: 130–178 mA vs 57 mA final). The seating faces weren't flat and parallel, so the housing twisted. A printed register band I'd added for radial location made no measurable difference (187 vs 186 mA), which ruled out that cause.

  ![Gearbox drag](docs/img/gearbox_drag.png)
- **"1.0 A" torque points that were never at 1.0 A.** Checking the Iq plateau in every log showed the pushes ended while the velocity integrator was still ramping, and a second 3 V voltage clamp inside the FOC class capped current near 0.9 A ($V \approx 0.23 + R I$ at stall). Longer pushes with both clamps raised gave clean points that fall on one line.
- **Runaway after a bad calibration.** If the rotor is bumped during the 1 s boot alignment, the electrical offset is wrong, torque flips sign and the motor runs away until the over-current trip. Two firmware guards now catch it: the boot offset must be within 0.5 rad of the known-good 3.49 rad (5 resets gave 3.44–3.54), and the driver turns off if the speed stays 10 rad/s over the target for 100 ms. I tested the second one by adding π to the offset on purpose, which reverses the torque.

---

## Limitations and next steps

The goal was to build an actuator end to end and learn every part of it (mechanical, PCB, firmware, controls, comms, test), not to build the strongest joint. Torque is limited by the gimbal motor.

- Higher-torque motor.
- Friction compensation is one fixed current, tuned for this gearbox at its current screw setting. Friction changes with angle, load and assembly, so a measured friction map would hold up better.
- Faster current loop (ωc ≈ 2π·1 kHz) after scoping the ADC trigger point.
- PCB rev 2 (debug header, fixes from bring-up).
- Second actuator → 2-DOF arm over CAN.

---

## Repo layout

```
firmware/board_fw/   STM32CubeIDE project for the custom board
firmware/actuator_fw/  early dev-rig firmware (WeAct G474 + SimpleFOC Mini)
hardware/            Altium project, fab files, board outline
mechanical/          SolidWorks parts and assembly, global variables
host/                Python CAN tools
sim/                 simulation notes
docs/                build log (log.md), raw test logs (data/), images (img/)
```

Raw test logs are in [`docs/data`](docs/data): the CAN heartbeat log of every run behind the numbers above.

## Running it

1. Build and flash `firmware/board_fw` with STM32CubeIDE over SWD.
2. Power the board from 12–15 V with the output free; it calibrates for ~1 s at boot. Don't touch the output during calibration.
3. Connect a slcan-compatible USB-CAN adapter, set `CHANNEL` in the host script, then run `py velocity_cmd.py`, `py position_cmd.py`, `py torque_cmd.py` or `py impedance_cmd.py` from `host/`.

## License

MIT, see [`LICENSE`](LICENSE).
