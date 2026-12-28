# Build Log

One entry per work session. Write what you did, what broke, and what you decided. This becomes the "what broke and how I fixed it" section of the README.

---

## 2026-10-17
- Created repository and folder structure.

## 2026-10-2 to 2026-11-01 Learn FOC
- How a BLDC motor works (3 phases, pole pairs, GM3506)
- Six-step drive vs. FOC
- Core FOC idea: field 90° ahead of the magnet, d–q frame
- Current mode vs. voltage mode (back-EMF, why voltage mode first)
- PI control and cascaded loops
- Clarke and Park transforms (and their inverses)
- Sine PWM vs. SVPWM (+15% voltage, the hexagon)
- Center-aligned PWM on TIM1


## 2026-10-29: CubeMX/CubeIDE setup
- CubeIDE 2.x + standalone CubeMX; G474 project, 8 MHz HSE → PLL → 170 MHz, SWD, HAL tick on TIM6 (FreeRTOS later)
- C++ entry point app_main() in app.cpp
- USB CDC logging (HSI48 + CRS) → COM10
- TIM1 center-aligned 3-ch PWM, ARR 4250 → 20 kHz, verified 25/50/75% in PulseView (Zadig/WinUSB needed for this USB logic analyzer)
- Decided: pin map (PA8/9/10 PWM, PB0 DRV_EN, PA11/12 USB, PA15/PB7 I2C1); avoid PB8 (BOOT0)

## 2026-10-31: MT6701 and I2C test
- My MT6701 breakout doesn’t expose the SSI pins, so I’m using I2C (~8 kHz reads) for now; SSI on the custom PCB.
- I2C1 at 400 kHz on PA15/PB7; bus scan found the MT6701 at 0x06

## 2026-11-01: Writing FOC firmware
- FocController::computeDuties: inverse Park → inverse Clarke → SVPWM (min–max injection) → duties; ±6 V software limit (below the 8.66 V SVPWM max on 15 V)
- MotorDriver: CCR writes, PWM start, enable pin. Kept separate from the math so FocController is testable without hardware
- Verified SVPWM saddle waveforms on Serial Plotter: 154–846 ‰ at vq = 6 V / 15 V bus, matching 0.5 ± (√3/2)·vq/vbus
- Broke: max/min selection used strict `>`, so a two-way tie picked the smallest value as the max. Fixed with `>=`
- Broke: sign error in inverse Park Vβ (would reverse rotation); caught by checking θe = 0
- Broke: local `vbus` shadowed the member; member-name typos (vLimit vs vLimit_)
- Broke: newlib-nano can't printf floats → printed value ×1000 as int (alternative: -u _printf_float)

## 2026-11-02 - 2026-11-03: MT6701 Encoder - Encoder class, multi-turn, velocity

### Raw I2C read
- Angle = 14 bits across two registers: 0x03 = bits 13..6, 0x04 = bits 5..0 (in its upper 6 bits; low 2 bits ignored).
  `count = (reg03 << 6) | (reg04 >> 2)` → 0..16383 per mechanical turn (~0.022°/count).
- One `HAL_I2C_Mem_Read` of 2 bytes from 0x03 (register auto-increments), so both bytes come from the same
  sample. Two separate reads could stitch old + new bytes (~64-count glitch → velocity spike).
- HAL wants the 8-bit address form: 0x06 << 1 = 0x0C (R/W bit goes in bit 0). Plain 0x06 → HAL_ERROR.
- Timeout 5 ms (not HAL_MAX_DELAY) so a stuck bus can't freeze the loop while PWM keeps running.

### Encoder bench results (magnet by hand / taped, motor unpowered)
- Magnet hand-held over chip side: ~50 counts jitter (~1.1° mech ≈ 12° electrical).
- Magnet on back of board (PCB as spacer) or stuck to a header pin: ±1 count = sensor noise floor.
  → Gap and centring matter a lot: design a fixed ~1–2 mm, centred magnet gap into the mount.
- No magnet: random values (±~80 counts) but every read still HAL_OK.
  → "Bus worked" ≠ "data valid". TODO: read MT6701 field-strength status later.
- Turning: sawtooth 0 → 16383, wraps to 0. Screenshot: docs/img/<sawtooth>.png

### Encoder class (firmware/actuator_fw/Core/{Inc,Src}/encoder.*)
- `Encoder(I2C_HandleTypeDef* hi2c, uint8_t addr)`: takes the datasheet 7-bit address, shifts once in the
  initializer list.
- `update()`: one I2C read per call; updates state only on HAL_OK (keeps last good value on failure);
  returns the HAL status. Getters are const and never touch the bus, so each loop reads once and every
  user sees the same sample.
- `getRawCount()`, `getAngle()` (rad, 0..2π), `getMultiTurnAngle()` (rad, unbounded),
  `getRawVelocity()`, `getVelocity()` (filtered, rad/s).

### Multi-turn (unwrap)
- diff = new − prev (as int32_t); if diff > 8192 → −16384; if diff < −8192 → +16384; else unchanged.
  Always assumes the shorter way round, so the shaft must move < half a turn between reads
  (10 ms loop → max 50 rev/s; faster loop raises the limit). Threshold must be exactly half a turn.
- totalCount_ (int32_t) accumulates corrected diffs. First good read seeds prev/total (no fake jump).
- Verified: multi-turn angle climbs/falls smoothly across wraps, goes negative past start.

### Timing: DWT cycle counter
- Enabled once in app_main: `CoreDebug->DEMCR |= TRCENA`, `DWT->CTRL |= CYCCNTENA`.
  Read `DWT->CYCCNT` (170 MHz, ~6 ns resolution, wraps every ~25 s; unsigned subtraction handles the wrap).
- Measured loop period: ~1,870,000 cycles = 11.0 ms, not 10 ms (HAL_Delay adds a tick).
  Assuming 10 ms would have made velocity ~10% wrong → always measure Δt.

### Velocity
- velocity = (unwrapped diff → rad) / Δt, Δt = Δcycles / SystemCoreClock (float). Guard Δcycles > 0
  (avoids NaN, e.g. if the counter was never enabled).
- Still test: raw velocity is exactly 0 / ±34 mrad/s = ±1 count per 11 ms ((2π/16384)/0.011 ≈ 34.9).
  Matches prediction → angle conversion and Δt are correct.
- No-magnet test: ±4000 mrad/s (≈ ±115 counts per sample) → velocity amplifies angle noise.
  Faster loops make this worse (1 count at 1 kHz ≈ 380 mrad/s).

### Velocity low-pass filter (EMA)
- filt += α·(raw − filt), with α = Δt / (τ + Δt), τ = 20 ms. α recomputed each update from the measured Δt,
  so the reaction time stays ~τ regardless of loop rate or missed reads.
- At 11 ms: α ≈ 0.355. Still-test noise ±34 → ~±15 mrad/s; first step = 0.355 × 34 ≈ 12 and
  decay ×0.645 per step, both match the plot.
- Hand-spin test: filt is smoother, lags raw by ~1–2 samples (~20 ms), and shaves peaks
  (4200 → 3800, −6900 → −5800). Trade-off: bigger τ = smoother but laggier.
  Screenshot: docs/img/<raw_vs_filt>.png

## 2026-11-03 - 2026-11-04: First spin, calibration, closed-loop code

### Electrical angle (FocController)
- Added pole pairs, offset and direction to FocController (Encoder stays a pure sensor).
  `electricalAngle(mech) = fmodf(mech·11·dir − offset, 2π)`, +2π if negative.
- Verified by hand: elec = 11 × mech (mod 2π) at 5 positions.

### Dev rig + first open-loop spin (WARG bay bench supply)
- Keysight EDU36311A CH2: 12 V, 0.5 A limit → SimpleFOC Mini +/− screw terminal.
  Signals: PA8/PA9/PA10 → IN1/IN2/IN3, PB0 → EN, common GND. nRT/nSP/nFT/3.3V unconnected.
- Power-up with driver disabled: 11 mA.
- Open loop (vd 0, vq 1.5 V, θe +0.07 rad/loop): smooth spin, ~0.10 A. Reverse works.
- Stutters below vq ≈ 0.3–0.4 V (friction/cogging).
- Habit: supply output OFF before every flash.

### Encoder on the motor
- First try: flat encoder reading → magnet was on a part that doesn't rotate.
  Magnet must spin with the rotor, centred on the axis; chip fixed, facing it.
- Open-loop ramp vs encoder: same slope and direction → direction +1, 11 pole pairs.

### Calibration
- Hold vd at θe = 0 for 1 s, read encoder → offset; setCalibration(offset, +1).
- Mistake 1: calibrated with motor power off (firmware runs right after flashing) → wrong offset.
  Fix: output ON, then press NRST.
- Mistake 2: vd = 1.5 V too weak → friction/cogging left the rotor ~0.9 rad (electrical) off.
  Fix: calibrate at vd = 2.5 V.
- Verified: holding θe at 0 / π/2 / π / 3π/2 → encoder read 0 / 1570 / 3141 / 4712 mrad
  (within ~1 mrad). Offset ≈ 1.1 rad.

### Closed-loop voltage-mode FOC (written, compiles, not yet tested)
- Calibrate at boot (fail → driver off, print "cal failed"), then loop with no delay:
  encoder → θe → computeDuties(vd 0, vq 1 V, θe) → setDuty.
- 20 consecutive failed encoder reads → driver off (latched until reset).

### Encoder magnet choice
- Noise test (spread = max − min over 50 still reads):
  - off-centre, next to a steel header pin: big magnet 20–30, small 60–80
  - centred on the back of the board (~1.6 mm gap): big 0, small 2
- → Using the bigger magnet.
- Mount plan: magnet flush in the shaft end (printed centring)
  MT6701 centred under it at ~1.5–2 mm. Quick bracket/tape rig for now;
  final encoder placement comes with the custom PCB.

### PIController
- `PIController(kp, ki, outLimit)`, `update(error, dt)`, `reset()`.
  Caller computes the error, so it works for the velocity and position loops.
- update(): if dt > 0 → integral += Ki·e·dt, clamped to ±outLimit;
  output = Kp·e + integral, clamped to ±outLimit.
- Anti-windup: clamp the integral itself, not just the output.
  Otherwise a stuck rotor winds it up far past the limit and the motor stays at full vq after release.
- if dt ≤ 0 → skip integration only. reset() → integral = 0 (call after calibration / any disable).

## 2026-11-04 - 2026-11-05: Velocity loop, closed-loop FOC on hardware, tuning

### Velocity loop code
- Velocity PI runs every ~1 ms; FOC runs every pass with the latest vq.
  Timing: lap timer on DWT->CYCCNT (elapsed = now − last, uint32 handles the ~25 s wrap);
  dt = elapsed / 170e6 (measured, not assumed).
- error = target − getVelocity(); vq = PI.update(error, dt). vq and target declared
  before the loop so they persist between passes.
- Step command: target 0 until STEP_DELAY_MS after loop start (HAL_GetTick), then 10 rad/s.
- USE_VELOCITY_LOOP switch: false = constant VQ (FOC test), true = PI sets vq.

### Encoder placement test
- Test app.cpp: per 50 reads prints count, spread (still noise), max jump, direction flips, I2C errors.
- Still: spread 0. Full turn: smooth count, no jump spikes, err 0.
- Flips only when nudging by hand (cogging snap-back); continuous spin → 0 flips. Passes.

### Closed-loop voltage-mode FOC (first hardware test)
- VQ = +1 V: spins by itself at ~17.6 rad/s. VQ = −1 V: ~−17.9 rad/s. Symmetric.
- Slow ±1 rad/s ripple, ~once per revolution (mechanical/placement, not firmware).
- Mistake: vLimit 2 V clipped calibration's vd 2.5 V (computeDuties clamps vd too).
  Fix: FocController vLimit 3 V, PI limit 2 V as the safety cap.
- "cal failed" after an NRST: MT6701 I2C bus stuck (encoder stays powered through NRST).
  Fix: full power cycle (unplug motor power + STM32 USB).

### Velocity loop tuning (step 0 → 10 rad/s)
| Kp  | Ki | Peak | Settles     | Notes                                    |
|-----|----|------|-------------|------------------------------------------|
| 0.1 | 0  | 6.7  | 5.7         | vq 0.42 V = Kp·e (P-only balance point)  |
| 0.2 | 0  | 9.4  | 7.5         | vq hits 2 V limit at the step            |
| 0.4 | 0  | 11.8 | 8.6         | rings, vq goes negative (braking)        |
| 0.3 | 3  | 11.6 | 10.0 ± 0.35 | chosen: ~16% overshoot, on target ~0.2 s |
- P-only overshoot comes from lag (EMA τ 20 ms vs ~25 ms rise) → limits Kp.
- Integral learns the steady push: vq ~0.6–0.7 V at 10 rad/s, P ≈ 0.
- Pinch test: speed dips, recovers to 10 while still pinched.

## 2026-11-04 - 2026-11-06: PCB prep — DRV8316 datasheet, requirements, parts, pin plan

### DRV8316 datasheet
- Went through pins + typical application, PWM modes, current sensing, variants, thermal pad.
- Learned along the way: FETs and half-bridges, why the high side needs a charge pump,
  decoupling vs bulk caps, buck vs LDO, pull-ups, open-drain, floating inputs, zener clamps.

### Key decisions
- 3.3 V from the DRV8316's buck at its default 3.3 V, straight to the STM32 (47 µH inductor, ~72 mA budget).
- nSLEEP woken from VM (10 kΩ + 3.3 V zener), not connected to the STM32 → firmware can't cut its own power.
- 3x PWM mode: TIM1 CH1–3 → INHx (same as dev rig), all INLx on one enable GPIO.
- DRV8316CR (newer "C", better current-sense amps) + STM32G431CBT6 (LQFP-48, hand-reworkable).
- MT6701 goes on the main board, centred over the magnet; board screws to the motor's 4 stationary back-face holes.
- JLCPCB assembles the SMD parts (thermal pad can't be done with an iron); quote PCBWay too (student 50%).

### Mistakes caught (datasheet re-check)
- nSLEEP pull-up to AVDD wouldn't work: AVDD is off while the chip sleeps → chicken-and-egg. Fix: from VM + zener.
- nFAULT pull-up to the buck rail: chip can enter test mode if the pull-up supply is < 2.2 V at power-up. Fix: to AVDD.
- VREF from the buck rail: VREF must not exceed AVDD. Fix: VREF → AVDD.
- Current-sense gain: lowest gain (0.15 V/A) is too coarse for ~1 A → firmware setting, likely 0.6 V/A.
- Bulk cap: small electrolytics can't take the PWM ripple current → added 2× 10 µF ceramics.

### Parts + pin plan
- All parts picked with LCSC numbers (chips, power, input protection, crystal, connectors); passives as Basic parts at BOM time.
- CubeMX pin plan (`hardware/pinplan/pinplan.ioc`): CAN on PB8/PB9 + USB on PA11/PA12 both fit.
  BOOT0 clash on PB8 solved with option bytes (nSWBOOT0 = 0, nBOOT0 = 1), same as ST's B-G431B-ESC1.
- Clocks same as dev rig (8 MHz HSE → 170 MHz), USB from HSI48 + CRS, FDCAN from PCLK1.

## 2026-11-06 - 2026-11-07: Motor measurements, board outline, Altium project

### Motor back-face measurements (calipers)
- Back face Ø40 mm. 4 stationary mounting holes, **M2.5**, on a **24.0 × 24.0 mm square**
  (34.0 mm diagonal; centre-to-centre = average of near-edge and far-edge readings). ~6.3 mm usable thread.
- Magnet 0.1 mm sticking out. Everything else flush, except the motor wires leaving the recessed pad pocket
  (pocket sits midway between two holes).

### Mounting decision: low mount, MT6701 on top
- Board sits 1 mm above the motor face on nylon M2.5 washers (no standoffs), M2.5 × 8 mm stainless/nylon screws.
- MT6701 on the top side, centred over the magnet. Magnet → die ≈ 1 + 1.6 − 0.1 + ~0.75 ≈ 3.25 mm.
  The passing 2.8 mm paper test had the die at ~3.55 mm (chip faced the magnet), so the board is closer.
- Why a gap at all: the magnet sleeve spins, through-hole legs poke out the bottom, and the motor face is metal.
- Rules: no through-hole legs inside the Ø40 motor circle; motor wires go up through a window in the board
  (shortened), never out over the rim under the board.
- Board Ø50 mm: Ø40 is too tight for single-sided parts + routing, and the overhang ring holds the
  through-hole connectors. 50 mm = largest round board inside the planned ~60 mm housing → re-check after the cycloid CAD.

### Board outline (Onshape)
- Built on a downloaded GM3506 model, checked against the caliper numbers.
- Ø50 board, 4 holes on the 24 × 24 mm square, ~8 × 13 mm window over the motor pads, MT6701 box at the centre.
- Exported `hardware/outline/board-outline.dxf` (outline + holes + window) and `board-on-motor.step` (fit check later).

### Altium project
- `hardware/altium/actuator-driver/` (local project): PrjPcb + SchDoc + PcbDoc.
- Imported the DXF, set the origin at the board centre (outline arc reads centre 0,0, radius 25 mm),
  defined the board shape from the circle and the window as a board cutout.
- Mounting holes: 4 unplated drilled pads MH1–MH4, 2.7 mm, at (±12.021, ±12.021) mm.
- Mistakes: origin was ~0.4 mm off the centre after import → fixed with arc-centre snapping and checked by number.
  First made the 4 holes as routed cutouts → redone as drilled holes (standard, more accurate).

## 2026-11-07 - 2026-11-08: Part libraries

### Setup
- Project libraries `actuator-driver.SchLib` + `.PcbLib`. Downloaded parts (Ultra Librarian, Altium Manufacturer
  Part Search, EasyEDA export) go in a downloads folder, get checked, then copied in.
- Every footprint checked against the maker's land pattern. Solder mask expansion 0.05 mm on every pad.

### Chips
- DRV8316C: Ultra Librarian footprint was wrong (pads too long, thermal pad too big, 0.14 mm gap to signal pads).
  Fixed to TI's pattern: 0.25 × 0.6 mm pads, 3.7 × 5.7 mm thermal pad, 0.25 mm gap, TI's 12 paste windows (69%).
- STM32G431 (ST's recommended LQFP-48), SN65HVD230 (TI D0008A), MT6701 (same SOIC-8 footprint as the SN65).

### Discretes and connectors
- AO3401A (gate limit ±12 V, so the 10 V zener clamp is fine), SMBJ18A (pin 1 = cathode = band).
- Drew by hand from datasheets: BZT52 zeners (SOD-123; Altium only had SOD-323), PTC 1812, 8 MHz crystal (2-pad),
  47 µH inductor, SWD header, test pad, solder jumper, motor pads (2.0 × 3.0 mm, 3 mm pitch).
- EasyEDA exports (checked): 47 µF cap (pad 1 = +), JST GH CAN connector.
- Generic RES/CAP/FB parts (Comment = value): 0603 R/C share one footprint, plus CAP_0805 and CAP_1206. LED_0603 (pad 1 = cathode).
- Swapped the XT30 for a 2-pin 3.5 mm screw terminal. Power comes from the PD trigger (15 V) through an 18 AWG lead with the 2 A fuse.

### Other
- Accidentally cut a motor wire; 10+ cm left, so re-strip and reconnect.
- Set up the Salitronic EDA agent: Claude can read/check Altium directly. Both libraries pass Altium's rule checks
  (only duplicate outline lines on the DRV8316's Mechanical 13 layer, harmless).
- Before layout: board rule Mask → Solder Mask Expansion = 0.05 mm (the AO3401A uses the rule).
- Next: schematic.

## 2026-11-08 - 2026-11-09: Datasheet check + schematic

### Datasheet check (before drawing)
- Re-checked every part and circuit choice against the maker's datasheet; page numbers are in `hardware/requirements.md`.
  The STM32 (48 pins) and DRV8316 (41 pins) symbols match the datasheets.
- Fixes:
  - nFAULT moved PB2 → PB11. PB2 only tolerates 3.6 V, but nFAULT is pulled up to AVDD, which can sit above the 3.3 V rail.
    PB11 is 5 V-tolerant. Updated `pinplan.ioc` (EXTI11, falling edge) and checked it in CubeMX.
  - VBAT → 3.3 V (it was left unconnected; the datasheet says it must be connected).
  - Crystal caps 30 → 20 pF (worked out from the crystal's load capacitance).
  - Current-sense filter cap 2.2 nF → 220 pF; with the 330 Ω this is fast enough for 20 kHz PWM.
  - AVDD cap rated ≥ 16 V, because a ceramic cap loses capacitance under voltage.
- Corrections to my notes: the 47 µH inductor must handle more than the 900 mA buck current limit (it's rated 1.1 A, OK);
  the MT6701 needs 32 ms after power-up before it reads correctly; the DRV8316 SDO pin is push-pull after reset.
- Library cleanup: removed junk parameters, set maker + LCSC numbers on the zeners and the TVS, named the 47 µF cap pins +/-.

### Schematic (6 sheets, global net names)
1. Power input: screw terminal → PTC → P-FET reverse protection → TVS → bulk caps → VM; VM sense divider ÷11.
2. DRV8316: buck to 3.3 V, charge pump caps, nSLEEP from VM (10k + 3.3 V zener), nFAULT 5.1k to AVDD,
   VREF to AVDD, PGND and GND joined by a 0 Ω net-tie (R4).
3. STM32: decoupling caps per the datasheet, ferrite bead to VDDA, 8 MHz crystal, 330 Ω + 220 pF filter on each current-sense
   signal (SOx → SOx_ADC), status LED (PB10), power LED.
4. Encoder: MT6701 over SSI (SPI2, receive only).
5. CAN: SN65HVD230, 120 Ω terminator behind a solder jumper (open by default).
6. Connectors: 2× JST GH CAN, SWD header, motor pads, test pads.
- Mistakes caught while drawing (worth remembering): reversed diode, PGND/GND mixed up, caps accidentally in series,
  power ports used for signals (use net labels), a power port left a cap pin floating, a shorted crystal, a filter that was
  bypassed by a net name, SOA/SOC swapped.
- Claude checked the full netlist (241 pin connections) against the requirements, and it matches.
- Compile is clean. No ERC on: USB_DM/DP (USB-C not decided yet), CAN_RX/DRV_FAULT/DRV_MISO (Altium flags IO vs Output,
  which is fine here), and nSLEEP (it's driven by a resistor, not a chip pin).

## 2026-11-09 - 2026-11-10: Placement + placement review

### Getting the parts onto the board
- Design → Update PCB Document. First try did nothing: Validate only checks the changes, Execute is what adds them.
- Rooms off. Parts pulled in one sheet at a time with Cross Select Mode + Tools → Component Placement → Arrange Within Rectangle.

### Placement
- All 69 parts on the top side; board origin = centre, motor-wire window at 12 o'clock.
- U3 (MT6701) at the exact centre over the magnet; U1 (DRV8316) to its right with the OUT pins facing the motor pads
  (J5 pads in the same OUTC/OUTB/OUTA order as U1, no crossings), U2 (STM32) to its left, CAN at the bottom,
  power input lower right (J1 → F1 → Q1 → TVS → 47 µF → 10 µF next to the VM caps).
- Rules used: through-hole pins ≥ 21 mm from centre (motor face is Ø40, legs clipped flush), copper ≥ 0.3 mm from the edge,
  nothing near the mounting holes.
- JST GH side-entry: the small signal pads are at the back and the opening is on the big-tab side (JST datasheet).
  J2/J3 were facing inward at first → rotated 180°.

### Placement review (Claude).
- Mounting-hole keepouts were drawn inside the holes (r 1.2 < hole r 1.35), so they protected nothing. Measured the screw
  heads (Ø4.7) → keepouts now r 2.8. Moved Q1 (its VM pad was under the screw head), TP1 and J3 off the holes.
- DRV8316 pins 5–8 (SW, CPL, CPH, CP) couldn't all be routed on top: C13 sat right in front of SW. Changed C13 to 0402
  (new CAP_0402 footprint + symbol, LCSC C307339), lined it up with pin 7, moved C11 onto pin 8's line and shifted the
  VM caps and R4 up. SW now has a straight path to the inductor.
- AVDD cap C12 was 6 mm from its pin (sitting next to the VREF cap instead) → moved next to pins 25/26.
- R5/R7 were in the path of the three motor-phase traces → moved next to the DRV8316 pins they connect to.
- Rotated U3 180° so its SPI pins face the STM32 (no crossing). Only changes the zero offset, which calibration measures.
- Crystal rotated 90° so OSC_IN/OSC_OUT don't cross; R9 in line with pin 6.
- J1 pulled 0.65 mm in (overhang 1.6 → ~1 mm), small VDDA caps swapped to be nearest the pins.
- Left as is: C17 (no room between the hole and the STM32), current-sense resistors (routable as is).
- Re-check of the whole board is clean (pad gaps, outlines, holes, edge).

### Other
- Altium caches libraries: the new footprint showed "Footprint Not Found" until I reopened the project.
- From the PCB, schematic changes come in with Design → Import Changes From <project>, NOT "Update Schematics".
- The ECO also listed 4 "Unavailable footprint" lines (Q1, U2, U3/U4, D2): same footprints, accepted, nothing moved.
- Housing notes: J1/J2/J3 need slots in the wall; rear cover needs ≥ 9 mm clear above the board
  (J1 8.8 mm, SWD header 8.5 mm, 47 µF 7.7 mm).

## 2026-11-10 - 2026-11-11: Stackup, rules, pours + routing (sections 1–5)

### Stackup, rules, ground pours
- 4 layers, JLC04161H-3313 (1.6 mm): Top / L2 GND / L3 signals + power / Bottom. Thin 0.1 mm prepreg so Top sits close to the L2 ground.
- Net classes: PWR_RAIL (VM, PGND, VIN), MOTOR_OUT (OUTA–C), SW, LOGIC_PWR (3V3, AVDD, VDDA). Clearance 0.15 general,
  0.2 for power nets and vias, 0.35 around the hand-soldered J1/J4. Vias tented on both sides (the bottom faces the motor).
- GND pours on L2 + Bottom with a PGND island under the power section (input, VM caps, motor-phase corridor),
  joined to GND only at the R4 net-tie. Remove Dead Copper is off on the PGND pours until the PGND vias exist.
- Mounting-hole keepouts on every copper layer; pin-1 dot added on U1.

### Routing
- DRV8316 corner: charge-pump caps and SW on Top with no vias (C13 is 0402 so CPL can pass under it and CP over it).
  The buck feedback (FB) moved to the right side to free the space under the current-sense pins.
- VM: a fill joins VM pins 9–11 to the first cap. The two cap columns are separated by a PGND column, so VM crosses
  between them on L3 through VM vias. 15 thermal vias in the DRV8316 pad.
- Motor phases: 0.5 mm, not the planned 0.8 (0.8 didn't fit between the pin pairs, the PGND vias, the screw-head ring
  and the PGND island edge). 0.5 mm carries ~2 A for ~10 °C rise; the motor needs ~1 A. The top bend of OUTA has to
  stay ≥ 3.25 mm from MH1's centre (keepout ring + power clearance); the first version failed DRC by 0.05 mm.
- Power input routed at 1.0 mm with PGND vias. Crystal on Top only, no vias, nothing else nearby.
- Current sense: SOA/SOB/SOC on L3 to the 330 Ω resistors at the left edge. The filtered nodes (R → 220 pF → ADC)
  run on Top through the 0.57 mm gaps between the resistor/cap rows (a via never fits in a gap, a 0.15 mm trace does).
  The cap grounds had to become vias in the middle of the pads (via-in-pad); decide at ordering whether to pay for
  plugged vias.
- Last DRC: 0 clearance/short errors; 90 nets left to route; silkscreen items unchanged.

### Lessons
- Repour after adding vias: old pours run straight through new vias and DRC reports them as shorts.
- A via that only touches a pad edge isn't connected — draw a trace.
- Keepout rings are checked with the normal clearance rules, so power traces need keepout + 0.2 mm.
- Check where the neighbouring vias are before picking a via spot (one suggested spot landed on another via).
- Running a thick trace straight through the middle of an inner layer walls it off for every signal that has to cross.

## 2026-11-11 - 2026-11-13: Routing finished (sections 6–8), fab outputs, review, JLC order placed

### Routing
- DRV SPI, INH/PHASE_EN/DRV_OFF/nFAULT and encoder SPI routed, mostly on L3 with short Top fan-outs.
- CANH/CANL routed as a 0.2 mm pair. Impedance control isn't needed on ~1 cm of trace.
- SWD runs ~10 cm around the board on L3. (Later check: it crosses the PGND islands, see "GND / PGND split check".)
- LEDs and UART routed. Every STM32 GND pin gets its own short via to the ground plane.
- 3V3 had a ratsnest line between two islands. There's only one 3V3 source (the DRV8316 buck, L1 → C15),
  so the two islands had to be joined.
- 7 GND vias were shorting L3 traces (INHB, 3V3, SOA, VM, UART_TX), because vias go through every layer.
  Moved them next to C12/C19/C14/C30/C31/D3/U4 pin 2.
- SO vias at x −22.25 needed Top stubs to the resistor inputs. They aren't dead ends.

### Pours, stitching, Remove Dead Copper
- GND stitching vias added around the board, none under the crystal.
- Remove Dead Copper stays OFF on the PGND pours. The island is made of 9 overlapping rectangles, each
  rectangle is judged on its own, and turning it on deleted the whole island. The merged copper is one
  piece with plenty of PGND vias, so nothing is actually floating.

### DRC and board sweep (EDA tool, beyond DRC)
- 0 unrouted, 0 shorts, 0 clearance/width/via errors. Schematic vs PCB matches (69/69). ERC 0.
- Accepted leftovers (30 after the OUTB fill): silk-to-mask (footprint outlines on pads), 1 silk-to-silk,
  board-outline, net antennae (thermal-pad GND vias).
- Silkscreen 1 mm height / 0.15 mm stroke; small passives' designators hidden where they sat on pads.
  J1 overhangs the board edge by ~0.96 mm on purpose (connector lip).
- Netlist: no floating pins; the 18 single-pin nets are all intentional (NC pins, spare GPIO, MT6701 OUT/PUSH,
  SN65 Vref, USB not fitted, J2/J3 pin 1). Every pour is one piece per layer.
- Component Clearance rule wasn't in the DRC → enabled: 0. The placement-audit overlaps (R3/J4, F1/J1,
  U4/J3) were bounding-box false alarms; 3D view agrees.
- Real short found: a UART_TX via sat inside the GND pours on L2/Bottom (pours not redone after the via was
  added). Repour All fixed it. The first Gerbers would have shipped with UART_TX shorted to GND.

### Fab outputs (hardware/fab/)
- Gerbers in mm 4:4, 11 layers, board centre = (0,0) in every file, drill files line up. NC drill mm 4:4,
  plated / non-plated separate. Re-exported after every save.
- actuator-driver_gerbers.zip (Gerbers + drill), actuator-driver_BOM_JLC.csv (LCSC numbers),
  actuator-driver_CPL_JLC.csv (Altium pick-and-place, mm from board centre), actuator-driver_BOM_PCBWay.csv.
- Small-part picks: all 100 nF = 50 V (C14663, the VM caps need it), 1 µF = C15849 (50 V X5R), 220 pF filter
  = C1603 (X7R, not C0G — free Basic part, fine at 2 MHz cutoff), 20 pF C0G = C1648, ferrite GZ1608D601TF
  (C1002, 200 mA), resistors UNI-ROYAL 0603.
- Stock: LED C72043 out of stock → final pick KT-0603YG (C2289). J2/J3 short by one → J3 not assembled
  (J2/J3 are in parallel; hand-solder J3 later for daisy-chaining). Assemble 2 boards, not 5.

### Pre-order review (fresh eyes)
- Checked against datasheets: power path, polarity of every diode/LED/electrolytic, pin 1 of every IC, U1 footprint
  vs TI's land pattern, MT6701 / SN65HVD230 / STM32 pinouts.
- Scanned the actual Gerbers for every one of the 249 pads: copper, mask opening, paste, gaps, slivers, annular ring.
- Similar projects (MicroSpora DRV8316 + STM32G431 thread and other open-source FOC boards): every hardware problem
  they hit is already handled here — DRVOFF pull-up, buck feeds 3.3 V direct (no diode/LDO), BOOT0/PB8 via option
  bytes, crystal series resistor, separate SPI buses, SWD header, nSLEEP wake, thermal vias.

### Fixes before ordering
- Q1 (AO3401A) and C13 had NO solder-mask openings: their pads were on mask "from rule", which covered them.
  Set to manual 0.05 mm expansion. Found from JLC's preview showing no Q1 pads; the first scans only checked
  copper and drill, which is why it was missed.
- Closed a 0.04 mm copper sliver at U1 pin 16 with a small Top fill (OUTB).
- PCBWay's audit found a 0.05 mm gap between two 1 mm PGND traces on L3 (left of C1). Same net, so DRC ignored
  it, but a fab can't etch it. Deleted the redundant short trace (its vias stay connected through the PGND
  island on L2/Bottom), repoured.
- Final vias: 81 small vias at 0.3 mm hole / 0.45 mm pad (ring 0.075). Avoids JLC's small-via + 4-wire Kelvin
  test fees (~$33.5). Annular ring rule set to 0.07 (exactly-at-limit values were flagged by rounding).

### Second opinion (another AI, given the Gerbers/BOM/CPL)
- Its own pad-by-pad Gerber check agreed: every pad has copper, mask and paste.
- Its two "critical" findings were wrong: MT6701 MODE high = I2C/SSI (the dev-rig breakout has MODE at VDD and runs
  I2C), and the SMBJ18A complaint came from the handoff saying 12–24 V. The design is 12–15 V.
- Everything else was already known or harmless (BOOT0 via option bytes, J3 not assembled on purpose, L2 and
  Bottom both GND pours, 0.075 mm via ring OK with epoxy-filled vias).

### GND / PGND split check
- Checked every L3 and Top signal trace against the 9 PGND islands. Only SWDIO and SWCLK cross the split.
  All motor-control signals (DRV SPI, INHx, PHASE_EN, SOx, encoder SPI, CAN, UART) are over solid GND.
- Accepted for rev 1: if SWD is flaky, lower the ST-Link clock (≤ 1 MHz); worst case, solder wires straight to
  the PA13/PA14 legs.

### Quotes and fab choice
- PCBWay (4 layers, S1000H TG150, 5/5 mil, 0.3 mm min hole, HASL lead-free): its human audit caught the L3 gap.
  Student program = 50% of board + assembly labour only (not parts, shipping, duties) and needs "PCBWay" on the
  silkscreen → not used. Chose JLC (only a bit more expensive, faster).
- JLC: the 3313 stackup doesn't allow Economic assembly → default stackup is fine (no impedance-controlled traces).
  Customs description: DIY Hobby Circuit Board (HS 902300).
- Placement preview: all ICs (U1–U4) rotated 90° CW and Q1 180° by hand to match the pin-1 dots and pads.
  Diode polarity checked against pad nets: D1 cathode on VM pad (top), D2 cathode on VM pad (left),
  D3 cathode on nSLEEP pad (right), D4/D5 cathode on GND pad (left); Q1 pin 1 = gate.

### JLC order (W2026111309131766), paid Nov 13, In Production
- PCB: 5 pcs, 4-layer, 1.6 mm, ENIG, Epoxy Filled & Capped vias (13 small pads have via-in-pad, incl. the
  current-sense caps), flying probe, JLC mark removed. PCBA: Economic, top side, 2 assembled, nitrogen reflow,
  assembly remark for polarity.
- Review Before Payment; approved in ~3 h (PCBA review takes longer than PCB).
- Paid US$139.17 (boards $124.17 + DHL $15) after the shipping coupon and JLCONE discount; about C$185.
  Expect Canadian tax (~C$25–35) from DHL before delivery.
- Still to do: confirm the production-file and parts-placement previews when JLC sends them.

### Rev 2 list
- Route SWD over solid GND (avoid the PGND islands).
- Set the AO3401A and CAP_0402 library footprints to manual 0.05 mm mask so the Q1/C13 fault can't come back.
- Crystal load caps: 20 pF gives ~14 pF effective vs the crystal's 20 pF → 30 pF would be closer.
- Optional: silkscreen labels (+/− J1, A/B/C J5, CAN, SWD, name/version), VM stub to the via at 0.4 mm,
  C2/C3 PGND stubs at 0.5 mm or a second via.

### Before bring-up
- Buy: CP2102 or CH340 USB-serial adapter (3.3 V), JST GH 4-pin pre-crimped cables (check pin order vs the CANable).
- Board runs on 12–15 V only (TVS starts conducting ~20 V).
- First power-up: 12 V, 50 mA limit, no motor; check 3.3 V. Then set option bytes nSWBOOT0 = 0, nBOOT0 = 1.
- Firmware: BUCK_PS_DIS = 1 first; NEVER set the DRV8316 buck to 5 V (SimpleFOC examples do; it feeds the
  STM32 here); read back registers after writing (a constructor flag didn't set PWM mode in MicroSpora);
  ADC at the PWM centre, cap the duty.

### Lessons
- Check what's on L3 before placing a via. A GND via on an L3 trace is a short.
- A ratsnest line means two copper islands of the same net aren't joined. Join them anywhere.
- The tool's "unrouted" list can be stale; trust the DRC counts.
- Repour after any via change, and re-export after any save.
- DRC ignores pad-to-pad gaps inside a footprint and gaps between same-net copper; a fab's CAM check doesn't.
- Check mask and paste from the Gerbers too, not just copper: a pad on "mask from rule" can end up covered.
- Turn on the Component Clearance rule; it wasn't checked by default.
- Zeners/TVS face backwards on purpose: the cathode goes to the higher voltage. Orient diodes by the pad nets,
  not by "GND = −".
- Fab part models can be 90° off from the footprint: check every IC's pin 1 in the placement preview.
- A manufacturer's "approved" means they can build it, not that the circuit is right.

## Nov 13–15: board_fw builds, safety basics, first test program, start of Drv8316

### board_fw now builds
- Copied FocController, PIController, MotorDriver, Encoder and app from actuator_fw.
- MotorDriver on the board: enable = DRV_OFF low, disable = DRV_OFF high.
- encoder.cpp excluded from the build (still the I2C version; gets rewritten for SSI on SPI2).
- The old dev-rig loop is parked as `focVelocityTest()` (not called). It turns the driver on before any
  DRV8316 setup, so it must not run on the board until the boot order exists.
- Build: 0 errors; the only warnings are unused variables in the parked function.

### Safety basics
- `__HAL_DBGMCU_FREEZE_TIM1()` right after `HAL_Init()`: when the debugger halts the CPU, TIM1 stops and its
  outputs are switched off, so a breakpoint can't leave a fixed voltage on the motor.
- HardFault_Handler and Error_Handler first set DRV_OFF high (driver off) and PHASE_EN low (phases Hi-Z),
  with direct BSRR writes (one register write per pin, no function calls).
- Before GPIO init those writes do nothing, but the board is still safe: the 10 k pull-up holds DRV_OFF high
  and the DRV8316's pull-downs hold INLx low.
- Still to do: independent watchdog (IWDG).

### First bring-up program (ready to flash)
- `app_main()`: LED on PB10 toggles every second and prints "blink N" on USART1 (PB6, 115200).
  Never touches the motor driver. Proves power, SWD flashing, clock and code running.

### Drv8316 class (in progress)
- SPI frame: bit 15 R/W (1 = read), bits 14–9 register address, bit 8 even parity, bits 7–0 data.
- `buildFrame()` (private): puts each part in place with shifts, counts the 1s and sets the parity bit if the
  count is odd. Tested on PC: write reg 3 data 3 → 0 000011 0 00000011, read reg 0 → 1 000000 1 00000000,
  all 32,768 possible frames come out with even parity.
- `transfer()` (private): CS low → HAL_SPI_TransmitReceive (one 16-bit item, 5 ms timeout) → CS high →
  return the status. CS always goes back high, even if the transfer fails.
- `writeRegister(address, data)` (public): buildFrame → transfer.
- Next: `readRegister(address, data)`, then the setup sequence (unlock, BUCK_PS_DIS = 1 first, 3x PWM,
  current-sense gain, overcurrent settings) with a read-back of every register, then fault read/clear.

### Lessons
- CubeIDE builds the saved file on disk: an unsaved tab (`*`) means you're building the old version.
- Incremental builds only re-print warnings for files that changed; Clean → Build to see them all.
- C++ is case-sensitive: `DRV_OFF_Pin` and `DRV_OFF_PIN` are different names.
- Parity only detects a single flipped bit (two flips cancel out) and doesn't fix anything: the DRV8316
  ignores a bad frame. Reading every register back after writing it is what catches and fixes errors.
- `reinterpret_cast` relabels an address's type without changing anything in memory (for HAL's `uint8_t*`
  buffers); `static_cast` converts a value (float → int, 16-bit → 8-bit).
- Each setup step for the motor driver must happen before DRV_OFF goes low; the first test program should
  never enable the driver.

## Nov 15–16: Drv8316 setup code, cross-check, cycloid drive designed + first SolidWorks parts

### Firmware: cross-check before writing the setup code
- Compared the final Altium netlist, board_fw.ioc + generated init code, and the firmware against the
  DRV8316C (SLVSH07) and MT6701 (Rev 1.9) PDFs. Every STM32 pin agrees with the PCB.
- DRV8316C facts confirmed from the PDF: frame format matches buildFrame; SCLK falling-edge capture
  (= CPOL low, CPHA 2 edge); reply = 8 status + 8 data (on a write, the register's old value);
  SPI ready 1 ms after power-up; CS high ≥ 400 ns between frames.
- PWM_MODE must be 2 (3x). Mode 3 turns VREF into a current-limit input and disables SOA/SOB/SOC.
- BUCK_SEL stays 0 (3.3 V); BUCK_PS_DIS = 1 (power sequencing only works at 5.0/5.7 V).
- Found for later: SPI2 (MT6701) mode is wrong in CubeMX. It samples on the rising edge, but the
  MT6701 changes DO on the rising edge. Fix at the encoder step (likely CPOL high, CPHA 1 edge) and
  confirm with the logic analyzer.

### Firmware: Drv8316 class
- `readRegister(address, data&)`: read frame → if HAL_OK, data = bottom 8 bits of the reply.
- `writeVerified(address, data)`: write → read back → compare → retry up to 3 times, else HAL_ERROR.
- `modifyRegister(address, mask, newBits)`: read → `(value & ~mask) | (newBits & mask)` → writeVerified.
  Needed because most registers pack several settings, and some reserved bits reset to 1.
- `transfer()` now waits 80 CPU cycles (~470 ns) after CS goes high, timed with the DWT cycle counter.
  DWT is switched on at the top of `app_main()` (otherwise the wait would hang forever).
- `init()`: wait 1 ms → unlock (plain write) → BUCK_PS_DIS = 1 → PWM_MODE = 3x → CSA_GAIN = 0.6 V/A.
  Stops at the first failed step. Overvoltage (34 V) and overcurrent (latched) left at power-up values.
- Tested on PC against a fake DRV8316: every register ends at the expected value, other bits untouched,
  dropped writes get retried, and a dead SPI stops init() without changing anything.
- Next: `clearFaults()` (read CR2, set bit 0, plain write), then the boot order in app.cpp.

### Mechanical: cycloid drive (started Nov 13)
**Fit check against parts on hand**
- Bearings already bought both work: 6803 (17×26×5) as the cam bearing, 6806 (30×42×7) as the output bearing.
  One of each per disc/output; 5 of each on hand.
- Ring-pin circle moved from Ø50 → Ø54: at Ø50 the plastic between the disc's output holes and the bore is only
  1.5 mm; at Ø54 it's 2.5 mm. Housing grows to ~Ø64.
- Final geometry: 11 ring pins (3 mm dowels), 10-lobe discs → 10:1, eccentricity 1.5 mm (e·N/R = 0.61),
  6 output pins on r 18.5, disc output holes Ø6.2 (pin + 2e + 0.2 clearance). Tightest profile curve
  8.45 mm radius vs 1.5 mm pin radius → no undercut.
- Rotor bolt pattern measured: 4× M2.5 on a Ø20.0 circle (diagonals 18.0 inner / 22.0 outer), ~5.2 mm deep.

**Research (printed cycloidal drives)**
- Two discs 180° apart (vibration from one disc showed up in other small builds). Three discs rejected:
  needs longer dowels and a three-piece cam for a benefit too small at this size.
- Kept steel dowel pins, free to spin in greased slip-fit holes. Bearings on every pin = most efficient but needs
  ~22 tiny bearings and a bigger pin circle; printed lobes instead of pins = plastic on plastic, wears fast.
- Expected: 55–66% efficiency in hobby tests → ~0.5–0.65 N·m at the output from ~0.1 N·m motor torque.
  Play ~0.2–0.25° in a lab build. Printed discs need 4+ walls (one cracked at the bearing with fewer).
- With two discs the output pins need ~19 mm → the 20 mm dowels work everywhere, nothing to buy.

**Screws (all on hand, nothing to buy)**
- Cam → rotor: countersunk M2.5 × 10 (head Ø4.6). 0.6 mm × 45° chamfer on a Ø2.8 hole → head ~0.3 mm proud,
  ~4.4 mm of thread in the 5.2 mm rotor hole, head stays below the bearing.
- Housing → motor: socket-head M2.5 × 10 through the PCB + a 2.0 mm printed plate: 9.7 − 1.6 − 2.0 = 6.1 mm
  in the ~6.3 mm stator thread. If they bottom out: small washers on top of the PCB.
- Plate replaces the 1 mm nylon washers → magnet sleeve gets reprinted 1 mm taller.

**SolidWorks parts done**
- Global variables in a linked `mechanical/solidworks/vars.txt` (fits like `disc_clr`, `seat_6803`, `insert_hole`
  can be changed after the fit coupons without editing sketches).
- `disc.SLDPRT`: profile from the epitrochoid equations in an Equation Driven Curve; output holes at 9° from a
  lobe valley so disc B is the same part flipped over and turned 18°.
- `cam_1.SLDPRT`: flange + offset boss A; screw access pockets cut upward only (two notch the boss, unavoidable);
  key pegs Ø3.0 / Ø2.4 at ±5.8 (different sizes → cam 2 only fits one way); M3 insert hole 6.5 deep.
- `cam_plug.SLDPRT`: Ø8.4 × 6.3 centring pin for the motor's hollow shaft.
- `cam_2.SLDPRT`: lens-shaped 0.5 mm spacer (touches only the bearings' inner rings) + boss B offset the other way;
  M3 counterbore. Prints boss-down (spacer-down would leave a 1.9 mm overhang).
- Next: output carrier + plate, then housings, assembly, fit coupons, first print.

### Lessons
**Firmware**
- Switches vs buttons: most settings stay where you put them (verify them); CLR_FLT resets itself and
  REG_LOCK is a "password" write, so those two can't be verified and use a plain write.
- `|` can only turn bits on. To change a setting: clear its bits with `& ~mask`, then `|` the new value.
- mask = which bits (all 1s across the setting); newBits = the option number. Both are slid by the
  setting's lowest bit number: `0b11 << 1`, `0b10 << 1`.
- `&`, `|`, `~` and `<<` widen uint8_t to a 32-bit int first; static_cast<uint8_t> squeezes it back.
- A do-nothing loop gets deleted by the compiler unless the counter is `volatile`; the DWT counter is
  the exact way to wait a short time (cycles = time × 170 MHz).
- Check the real folder before assuming a file name: the files are Drv8316.h/.cpp (capital D).

**Mechanical**
- SolidWorks wouldn't take a 0 → 2π equation curve in one go: enter it as two halves (0 → π, π → 2π).
- `vars.txt` must end with a line break, and after editing it, re-link it (the "…" button) or SolidWorks keeps
  the old values. Save Notepad first.
- Rule I'm using: if a number depends on the printer, it gets a variable; if it follows from the design, type it.
- A cut sketched on a bottom face is seen from underneath, so left/right flips. Sketch on the Top plane instead.
- Symmetric key pegs let a part go on 180° wrong; making them different sizes makes it foolproof.
- Do the screw-length arithmetic before drawing: my first insert hole was 0.2 mm too shallow for the M3 × 8.
- Check overhangs per print orientation: cam 2 had to flip to print without sagging.

## Nov 16–17: Rest of the parts drawn, fit coupon results, first motion test ready to print

### SolidWorks parts done
- `output_carrier.SLDPRT` (15.3 tall, prints flange-down): Ø44 × 8 flange, Ø33 × 0.5 neck, hub_30 hub
  (7 − hub_short tall, sits in the 6806's bore), Ø12 bore. 6 output pin holes pin_press × 7 deep on r18.5 at
  9° + 60k (lined up with the disc holes). 4 M3 inserts on r10.5 at 0/90/180/270 for the output plate.
- `output_plate.SLDPRT`: Ø33 × 0.5 lip + Ø36 × 3 plate, Ø12 bore. Clamps the 6806 from the other side
  with 4 × M3 into the carrier's inserts (Ø3.4 on r10.5). 4 × M3 tap holes (Ø2.8) on r14 at 45° + 90k to
  bolt the next link/load onto the output. First drawn with 6 tap holes; fixed to 4.
- Housings changed to option B: plain Ø74 cylinder instead of Ø64 + lugs (the lugs needed supports).
  4 M3 screws on r32.5, halfway between ring pins: 16.36°, 114.55°, 180°, 278.18° (360·(k+0.5)/11, k = 0, 3, 5, 8).
- `housing_rear.SLDPRT` (25.05 tall, prints plate-down): 2.0 plate, Ø40.4 motor ring, Ø43 can bore, Ø28
  opening, wire window, 4 × Ø2.8 motor screw holes at ±12.021, 11 ring-pin holes pin_slip × 4.75 deep,
  4 M3 inserts. Window bottom moved Y 13 → 11 to remove two sharp horns. Ø41–52 × 1.0 relief ring under
  the plate so the PCB's THT solder joints (J1/J4) don't touch it.
- `housing_front.SLDPRT` (28.25 tall): Ø57.6 disc cavity, Ø45 shelf, 6806 seat, Ø39 lip, 11 ring-pin holes,
  4 × M3×16 through with Ø6.2 counterbores 16.25 deep (1 mm floor above the cavity).
- Test spacers: 4 × Ø5.5 rings, Ø2.8 hole, 1.6 thick. They stand in for the PCB between the motor and
  housing_rear until the board arrives.

### Fit coupon results → vars.txt
- Bearing seats: 6803 in Ø26.1 and 6806 in Ø42.1 both "very good" → seat_6803 26.1, seat_6806 42.1.
- Shaft stubs too loose (bearings fall off with a light push) → boss_17 17.15, hub_30 30.25 for now.
  Shaft coupon v2 (Ø17.10/17.20 stubs, Ø30.20/30.30 tubes) printed to confirm.
- Dowel holes: 3.3 = dowel spins freely (pin_slip), 3.2 = press fit (pin_press), 3.1 too tight.
- Heat inserts: 4.4 cleanest → insert_hole 4.4. Disc output hole clearance 0.2 → out_hole_clr 0.5 (Ø6.5).
- Motor shaft bore measured 8.5 → plug_d 8.6 (was 8.4); cam_1 plug pocket = plug_d + 0.1.
- Belt plate: holes line up, but the screws are too long to bite, so it wobbles (screw length, not the holes).
- Printer pattern: holes print ~0.2–0.3 small, outside diameters ~0.15–0.25 small.

### Test discs
- disc_clr in the equation curve didn't update the geometry, even with Ctrl+Q. Workaround: typed pin radius
  per disc (1.5 / 1.55 / 1.6) → three files at clearance 0.00 / 0.05 / 0.10 (valley at 24.00 / 23.95 / 23.90).
- Over-defined sketch on the 0.05 disc: both curve halves have to be changed, not just one.
- Disc orientation dot still not cut (needed before the final disc pair).

### Export + print setup
- STL: binary, mm, custom deviation 0.02 mm (type 0.0008: the box works in inches), angle 5°.
- Checked housing_rear and two discs from the STL files: every dimension matches the design.
- Bambu plate: housing_rear, 3 discs, plug, 4 spacers, shaft coupon v2. Discs per-object 0.16 mm,
  5 walls, 40% gyroid. Brim only on spacers + plug. ~2 h 9 min, 55 g. cam_1 waits for the shaft coupon.

### Lessons
- Leave room for what sticks out of the PCB: THT solder joints needed a 1 mm relief under the housing.
- When a rectangle cut ends inside a circle's edge, it leaves thin horns. Start it inside the hole instead.
- A global variable inside an equation-driven curve doesn't reliably rebuild the curve. Type the number, or
  offset a fixed curve.
- Bambu Studio: per-object settings only apply to the objects with the orange icon; check every one.
- SolidWorks STLs come in Y-up: use Lay on Face (F) in Bambu Studio.

## Nov 18–19: First motion test, fits corrected, front housing + test disc batch; Drv8316 fault functions

### Shaft coupon v2 → vars.txt
- Stubs printed 0.3 small (17.20 → 16.9, 17.10 → 16.8); tubes the same (30.20 → 29.8, 30.30 → 30.0).
- 16.9 stub = firm push on the 6803 → boss_17 17.20. 29.8 tube held the 6806, 29.9 would be perfect →
  hub_30 stays 30.25.
- Printed cam_1, cam_2, output carrier, output plate (~1 h 6 min). Linked sketch dimensions DO follow
  vars.txt (Σ next to the value); only the disc's equation curve didn't.

### First motion test (rear half only)
- Assembly order: plug → cam_1 + 4 countersunk M2.5 → 6803 pressed on (it covers the cam screws, so the cam
  must be screwed down first) → motor into housing_rear, socket-head M2.5 through spacer + plate into the
  stator → 11 greased ring pins → disc.
- cam_1 heat insert: centre hole on the boss/peg side, pressed flush (M3×8 from cam_2 reaches ~5.7 mm).
- Both bearings needed plastic scraped off before they'd go on: 6803 on the 17.20 boss, 6806 on the carrier
  hub. Real parts print fatter than the thin coupons.
- Some ring-pin holes dragged on the dowels. Plug was loose in the motor shaft (8.6 prints ~8.4 in an 8.5 bore).
- All three test discs turned, with some resistance spots. Hard to judge: the ring pins are only held 4.75 mm
  deep at the bottom and lean.
- Forgot to label the discs. Measured tip to tip: 53.5 / 53.4 / 53.3 = 0.00 / 0.05 / 0.10 (design 54.00 /
  53.90 / 53.80). Discs print ~0.5 small across the tips → real clearance ≈ 0.25 / 0.30 / 0.35.
- Two discs + output carrier: the gearing works (carrier dowels pass through both discs and get driven
  round). The whole carrier tilts and the top disc climbs, because nothing holds the 6806 or the pin tops
  yet. That's the front housing's job; the dowels themselves were solid in the carrier.

### Changes
- vars.txt: boss_17 17.20 → 17.13, hub_30 30.25 → 30.18, pin_slip 3.30 → 3.35, new plug_shaft_d 8.8.
- Stepped cam plug: Ø8.8 × 3.8 (motor shaft, chamfered) + Ø8.6 × 2.5 (cam_1 pocket). Kept separate so
  cam_1's pocket doesn't change.
- New test discs with negative clearance (pin radius 1.45 / 1.40 / 1.35 → valley 24.05 / 24.10 / 24.15),
  1 / 2 / 3 dots to tell them apart. Printed in pairs, plus a second 0.00 and 0.05 to make pairs.
- New cams exported. STL check: bosses came out 17.13, not 17.10 (vars value to double-check).
- `output_arm.SLDPRT`: Ø36 hub + 12 × 5 bar to 80 mm, chamfered tip, 4 × Ø3.4 on r14 at 45° + 90k (output
  plate tap holes, M3×8), Ø12 centre. For turning the output by hand and measuring backlash:
  backlash (°) = tip movement / 80 × 57.3.
- Checked housing_front.STL: 57.6 cavity 0–11, Ø45 shelf to 19.75, 6806 seat to 26.75, Ø39 lip, pin holes
  3.35 × 15.75, M3 counterbores to 12 (1 mm floor). Prints lip face down: every bore widens upward, no supports.
- Batch plate: housing_front, 9 discs, new cam_1 + cam_2, stepped plug, output arm. ~4 h 54 min, 114 g.

### Firmware: Drv8316 class
- `clearFaults()`: read CR2 (reg 4) → set CLR_FLT (bit 0) → plain `writeRegister`. Not writeVerified:
  CLR_FLT is a button. The chip clears the faults and sets the bit back to 0 by itself, so a read-back
  would always fail and report an error after a clear that worked. Must run after `init()` (registers
  have to be unlocked first).
- `readFaults(faults&)`: reads IC Status (reg 0). Boxes: 6 BK_FLT, 5 SPI_FLT, 4 OCP, 3 NPOR, 2 OVP,
  1 OT, 0 FAULT. Read-only register.
- Added a comment above writeVerified explaining switches (writeVerified) vs buttons (writeRegister).

### Firmware: app.cpp
- `printFaults(faults)`: plain function, not part of the class (printing is the app's job). Pulls each
  box out with `(faults >> n) & 0b1` and prints one line over USART1:
  `FAULT=0 OT=0 OVP=0 NPOR=1 OCP=0 SPI=0 BK=0`. Prints 0s and 1s, not just the names of set flags,
  because NPOR is inverted.
- NPOR is inverted (checked in the datasheet): 0 = power-on reset detected, 1 = normal. It stays 0 after
  power-up until CLR_FLT is written, so a healthy board shows NPOR=0 before clearFaults() and
  NPOR=1 after.
- `Drv8316 myDrv8316(&hspi3, DRV_CS_GPIO_Port, DRV_CS_Pin)` created in `app_main()` after the DWT
  lines (transfer() needs DWT running). Added `#include "spi.h"` for hspi3.
- Not tested on hardware yet (board not here).

### Next
- Mechanical:
  - Cams: tell how hard the bearings push on. Free the stiff housing_rear pin holes with a 3.3–3.4 mm drill bit.
  - Heat inserts in housing_rear (4) once the front housing fits, then full build: cam_1 + bearing A → disc A →
    cam_2 + bearing B → disc B (flipped) → carrier → front housing.
  - Test disc pairs loosest to tightest; keep the tightest pair that turns smoothly all the way round.
  - Carrier inserts + output plate + arm → friction and backlash.
- Firmware:
  - Boot order in app_main(): init() → PHASE_EN high → DRV_OFF low → clearFaults() →
    readFaults() → printFaults() + register dump over UART.

### Lessons
- Coupons print smaller than real parts: thin rings at default walls vs solid parts at 5 walls. Leave margin.
- Label test parts before printing (dots or a marker), or measure them apart afterwards.
- Disc B is the same part as disc A, flipped. Their holes sit 3 mm apart (2 × eccentricity) on purpose;
  the output dowel sits halfway between, and each Ø6.5 hole rolls around it.
- Build order matters: disc A can't get past cam_2's bearing, and the cam screws hide under bearing A.
- The cam plug centres cam_1 on the motor axis. The screws alone allow ~0.15 mm of slop, more than the
  clearance steps being tested.
- The rear half alone can't hold the output straight; test the drive with the front housing on.
- Heat inserts are semi-permanent: dry-fit everything first, insert last.

## Nov 19: Output-hole binding found, final disc test plate; boot sequence (bootDriver), PHASE_EN in MotorDriver

### Mechanical: batch results (black PETG, second P2S)
- Printed housing_front, 9 test discs, new cam_1 + cam_2 (boss 17.13), stepped plug, output arm.
- Holes print 0.3 small on both printers and both colours (disc output hole 6.5 → 6.2, grey and black).
  Printer/colour switch made no measurable difference.
- housing_front M3×16: 3.6 mm of thread reaches the rear inserts (designed 4.0). Lost 0.4 because the
  counterbore floor printed as a bridge (lip face down) and sagged. Enough for a brass insert.
  CAD counterbore 16.25 → 16.75 for next time. Counterbores sit over solid wall (r32.5 vs cavity r28.8),
  not over the cavity.

### Mechanical: disc mesh test (front housing held by hand, no carrier, dry)
- 0.00 smooth; −0.05 turns but rough; −0.10 binds. 0.05 / 0.10 (single grey discs) loosest.
- Felt the discs nudge the front housing: strong at −0.05, less at 0.00, barely at 0.05 / 0.10. Means real
  contact force each turn; unknown whether screwing the housing down makes 0.00 better or worse.
- Ring pins don't spin; the disc slides on them. Normal for plain dowel pins (disc-pin friction is lower than
  pin-hole friction). Grease is what helps, not a looser hole.

### Mechanical: output carrier binding
- Carrier dowels wouldn't turn with both discs on. Cause: disc output holes too small.
- Simulated a full output turn: every hole centre stays exactly e = 1.5 from its dowel centre, so the hole
  needs Ø ≥ 6.0 (dowel 3.0 + 2e). Printed 6.2 left only 0.1 per side for dowel placement, hole accuracy and
  carrier-to-cam misalignment, which isn't enough.
- How the output works: the 6806 in the front housing keeps the carrier centred and upright; the dowels only
  turn it. Loose output holes give backlash (≈ extra clearance / 18.5 mm rad), not wobble. At any moment
  disc A drives the dowels on one half of the circle and disc B the other half; the sideways pushes cancel,
  so the carrier gets a pure twist. The dividing line goes round once per motor turn.
- Why the dowels "only fit sometimes": each disc seats on the pins in 10 positions (36° apart), holes repeat
  every 60°. Unflipped disc B never lines up; flipped disc B lines up in only 2 of its 10 positions. Fix: drop
  B in, check all 6 hole pairs overlap the same way, else turn B one lobe and retry; pencil a line across
  both rims once found.

### Mechanical: changes
- vars.txt: seat_6803 26.1 → 26.02 (discs slid on/off the bearing too easily), out_hole_clr per test disc,
  pin_slip 3.35 (one rear pin hole still dragged at 3.30). hub_30 settled at 30.20 (previous entry's 30.18
  was a typo); only matters for the next carrier print.
- New housing_rear: pin holes 3.35, plus 4 × M3 insert holes in the bottom face for a PCB cover at r31,
  45° + 90k, 5.5 deep. First export had the holes drifting (r31/32.5, 42–48°) from an under-defined sketch;
  fixed with one circle + circular pattern. r31 leaves 3.5 mm of outer wall (r32.5 left 2.0) and stays
  clear of the Ø50 PCB and the relief ring.
- Final test discs (all checked from the STLs):
  - 2 dots: 0.00 profile, out_hole_clr 0.7 (Ø6.7, ~6.4 printed, 0.2 spare per side)
  - 4 dots: 0.00 profile, out_hole_clr 0.9 (Ø6.9)
  - 6 dots: +0.05 profile (pin radius 1.55), out_hole_clr 0.8 (Ø6.8), backup if 0.00 tightens when screwed down
  - All bore 26.02. Dots came out as matching pairs on one face (1/2/3 → 2/4/6).
- Plate: new housing_rear + 2 of each disc, same printer and filament, ~3 h 30 min.
- Plan: PCB cover as a cup on housing_rear's bottom face (≥ ~12 mm inside, cable exit) once the PCB STEP is in.

### Firmware: MotorDriver
- PHASE_EN moved into the class: constructor now also takes `phasePort, phasePin`.
  `enable()` = PHASE_EN high → DRV_OFF low; `disable()` = PHASE_EN low → DRV_OFF high.
  "On" and "off" are now one call each and can't be done half-way.
- The two pins work in opposite directions: PHASE_EN high = phases connected, DRV_OFF high = driver off.
- Fixed the stale "DRV_EN" comments; they now say what each pin level does.

### Firmware: app.cpp
- `printRegister(address, value)`: prints one register as its 8 boxes, bit 7 first (same order as the
  datasheet tables), e.g. `reg 4 = 01100100`. No hex.
- `bootDriver(Drv8316& drv, MotorDriver& motor)`: the whole boot sequence, printing each step:
  init() → register dump CR1–CR6 (driver still off) → PWM start at 0 duty → enable() → 1 ms settle →
  read + print faults ("before clear") → clearFaults() → read + print faults ("after clear") →
  FAULT bit still 1 → error. Any failure prints which step failed and returns HAL_ERROR.
- Before clear = history since power-up; after clear = problems still happening. Decide on "after".
  The NPOR 0 → 1 change also proves clearFaults() works on the real chip.
- Turn-on order: PWM at 0 → PHASE_EN high → DRV_OFF low. With all duties 0, PHASE_EN high just ties every
  phase to ground (braking), so nothing can drive current.
- `app_main()`: DWT on → create Drv8316 (`&hspi3, DRV_CS_GPIO_Port, DRV_CS_Pin`) + MotorDriver →
  `bootDriver()`; on failure: disable() → print "boot failed, driver off" → stop forever (written once).
  Then the blink loop. No blinking = boot failed, even without a serial cable.
- Expected output on a healthy board: reg 3..8 = 00000011 / 01100100 / 01000110 / 00010000 / 00000010 /
  00010000 (reg 3 might read 0, which is fine if 4/7/8 hold their values), "after clear" all 0 with NPOR=1,
  then "drv ready".
- Builds with 0 errors. Not tested on hardware yet (board not here).

### Next
- Mechanical:
  - 8 inserts into the new housing_rear before the motor goes in (4 top for the front housing, 4 bottom for
    the cover). Swap the motor/cam unit across: 4 M2.5 from underneath, motor + cam + bearing lift out as one piece.
  - Test with the front housing screwed down: 0.00/0.7 first, then 0.00/0.9, then +0.05/0.8. Pick the smallest
    holes and tightest profile that turn smoothly; set out_hole_clr in vars.txt to the winner.
  - Buy Super Lube (synthetic grease with PTFE); retry the −0.05 pair once greased.
  - Then carrier inserts → output plate → arm → friction and backlash.
- Firmware:
  - MT6701 encoder over SPI2: fix SPI mode in CubeMX, then 3-byte read + CRC in `Encoder::update()`.
  - nFAULT interrupt (driver off, latched) and IWDG watchdog.

### Lessons
**Mechanical**
- Make each geometric requirement explicit and check it: the output holes needed Ø ≥ pin + 2e, and the
  printed size was only 0.2 above that.
- A sketch that says "Under Defined" can move when one dimension changes. Pattern one fully defined circle
  instead of placing four by hand.
- A bigger hole is a looser fit. Check the direction before changing a value.
- 0.02 mm changes are below what the printer can repeat (~±0.05); don't re-export for them.
- Keep fit-critical parts on the same printer and filament where possible, and note which one was used.
- Counterbore floors printed as bridges sag a few tenths; add a little depth.
- When a test needs a feature that isn't printed yet (front housing screwed down), results are only a guide.

**Firmware**
- C++: `==` is worked out before `&`, so write `((x >> n) & 0b1) == 1` with the extra brackets.
- C++: a variable name can be created once per level of braces; after that, reuse it (`len = ...`, no `int`).
- A function isn't only for reuse: bootDriver() runs once, but it gives failure handling one place and
  gives the sequence a name.

## Nov 20–21: Full-assembly tests, tracking down the output binding, final profile chosen

### Setup
- New housing_rear printed (pin holes 3.35, cover inserts at r31) + disc pairs: 2 dots = 0.00/0.7 holes,
  4 dots = 0.00/0.9, 6 dots = +0.05/0.8. Same printer + black filament.
- 8 inserts in the new housing_rear (4 top for the front housing, 4 bottom for the cover). Motor + cam_1 +
  bearing lifted out of the old housing as one unit (4 M2.5 from underneath) and dropped into the new one.
- Cranking: hex/screwdriver on cam_2's M3, clockwise only (anticlockwise unscrews it). Target effort =
  fingertip twist on a screwdriver handle: 0.02 N·m input ≈ 1.6 N at a 12.5 mm handle radius.

### Test 1: hand-held vs screwed-down front housing
- Hand-held: turned but stiff, and the front housing shifted under my hand. The 6806 + carrier live in the
  front housing, so every time it moves the carrier goes off the cam axis. Hand-held results only a guide.

### Test 2: disc pairs with front housing screwed down + carrier
- 2 dots (0.00 / 0.7): won't turn. 6 dots (+0.05 / 0.8): won't turn. 4 dots (0.00 / 0.9): turns, stiff.
- Bigger output holes help but even 0.9 (~0.3 mm spare per side) isn't enough → something systematic,
  not random print error.

### Test 3: isolate the problem (one change at a time)
- No carrier, front housing screwed down → mesh spins fine.
- Carrier + disc A only + front housing → easy.
- Both discs + carrier, no front housing → turns, but the carrier tilts at the same point every motor turn.
- Conclusion: disc A alone is fine; adding disc B makes the two discs disagree on where the dowels are,
  and the dowels get squeezed between them.
- Why both discs must agree: if disc B's centre is off by δ, its hole-to-dowel distance swings between
  1.5 − δ and 1.5 + δ every motor turn, so each hole needs r ≥ 1.5 + 1.5 + δ. With the front housing on,
  the carrier can't move → friction/jam. Without it → the carrier gets shoved over → periodic tilt.

### Test 4: is it cam_2?
- Theory: cam_2 can slide ~0.1–0.15 on its pegs (Ø3.3 holes on Ø3.0 pegs, peg_clr 0.3) before the M3
  clamps it, putting disc B off-centre.
- Checked new_cam_1/new_cam_2 STLs: big peg in big hole → boss A +1.5, boss B −1.5, exactly opposite.
  Design is correct; only the real-world slop is in question.
- Bench test with cam_2's M3 removed (no front housing): turned better and tilted less at first; on a
  second check the tilt looked about the same. Inconclusive.
- Backdriving the output by hand (hex key in a carrier insert hole) is useless as a test: 10× the friction
  through a short lever, dry. Even a healthy printed cycloid is hard to backdrive that way.
- Some carrier tilt with no front housing is normal anyway: disc A pushes the dowels low, disc B high, in
  opposite directions (a couple). The 6806 in the front housing exists to take it.

### Test 5: the pinch is at a fixed spot
- Pulling the carrier out: 1–2 dowels stick, then free up after turning the rotor. If the holes were just
  too small everywhere, every dowel would be tight all the time → it's a position error, not size.
- The pinch always happens at one place on the housing (bottom right), whatever dowel is there. A cam_2
  error would move round with the motor, so this points at something fixed to the housing.
- 3 ring pins at bottom right lock up during the pinch while the rest stay free (the squeeze reacts into
  the pins there).
- One ring pin was sticky: swapped some pins → the +0.05 pair then ran almost smoothly all the way round.
  0.00 pair: smooth for about half a turn, resistance on the other half → pin circle slightly off-centre
  from the motor axis (or loose pins), absorbed by the extra +0.05.
- Disc mesh is 180° by design (checked). Quick visual check: front housing off, lower disc sticks out
  ~3 mm on one side, upper disc on the opposite side.

### Test 6: ring pins move in their holes
- Measured neighbouring ring pins outside-to-outside (design 2 · 27 · sin(180°/11) + 3 = 18.22):
  free 17.8–17.9 (one 18.0), loaded and stiff 18.1–18.2 → pins shift 0.2–0.4 mm.
- Each pin is only held ~4.5 mm at each end (rear 4.75, front ~4.6). The middle ~11 mm spans the disc stack
  (5 + 0.5 + 5); the cavity height is set by the discs and can't shrink, and the 20 mm pins can't go deeper.
- The pins don't spin anyway (the disc slides on them), so there's no reason for slip holes. Fix them.
- Tape test: one layer of tape on both pin ends, only inside the holes (the discs touch the bare middle,
  so no added friction).
  - Full assembly, +0.05 / 0.8 pair: can't turn.
  - Same taped pins, no carrier: mesh spins freely.
  → Mesh is fine with rigid pins; the output holes are the limit. The loose pins had been hiding part of
    the error by shuffling.

### Conclusions
- Final disc profile: +0.05 (pin radius 1.55) for now. +0.10 felt smoothest of all; decide after grease
  (+0.10 costs only ~0.4° extra backlash).
- Output holes need to be bigger than 0.9. Backlash cost: total play ≈ 2c / 18.5 mm rad (c = spare per
  side): 0.8 → ~1.5°, 1.0 → ~2°, 1.2 → ~2.8°. Bigger holes also mean fewer dowels share the load and
  thinner disc walls (~1.9 mm at Ø7.1), so keep them as small as works.
- Keeping the tape on the pin ends for v1. If the pinch comes back, reprint housing_front with 3.2 press
  holes (only the front; the rear stays 3.35 slip).

### Changes / next plate
- vars.txt: boss_17 17.15 (confirmed), peg_clr 0.3 → 0.18 (Ø3.18 / Ø2.58), out_hole_clr testing 1.0 / 1.2.
- Plate (all checked from the STLs): 2 × (+0.05, Ø7.0, 1 dot), 2 × (+0.05, Ø7.2, 2 dots), cam_2 (peg 0.18,
  boss-down). Old 6-dot pair = +0.05 / 0.8.

### Lessons
- Change one thing per test. Mesh only → one disc + carrier → both discs found the problem in three tries.
- Where the problem happens is a clue: something that turns with the motor gives a pinch that moves round;
  something fixed to the housing gives a pinch in one spot.
- "Too small everywhere" and "off-position" feel different: the first is tight all the time, the second
  only at certain angles.
- A clearance that looks fine can be hidden by parts that shuffle (loose pins). Hold them still before judging.
- Pick a "good enough" line for v1: smooth by hand, backlash measured and written down, weak spots on a
  v2 list. Don't chase the last 0.2°.
- Backdriving a reducer by hand isn't a friction test; drive it from the input.

## Nov 20–23: boards shipped, arrived, inspected, first power-off checks

**Shipping and customs**
- DHL Express from JLC (tracking 6696727170). Import charge C$43.45, paid online:
  C$23.11 HST on the boards + C$20.34 DHL clearance fee (C$18 + HST). No duty on PCBs.
  My earlier estimate (C$25–35) forgot DHL's own fee.
- DHL couldn't deliver to the residence P.O. box, so I had it redirected to the
  MKV front desk (where REV parcels go). Arrived Nov 23, earlier than the Nov 27 estimate.

**Unboxing and arrival damage**
- 2 assembled boards + 3 bare boards. Recorded the unboxing.
- Board B arrived with C2 (10 µF 1206 bulk cap on the motor supply) missing. The unboxing
  video shows it stuck to the packing tape. Part of its pad's surface came off with it
  (copper still attached to the board), and the cap took some damage.
- Decision: board A = main board, board B = spare. C2 left off for now; C1 (47 µF) and
  C3 (10 µF) are on the same rail, so B still works without it. Kept the cap and photos.

**Stage 0: visual inspection (both boards): pass**
- Photographed both boards, then close-ups of the STM32 (LQFP-48) and DRV8316 (QFN)
  under angled light. No solder bridges, all parts present, orientation matches on both
  boards and matches the placement check.

**Soldering (board A)**
- Right-angle 1×5 header into J4 (SWD), pointing out past the board edge. It's lower than
  a straight header, which helps the housing clearance later.
- Jumper wires (plugs cut off) into J1 for power: red = square pad (+), black = −.
- Tried to salvage a screw terminal from an old board for J1. Couldn't desolder it with a
  fine tip, so I went with wires for now.
- Lessons: fix an oxidised tip with rosin + fresh solder; a solder blob on a fine tip
  helps heat big pads; the GND pin takes longer because of the ground planes.

**Stage 1: power-off resistance checks (board A): pass**

| Check | Reading (200k range) | Meaning |
|---|---|---|
| J1 + ↔ J1 − | 85.3 kΩ / over range (reversed) | no short; Q1 blocks reverse polarity |
| VM ↔ PGND (C1) | 85.5 kΩ / 20.3 kΩ | no short (VM divider ∥ DRV8316) |
| 3V3 ↔ GND (J4 1–5) | 24.5 kΩ / 14.3 kΩ | no short |
| GND ↔ PGND (J4 5 ↔ J1 −) | ≈ 0 Ω | R4 net-tie OK; confirms J4 pin 5 = end nearest J3 |
| VM ↔ 3V3 | 114.9 kΩ / 24.2 kΩ | 12 V side not shorted to 3.3 V side |
| CANH ↔ CANL (J2) | 70.1 kΩ | JP1 termination open |

- Learned: a lone "1" on the meter = over range, not 1 Ω. Readings that climb are the
  capacitors charging. Measure both probe directions, because diodes and chips read
  differently each way.

**Next**
- Stage 2 at the WARG bench: first power-up with a 50 mA current limit, ramp to 12 V,
  check that the power LED comes on and nothing gets warm. Then Stage 3 (rail voltages)
  and Stage 4 (SWD connect + option bytes).
- In parallel: get board_fw building for the first blink/UART test.

## Nov 20–26: encoder over SPI, nFAULT + watchdog, first power-up and firmware on board A, vbus + current offsets, mounted on the motor

### Electrical: board A bring-up
**Stage 2: first power-up (WARG bench, Nov 24): pass**
- Keysight EDU36311A CH2, 50 mA current limit, ramped slowly from 0 to 12 V.
- Setup mistakes before it worked: the voltage got set to 0.620 V and the current limit to 0.5 A / 1 A before
  I got 0.050 A on the display. The alligator clips were on the plastic Dupont housings of my jumper-wire leads:
  CV at 5.6 V with 0.000 A. Fixed by pushing male pins into the sockets and clipping onto the metal.
- Power LED (D5) came on around 5 V. 32 mA at 5.11 V, **19 mA at 12.11 V**, steady for 1 minute, current
  dropping as voltage rises (the buck draws roughly constant power). Nothing warm.
- The clips touched while probing at 15 V: the supply went to CC at 0.11 V / 50 mA. The current limit did its
  job. Re-measured J1 +/− at 85.3 kΩ, unchanged. Now I tape the leads down and keep the clips apart.

**Stage 3: rail voltages: pass**

| Check | Reading | Meaning |
|---|---|---|
| VM (C1) | 12.02 V at 12.11 V in | 0.09 V drop → Q1 (reverse-polarity FET) is on |
| 3V3 (J4 pin 1) at 8 / 12 / 15 V in | 3.23 / 3.24 / 3.24 V | buck output steady across the input range |
| AVDD (R6 bottom end) | 3.30 V | C12 sits too close to U1's pins to probe safely |
| nFAULT (R6 top end) | 0.02 V (low) | allowed while DRVOFF holds the driver off |

**Stage 4: SWD — the programmer was dead, not the board**
- Nov 24: SWD idle levels on J4 were right (SWDIO high, SWCLK low, NRST high), but my ST-Link clone gave
  "Unable to get core ID" at every speed. The CubeProgrammer GUI showed nothing useful; the CLI printed the
  real error.
- Back in my room I tested the clone on my G474 dev board: it only worked with the target's 3.3 V wired to it.
  Measured the clone's own 3.3 V pin: **2.05 V**. Its regulator is dead. It only ever worked when the target
  back-fed it. I'd started to worry the long SWD traces on my PCB were the cause; they weren't.
- Nov 25: found a healthy clone in the WARG bay (3.3 V measured OK first). Connected first try at 100 kHz:
  STM32G43x/G44x, Device ID 0x468, 128 KB.
- Set option bytes nSWBOOT0 = 0, nBOOT0 = 1 (always boot from flash; PB8 = BOOT0 is also CAN RX). Verified
  with `-ob displ`; RDP left at 0xAA.

**Stages 5–6: first firmware (WARG, Nov 25): pass**
- LED blinks every second from flash. `SystemCoreClock` = 170 MHz in Live Expressions, so the 8 MHz crystal
  and PLL work. 31 mA at 12 V with the driver enabled; still cool.
- `bootDriver()` passed first try: every DRV8316 SPI write read back, no faults after the clear.
- Checked without UART: Live Expressions on `faultArmed` (true = bootDriver passed) and `SystemCoreClock`.

**Evening at home (15 V USB-PD trigger, WARG's clone borrowed)**
- **UART:** soldered the stripped ends of jumper wires straight onto the test pads. The terminal was blank at
  first: TX/RX were crossed the wrong way. Swapping them fixed it. Also learned that only one program can hold
  a COM port ("access denied" = Arduino's Serial Monitor still had it). Using Tera Term at 115200.
- **DRV8316 register dump** (regs 3–8): `00000011 / 01100100 / 01000110 / 00010000 / 00000010 / 00010000`,
  exactly as expected. No faults. NPOR is active-low: it reads 0 before the clear after a real power-cycle
  (a power-on reset happened), then 1.
- **Bus voltage (VM_SENSE through the ADC):** firmware ~14.7–14.9 V vs **14.94 V** on the meter. About 0.5 %
  low, within resistor + ADC tolerance.
- **Current-sense zero offsets:** A/B/C = **2073 / 2072 / 2072** counts. All three phases within a few counts
  of each other, re-measured every boot.
- **Encoder:** works on every read now (bug and fix under Firmware).

### Mechanical: mounted on the motor
- Board screwed onto the GM3506 through housing_rear's 2 mm printed plate, with printed washers under the screw
  heads so no bare metal touches the board.
- Motor wires up through the window, soldered to J5 (any order). Phase to phase: **5.6 / 5.6 / 5.6 Ω**. Each
  phase to ground: 118.9 kΩ, so no shorts.
- **Magnet test:** turning the motor by hand, the angle sweeps 0 → 16383 and wraps smoothly, CRC passes on
  every read, magnet status = **0 (field normal)**. The magnet gap works through the plate with the current
  sleeve.

### Firmware: MT6701 encoder over SPI2 (SSI) with CRC
- CubeMX: SPI2 changed to Full-Duplex Master, CPOL High, CPHA 1 Edge (SPI mode 2), 8-bit, prescaler 32
  (5.3 MHz), software CS on PB12. MOSI put on PB15 (free pin, no trace).
- Why full-duplex: a receive-only master keeps clocking for as long as SPI is enabled. Full-duplex with dummy
  bytes gives an exact number of clocks.
- Mode from the datasheet: CLK idles high, data changes on the rising edge, is read on the falling edge.
- Constructor now `Encoder(&hspi2, ENC_CS_GPIO_Port, ENC_CS_Pin)` instead of the I2C one.
- `update()`: CS low → `HAL_SPI_TransmitReceive` → CS high (before checking the status) → unpack into local
  variables → check the CRC → only then copy into the members. A bad read changes nothing.
- Frame = 24 bits: 14-bit angle, 4 magnet-status bits, 6-bit CRC.
- `computeCrc()`: CRC-6, polynomial x^6 + x + 1 (`0b1000011`), start value 0 (the datasheet doesn't say),
  done as binary long division over the 18 data bits. PC-tested: (10000, 9) → 11, (16383, 15) → 14, 0 → 0.
- New `getMagStatus()`: bits 1–0 = field (0 normal, 1 too strong, 2 too weak), bit 3 = loss of track.
- **Bug found at home and fixed.** Every read after the first failed its CRC, so the angle froze. (The "pass"
  at WARG was a single first read, and a random 6-bit CRC matches about 1 time in 64.) Captured the raw bytes
  at a breakpoint and tested bit shifts against my CRC function: the MT6701 sends **one extra bit before the
  angle**, so the 24-bit frame needs 25 clocks and my 3-byte read cut off the last CRC bit.
  - Fix: read 4 bytes (32 clocks) and take `frame = (word >> 7) & 0xFFFFFF`.
  - The first read was then the odd one out: HAL switched SPI2 on inside the first transfer, after CS was
    already low, and the MT6701 counted the clock line jumping to idle-high as an extra clock. Fix:
    `__HAL_SPI_ENABLE(&hspi2)` once at startup.
  - Tried SPI mode 3 on the way; it wasn't the cause. Back on mode 2.
  - Now `status=0` on every read, including the first.

### Firmware: nFAULT interrupt (latched shutdown) + IWDG watchdog
- CubeMX already had PB11 = EXTI falling edge, so only app.cpp changed.
- `HAL_GPIO_EXTI_Callback(pin)` (ST's copy is "weak" and empty, so writing one with the same name replaces it):
  wrong pin → return; not armed → return; DRV_OFF high + PHASE_EN low by direct register writes (same as
  HardFault_Handler); `faultLatched = true`. The driver is off within microseconds.
- Two `volatile bool` flags shared between the interrupt and the main code: `faultArmed`, `faultLatched`.
  volatile = always read from RAM, because an interrupt can change it.
- Armed only after bootDriver() succeeds: DRV_OFF high at boot can pull nFAULT low by itself, which would look
  like a fault. Right after arming, read the pin once: if nFAULT was already low there's no new edge, so the
  interrupt would never fire.
- No SPI inside the interrupt: the HAL timeout counts with HAL_GetTick(), whose TIM6 interrupt has the same
  priority and can't run. The main loop reads and prints which fault it was.
- Latched = never cleared in code, only a reset turns it back on.
- IWDG: prescaler 64, reload 999 → 64 × 1000 / 32 kHz = 2.0 s timeout. Refreshed once per loop pass and inside
  every "stop forever" loop. Otherwise a stop → 2 s → reset → boot clears the faults → driver back on → fault
  again, every 2 s.
- `__HAL_DBGMCU_FREEZE_IWDG()` next to the TIM1 freeze, so a breakpoint doesn't reset the chip.
- Committed together: "board_fw: nFAULT latched shutdown + IWDG (2 s) with debug freeze".

### Firmware: calibrate()
- Own function, same shape as bootDriver(): hold vd = 2.5 V at θe = 0 for 1 s → read the encoder (up to 3
  tries) → magnet status must be 0 → offset → `setCalibration(offset, 1)` → 0 V → print "cal ok offset=".
- Direction +1 is a guess for the board (dev rig was +1). Jerks or runs away → try −1.

### Firmware: RUN_MOTOR switch + control loop
- `static constexpr bool RUN_MOTOR`: false = blink loop (bring-up Stages 5–7, no motor), true = calibrate +
  control loop (Stage 8). My call: if calibration always ran, it would fail with no magnet and stop the board
  before the encoder test.
- Control loop = the dev-rig loop moved over: fault check → watchdog → velocity PI every 1 ms → encoder → θe →
  duties every pass. `USE_VELOCITY_LOOP = false` for the first spin (fixed VQ = 1.0 V).
- 20 failed encoder reads in a row → driver off, print, stop forever (the dev rig kept looping silently).
- `stopOnFault()`: one function for both loops; prints which fault from the IC status register.
- Deleted the old parked `focVelocityTest()` (half-broken copy, caused all the unused-variable warnings).

### Firmware: prints that don't freeze the loop
- `HAL_UART_Transmit` waits for every character: 32 chars × 87 µs = 2.8 ms with the duties frozen.
- Plotter prints now use `HAL_UART_Transmit_IT` (sent in the background by the USART interrupt) every 20 ms,
  into their own buffer, only when `huart1.gState == HAL_UART_STATE_READY`.
- `waitForUart()` before the stop messages: HAL has no queue, so a blocking print during a background one
  returns HAL_BUSY and the message is lost.

### Firmware: ADC (vbus + current-sense zero offsets)
- `HAL_ADCEx_Calibration_Start()` once at boot, before the ADC is first started (covers all channels).
- `readVbus()`: VM goes through a 100k/10k divider (÷11) to PA3. vbus = counts / 4095 × 3.24 × 11.
  3.24 V = the measured 3V3 rail, which is the ADC reference. Assuming 3.3 V would read 1.8 % high.
  Expect ~1379 counts at 12 V. No `HAL_ADC_Stop` (it would switch off the whole ADC).
- Why vbus matters: computeDuties() divides by it. Code says 12 V on a 15 V supply → ask 1.0 V, get 1.25 V.
- `measureCurrentOffsets()`: TIM1 channel 4 (no pin) set to 4249 (near the PWM peak, all low-side FETs on)
  triggers the injected ADC group (SOA/SOB/SOC) every 50 µs. 64 readings averaged per phase at zero current
  (duty 0 + PHASE_EN high). Must be within 2085 ± 200 counts (AVDD/2 = 1.65 V).
- CubeMX: ADC end-of-conversion = "end of sequence". Reading ST's HAL source showed the injected poll only
  waits for rank 1 otherwise, so SOB/SOC would be from the previous trigger.
- `step6-explained.md` written as a plain-words walkthrough of everything in step 6.

### Firmware: measured vbus into FocController + range check (step 7a-2)
- vbus is now read once at boot, right after the ADC self-calibration and before the objects are made, and
  passed to the constructor: `FocController myFocController(vbus, 3.0f, 11)` instead of `12.0f`.
  Read fails → print "vbus read failed", stop forever (driver still off at that point). Prints `vbus mV=`.
- Range check `VBUS_MIN = 8.0f` / `VBUS_MAX = 20.0f`: outside it → driver off, "vbus out of range, driver
  off", stop forever. Why these limits:
  - above 20 V the input TVS (SMBJ18A, breakdown 20.0–22.1 V) starts conducting, and the PTC is only rated
    24 V. Realistic cause: the PD trigger set to 20 V by mistake.
  - below 8 V: the 3V3 rail was only measured flat from 8–15 V. A reading that low more likely means a broken
    divider or the supply being off, and 0 V would make computeDuties() divide by 0.
- The check sits right before calibrate(), not at the top, so a bad ADC reading can't stop the register dump
  and the encoder test. In blink mode the loop prints vbus every second anyway.
- Renamed the blink loop's own `float vbus` to `vbusNow`, so it doesn't hide the outer `vbus`.

### Lessons
- CRC = the remainder of a binary division; sender and receiver divide the same bits the same way, so any
  flipped bit almost always changes the remainder.
- One passing CRC proves nothing: a random 6-bit CRC matches 1 time in 64. Check many reads in a row.
- `static_cast` has to wrap the whole expression (the last operation), not one part of it.
- Unpack into locals, check, then assign: a failed read must not change any member.
- `a->b` = follow the pointer `a`, then use its member `b` (`DRV_OFF_GPIO_Port->BSRR`).
- `extern "C"` keeps a function's plain C name so ST's C code can find it.
- Code outside a CubeMX USER CODE block is deleted on the next Generate (happened with the freeze line).
- A variable isn't a register: `uint16_t CCR4 = ...` stores a number, `__HAL_TIM_SET_COMPARE` writes the timer.
- Average after the loop, not inside it (inside, the first pass divides one reading by 64 and fails).
- Measure reference voltages instead of assuming the nominal value.
- A watchdog changes what "stop forever" means: every stop loop has to keep feeding it.
- A check that only prints doesn't stop anything: a refuse-to-run check needs its stop loop.
- When unsure what HAL does, read its source: it's in the project's Drivers folder.
- Test the tool before blaming the board: measure the programmer's own 3.3 V.
- Soldering: the UART test pads are tiny and close together. The GND wire's joint ended up almost touching a
  signal wire's joint, and later the RX wire came off (not needed: the firmware only sends). I'm not soldering
  on those pads again; CAN on J2 needs no soldering.
- An oxidised tip won't take solder at all. Rosin + fresh solder to re-tin, and melt solder on the joint, not
  on the tip, so the flux isn't burnt off before it reaches the pad.
- The white film after soldering is rosin residue: harmless, cleans off with IPA.

### Next
- Stage 8 at WARG: first spin on the bench supply (12 V, 0.3–0.5 A limit), `RUN_MOTOR = true`, fixed
  VQ = 1 V, watched with Live Expressions. Probably with the gearbox front taken off so the rotor is free for
  calibration.
- At home on the PD trigger: CAN bring-up on J2 with the CANable (check the GH cable's pin order, termination,
  then a heartbeat frame and a Python script that prints it).
- Then the current loop: readings → amps → Clarke/Park → Id/Iq PI in the ADC interrupt.

## Nov 26: first motor spin on the custom board

**Setup (WARG bench)**
- Board A on the GM3506 through housing_rear's 2 mm plate, motor wires on J5.
- Keysight at 12 V with a 0.3 A current limit. Jumper-wire leads were fine at this current.
- Powered up first with `RUN_MOTOR = false`: 31 mA, same as before, so the board
  survived the trip. Then flashed the `RUN_MOTOR = true` build.
- No UART this time (the pads are too fragile to keep re-soldering). Watched everything
  in CubeIDE Live Expressions instead, using debug globals I added: `dbgStage`
  (1 driver ready, 2 calibrated, 3 running, negative = which failure),
  `dbgCalOffset`, `dbgAngle`, `dbgVel`.

**Results**

| Test | Result |
|---|---|
| Calibration repeatability | offset 3.5416 / 3.6068 / 3.5462 rad free, 3.5236 / 3.6620 with the gearbox (≈ 0.7° spread at the rotor) |
| Fixed VQ = +1 V / −1 V | +16.8 / −16.8 rad/s, same speed both ways, so the calibration offset is right |
| Current and heat | 0.039 A at 12 V free-running (~8 mA over idle); driver, inductor and motor cool |
| Velocity loop (target 10 rad/s, dev-rig gains) | 9.9–10 rad/s free; 9.3–10.6 rad/s through the gearbox |
| Gearbox current | 0.057–0.10 A, rising and falling over each turn |
| Faults | none |

- The dev-rig code and gains worked unchanged on the new hardware. Direction +1 was
  right first time.
- The speed and current swings through the gearbox come from the cycloid's tight spots
  (the housing misalignment): the loop speeds up and slows down as it pushes through
  them. These are my "before" numbers for the housing_front skirt reprint.
- Cleaned the rosin residue off the board with IPA afterwards.

**Lessons**
- Live Expressions only shows globals. If the only code that writes a variable can never
  run (e.g. `RUN_MOTOR = false`), the compiler removes the variable and it shows
  "Failed to evaluate".
- `dbgCalOffset` is an electrical angle. Divide by 11 pole pairs for the rotor angle,
  so 0.14 rad of spread is only ~0.7° at the rotor.
- Running ±VQ and comparing the two speeds is a quick check that the calibration
  offset is right.

**Next**
- CAN at home on the PD trigger: check the GH cable, then a heartbeat frame and a Python
  script to receive it.
- Current sensing with the motor spinning, then the current loop (first closed-loop
  test back on the bench supply).
- Return the borrowed ST-Link or buy my own.
- housing_front v2 with the skirt, then re-run the gearbox test.

## Nov 28–29: CAN bring-up, no more UART, a USB-PD boot bug, and phase current sensing

**Setup (at home, 15 V PD trigger)**
- No CANable after all. What I actually had was a bare SN65HVD230 transceiver module, which only converts
  3.3 V logic to CANH/CANL; it can't talk to a laptop on its own. Built a USB-CAN bridge instead: a spare
  ESP32 running an slcan bridge sketch (not my code; test equipment, like a CANable) → SN65HVD230 module →
  WARG's GH 4-pin cable, cut and tinned at the module end → J2.
  - ESP32 GPIO 5 → module CTX, GPIO 4 ← CRX, 3V3 + GND. Cable: CANH, CANL, GND; pin 1 (VCC) left unconnected.
  - Termination: the module's 120 Ω jumper on, JP1 on my board left open. 120 Ω measured across CANH/CANL.
  - Laptop: python-can (slcan, 1 Mbit/s) and a small test script that prints what arrives.
- Desoldered the UART wires. No UART at all now: status comes from the LEDs, Live Expressions over SWD,
  and CAN.

### Firmware: CAN on FDCAN1
- CubeMX check: FDCAN clock mux = PCLK1 (170 MHz), prescaler 10, seg1 13, seg2 3 → 17 time quanta of
  58.8 ns = 1000 ns per bit = 1 Mbit/s, sample point 82 %. (CubeMX shows 999999 bit/s; that's display rounding.)
- Changed Auto Retransmission from Disable to Enable: a frame nobody acknowledges is re-sent instead of lost.
- `startCan()`: global filter (standard-ID frames → RX FIFO 0, everything else rejected; 0 filters) →
  `HAL_FDCAN_Start`. A failure doesn't stop the board, because CAN doesn't drive the motor yet.
- `sendHeartBeat()`, once a second in the blink loop: queue-full check → `FDCAN_TxHeaderTypeDef` with all
  9 fields set (a local struct starts with garbage, and a random `FDFormat` could make it a CAN-FD frame) →
  8 data bytes → `HAL_FDCAN_AddMessageToTxFifoQ`.

  | Byte | Holds |
  |---|---|
  | 0 | blink counter (low byte) |
  | 1, 2 | vbus in mV, low byte first |
  | 3, 4 | encoder raw count, low byte first |
  | 5 | magnet status |
  | 6 | fault latched (0/1) |
  | 7 | echo of byte 0 of the last test frame from the laptop |

  ID 0x701 = heartbeat. 16-bit numbers are split with shift-then-mask: 14870 mV → low byte 22, high byte 58,
  and the laptop rebuilds 58 × 256 + 22 = 14870.
- `pollCanRx(lastCmd)`: empties RX FIFO 0 every pass and keeps byte 0 of the last frame with ID 0x201
  (laptop → board test frame). No UART to print it, so the board sends it back in heartbeat byte 7.
- `dbgCanRxStatus` debug global so the receive status shows in Live Expressions.
- Dropped the planned `printCanStatus()` (error counters): it only printed to the UART.
- Committed: "CAN heartbeat and test-frame echo over FDCAN1".

**Result (Stage 9 passed, both directions)**

| Test | Result |
|---|---|
| Board → laptop | heartbeat every second, counter unbroken, vbus 14.65–14.93 V, mag 0, fault 0 |
| Laptop → board | every test frame the laptop sent came back as the echo within 1–2 heartbeats |

### Firmware: heartbeat LED in motor mode
- D4 now toggles every 500 ms inside the control loop (`HAL_GetTick()` check, no `HAL_Delay`, so the loop
  never stops). Blink mode stays at 1 s, so the blink rate shows which mode is running, and an LED stuck
  on or off means a stop loop.
- While adding it I accidentally deleted the control loop's `HAL_IWDG_Refresh()`. It still built with
  0 errors, but the watchdog would have reset the chip every 2 s (recalibrating each time). Caught by
  reading the file before flashing.

### Bug: motor mode dead on the PD trigger, fine on the bench supply
- Symptom: power LED on, no heartbeat, motor doesn't move. Blink mode worked fine on the same supply.
- Cause: a USB-PD trigger outputs ~5 V first and only switches to 15 V after negotiating. The board boots at
  ~5 V, and the firmware read vbus **once**, right at boot, so it read ~5 V. In motor mode that goes through
  the 8–20 V safety check before calibration, which stopped the boot with "vbus out of range" — a message
  that went to the UART I'd just removed. Blink mode has no range check, and the bench supply has no 5 V
  step, which is why it never showed up before.
- Proof: power up, wait for 15 V, then reset the chip by touching J4 pin 4 (NRST) to pin 5 (GND) → the motor
  calibrated and spun.
- Fix: `waitForVbus(minVolts, vbus)`: reads vbus every 10 ms (feeding the watchdog) until it has stayed above
  8 V for 200 ms in a row, then takes that reading. One timestamp does the counting: every reading below 8 V
  moves it to "now", so `now − aboveSinceMs` only reaches 200 ms once vbus stays up. Times out after 3 s and
  lets the existing range check decide; an ADC failure still stops the boot.
- Result: motor started on its own on 3 out of 3 power-ups.

### Firmware: phase current sensing (Stage 8.6)
- `readPhaseCurrents(offsets, currents[3], commonMode)`:
  - The ADC has been converting SOA/SOB/SOC every 50 µs since `measureCurrentOffsets()` started it
    (TIM1 CH4 trigger). The function only reads when the ADC's **JEOS** flag (end of injected sequence) is
    set, so all three values are from the same trigger and never half-updated. No complete set yet →
    returns `HAL_BUSY` straight away instead of waiting up to 50 µs like `InjectedPollForConversion`.
  - Reads ranks 1–3, clears JEOC + JEOS, converts:
    I = (counts − offset) / 4095 × 3.24 V / 0.6 V/A → 1.319 mA per count.
  - Then subtracts the common-mode part (the average of the three), see below. Returns it as `commonMode`
    so it can still be watched (`dbgIcommon`).
  - Called every control-loop pass after the encoder block, and in the blink loop.
  - Sign (whether + means current into or out of the motor) isn't fixed yet; Iq will settle it.
- First test, motor off (blink loop): Ia +3.0, Ib −1.7, Ic −15.0 mA. Zero is still where the boot offsets
  put it.
- Motor at VQ 1 V: Live Expressions showed the sum swinging ±0.05–0.08 A. But adding up the three values
  on screen didn't even give the `dbgIsum` shown next to them: **Live Expressions reads the globals one at a
  time while the loop keeps overwriting them**, so one screenshot mixes different loop passes.
- **RAM capture buffer** to get values from the same instant: `capture[200][4]` (Ia, Ib, Ic, mechanical
  angle), one row per ms inside the control loop's 1 ms block, starting 2 s after the spin starts
  (`CAPTURE_START_MS`), then `captureDone = true`. Read out by suspending the core and typing
  `dump binary value C:/Users/jonny/Desktop/capture.bin capture` in CubeIDE's Debugger Console (GDB writes
  the 3200 bytes straight to a file), then plotting with a throwaway Python script (not in the repo).
  A reset loses it (startup code zeroes all globals).
- **What the capture showed:** the rows did add up wrong, by up to −80…+130 mA, and all three phases jumped
  up or down **together** from one row to the next, faster than a 36 ms sine can change (about 11 mA/ms
  at most). That's common-mode noise (the same error on every channel), and it was bigger than the
  free-running signal. Subtracting the three-phase average left three clean waves. Real currents in a
  3-wire motor always add to 0, so anything all three share is error. Moved that subtraction into the
  firmware.
- Source of the common-mode noise not found yet (it appears with the bridge switching; candidates: the
  amplifiers' shared reference, the ADC reference / 3V3 rail, ground bounce). Check with the scope at WARG.

**Results (15 V PD trigger, front housing off)**

| Test | Result |
|---|---|
| VQ 1 V, free | 15.8 rad/s, three waves 120° apart, period 36 ms (= 2π / (15.8 × 11)), ±40 mA, sum 0 |
| VQ 0 (switching at 50 %, no current) | rotor still; phase averages within ±5 mA; noise ±10 mA on A and C, ±2 mA on B |
| VQ 1 V, pinched by hand | 6.8 rad/s, period 84 ms, ±140–175 mA, order A → B → C, noise still ±10 mA |

- The current follows the load: pinching slowed it and the current rose about 4×.
- The waves are flat-topped and pause near 0 at each zero crossing. Likely the driver's dead time: during
  the short gap where both FETs of a phase are off, the phase voltage depends on the current's direction,
  not the PWM, and at only 1 V commanded out of 15 V that error is a big fraction. A closed current loop
  should correct it.
- A few single-sample spikes (~50 mA); recheck once the FOC update runs in the ADC interrupt.
- Plots saved: raw vs common-mode removed, the VQ 0 noise floor, the pinched run.

**Bugs caught by reading the file before flashing (all built with 0 errors)**
- `counts[1]`, `[2]`, `[3]` on a 3-element array: writes past the end, and phase A never filled.
- `for (j = 0; j < 2; ...)`: phase C never converted.
- `captureIndex >+ CAPTURE_LEN` compiles as `> +200`, so one extra row is written past the end of the buffer.
- `(a + b + c / 3)`: only `c` gets divided. Needs brackets.
- The capture block pasted over `vq = PI.update(...)`, which would have silently broken the velocity loop.
- A volatile global passed to a `float&` parameter: compile error. Pass a local and copy it after.
- Test call placed before the loop instead of inside it: it would have run once, returned `HAL_BUSY`, and
  the debug values would have stayed at a "perfect" 0.

### Scares (none were the board)
- **"No blink" after flashing:** the board still had the old motor-mode firmware, and the debug session that
  flashed the new one was halted at `main()` waiting for Resume.
- **J1 read 10.6 Ω instead of 85.3 kΩ:** measured with the PD trigger, ST-Link and CAN cable still attached.
  With everything unplugged: 85.3 kΩ, same as the day it arrived. 3V3–GND and GND–PGND also matched
  Nov 23.
- **Power LED off after a power-cycle:** I'd re-plugged the charger after ~1 s. The charger/PD trigger
  needs a few seconds to renegotiate 15 V; with a 10 s wait it came on every time.
- **"Target is not responding" with the motor running:** first blamed on the long SWD traces. After the
  PD-trigger fix, the debugger stayed connected on Auto speed for the whole current-sensing session with
  the motor running, so it was most likely the power-up problem, not the traces.

### Lessons
- "Is it shorted?" only means something with the board on its own. Anything attached (a PD trigger, a
  powered ST-Link) is part of what the meter measures.
- After flashing, end the debug session or press Resume, then power-cycle. Otherwise the chip sits at
  `main()` and looks dead.
- Wait ~10 s before plugging a USB-PD supply back in.
- A safety check that runs once at boot needs the supply to have settled first. And a check that stops the
  board needs a way to say why, even without a UART.
- A variable only exists inside the `{ }` it was declared in (the heartbeat call outside the blink loop
  couldn't see `vbusNow`).
- An output parameter (`float& vbus`) still needs the caller's variable to be declared.
- `return someHalFunction(...);` returns that function's status directly.
- Structs: `object.member` for an object, `pointer->member` for a pointer.
- A float's bits aren't the number: cast to `uint16_t` before splitting it into bytes.
- 0 errors doesn't mean correct: every step today built cleanly with a real bug in it. Read the saved file
  before flashing.
- An array of size 3 has indices 0, 1, 2. Writing `[3]` doesn't fail; it overwrites whatever is next.
- Live Expressions is for slow status values. Anything that has to be from the same instant needs a
  capture buffer.
- A RAM buffer + GDB `dump` works like a free oscilloscope for values inside the loop.
- Look at the data before trusting a sum: the problem wasn't the conversion, it was noise shared by all
  three channels.
- Never use `HAL_Delay` in the control loop; use a `HAL_GetTick()` timestamp check.

## Nov 30: Id/Iq from the measured currents, stop codes on the LED, FOC update in the ADC interrupt

### Firmware: Clarke/Park on the measured currents
- `FocController::currentsToDq(currents[3], thetaE, id, iq) const`: pure math, next to `computeDuties()`.
  - Clarke: Iα = Ia, Iβ = (Ib − Ic)/√3. Park: Id = Iα·cos θe + Iβ·sin θe, Iq = −Iα·sin θe + Iβ·cos θe.
  - Same (amplitude-invariant) form as the inverse transforms in `computeDuties()`, so Iq comes out equal to
    the peak phase current.
  - Tested on the PC first with three made-up vectors (θe = 0, π/2, 1.0 rad, all a pure 40 mA q current):
    all three gave Id = 0, Iq = 0.040.
- Called right after `readPhaseCurrents()`, using this pass's θe. Id and Iq added to the capture buffer
  (now 200 × 6: Ia, Ib, Ic, angle, Id, Iq = 4800 bytes).

**Results (VQ 1 V, 15 V PD trigger, front housing off)**

| Run | Speed | Iq mean (std) | Id mean (std) |
|---|---|---|---|
| Free | 15.44 rad/s | +34.4 mA (9.0) | +1.6 mA (11.5) |
| Pinched | 9.74 rad/s | +116.6 mA (12.9) | +6.5 mA (16.6) |

- Positive VQ gives positive Iq, so the current sign convention is settled: `readPhaseCurrents()` stays
  as it is.
- Iq is steady and Id stays near 0, which also rules out the sense channels being swapped (that would make
  Id/Iq swing at twice the electrical frequency) or shifted by one phase (that would give a big steady Id).
- Pinching tripled Iq while Id stayed small: the current that rises with load is all torque current.
- In the pinched run Id has a ripple about 6 times per electrical turn, which fits the dead-time flattening
  seen in the phase waves. Iq's occasional dips line up with the single-sample spikes in the phase currents.

### Firmware: stop codes on the status LED
- With no UART, all 8 "stop forever" places looked the same: D5 on, D4 frozen, motor off.
- `stopForever(code)`: stores the code in `dbgStopCode` (for Live Expressions) and blinks D4 that many times
  (200 ms on/off), pauses 1 s, repeats, feeding the watchdog. Every stop loop now calls it after turning the
  driver off.

  | Blinks | Stop |
  |---|---|
  | 1 | ADC calibration failed |
  | 2 | vbus read failed |
  | 3 | driver boot failed |
  | 4 | current offsets failed |
  | 5 | vbus out of range |
  | 6 | calibration failed (`dbgStage` −1/−2 says which part) |
  | 7 | encoder failed while running |
  | 8 | nFAULT |
  | 9 | over-current (any phase above 1.5 A) |

- Tested by setting `VBUS_MAX = 10` → 5 blinks, `dbgStopCode = 5`. The heartbeat toggles evenly with no
  pause, so the two can't be confused.

### Firmware: FOC update moved into the ADC interrupt (20 kHz)
- Why: a current loop needs a fixed rhythm (sample currents → compute → new duties once per PWM cycle).
  Before, the loop ran as fast as `while (true)` went and used whichever current set happened to be ready.
- The ADC already converts SOA/SOB/SOC every 50 µs (TIM1 CC4). Turned on its end-of-sequence interrupt and
  wrote `HAL_ADCEx_InjectedConvCpltCallback()` (overrides ST's empty weak one, same idea as the nFAULT
  callback).
  - Read ST's `HAL_ADC_IRQHandler`: it calls the callback while JEOS is still set and clears JEOC/JEOS after
    it returns, so `readPhaseCurrents()` works unchanged inside it. With an external trigger it doesn't
    turn itself off after one sequence.
  - The interrupt is only switched on (`__HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOS)`) right before the control
    loop. Blink mode never turns it on.
- Inside the callback, in order: encoder → θe → currents → Id/Iq → `computeDuties` → `setDuty`. The current
  PI will slot in between Id/Iq and the duties.
- The capture moved in too: every 20th call (1 ms), starting after 40 000 calls (2 s). All 6 columns of a
  row now come from the same 50 µs sample.
- Main loop now only does the slow jobs: fault check, encoder-failed check, watchdog, heartbeat, and every
  1 ms the velocity PI, which writes `vqCommand` for the interrupt to use.
- Things I had to learn for this:
  - The objects are locals in `app_main` and ST's code calls the callback with no way to pass them in → global
    pointers (`focPtr`, `driverPtr`, `encPtr`), set with `&myEncoder` etc. after calibration;
    `encPtr->getAngle()` calls the same object as `myEncoder.getAngle()`.
  - `focRunning` gates the callback: it does nothing until calibration is done (otherwise it would overwrite
    calibration's hold duties).
  - Encoder failures are counted in the interrupt (21 in a row → driver off + `encoderFailed` flag); main
    sees the flag and stops with code 7. No delays, prints or stop loops inside an interrupt.
  - **Only one place may touch the encoder.** If main still read it, the interrupt could cut in halfway
    through main's SPI transfer and both reads would get garbage.
  - Floats and bools shared between main and the interrupt are `volatile`, and a single one is read in one
    step on this chip, so no extra locking is needed for these.
- NVIC: USART1 and FDCAN1 lowered from 0 to 5 so they can never delay the FOC interrupt. ADC and nFAULT
  stay at 0. The HAL tick (TIM6) is 15, the lowest, so `HAL_GetTick()` doesn't advance inside the callback.
- Result: same as before the move. 15.56 rad/s, Iq +35.2 mA, Id −4.8 mA, `isrCount` climbing ~20 000/s.

### How long the interrupt takes
- Stopwatch with the DWT cycle counter (170 cycles = 1 µs, budget 50 µs = 8500 cycles), plus split timers
  around each part.
- I expected 3000–5000 cycles. At the default Debug setting (no optimization, `-O0`) the worst call took
  8116 cycles = 95 % of the budget, with no room for a current loop. Measuring beat guessing.
- Switched both compilers (G++ for my code, GCC for the C files including ST's HAL) to `-O2`.

| Part | -O0 | -O2 | -O2 µs |
|---|---|---|---|
| Encoder read | 3917 | 2587 | 15.2 |
| θe + currents + Clarke/Park | 2163 | 1511 | 8.9 |
| `computeDuties` + `setDuty` | 1480 | 1028 | 6.0 |
| Total (latest call) | 7664 | 5343 | 31.4 |
| **Worst call** | 8116 | **5607** | **33.0 (66 %)** |

- The FPU is on (FPv4-SP-D16, hard-float ABI), so the remaining time is mostly the library `cosf`/`sinf`
  (called 4 times per interrupt for the same angle) and ST's general-purpose SPI code. The SPI clock itself
  is only ~6 µs of the encoder's 15 µs.
- ~17 µs of room left; a current loop's two PIs need only a few hundred cycles. Possible later speed-ups:
  SPI2 prescaler 32 → 16, one `cosf`/`sinf` per interrupt, a register-level SPI read.

**Bugs caught by reading the file before flashing**
- `currentsToDq` written without `FocController::` in front: a separate plain function, not the class member.
- Iβ divided by 1/√3 instead of multiplied: 3× too big.
- Missing minus on the Iq line: would have looked exactly like an inverted current sign.
- Pointers declared inside `app_main`, where the callback can't see them.
- `encPtr = myEncoder` instead of `&myEncoder`.
- Constants the callback needs left inside `app_main`.
- A failed encoder read didn't `return`: it would have set duties from a stale angle, and kept doing it
  after the shutdown.
- `float duty[3] = computeDuties(...)`: the function fills the array, it doesn't return one.
- Max timer written as `+=` instead of `=`, so the max would never have been right.

### Lessons
- An interrupt callback can't see `app_main`'s locals. Hand it the objects through global pointers, and
  gate it with a flag until it's safe to run.
- One owner per peripheral: if an interrupt uses the SPI bus, nothing else may.
- Interrupt rules: no delays, no prints, no waiting on `HAL_GetTick()`, finish well inside the period.
  Slow decisions (stop forever) go back to main through a flag.
- Measure timing, don't estimate it. My guess was off by 2×.
- CubeIDE's Debug build uses `-O0` by default; check the optimization level before judging speed.
- 0 errors still doesn't mean correct. Read the saved file before flashing.
- A driver chip's built-in over-current limit may be far too high for a small motor; the real limit has to
  be in firmware, on the measured current.
- A safety setting written over SPI should be read back, so a failed write stops the boot instead of
  passing silently.

## Nov 30 (evening): over-voltage/over-current protection, measuring the winding, closed current loop

### Firmware: protection before the current loop
- **OVP lowered to 22 V.** `Drv8316::init()` now sets OVP_SEL (CR3 bit 3) after the CSA gain:
  `modifyRegister(5, 0b1 << 3, 0b1 << 3)`. The trip is 20–22–23 V rising (SLVSH07 p13, p64).
  - Why: a USB-C charger can't absorb regen current, so hard braking pumps VM up. The default 34 V is far
    above what this board's TVS (~20 V) and PTC (24 V) are happy with.
  - On OVP the DRV8316 turns all FETs off and pulls nFAULT low, so my nFAULT latch stops with code 8.
- **Software over-current trip at 1.5 A.** The DRV8316's own OCP only offers 16 A or 24 A, so it's just a
  dead-short backstop (left at 16 A, latched). In the ADC callback, any phase outside ±1.5 A → driver off,
  `focRunning = false`, `overCurrent` flag → main stops with **9 blinks**. That's within one 50 µs cycle.
  - 1.5 A = F1's hold current, inside the ±2.17 A sense range.
  - Tested with the limit set to 0.08 A and a pinch → 9 blinks. Set back to 1.5 A.

### Measuring the winding inductance
- The current loop gains need the winding's L, and the GM3506 has none published (checked iFlight and
  reseller pages).
- Test mode `L_TEST`: θe frozen at the rotor's angle, vq = 0, vd stepped 0 → 1 V, capture every call
  (50 µs rows). All current goes on the d-axis, which makes no torque, so the rotor stays still and the
  winding acts like a plain R–L circuit: Id rises as I_final·(1 − e^(−t/τ)), τ = L/R.
- Result: angle constant in all 200 rows, Id 3 → 256 mA, exponential fit **τ = 85 µs ± 7 µs**
  → **L = τ·R = 85 µs × 2.8 Ω ≈ 0.24 mH per phase.**
- Final current 256 mA, not 1 V / 2.8 Ω = 357 mA: about 0.28 V of the 1 V never reaches the winding
  (dead time mostly, I think). That's a fixed voltage loss, so it doesn't change τ.

![Inductance step](img/inductance_step_fit.png)

### Firmware: the current loop
- Two `PIController`s (my existing class) inside the ADC callback, right after `currentsToDq`:
  vd = PI_d(0 − Id), vq = PI_q(iqTarget − Iq), dt = 50 µs, limit 3 V. Main only sets `iqTarget`.
  - Global objects, because the callback can't see `app_main`'s locals.
  - Inside the "currents read OK" branch, so the PIs never act on unread currents.
  - Both reset right before `focRunning = true`.
- Gains from the measured L: Kp = L·ωc, Ki = R·ωc. Ki/Kp = R/L, so the PI cancels the winding's own lag
  and the closed loop is a simple first-order lag. First choice ωc = 2π × 300 Hz → **Kp 0.45 V/A,
  Ki 5300 V/(A·s)**. Room to go to ~1 kHz later (the 20 kHz update + one-call delay set the ceiling).

**Results (Iq target 50 mA, 15 V PD trigger, front housing off)**

| | VQ 1 V, no current loop | Current loop, target 50 mA |
|---|---|---|
| Free | Iq 34.4 mA | **Iq 50.5 mA** (std 7.4), Id −0.2, 31 rad/s |
| Pinched | Iq 116.6 mA | **Iq 50.5 mA** (std 5.6), Id −0.6, rotor stopped |

- Before, the current was whatever the load made it. Now it's what I ask for, free or held.
- Free, the speed isn't controlled (torque mode): 50 mA is more than friction needs, so it sped up until
  friction took all of it.
- Pinched, the phase currents are flat DC: Ib ≈ +50, Ia ≈ Ic ≈ −25 mA. That's a 50 mA vector pointing
  along phase B, which double-checks the amplitude-invariant Park (Iq = peak phase current).

![Current loop, free](img/current_loop_iq50_free.png)
![Current loop, pinched](img/current_loop_iq50_pinched.png)

### Firmware: velocity loop on top (cascade)
- The velocity PI (every 1 ms in main) now outputs `iqTarget` in amps instead of volts. New gains, because
  the old ones (0.3 / 3) were in volts: Kp 0.02, Ki 0.2, limit 0.3 A to start.
- Step 0 → 10 rad/s, speed worked out from the capture's angle column:

| Kp | Velocity filter τ | Peak | Dip after | Last 50 ms |
|---|---|---|---|---|
| 0.02 | 20 ms | ~20–25 | ~4 | ~9–10 |
| 0.01 | 20 ms | 17.4 (+74 %) | 6.3 | not settled |
| **0.01** | **5 ms** | **11.4 (+14 %)** | **9.4** | **10.0 ± 0.4** |
| 0.02 | 5 ms | 11.5 | 7.8 | 9.7 ± 0.4, wobbly |

- Halving Kp only made the swing slower, not smaller. The real problem was the **20 ms velocity filter**:
  the PI was reacting to a speed 20 ms old, so it kept pushing after the rotor passed the target. Voltage
  mode had back-EMF damping that hid this; current mode doesn't.
- The encoder is read every 50 µs in the interrupt now, so a 5 ms filter still averages ~100 reads.
  Changed `VEL_FILTER_TAU` 0.02 → 0.005 → on target in ~25 ms, 14 % overshoot.
- Kept Kp 0.01 / Ki 0.2 / 5 ms. Pinch at 10 rad/s: speed held, Iq rose to ~0.15 A. No buzzing.
- Tuned on a light rotor with the front housing off → retune once the gearbox is back on.

![Velocity step, 20 ms vs 5 ms filter](img/velocity_step_filter_compare.png)

**Bugs caught by reading the file before flashing**
- The `vd = L_TEST_VD` step was outside `if (L_TEST)`: normal runs would have had 1 V on the d-axis
  forever (~350 mA of heat, no torque).
- The normal every-20th capture was replaced instead of split into a test/normal if/else.
- A stray paste inside a comment.

### Lessons
- No datasheet value? Measure it in the system. A voltage step with the rotor locked by physics (d-axis)
  gave L in one capture.
- Gains from a model (Kp = L·ωc, Ki = R·ωc) worked on the first flash, with no trial and error.
- When lowering a gain makes oscillation slower instead of smaller, look for delay in the loop. Here it
  was the measurement filter.
- A current loop is tested by holding the rotor: the current must stay the same whatever the load.
- Calculate numbers from the raw capture instead of reading them off a plot.

## Dec 1: CAN speed control, gearbox back on, and finding the bind

### Firmware: speed commands over CAN
- Until now CAN only ran in the bring-up loop (1 Hz heartbeat + echo). Now the motor loop takes its target
  speed from the laptop.
- **Command 0x201** (laptop → board, 8 bytes): [0] mode (0 stop, 1 run), [1–2] target speed as int16,
  0.01 rad/s per count, low byte first. Clamped to ±30 rad/s. Frames with the wrong ID, length or mode are skipped.
- **Heartbeat 0x701** (board → laptop, every 100 ms): counter, state (stopped / running / timeout),
  measured speed, target in use (both 0.01 rad/s), Iq in mA.
- **Safety timeout:** no valid command for 250 ms → stop. The laptop sends every 50 ms, so 5 frames in a
  row have to go missing. Stop = Iq target 0 (coast): the driver stays on, nothing brakes into the charger.
- `readCanCommand()` empties the RX queue every pass; `sendMotorHeartBeat()` checks for a free TX slot
  first, so an unplugged laptop can't make the loop wait. Speed PI reset whenever it goes into "running".
- `USE_CAN_TARGET = false` brings back the hard-coded 3 s step, for captures.

### Host: `host/velocity_cmd.py`
- python-can over the ESP32 slcan bridge. `struct.pack("<Bh5x", ...)` builds the command,
  `struct.unpack("<BBhhh", ...)` decodes the heartbeat.
- Runs a sequence (0 → 10 → −5 → 0 rad/s → stop), prints every heartbeat, flags lost ones (counter jumps).
- `try`/`finally`: Ctrl+C still sends a stop frame and closes the COM port.

**Results (front housing off):**

| Target | Speed | Iq |
|---|---|---|
| 10 rad/s | 10.17 ± 0.38 | 29 ± 9 mA |
| −5 rad/s | −4.95 ± 0.90 | −25 ± 12 mA |

- New target reached within one heartbeat (< 100 ms). Ctrl+C → coasts at once.
  Pulled the CAN cable mid-run → coasted within 0.25 s, plugged back in → spun up again.

### Gearbox back on: stall, and one unexplained restart
- With the front housing on, it reached 10 rad/s for half a second, then **stalled with Iq pinned at
  0.3 A** (the speed loop's current limit). The old voltage-mode loop got through on Nov 26 because its
  2 V limit allows ~0.7 A stalled. → limit raised to **0.6 A**.
- In that stalled run the **board restarted once** (heartbeat counter jumped back to 0). None of my stop
  paths restart the board, so I added `dbgResetFlags` = `RCC->CSR` at boot (watchdog / brown-out /
  software / pin). Hasn't happened again yet.
- ISR worst case with the current PIs in: **5913 cycles = 34.8 µs** of 50 µs.

### Retuning the speed loop
- With the housing on, the speed dipped **once per motor turn** (pattern repeats every 0.63 s = one rev at
  10 rad/s), with Iq spikes up to 409 mA.
- Current mode is much softer against load than my old voltage mode: Kp 0.01 adds 0.01 A per rad/s lost,
  voltage mode effectively added ~0.13 A per rad/s (Kp / R + back-EMF).
- CAN runs, 15 s at 10 rad/s, housing on:

| Kp / Ki | Speed | Iq (max) |
|---|---|---|
| 0.01 / 0.2 | 9.94 ± 2.91 (1.3 … 20.4) | 168 ± 49 mA (409) |
| 0.03 / 0.6 | 10.03 ± 1.01 | 145 ± 38 (290) |
| 0.06 / 1.2 | 10.23 ± 0.49 | 124 ± 40 (286) |

- But the step capture showed Kp 0.06 **rings at ~70 Hz**: +115 % overshoot with the 5 ms filter, +48 %
  with 2 ms, and it kept ringing **with the housing off too** → too stiff for the loop's own delays
  (1 ms speed update, 300 Hz current loop). The 10 Hz heartbeat couldn't show it (a 70 Hz wobble sampled
  at 10 Hz just looks like scatter).
- Kp 0.03 / Ki 0.6 with a **2 ms velocity filter**: no ringing, 10 rad/s in ~30 ms, 9.97 ± 0.84 after.
  **Kept: Kp 0.03, Ki 0.6, 0.6 A limit, 2 ms filter.** (Too stiff for a bare rotor: +27 % and wobbly.
  The discs alone are enough load to calm it.)
- Trap: a "baseline" capture with my old gains still had the new ones. Quick check: Iq right at a
  0 → 10 rad/s step ≈ Kp × 10 (Kp 0.03 → ~300 mA, Kp 0.01 → ~100 mA). Mine read 291 mA, so the flash
  hadn't gone through.

### Finding the bind: removing parts one at a time
- The front cover rocked once per motor turn and ground now and then. Grease didn't help.
- Same 15 s CAN run (10 rad/s) for each setup:

| Setup | Iq | Once-per-turn dip |
|---|---|---|
| Discs only | 32 ± 11 mA | none |
| + carrier, no front housing | 76 ± 12 mA | weak |
| + front housing, no carrier | 59 ± 23 mA | weak |
| Everything, front-housing screws **snug** | **165 ± 74 mA (max 377)** | **strong** |
| Everything, screws **½ turn loose** | **63 ± 25 mA (max 124)** | weak |

- Tightening the screws while it ran: loose **40–80 mA**, **90–115 mA** as they grip, **100–300 mA** tight.
- Each part on its own is fine. Only the carrier and the front housing together bind, and only when the
  screws are tight. Tightening pulls `housing_front` off the motor axis, the carrier's bearing sits in it,
  and the carrier dowels get dragged sideways in the disc holes once per cam turn.
- With the output bearing out, the carrier floats around in the disc holes. That's normal: the dowels only
  carry torque, the bearing does the centring. So the output axis depends entirely on `housing_front` being
  lined up, and nothing lines it up (M3 screws in Ø3.4 holes).
- Other things found along the way:
  - **cam_1's countersunk screw heads stood 0.5–0.7 mm proud and scraped bearing A.** The "countersink"
    was a 1.0 × 45° chamfer → Ø4.8 at the top; the head is Ø4.7 and holes print ~0.3 small, so the head
    sat on the rim. And the screws (9.7 long) bottom out in the rotor with the head exactly flush, so no
    countersink could have sunk them.
  - Cam plug stub < 2.4 above the rotor → not crooked, not the cause.
  - Loosening cam_2's M3 → no change.
  - Disc B's top face scrubs the cavity ceiling when the housing is tight (constant, not once per turn)
    → sand ~0.15 off.
  - Swapping the two discs made it better → one disc is worse in the front position.
- Raw logs in `docs/data/can_runs_dec1/`.

### A "new noise" that was just loose screws
- Partway through, the motor started sounding different. 1 ms captures showed Iq bumps every **28 ms** at
  10 rad/s: 2× the electrical frequency, 22 per motor turn, with the speed dropping first.
- Cause: the **motor's stator screws on the PCB side had come loose**. Tightened → fixed.

### The fix: a register band
- Both housings measured **73.7–73.8** across the joint (Ø74 nominal), so one band size fits both.
- My old thin coupon rings (2 mm wall) flexed too much to trust. Instead I printed the **band itself in
  3 sizes**: bore **74.05 / 74.15 / 74.25** (1/2/3 dots), 5 mm wall, 10 tall (5 mm on each housing),
  0.5 mm lead-in chamfers. I keep the smallest one that slides onto both housings with thumb pressure and
  doesn't rock.
- My housing_rear inserts are flush but not dead straight (sharp iron tip, nudged by eye). So I'm opening
  `housing_front`'s screw holes from Ø3.4 to ~Ø3.8–4.0: the band centres, the screws only clamp.
- Until it's in: front screws ½ turn loose.

### cam_1 v2
- Chamfer **1.0 → 1.4 × 45°** (Ø5.6 at the top) and access pockets **Ø5 → Ø5.6**. Everything else is the same.
- The head should now sit ~0.3 below the flange, leaving ~0.8 mm under bearing A, **once the screws are
  shortened** to 8.9 (or swapped for M2.5 × 8). Otherwise they still bottom out at flush.
- Printed on the same plate as the bands (0.16 mm; walls/infill set per object in Bambu Studio).

**Bugs caught by reading the file before flashing**
- Mode check `!= STOP || != RUN` — always true, every command would have been rejected.
- Speed bytes read from [1]/[0] instead of [2]/[1] (the mode byte was being used as the low byte).
- Skipped frames used `return HAL_ERROR` instead of `continue`, which would have left good commands in the queue.
- The CAN-target block kept the old step in both branches. Python: `{ }` around function bodies,
  forgot to scale the speeds when decoding.

### Lessons
- Decide the safety behaviour first (timeout, what "stop" means), then the byte layout.
- A 10 Hz log can hide a 70 Hz oscillation completely. Tune loops with the 1 ms capture, use the
  heartbeat for long runs.
- When a loop rings, check whether it rings without the load too before blaming the mechanics.
- To find a mechanical problem, add one part at a time and measure the same thing each time.
  Motor current is the measurement: it shows drag even when the speed loop hides it. But single 100 ms
  readings scatter too much to judge small changes by eye: average a couple of seconds, or crank by hand
  through cam_2's screw.
- "No noise with the cover off" doesn't prove nothing rubs: the cover is what holds things down.
- Size a countersink from the real head and the printer's shrink, and check the screw doesn't bottom out first.
- Heat-set inserts: press in ¾ with the iron, then push flush with something flat.
- A bearing in one housing only lines up with a motor in the other if something locates the two housings
  together. Screws in clearance holes don't.

### Next
- Fit the band, rebuild cam_1, CAN run with the front screws firm (target ≈ the ½-turn-loose numbers).
- Check why bearings A/B rub when cam_2 is tightened.
- Then a step capture with the gearbox, a target ramp for smooth CAN speed changes, the demo video,
  a light tidy and the README.

  ## Dec 5–20: re-measuring, backdrive and backlash, demo video, firmware clean-up

### Re-checking old numbers (Dec 5)
- **ISR time with the current PIs in:** `dbgIsrMaxCycles` 5821 = **34 µs** of 50 µs (typical 5727–5744).
  README/docs updated from 33 µs.
- **Velocity step re-analysed** (`step_gearbox_dec2.bin`, 2 ms central difference): ~4 ms to 9 rad/s,
  **13 % first overshoot**, then **9.7 ± 0.8 rad/s** (8.1–11.5). The earlier "11 %, settled in ~10 ms" was wrong:
  the ripple never settles inside ±10 %. FFT peaks ~31 Hz and 62–70 Hz (motor 22-pole rate ≈ 34 Hz, loop ring
  seen earlier ~70 Hz). Cause still open.
- **Torque vs current re-fit:** τ = 0.49 (Iq − 0.11 A) N·m, all 5 points within 3 %.
- **Gearbox drag re-parsed from the logs:** 164 → 56 mA no-load (−66 %).
- Repo: raw logs copied into `docs/data/` (host/*.txt stays gitignored), plots in `docs/img/`, MIT licence,
  `host/README.md` rewritten for the ESP32 + SN65HVD230 bridge, slow Vq/Iq averages committed.

### Backdrive (Dec 7)
- Motor unpowered, weights hung at the 80 mm hole (string + hanger included) until the output turned.

| Spot | Holds | Turns with a tap | Torque |
|---|---|---|---|
| Normal | 75 g | 75 g | ≈ 0.06 N·m (11 % of peak) |
| Tight spot | 130 g | 115 g | ≈ 0.09 N·m (17 %) |

- The tight spot comes **once per motor turn** (10 per output turn), same in both directions → something
  turning with the motor (cams / bearings A–B), not the output side.
- For scale: a machined 10:1 cycloidal QDD (UCLA) backdrives at ~2 % of peak. Mine is higher mostly because the
  gimbal motor's peak torque is small, plus printed-gear friction and cogging.

### Backlash, measured properly (Dec 7)
- First try: −5 → 0 → −5, mark, then +5 → 0 → +5, mark. Both marks at each target came from the **same direction**,
  so that measured repeatability, not backlash.
- Proper method: **motor holding position, push the rod tip gently each way**, mark both ends, measure at 525 mm.

| Spot | Gap | Backlash |
|---|---|---|
| Best | 1.5 mm | 0.16° |
| Most positions | 2.8–3.5 mm | 0.31–0.38° |
| Worst | 4.9 mm | 0.53° |

- Commanding the same target from either side gave the same 4.9 mm at the worst spot → it's gearbox play,
  not the P-only position loop stopping short.
- Varies with output angle → likely runout in the output stage (pin circle / output pins not concentric).
  The Dec 4 "0.17°" was the best spot. README now says 0.16–0.53°; still better than typical printed
  cycloidals (~0.8–2.5°).
- Repeatability unchanged (same-direction returns inside one 0.94 mm mark ≈ 0.1°); filmed overhead,
  10 × (0 → −5 → 0).
- **Mass:** 299 g with the arm off → ≈ 1.8 N·m/kg.
- Side note: after the backdrive test the position script only printed `None` (no heartbeat). LED fine →
  CAN link. Restarting the ESP32 bridge / reseating the J2 cable fixed it.

### Position demo (Dec 14)
- Actuator flat on the desk, camera directly overhead (angles stay true; arm height only shifts it along its
  own line), pencil lines at 0°, ±45°, ±90°, `MAX_SPEED` 15 rad/s motor (~86°/s output).
- The zero is taken **after** calibration, which can nudge the rotor up to ~½ electrical step (~1.6° output)
  → power up first, command 0, then line the paper up under the arm.
- GIFs made from the videos: position demo (top of README), lift (moved down to the lift test, stick-slip
  explained), repeatability, plus rig / print-iteration / PCB photos.

### Firmware clean-up (Dec 19–20)
- Removed the dead UART code (tested, committed).
- **`Inc/app_config.h`:** every tunable constant in one place (CAN IDs/modes/scales, gear ratio, gains incl.
  the velocity PI as `static constexpr`, limits, timing, mode/test flags, capture). Duplicated
  `ADC_MAX_COUNTS` / `VDDA_VOLTS` (defined in two functions) now defined once.
- Stale comments fixed (old "test frame", sense range ±2.7 A not ±2.17, calibration prints that no longer
  exist, encoder direction now confirmed, typos).
- **`can_protocol.cpp/.h`:** the 5 CAN functions; `faultLatched` reached with `extern`.
- **`debug.cpp/.h`:** all `dbg*`, capture and timing globals, defined once in the .cpp, `extern` in the header.
  Still visible in Live Expressions.
- `app.cpp`: 1114 → 831 lines. Each step: build → flash → spin test → commit.

### Board headroom for a bigger motor (notes)
- The fuse (F1, 1.5 A hold) limits **supply** current, i.e. power. Torque comes from **phase** current.
  At low speed the supply current is only losses / V_bus (≈ 0.45 A at 5 A phase with a low-R motor).
- Real torque limits: DRV8316 heat (estimate ~4–5 A continuous, 8 A peak per datasheet — to verify),
  current-sense gain (±2.7 A now, lower gain stretches it), the 1.5 A software trip.
- GM3506: Kt 0.067, R 2.8 Ω → Km = Kt/√R ≈ 0.04. A 100 KV 81xx drone motor: Kt ≈ 0.095, R ≈ 0.16 Ω →
  Km ≈ 0.24 (~6× torque per heat). Big gimbal motors (5208, 15 Ω) are voltage-limited to ~1 A at 15 V.

### Teleoperation plan
- Board-to-board leader-follower: each board broadcasts its angle, torque = K(θ_other − θ_self) − B·ω.
  Same firmware on both; blocking one is felt through the other.
- J3 (second GH footprint) isn't populated → hand-solder an SM04B-GHS-TB, then laptop → A J2, A J3 → B J2.
  Termination at the ends only: bridge module + JP1 on board B.
- Board B still needs C2 and a current-limited bring-up.

### Lessons
- A measurement method decides what you actually measured: same-direction approaches give repeatability,
  backlash needs the input locked and the output pushed both ways.
- Measure backlash at several output angles; a printed gearbox isn't uniform.
- Supply current ≠ phase current. Check which one a part actually carries before calling it the limit.
- `#include` pastes text. `constexpr` constants can live in a header (no memory, the value is substituted);
  variables need one definition in a .cpp and `extern` declarations everywhere else.
- When cutting many line ranges out of a file, delete bottom-up so the line numbers stay valid.

### Next
- Calibration guard: reject an offset > 0.5 rad from the measured known-good value (stop code 10), then a
  runaway check while running.
- Torque mode over CAN → impedance (spring/damper) → leader-follower teleop with board B.
- Push the clean-up commits.

## Dec 21–22: safety guards, torque mode, impedance mode

### Firmware
**Clean-up.** Moved the tunable constants to `app_config.h`, the CAN functions to `can_protocol.cpp/.h` and the debug globals to `debug.cpp/.h`. Removed the dead UART code.

**Calibration offset check at boot (stop code 10).** If the rotor is blocked during the 1 s calibration hold, the offset is wrong and the motor can run away. Now the offset is compared with the known-good value, and the board refuses to run if it's more than 0.5 rad off.
- 5 resets, nudging the arm in between: 3.44–3.54 rad, average 3.49.
- Tested with a wrong expected value (stops) and with the expected value + 2π (runs, so the angle wrap works).

**Runaway check while running (stop code 11).** If the speed is more than 10 rad/s over the target for 100 ms, the driver turns off. Tested by adding π to the calibration offset on purpose, which reverses the torque. The driver cut out.

**Torque mode (CAN mode 3).** The laptop commands a motor current instead of a speed. Each frame also has a speed limit, because with nothing to push against the motor would keep speeding up. The allowed current shrinks as the motor gets close to the limit.

**Impedance mode (CAN mode 4).** The actuator acts like a spring and damper: torque = K × (target angle − angle) − D × speed. Push it away and it pushes back, let go and it returns. K, D and the target angle are set over CAN.

| K (N·m/rad) | Stops at, + side | Stops at, − side |
|---|---|---|
| 0.5 | +1.65° | −2.17° |
| 1 | +1.51° | −1.35° |
| 2 | +0.20° | −0.64° |

It doesn't return exactly to 0 because near the target the spring torque is smaller than the gearbox friction.

**Angle telemetry (0x702).** The board now sends its output angle every 20 ms. The angle is an int32, because an int16 in 0.01° steps overflows after about one turn.

**Tracking test.** Sent a moving target (±30°, 4 s period) from the laptop at K = 2, D = 0.07:
- average error 2.2°, worst 3.8°
- the output lags the target by about 71 ms (from a sine fit to the data)
- all angles are from the motor encoder ÷ 10, so gearbox backlash isn't included

![Impedance tracking](img/impedance_tracking_plot.jpg)

### Mechanical
In torque mode the output got stuck at a tight spot at 200 mA. Speed mode had been hiding it, because the speed loop just adds current until it gets through. After loosening the front housing, 80 mA keeps it turning in both directions. Drag at 10 rad/s is 69 ± 20 mA, compared with 57 ± 17 mA on the Dec 2–4 build. The backlash and torque numbers from that build need a recheck at this screw setting.

### Lessons
- Friction to start moving is higher than friction to keep moving. I used 80 mA to predict where the spring would stop, and it stopped much further out.
- Change one thing at a time. I loosened the housing in the middle of the spring measurements, so I had to throw out the first set.
- Copying a function means checking every variable in it. The angle function still had 16-bit types from the heartbeat, which built fine but would have sent wrong negative angles.

### Next
- README and demo video
- Leader-follower with board B
- Damp only the speed difference between leader and follower, to cut the lag

## Dec 28: friction compensation in impedance mode

### Firmware
**Problem.** The spring didn't bring the output all the way back to the target. Near the target the spring current is smaller than the current needed to overcome gearbox friction, so the arm stops early.

**Fix.** Impedance mode now adds an extra current in the direction of the spring (`FRICTION_COMP_IQ`). It's at full strength more than 0.5° from the target (`FRICTION_BAND_DEG`) and ramps down to zero at the target, so it doesn't jump on and off and chatter. The direction comes from the angle error, not the speed, because the speed is about 0 when the arm is stuck. It's off when K = 0.

**Test.** Pushed the arm about 10° away, let go and read where it stopped. Each number is the average of 4–6 releases, all in one session without touching the housing screws:

| K (N·m/rad) | D (N·m·s/rad) | Side | Off | 60 mA | 80 mA |
|---|---|---|---|---|---|
| 0.5 | 0.03 | + | 3.50° | 1.23° | 0.21° |
| 0.5 | 0.03 | − | 4.77° | 1.50° | 0.11° |
| 1 | 0.05 | + | 2.25° | 0.78° | 0.21° |
| 1 | 0.05 | − | 3.07° | 1.42° | 0.21° |
| 2 | 0.07 | + | 1.37° | 0.66° | 0.22° |
| 2 | 0.07 | − | 1.49° | 0.55° | 0.17° |
| Average | | | 2.74° | 1.02° | 0.19° |

- Kept 80 mA. No buzzing, rocking or creeping, and it also settles at 20°, 45° and −30°.
- With K = 0 the arm stays where I leave it, so the compensation really is off.
- The angles are from the motor encoder ÷ 10, so gearbox backlash isn't included.
- With compensation off, the arm stopped further out than on Dec 22. I don't know why yet, so I only compare numbers from the same session.

### Docs
README updated with torque and impedance mode, the angle frame, the safety guards, the friction compensation results and a GIF of the arm springing back.

### What went wrong
- My first version divided by the band in degrees and then multiplied by `DEG_TO_RAD`, instead of dividing by the band in radians. It would have built fine and done almost nothing. Fixed with brackets.
- While setting up the GIF the arm stopped pushing back and the script printed `None`. The board was fine: a CAN wire had come out of the screw terminal on the USB-CAN bridge.

### Next
- Restart CAN automatically if the controller shuts itself off after a wiring fault
- Repeat the tracking test with friction compensation on
- Leader-follower with board B
