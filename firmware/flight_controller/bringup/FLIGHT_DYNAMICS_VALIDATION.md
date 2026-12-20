# Flight Dynamics Validation

**Date:** 2026-11-11  
**Scope:** Virtual-plant characterization only. These tests do not use or
emulate MCU control output, and do not establish controlled flight or live HIL.
The recorded cases below are historical results from the original 10-inch
propeller defaults; they are not results for the current propulsion defaults.

## Method and model

The historical plant runs used a `0.65 kg` vehicle, 2 ms integration step,
100 Hz virtual sensor output, a 2200 KV motor, and 10-inch propellers. Each
plant run explicitly armed the virtual ESCs. Fixed motor values below are
**open-loop plant test stimuli**, not MCU telemetry and not a substitute
controller. The actual closed-loop HIL path was unavailable because no
MCXA153 serial device was present.

The current default propulsion configuration pairs the 2200 KV motor with a
5-inch, 2.25-inch-pitch propeller. Its 1000-step (2 s) open-loop command sweep
from 100 through 900 is strictly increasing in RPM, thrust, and reaction
torque, and stays below the motor's 22 A steady-state limit. At command 900,
the model produces 25,562.6 RPM, 5.024 N thrust, 0.014692 Nm propeller reaction
torque, and 15.695 A winding current. At that speed, propeller load plus the
motor's modeled friction is about 0.0682 Nm, requiring about 15.7 A with
`Kt = 0.0043406 Nm/A`; this leaves current headroom rather than pinning the
rotor speed at the current clamp. The 4S battery's modeled internal resistance
is 0.03 ohm so the startup transient does not turn the former 45 milliohm
assumption into a spurious low-voltage cutoff at high commands.

Regression tests also apply 1000-step Quad-X yaw, roll, and pitch differentials
and check that the rotor-speed patterns differ and the angular-rate signs
follow the firmware mixer. These are plant-axis checks only; they do not
demonstrate closed-loop flight stability.

Virtual pressure is generated from simulated position using the atmosphere
model and filtered by the sensor model; it is not substituted with the MCU
altitude estimate. The virtual IMU comes from simulated acceleration, attitude
and angular rate. Ground truth and sensor fields are recorded separately.

## Test records

| Case | Initial conditions | Input command / stimulus | MCU outputs | Sensor measurements | Ground truth | Timing | Expected | Actual | Result |
|---|---|---|---|---|---|---|---|---|---|
| Takeoff / climb response | At rest on ground; armed; default model; 2 ms step; 100 Hz sensor | Fixed `(150,150,150,150)` for 1.0 s | None; fixed stimulus is not attributed to MCU | At 1 s: pressure `101310 Pa`, baro altitude `1.249 m`, FRD acceleration `(0,0,-13.5803) m/s^2`, gyro `(0,0,0) rad/s` | Altitude `1.530 m`; up velocity `3.483 m/s`; attitude `(0,0,0) deg`; motor 0 `3942 rpm`, thrust `2.311 N` | 500 simulated steps; wall/deadline timing not collected | Equal positive thrust should create positive altitude and return pressure below sea-level reference | Positive climb and lower pressure observed | **PASS: plant response only** |
| Hover-feed-forward characterization | At rest on ground; armed; default model | Constant `(275,275,275,275)` for 2.0 s; open-loop; not MCU-controlled altitude hold | None | Pressure `101015 Pa`; barometric altitude `25.845 m`; FRD acceleration `(0,0,-22.369) m/s^2`; gyro `(0,0,0)` | Altitude `28.109 m`; up velocity `28.282 m/s`; motor 0 `5489 rpm`, thrust `4.482 N` | 1000 simulated steps; wall/deadline timing not collected | If 0.275 were a hover feed-forward for this model, altitude should remain near its initial value | Rapid climb; static hover hypothesis rejected for this fixed input | **FAIL: open-loop hover hypothesis** |
| Landing / ground contact | Same vehicle after the 1 s, command-150 climb; still armed | Fixed `(0,0,0,0)` for the next 3.0 s; propulsion command cut, no active descent controller | None | At 4 s: pressure `101325 Pa`, barometric altitude `0 m` | Altitude `0 m`; vertical velocity `0 m/s`; `on_ground=True`; ESC state remains `ARMED` because zero commands were kept fresh | 1500 simulated steps; wall/deadline timing not collected | Model should settle at the ground after propulsion is removed; this does not assert controlled landing | Ground contact reached; it was not disarmed | **PASS: ground-contact model only; controlled landing not tested** |
| Positive roll axis | At rest on ground; armed; default model | Mixer-sign stimulus `(160,60,60,160)` for 0.2 s, then equal 110 for 1.8 s; fixed open-loop | None | At 0.2 s: gyro `(2.0104,0,0) rad/s`; accelerometer `(0,-0.0432,-9.9794) m/s^2`; pressure `101325 Pa` | At 0.2 s roll `+7.662 deg`, roll rate `+2.0453 rad/s`; by 2 s Euler roll wraps to `-71.50 deg` while rate remains `+2.582 rad/s` | 100 then 900 simulation steps; no wall timing | Initial roll sign should agree with the Quad-X mixer sign; without feedback, the attitude should not be called stable | Initial sign agrees, but the angle continues rotating without a controller | **PASS: initial plant sign; no stability claim** |
| Positive pitch axis | At rest on ground; armed; default model | `(160,160,60,60)` for 0.2 s, then equal 110 for 1.8 s | None | At 0.2 s: gyro `(0,2.0103,0) rad/s`; accelerometer `(0.0432,0,-9.9760) m/s^2`; pressure `101325 Pa` | At 0.2 s pitch `+7.662 deg`, pitch rate `+2.0452 rad/s`; at 2 s pitch wraps to `-71.54 deg`, rate `+2.581 rad/s` | 100 then 900 simulation steps; no wall timing | Initial pitch sign should agree with mixer sign; open-loop motion is not expected to stabilize | Initial sign agrees; open-loop rotation continues | **PASS: initial plant sign; no stability claim** |
| Positive yaw axis | At rest on ground; armed; default model | `(160,60,160,60)` for 0.2 s, then equal 110 for 1.8 s | None | At 0.2 s: gyro `(0,0,0.1168) rad/s`; accelerometer `(0,0,-9.9797) m/s^2`; pressure `101325 Pa` | At 0.2 s yaw `+0.445 deg`, yaw rate `+0.1188 rad/s`; at 2 s yaw `+17.14 deg`, rate `+0.157 rad/s` | 100 then 900 simulation steps; no wall timing | Initial yaw sign should agree with Quad-X spin convention | Initial sign agrees; yaw keeps increasing without feedback | **PASS: initial plant sign; no stability claim** |
| Disturbance rejection | No closed-loop HIL session or board | No controlled disturbance applied | None | No MCU sensor stream | N/A | N/A | MCU should reject a defined disturbance within a predeclared recovery envelope | No disturbance envelope or closed-loop run was available | **NOT RUN** |

## Interpretation

- Takeoff/landing rows demonstrate only the virtual propulsion and ground-contact
  model under fixed inputs. They do not prove MCU command generation or piloting.
- The three axis responses agree with the plant/mixer sign convention at the
  initial 0.2 s sample. Their later large rotations are expected in this
  deliberately open-loop test and show why they cannot be reported as
  stabilization tests.
- The constant-275 test is a model calibration warning, not a closed-loop
  altitude-hold result. It rejects 0.275 as a static hover input for this
  particular default plant setup; it does not establish a safe replacement
  value for real hardware. The MCU gains/feed-forward must be calibrated against
  measured vehicle and simulator behavior before asserting altitude hold.
- The ideal rigid-body hover-equilibrium unit test applies exactly `mass*g/4`
  thrust per rotor. That validates the force balance equation, not the
  motor/propeller throttle-to-thrust map or an aircraft hover.
- No phone commands, MCU attitude estimates, MCU altitude estimates, or MCU
  motor outputs were present in these records.

## Delayed closed-loop regression (2026-12-20)

The end-to-end regression mirrors the HIL controller PID, mixer, sensor
mapping, complementary estimator, timestamp-derived `dt`, delayed sensor
delivery, and delayed motor-command application. It runs the virtual plant
with a 1 ms physics step and 100 Hz sensors at `(20 ms update, 20 ms delay)`
and `(25 ms update, 30 ms delay)`.

The firmware uses attitude proportional gain `0.06`, roll/pitch rate gains
`(0.12, 0.0, 0.006)`, yaw rate gains `(1.50, 0.05, 0.0)`, and HIL hover
feed-forward `0.395`. The estimator converts FRD body rates to 3-2-1 Euler
rates and only blends accelerometer angles when specific-force magnitude is
within 5% of gravity.

| Update / delay | Peak absolute roll / pitch | Settled roll / pitch | Yaw heading delta (+ / -) | Saturation | Hover altitude / vertical speed |
|---|---:|---:|---:|---:|---:|
| 20 / 20 ms | 14.80 / 15.62 deg | 0.29 / 1.31 deg | +0.935 / -0.303 rad | 0 powered ticks | 0.342 m / +0.044 m/s |
| 25 / 30 ms | 17.55 / 17.54 deg | 0.53 / 0.87 deg | +0.937 / -0.291 rad | 0 powered ticks | 0.328 m / -0.074 m/s |

Both cases also produced the expected roll/pitch motor differentials, recovered
from the modeled `0.002 Nm` roll disturbance, and commanded `(0,0,0,0)` at zero
throttle. These are offline virtual-plant results for the controller equations,
not COM5 acceptance evidence or proof of physical-flight safety.

## Required follow-up before controlled-flight acceptance

1. Capture live sensor and motor telemetry from the target while all physical
   propulsion remains disconnected.
2. Characterize motor command to RPM/thrust/current and verify simulator
   parameters against measured hardware safely on a test stand.
3. Calibrate altitude feed-forward and gains on an instrumented, restrained
   setup; agree acceptance bands before running the closed-loop maneuver.
4. Add a defined disturbance magnitude and recovery-time envelope; log both
   MCU estimates and independent ground truth.
5. Only after bench evidence and explicit flight-safety review, evaluate
   takeoff, hover, landing and attitude axes. Nothing in this report authorizes
   physical flight.
