# Flight Dynamics Validation

**Date:** 2026-11-11  
**Scope:** Virtual-plant characterization only. These tests do not use or
emulate MCU control output, and do not establish controlled flight or live HIL.

## Method and model

The plant uses the default virtual configuration (`0.65 kg` vehicle, 2 ms
integration step, 100 Hz virtual sensor output). Each plant run explicitly
arms the virtual ESCs. Fixed motor values below are **open-loop plant test
stimuli**, not MCU telemetry and not a substitute controller. The actual
closed-loop HIL path was unavailable because no MCXA153 serial device was
present.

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
