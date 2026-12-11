# Replay Determinism Report

**Date:** 2026-11-11  
**Result:** **PASS for software fixture; captured-flight replay not demonstrated**

## Test procedure

The automated replay test creates a version-1 JSONL recording for the default
`VirtualQuadcopter` model, fixed timestep `0.002 s`, and sensor rate `100 Hz`.
Its three-step fixture includes:

1. Armed state with motor tuple `(300,300,300,300)`.
2. An armed step with no new command.
3. Disarmed state with no command.

The same input file is replayed twice through the offline replay implementation.
The test compares both final `VehicleState` values and the complete generated
CSV bytes.

| Field | Observation |
|---|---|
| Initial conditions | Default virtual model, new deterministic instance for each run |
| Input commands | The three fixture entries above; these are test data, not captured MCU telemetry |
| MCU outputs | None observed or synthesized by replay; it consumes the fixture's recorded-command field |
| Sensor measurements | Replay regenerates virtual pressure and barometer altitude; output CSV is byte-compared |
| Ground truth | Final `VehicleState` values are compared between runs |
| Timing | Offline accelerated replay; no live timing claim |
| Expected behavior | Same input and supported model/version produce identical final state and CSV |
| Actual behavior | State equality and byte-for-byte CSV equality assertions passed |
| Result | **PASS: deterministic software replay fixture** |

## Scope and limitations

The replay format identifies the default model, timestep and sensor rate. The
test does not establish determinism for arbitrary user configurations, other
Python/platform versions, or a full flight captured from an MCU. No live
`--record-replay` output was available because the MCU was not connected.
Replay reconstructs the plant from the motor-command timeline; it does not
replay MCU decisions, phone samples, or omitted configuration changes.

Step indices are validated as nonnegative integers and must be sequential.
Noninteger and out-of-order indices are covered by automated tests.
