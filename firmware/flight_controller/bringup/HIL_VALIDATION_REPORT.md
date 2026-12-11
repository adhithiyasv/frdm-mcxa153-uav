# FRDM-MCXA153 UAV HIL Validation Report

**Current status date:** 2026-12-11  
**Verified result:** `debug/frdm_mcxa153_uav.elf` (SHA-256
`56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D`) was
flashed and passed live COM5 HIL acceptance on **2026-12-11**, with **9/9
checks** and **477 telemetry samples**. The Python unit suite passed all 79
tests. The summary schema is `frdm-mcxa153-uav-hil-acceptance-v1`. The run used
scripted pilot input and simulated onboard sensors;
physical actuator outputs remained disabled.

`FC_MODE_HARDWARE` remains blocked until physical sensors and ESCs are
integrated with an independent arming interlock.

## Evidence boundary

The `hil_acceptance_com5_live.csv` and
`hil_acceptance_com5_live_summary.json` record 477 live COM5 MCU telemetry
responses at 115200 baud and **PASS** for startup, clock sync, calibration,
ARM, hover, roll/pitch response, disturbance rejection, pilot-timeout failsafe,
and final disarm on `debug/frdm_mcxa153_uav.elf`. The run used scripted pilot
setpoints and simulated onboard IMU/barometer data; physical actuator outputs
were disabled. It establishes live MCU-to-host-virtual-plant HIL, not
physical-phone input, physical sensors, ESC actuation, or flight. The earlier
2026-12-09 8/9 failure and 2026-12-08 COM5 enumeration failure are retained as
historical evidence only.

| Measurement | COM5 result |
|---|---:|
| Acceptance | **9/9 PASS**, 477 MCU telemetry samples |
| Best SYNC RTT / uncertainty (5 samples) | 7.56 ms / 3.78 ms |
| Host RTT, count / min / mean / p99 / max | 477 / 12.08 / 14.04 / 14.56 / 16.15 ms |
| MCU packet ingress age, count / min / mean / p99 / max | 477 / 5.36 / 7.02 / 10.69 / 11.00 ms |
| MCU control period, count / min / mean / p99 / max | 467 / 12,883 / 15,101.777 / 16,575 / 24,792 us |
| MCU control duration, count / min / mean / p99 / max | 477 / 0 / 896.266 / 997 / 997 us |
| MCU deadline-miss counter | 316 |
| MCU clock-rate estimate | 12,060,897 Hz |
| Hover target / final mean altitude | 0.300000 m / 0.274294 m |
| Hover final mean vertical speed | 0.201945 m/s |
| Disturbance recovery | 2.12° peak roll → 0.44° final mean absolute roll |
| `SENSOR_STALE` failsafe motor outputs | Disarmed; `[0, 0, 0, 0]` |

## Control pipeline status

| Stage | Current implementation | Verification status |
|---|---|---|
| Web/mobile touch pilot input | Browser touches produce bounded pilot setpoints. | Packet encoding, ownership, arm/ESTOP, stale failsafe, and dashboard behavior are covered by Python tests. The acceptance used scripted setpoints. |
| Host acquisition and communication | Python creates virtual IMU/barometer samples and sends correlated HIL packets over UART. | Live COM5 run passed with 477 telemetry responses; packet provenance and timing are in the acceptance CSV/summary. |
| MCU sensor processing | `FC_MODE_HIL` decodes virtual sensor packets through the HIL sensor HAL and runs calibration, attitude estimation, and pressure-derived altitude estimation. | Startup self-test and calibration passed on `frdm_mcxa153_uav.elf`; no physical sensor driver exists. |
| Flight-control computation | The MCU owns attitude/rate PID, altitude-hold collective control, failsafes, and Quad-X mixing. | ARM, hover, roll/pitch response, and disturbance rejection passed. `SENSOR_STALE` failsafe disarmed and zeroed all motors. |
| Motor output | The MCU reports numerical motor commands through the HIL actuator interface/telemetry; the host feeds those values to virtual ESCs. | Physical actuator outputs remained disabled. The onboard RGB visualizer was observed on `frdm_mcxa153_uav.elf`: Blue disarmed; armed Green scales with average motor output and has a 20% floor; positive left differential shifts Green toward Blue, right differential is Green-only; ESTOP is Red. |
| Virtual ESCs, motors, aircraft and feedback | Python models virtual ESCs, motors, propellers, 6-DoF physics, and virtual sensors; the next simulated sensor sample is sent back to the MCU. | The full scripted-input COM5 acceptance passed all 9 checks. |
| Physical aircraft | No validated physical IMU/barometer, PWM/ESC, motors, propellers, receiver, or aircraft are part of the verified implementation. | Not connected or validated. This is not flight-ready. |

The Python `MockMcu` tests exercise host packet plumbing and a small test-only
motor model. They do not execute or stand in for the firmware's flight
controller and are not HIL acceptance evidence.

## Verification performed

| Check | Result | What it establishes |
|---|---|---|
| `python -m unittest discover -s tests -q` | **PASS — 79 tests (2026-12-11)** | Host software, protocol, mapping, simulation, timing, failsafe and dashboard coverage. |
| Clean `FC_MODE=HIL` build of `frdm_mcxa153_uav.elf` | **PASS — 356,364-byte ELF** | Target and BIN built cleanly with zero C compiler warnings/errors. |
| `hil_acceptance_com5_live.csv` / summary | **PASS — COM5, 477 samples, 9/9 checks (2026-12-11)** | `frdm_mcxa153_uav.elf` passed startup, sync, calibration, ARM, hover, roll/pitch response, disturbance recovery, `SENSOR_STALE` zero-output failsafe, and final disarm. |
| Onboard RGB LED visualizer | **PASS — observed on `frdm_mcxa153_uav.elf` (2026-12-11)** | Blue disarmed; armed Green with 20% brightness floor; motor differential changes Green/Blue; ESTOP Red. This is a visualizer, not motor actuation. |
| `FC_MODE=HARDWARE` configure | **BLOCKED by design** | CMake rejects hardware mode until physical sensors and ESCs/actuator outputs plus an independently validated arming interlock are integrated. |

The COM5 run measured 14.04 ms mean / 14.56 ms p99 host RTT and
7.02 ms mean packet ingress age. The best SYNC RTT was 7.56 ms with
3.78 ms uncertainty. MCU control duration averaged 896 us and peaked at
997 us; this measures `update_hil_motors` only, not UART parsing or telemetry
transmission. Packet age is estimated from serial-exchange host midpoints and
is not an independent clock measurement. The acceptance summary records 316
deadline misses and still reports overall **PASS**; this observation does not
establish a hard real-time guarantee.

## Historical pre-fix failure diagnosis

The following analysis concerns the failed 2026-12-09 run and is retained for
diagnostic history; it is superseded as current acceptance evidence by the
2026-12-11 9/9 PASS on `frdm_mcxa153_uav.elf` described above.

At CSV line 1307, true roll was +5.84° and MCU roll +3.34°, while gyro X was
+0.130 rad/s and raw virtual acceleration was `ay=-0.052`, `az=-10.147 m/s²`.
The old Z-only HIL conversion yielded a -0.29° accelerometer roll correction;
inverting X/Y as well yields +0.29°. At line 3499, true roll was +7.82° and MCU
roll -0.71°; raw `ay=-0.392`, `az=-9.152 m/s²` produced -2.45° with the old
map and +2.45° with the corrected map. Gyro X remained aligned at +0.056 rad/s.
No motor command reached zero during these stages (minimum 56 during roll
recovery and 92 during disturbance recovery), so zero clipping was not the
cause. The roll/pitch mixer signs agree with the virtual plant. The correction
is localized to `sensor_hal_hil.c`; no estimator formula, PID gain, validity
limit, or acceptance threshold was weakened.

An offline replay of the estimator equations over the recorded virtual-IMU
samples reproduced the logged MCU attitude within 0.005° using the old
Z-only mapping. Replaying the same data with all accelerometer axes inverted
reduced mean absolute roll-estimation error across disturbance recovery from
7.058° to 4.125°. This is a counterfactual sensor/estimator replay against the
recorded plant truth; it does not rerun the controller against a forward-
evolving plant and is not a post-fix acceptance pass.

A separate targeted `VirtualQuadcopter` replay mirrored the firmware
filter/PID/mixer at 16 ms control updates, starting at +5° roll, applying the
acceptance disturbance (+0.002 N·m for 25 updates), then recovering for 100
updates at collective command 110. With the old Z-only map, true roll grew
from 5.08° to 6.76° during recovery and final mean absolute roll was 6.61°.
With all-axis inversion, roll recovered from 5.01° to 3.46° and final mean
absolute roll was 3.58°, below the 5.03° disturbance peak. This isolates the
roll-sign correction; it omits the preceding acceptance maneuvers and
altitude-hold feedback, and is not a full acceptance run or compiled-MCU
verification.

## Earlier hover failure analysis and remediation (historical)

The old run's first armed hover telemetry (line 107) reported
`[299,299,299,299]` with altitude 0 m, from the former 0.275 hover feed-forward.
By line 603 the vehicle was at 1.543 m and the commands were already zero; it
continued rising through lines 611–627. At line 635, true altitude was 1.664 m,
MCU altitude 1.42 m, the vertical accelerometer component was `-0.9682 m/s²`,
and `armed` changed to 0 as the failsafe count changed 0→1. `sensor_hal_hil.c`
flips the vertical axis sign, which does not change magnitude. The magnitude
0.9682 m/s² is finite low specific force. The old `IMU_ProcessSample()`
implementation rejected samples below 1.0 m/s² and
`FLIGHT_CONTROLLER_HandleInvalid()` disarmed with `FAILSAFE_INVALID_INPUT`.
Thus the immediate trigger was the old low-force rejection during the
overpowered virtual climb, not a barometer unit conversion, timestamp gap, or
the 15 ms deadline counter. The source fix retains finite low-force samples,
uses gyro propagation, and withholds accelerometer correction until the
magnitude is in the normal gravity band. At line 899 the
vehicle reached 2.099 m and the MCU estimate was 2.08 m for a 0.30 m target.

The HIL feed-forward and gains are now `0.110`, `0.045`, and `0.050`. A
deterministic virtual-plant replay of the vertical channel over 4.25 s,
spanning the acceptance schedule, reached 0.275 m mean altitude and 0.203 m/s
mean vertical speed in the final 100 ms of the initial hover; the final
recovery window was 0.343 m and 0.071 m/s. Peak altitude was 0.379 m and
minimum specific-force magnitude was 8.071 m/s². This replay does not execute
the compiled MCU controller or model roll/pitch controller response; it is not
a full acceptance run or physical calibration. The low-force rejection has been
removed; the upper 40 m/s² bound, finite-value checks, freshness checks, and
all acceptance thresholds remain unchanged.

The previous `SerialHIL.receive()` requested 128 bytes despite telemetry frames
being shorter and the serial timeout being 10 ms; this could add a timeout wait
per response. It now waits for one byte if the receive buffer is empty, then
drains only the bytes reported by `in_waiting`. The timeout failsafe now must
begin armed, disarm during that stage, increase the failsafe count during the
stage, report `SENSOR_STALE`, and zero all motors. Hover, roll/pitch and
disturbance checks also require the MCU to remain armed throughout, preventing
later stages from looking valid after an earlier disarm.

## Acceptance sequence when COM5 is available

Keep all physical motors/ESCs disconnected and propellers removed. Flash the
current HIL firmware, confirm the board's fresh post-self-test greeting, then
run:

```powershell
python run_hil_acceptance.py --port COM5 --baud 115200 --log frdm_mcxa153_uav_hil_acceptance.csv --summary frdm_mcxa153_uav_hil_acceptance_summary.json
```

The bounded script performs neutral sensor calibration, arms altitude hold,
applies small roll/pitch commands and a simulated disturbance, checks
MCU-reported motor telemetry and virtual-plant response, and verifies
pilot-timeout disarm with all motor commands zero. It records correlated
pilot/sensor/MCU/plant events and timing distributions. The 2026-12-11 run
completed this sequence with 9/9 checks passing; repeat it after subsequent
firmware or host changes. A failure or missing MCU telemetry must remain a
failure; the script must not be bypassed with a mock or synthetic pass.

The acceptance runner generates its own virtual sensor and scripted pilot
inputs. The passing run establishes live MCU-to-host-virtual-plant HIL for this
test, not physical actuation.

## Required work before physical bench/ESC tests

1. Implement and validate a physical IMU and barometer driver behind the
   sensor HAL; verify axes, units, sample timing, calibration, range checks,
   and stale-data behavior on the actual board.
2. Implement a physical actuator/PWM driver behind the actuator HAL with an
   independent hardware arming interlock, immediate disarm/ESTOP behavior,
   safe startup pin states, output limits, and measured PWM timing. Keep
   `FC_MODE_HARDWARE` blocked until these protections exist and pass tests.
3. Repeat the COM5 acceptance sequence after firmware or host changes. Review
   the correlated CSV/JSON and MCU timing distributions; resolve any failsafe,
   deadline, packet-age, or control-response failures before treating the
   changed image as verified.
4. Calibrate the real airframe, sensor alignment, motor order/direction,
   thrust range, battery limits, and controller gains with propulsion
   disconnected, then on a secured bench with qualified supervision and an
   independent emergency stop. Propeller/flight testing requires a separate
   safety review and is not authorized by software test results.

Historical reports may describe earlier board, phone, or plant checks. The
2026-12-11 COM5 acceptance on `frdm_mcxa153_uav.elf` above is the latest live
HIL result; older pre-fix failures remain useful diagnostic evidence but are
superseded for current source behavior. Neither result validates physical
phone integration, ESC outputs, or flight.
