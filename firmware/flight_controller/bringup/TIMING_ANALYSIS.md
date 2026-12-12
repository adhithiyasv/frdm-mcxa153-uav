# HIL Timing Analysis

**Date:** 2026-12-13
**Live timing result:** **Retained live COM5 evidence exists for 2026-12-11; no current live rerun was performed in this audit.**

## What the bridge measures

The HIL bridge targets 500 Hz fixed-step physics, 100 Hz virtual IMU
transmission, up to 50 Hz pilot setpoints and 30 Hz dashboard publication.
Its timing monitor records:

- Host monotonic physics-step start intervals and execution duration.
- Sensor frame TX timestamps after the host `serial.write` call returns.
- Scheduler resets and skipped fixed steps.
- Host-side time from just before a sensor serial write until matching motor
  telemetry is decoded.
- `mcu_age_ms`, which is time since the most recently received telemetry.

These are not all the same "latency." The reported sensor-to-response RTT
includes host queueing/dispatch, serial transport and MCU response, and ends
when the host decodes the telemetry. It is not UART wire-completion time,
one-way sensor delivery latency, or MCU-only processing time. `mcu_age_ms` is
telemetry recency, not sensor-packet age at MCU ingress.

## Measurements collected

| Measurement | Conditions | Result | Interpretation |
|---|---|---:|---|
| Physics execution benchmark | 3,000 immediate `VirtualQuadcopter.step` calls on this Windows host; unpaced; default plant | Mean `0.1461 ms`; p95 `0.2423 ms`; max `1.1329 ms`; throughput `6,845.1 steps/s` | Offline Python plant throughput only. This does not include scheduled waiting, UART, bridge queues, MCU execution, dashboard, or host load under live HIL. |
| Physics rate / jitter / overrun monitor | Explicit unit-test timestamps, not observed clocks | `333.33 Hz`, max jitter `1.5 ms`, 1 overrun, 1 deadline miss | Confirms monitor arithmetic and degraded classification only. |
| Sensor TX-rate monitor | Explicit unit-test timestamps 10 ms apart | `100 Hz` | Confirms rate calculation, not physical transmission rate. |
| RTT distribution monitor | Explicit unit-test samples `2, 4, 8 ms` | Mean `4.667 ms`; p95 `8 ms` | Confirms arithmetic only; no RTT sample from a board was collected. |
| Scheduler-loss monitor | Explicit unit-test reset, 3 skipped steps | 1 reset, 3 skipped steps, degraded | Confirms skip accounting only. |
| MCU telemetry age / sensor packet age | No live board or packets | N/A | No packet-age distribution can be reported. |
| Live deadline misses / jitter | No live scheduler session | N/A | No real-time claim can be made. |

The timing monitor tests use deterministic event times and assert that
overruns, deadline misses and resets mark the run degraded. Those test values
must not be copied as HIL measurements.

## Retained COM5 deadline-miss forensics

The 2026-12-11 live CSV contains 477 samples with a control-period distribution
of 12,883 to 24,792 us and 316 increases in the MCU deadline-miss counter.
The miss counter changed from 0 to 316 in exactly 316 one-count increments;
3455 consecutive sample deltas were 0. Miss-event spacing from host monotonic
timestamps had a median 15.313 ms, p95 44.815 ms, and maximum 220.617 ms.

| Stage | Miss-count increase |
|---|---:|
| Neutral calibration | 0 |
| Arm/hover | 0 |
| Altitude-hold hover | 26 |
| Positive roll step/recovery | 65 |
| Forward pitch step/recovery | 100 |
| Simulated disturbance | 25 |
| Disturbance recovery | 100 |
| Pilot timeout / shutdown | 0 |

The primary bottleneck for the 316 live misses cannot be assigned to a single
MCU instruction path from this evidence alone. The accepted HIL result shows
host/USB scheduling and 10 ms sensor exchange intersecting MCU polling/telemetry
work. The strongest current evidence separates:

- **MCU compute:** `update_hil_motors` averaged 896.266 us and peaked 997 us.
- **HIL transport/polling:** 477 host RTT values averaged 14.037 ms; MCU ingress
  age was estimated at 7.015 ms mean from serial-exchange midpoints.
- **Deadline misses:** the 15 ms MCU control deadline counter reached 316,
  so the run does not establish a hard real-time guarantee.

The existing `frdm_mcxa153_uav.c` main loop polls UART and performs
printf/snprintf formatting and binary telemetry encoding on the main loop.
`uart.c` performs byte reads/writes and diagnostics; `system_time.c` supplies
cycle-counter inputs. A safe Phase 2 architecture should use a fixed-rate
hardware timer ISR for control scheduling and DMA-backed SPI/I2C/UART transfers,
with bounded ISR work and queue-based nonblocking telemetry publication.

## Gaps and acceptance status

There is no collected live UART latency, packet age, MCU processing duration,
MCU loop jitter, packet-loss rate, or deadline-miss count. In particular,
cross-device one-way latency requires synchronized clocks or a separate
hardware measurement arrangement; the current bridge does not supply that.

No HIL timing acceptance thresholds were provided in the project specification
for p95/p99 latency, packet age, jitter, or missed deadlines. Therefore this
analysis reports measured quantities and limitations but does not invent a
pass threshold. Live timing acceptance remains **not tested**.
