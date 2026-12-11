# HIL Timing Analysis

**Date:** 2026-11-11  
**Live timing result:** **Not measured; no MCU serial device was available.**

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

## Gaps and acceptance status

There is no collected live UART latency, packet age, MCU processing duration,
MCU loop jitter, packet-loss rate, or deadline-miss count. In particular,
cross-device one-way latency requires synchronized clocks or a separate
hardware measurement arrangement; the current bridge does not supply that.

No HIL timing acceptance thresholds were provided in the project specification
for p95/p99 latency, packet age, jitter, or missed deadlines. Therefore this
analysis reports measured quantities and limitations but does not invent a
pass threshold. Live timing acceptance remains **not tested**.
