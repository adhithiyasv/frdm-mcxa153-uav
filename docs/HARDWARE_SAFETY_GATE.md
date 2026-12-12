# Hardware Safety Gate

## Status

**P0 / BLOCKED.** The repository must not remove the CMake `FC_MODE=HARDWARE` failure guard until every exit criterion below is evidence-backed.

## Independent hardware arming and ESTOP inhibit

The minimum design requirement is an independent, fail-safe actuator inhibit that does not depend only on MCU software state.

1. Propulsion PWM lines remain low or disabled from reset through boot.
2. A hardwired arming switch or controller holds a known disarmed state at power-up.
3. ESTOP removes actuator drive through a non-MCU-only circuit or a safety MCU/watchdog.
4. MCU reset, MCU hang, UART loss, watchdog timeout, brownout, and latch-reset faults all produce a disarmed/zero-output state.
5. The independent circuit has an observable state that can be probed without rotating machinery.
6. The inhibit is fail-safe on connector loss, switch loss, or single-wire failure.

## Software-to-hardware bring-up checklist

- Verify ground topology and power rail polarity without motors.
- Verify USB/UBEC interaction and battery-divider limits.
- Verify every sensor interface with the MCU in no-actuator mode.
- Verify startup pin states with the ESC outputs disconnected.
- Verify neutral PWM, deadband, and maximum-limit behavior with no propellers.
- Verify software ESTOP and independent ESTOP both zero actuator outputs.
- Verify loss of UART/heartbeat, brownout, sensor stale, and watchdog behavior.
- Verify ESC throttle arming procedures with the shield and ESC documentation.

## Required exit criteria

The hardware gate may be removed only when all are true:

- physical IMU and barometer drivers are implemented and sanity-tested;
- actuator PWM is implemented with measured startup, neutral, limit, and emergency timing;
- independent hardware inhibit and ESTOP have passed scripted fault injection;
- sensor and PWM behavior is recorded against independent instruments;
- battery/current/temperature limits are configured and documented;
- no propellers are used for initial validation;
- the shield assembly and rail measurements match the selected fabrication revision; and
- code review and safety review approve the exact hardware-mode image.
