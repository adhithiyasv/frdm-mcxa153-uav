# Hardware Safety Gate

## Status

`FC_MODE=HARDWARE` remains blocked until every exit criterion below has evidence.

## Independent inhibit

An independent, fail-safe actuator inhibit must not depend only on MCU software state.

- Propulsion PWM remains low or disabled from reset through boot.
- Startup establishes a known disarmed state.
- ESTOP removes actuator drive through a non-MCU-only circuit or safety controller.
- MCU reset, hang, UART loss, watchdog, brownout, and latch-reset faults reach a disarmed state.
- The inhibit state is observable without rotating machinery.
- Connector or single-wire failure fails toward disarmed.

J14 is an arming request on P3_15 only. It is not an independent inhibit.

## Bring-up

- Verify ground and rail polarity with motors disconnected.
- Verify USB/UBEC interaction and battery-divider limits.
- Verify sensor interfaces before actuator drive is enabled.
- Verify startup pin states with ESC outputs disconnected.
- Verify neutral PWM, deadband, limits, and ESTOP behavior with no propellers.
- Test UART loss, brownout, stale sensor data, and watchdog behavior.

## Exit criteria

Hardware mode may be enabled only when:

- real IMU and barometer drivers pass sanity tests;
- actuator PWM startup, neutral, limits, and emergency timing are measured;
- independent inhibit and ESTOP pass fault injection;
- sensor and PWM behavior is recorded against independent instruments;
- battery/current/temperature limits are configured;
- no propellers are used for initial validation;
- the shield assembly and rail measurements match the selected fabrication revision; and
- code review and safety review approve the exact hardware-mode image.
