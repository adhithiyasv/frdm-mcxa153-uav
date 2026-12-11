# FRDM-MCXA153 UAV Bringup

## Status

Bare-metal Cortex-M33 flight-control firmware provides numerical control, a virtual 6-DoF HIL plant, binary UART framing, and a browser/mobile touch controller. `FC_MODE=HARDWARE` remains blocked in CMake until independent hardware arming and actuator validation exist.

## Hardware evidence

The flashed `frdm_mcxa153_uav.elf` remains byte-for-byte unchanged and is bound to SHA-256 `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D`. The live COM5 run on 2026-12-11 passed **9/9 checks across 477 samples**:

- 7.56 ms best SYNC RTT; 3.78 ms uncertainty
- 14.04 ms mean host RTT; 14.56 ms p99
- 7.02 ms mean ingress age
- 896 us mean MCU compute; 997 us maximum
- 0.274 m hover error
- disturbance recovery 2.12 deg to 0.44 deg
- `SENSOR_STALE` disarms all motor outputs
- `FC_MODE_HARDWARE` safety block remains active

Detailed evidence: [HIL_VALIDATION_REPORT.md](HIL_VALIDATION_REPORT.md).

## Active host entry points

- `hil_bridge.py --port COM5 --baud 115200`: binary serial bridge, 6-DoF virtual plant, dashboard, and replay support.
- `run_hil_acceptance.py --port COM5 --baud 115200`: repeatable acceptance runner.
- `scripts/probe_live_hil.py --port COM5 --baud 115200`: live binary-protocol diagnostic.
- `dashboard_server.py`: serves `/` and `/controller` over HTTP and WebSocket.
- `dashboard/controller.js`: mobile/touch pilot commands sent as `pilot_cmd`.

The active WebSocket messages are `pilot_cmd`, `pilot_result`, `telemetry`, and `simulation_state`.

## Build

Use the existing VS Code CMake tasks or CMake presets. Do not switch `FC_MODE` to `HARDWARE`; the firmware currently guards that mode as unavailable.

## Test

```powershell
$env:PYTHON_EXE = '<PYTHON_EXE>'
& $env:PYTHON_EXE -m unittest discover -s tests -q
```

The post-cleanup Python suite passes **79 tests**.

## Documentation

- [Binary protocol](protocol.md)
- [HIL validation](HIL_VALIDATION_REPORT.md)
- [Firmware build](FIRMWARE_BUILD_REPORT.md)
- [Flight dynamics](FLIGHT_DYNAMICS_VALIDATION.md)
- [Replay determinism](REPLAY_DETERMINISM_REPORT.md)
- [Timing analysis](TIMING_ANALYSIS.md)
