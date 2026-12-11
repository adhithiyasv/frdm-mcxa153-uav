# Firmware Build Report

**Date:** 2026-12-11  
**Target:** FRDM-MCXA153 (`frdmmcxa153`), `frdm_mcxa153_uav`  
**Mode:** `FC_MODE=HIL`  
**Result:** **PASS — clean HIL build, flash/verify, and live COM5 acceptance**

## Commands and build environment

The MCUXpresso SDK, ARM GNU toolchain and MCUX Python environment were selected
through environment variables:

```powershell
$env:MCUX_SDK_ROOT = '<MCUX_SDK_ROOT>'
$env:ARMGCC_DIR = '<ARMGCC_DIR>'
$env:PYTHON_EXE = '<PYTHON_EXE>'
$env:MCUX_VENV_PATH = Split-Path -Parent $env:PYTHON_EXE
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav --clean-first
```

Both CMake commands completed successfully. The clean build compiled and linked
40 build actions with GNU Arm Embedded 14.2.1, CMake 3.30.0 and Ninja 1.13.2.
There were **zero C compiler warnings and zero C compiler errors**. The generated
`debug/CMakeCache.txt` is configured with `FC_MODE=HIL`.

## Artifacts and resource use

| Artifact / region | Result |
|---|---:|
| `debug/frdm_mcxa153_uav.elf` | 356,364 bytes |
| ELF SHA-256 | `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D` |
| `debug/frdm_mcxa153_uav.bin` | 66,852 bytes |
| Interrupt region | 384 / 512 bytes (75.00%) |
| Text region | 65,880 / 130,560 bytes (50.46%) |
| Data region | 5,200 / 24,576 bytes (21.16%) |

## Verification boundary

`debug/frdm_mcxa153_uav.elf` (SHA-256
`56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D`) was
flashed and passed live COM5 HIL acceptance on 2026-12-11: **9/9 checks, 477
telemetry samples**, schema `frdm-mcxa153-uav-hil-acceptance-v1`. Summary
values: best SYNC RTT **7.56 ms** (uncertainty
**3.78 ms**), host RTT **14.04 ms mean / 14.56 ms p99**, MCU packet ingress
age **7.02 ms mean**, MCU control compute **896 us mean / 997 us max**, hover
final mean **0.274294 m**, and disturbance recovery **2.12° peak to 0.44°
final mean absolute roll**. The `SENSOR_STALE` failsafe disarmed with motor
outputs `[0, 0, 0, 0]`. Input was scripted and onboard IMU/barometer data were
simulated; physical actuator outputs remained disabled. The Python 3.12 venv
suite passed all **79 tests**. CMake's `FC_MODE=HARDWARE` negative guard also
failed as expected with the explicit physical-sensors/actuator-PWM/independent-
arming-interlock block. See `HIL_VALIDATION_REPORT.md` for timing caveats and
the complete evidence boundary.

This verifies the compiled HIL firmware and its live MCU-to-host-virtual-plant
path. It does not validate physical phone sensors, physical IMU/barometer
drivers, ESC/motor outputs, or flight. `FC_MODE_HARDWARE` remains blocked.
