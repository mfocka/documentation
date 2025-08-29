# Motion Algorithms – Release Notes

## Overview
This release introduces an end-to-end motion detection pipeline for a static inclinometer use case, combining ST’s MotionDI with a custom MotionEstimator to produce stable altitude, azimuth, and zenith angles at 104 Hz. It adds threshold-based motion events with validation timing, persistent calibration, structured console output suitable for CSV logging, and console commands for calibration and configuration.

## Release vx.y.z - x = Major, y = Minor, z = bug fix

## Release v1.0.0

### Key Changes & Features
- **Integrated orientation stack**
  - MotionDI used as the primary attitude engine (ENU output, 104 Hz).
  - Custom `MotionEstimator` adds pre-filtering, simple integration and complementary filters, and trust-based fusion for cross-checks.
  - Unified quaternion utilities for relative rotation and Euler extraction.

- **MotionDetection state machine**
  - States: STARTUP → IDLE → CALIBRATING → MONITORING → VALIDATING → (ERROR on faults).
  - Hysteresis-based event clearing and optional rate gating per mode.
  - Periodic drift reset (guarded by angle bounds and state).

- **Event thresholds and validation**
  - Per-axis thresholds for altitude and azimuth (degrees), with hysteresis factor applied for clearing.
  - Validation time window (minutes) accumulates during VALIDATING; event declared on completion.
  - Events: ALTITUDE, AZIMUTH, COMBINED; corresponding hardware alarms are set/cleared.

- **Calibration & persistence**
  - Gyro bias calibrated continuously in MotionDI; bias shared with `MotionEstimator`.
  - Reference quaternion stored to EEPROM; calibration is reloaded on boot and resumes with a settling period.

- **Console & logging**
  - Commands: `ALCAL` (calibrate), `ALTH` (set thresholds in tenths), `TTC` (validation time), `MSTATUS` (status), `PRINTRAW` (debug mask).
  - Structured CSV-like prints: RAW_DATA, ANGLES, QUAT, EVENT, GYRO_BIAS_MDI, CALIBRATION_COMPLETE, REFERENCE, and estimator-specific streams (ANGLES_DI/SI/CO/FU).
  - Accelerometer thread emits `LOGGING_START` with column headers for easy ingestion.

#### Improvements
- Clear WDS→ENU coordinate mapping for IMU inputs before feeding MotionDI/Estimator.
- Trust-weighted fusion and consistency checks between MotionDI and `MotionEstimator` outputs.
- Low-pass prefiltering for accelerometer and gyro streams before fusion.
- Settling delay after reboot to avoid transient angles before MONITORING.

#### Known Issues / Risks
- Periodic reset `_synchronizedEstimatorReset()` currently sets `_reference_quat = _current_quat`; behavior needs a formalized policy.
- `MotionEstimator` fusion/decision logic uses ad‑hoc thresholds and may need refinement for robustness.
- `_validateSensorData()` is stubbed and bad-sample handling remains disabled.
- Debug prints are duplicated across modules; a compile-time–guarded structured logger is preferred.
- Angle mapping and axis semantics (WDS->ENU->Euler) should be fully documented and enforced across modules.

#### Compatibility Notes
- Angles and thresholds are in degrees; thresholds are persisted in EEPROM and applied at boot.
- MotionDI output is configured for ENU; all IMU inputs are mapped WDS->ENU before processing.
- Console output format is stable but intended for tooling consumption; downstream parsers should tolerate additional streams.

#### Dependencies
- ST MotionDI (static libraries/headers under Middlewares/extern as provided in this repo).
- CMSIS-RTOS2, STM32 HAL drivers (CubeH7), and board HAL present in this repository.
- Target sampling rate: 104 Hz (9,615 µs period); timing assumptions are embedded in filters and validation.


