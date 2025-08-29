### How to Use the Motion Pipeline

This guide explains how raw IMU samples flow through preprocessing and fusion to produce altitude, azimuth, and zenith angles, and how thresholded motion events are raised and cleared.

#### Relevant Components
- `app/thread/accelerometer_thread.cpp`: Reads IMU FIFO, converts to engineering units, timestamps samples, and calls `motionDetection.processData(...)`. It also prints structured logs and manages simple event capture for raw pretrigger buffers.
- `app/src/motion_algorithms/motion_detection.*`: State machine, interface to ST MotionDI, thresholding/validation, hysteresis clearing, event signaling, and angle derivation relative to a reference quaternion.
- `app/src/motion_algorithms/motion_estimator.*`: Preprocessing filters, simple integration and complementary filters, trust-based fusion and cross-checks, bias handling, and synchronized resets.
- `app/src/motion_algorithms/quaternion.*`: Quaternion operations, relative rotations, and Euler conversion.
- `app/src/commands*.cpp`: Console commands for calibration and configuration; status and debug outputs.

### Data Flow
1) Sampling and buffering (Accelerometer thread)
   - Reads IMU FIFO blocks at 104 Hz (approx. 9,615 µs period).
   - Copies accel (mg) and gyro (dps) samples into `MotionSensorData` and marks validity.
   - Computes timestamp in microseconds via sample counter; also polls/prints IMU temperature periodically.
   - Calls `motionDetection.processData(sensor_data, timestamp, fifo_index)` once per sample.

2) Coordinate mapping and preprocessing (MotionDetection)
   - Maps incoming data from WDS to ENU using `_convertWDStoENU()`.
   - MotionDI is updated via `MotionDI_update(...)` with ENU accel (g) and gyro (dps).
   - `MotionEstimator` receives ENU accel/gyro; before fusion it applies a single-pole low-pass to both signals.

3) Orientation estimation
   - MotionDI outputs `quaternion[w,x,y,z]` (ENU frame). MotionDetection stores `_current_quat` and computes relative rotation to `_reference_quat` (set during calibration) to derive Euler angles.
   - Euler mapping here uses a simple identity mapping for horizontal coordinates: yaw→azimuth, pitch->altitude, roll->zenith. Angles are clamped to positive domains for motion detection (yaw/pitch in [0,180], roll in [0,90]).

4) MotionEstimator fusion
   - Filters:
     - Simple filter: integrates gyro to estimate yaw/pitch/roll; normalized to +-180 then mapped to [0,180].
     - Complementary filter: uses accelerometer-derived tilt for pitch/roll blended with gyro integration (gain `alpha`, default ~0.88 from config).
     - Preprocessing low-pass (alpha~0.232) smooths accelerometer/gyro channels before the two filters.
   - Fusion logic:
     - Yaw (azimuth): primarily simple filter; blends toward complementary output on large disagreements.
     - Pitch/Roll (altitude/zenith): primarily complementary outputs to reduce drift, with sanity checks against previous values.
   - Trust-based fusion: `updateCompleteEulerAngles()` mixes MotionDI-derived Euler angles with estimator history using per-axis trust weights; conservative on disagreement.

5) Final angles and publishing
   - MotionDetection updates `_last_result.{altitude,azimuth,zenith}` each sample in MONITORING/VALIDATING.
   - Sensor abstractions `ALTITUDE_DEV` and `AZIMUTH_DEV` get updated with tenths-of-degrees for downstream consumers.

### Calibration and Reference
- Start calibration via console: `ALCAL`.
  - MotionDI continuous calibration is reset; MotionEstimator collects `calibration_samples` and sets biases.
  - MotionEstimator starts calibrating and setting new biases on accelerometer and gyroscope readings.
  - When sufficient samples and quality are reached (or timeout), `_reference_quat` is captured from current MotionDI quaternion and saved to EEPROM along with gyro bias.
  - On reboot, `loadCalibrationData()` restores reference/bias and runs a short STARTUP settling phase before MONITORING.

### Thresholds, Validation, and Events
- Configure thresholds with `ALTH <altitude_tenths> <azimuth_tenths>`; values persist in EEPROM and apply immediately.
- Configure validation time with `TTC <minutes>`; during VALIDATING, accumulated time must meet this requirement to raise an event.
- Detection flow:
  1. In MONITORING, `_checkMotionThresholdsWithMode()` compares current absolute angles against thresholds; optional rate gating can require rapid changes depending on mode.
  2. If exceeded, transition to VALIDATING and reset the validation accumulator.
  3. If the signal falls back within hysteresis (`threshold * 0.8`), VALIDATING is canceled and state returns to MONITORING.
  4. When accumulated validation time is complete and angles still exceed thresholds, an event is emitted: ALTITUDE, AZIMUTH, or COMBINED. Hardware alarms are set accordingly.
  5. Events are marked active and subsequently cleared when signals recede below hysteresis. Clears emit corresponding logs and clear hardware alarms.

### Modes
- Operation modes affect rate gating and drift logic:
  - __THRESHOLD_ONLY__: Treat thresholds as rate gates (requires per-sample rate > configured deg/s) to qualify.
  - __ALTITUDE_DRIFT__: Enable drift-based detection for altitude; standard thresholding for azimuth.
  - __FULL_DRIFT__: Enable drift-based detection on both axes.
  - __DEBUG__: Enables all debug streams.

**NOTE:** only __THRESHOLD_ONLY__ is fully implemented for version 1.0.0.

### Console and Logs
- Commands:
  - `ALCAL` — start calibration.
  - `ALTH <alt_tenths> <az_tenths>` — set thresholds in tenths of degrees.
  - `TTC <minutes>` — set validation time window.
  - `MSTATUS` — print current state, angles, thresholds, and event status.
  - `PRINTRAW <mask>` — enable/disable debug streams via bitmask.
- Streams (selected): `RAW_DATA`, `ANGLES`, `QUAT`, `EVENT`, `GYRO_BIAS_MDI`, `CALIBRATION_COMPLETE`, `REFERENCE`, plus `ANGLES_DI`, `ANGLES_SI`, `ANGLES_CO`, `ANGLES_FU` from the estimator path.
- The accelerometer thread prints `LOGGING_START` with CSV headers; data can be ingested by a serial logger or the provided console tools.

### Resets and Drift Handling
- Periodic estimator drift reset: after a fixed interval, if angles are small (< 10°) and no events are active in MONITORING, `_synchronizedEstimatorReset()` resets filter states and aligns estimator reference to current MotionDI.
- Known caveat: this currently sets `_reference_quat` to `_current_quat`; refine policy as noted in TODOs.

### Integration Notes
- Sampling must remain at 104 Hz; filters assume `dt = 1/104`.
- All IMU data must be mapped WDS→ENU before fusion.
- Thresholds and validation time are persisted in EEPROM; ensure `DebugModuleThread` flash save signaling is active when writing.

### Quick Start
1) Flash firmware; open console.
2) Start logging in accelerometer thread automatically; or use console to toggle debug masks as needed (`63` or `127` are most used for testing).
3) Run `ALCAL`; keep device still for the required period.
4) Set thresholds `ALTH 50 100` (5.0°, 10.0°) and validation time `TTC 240` (e.g., 4 hours).
5) Monitor with `MSTATUS`; watch for `EVENT` streams and ANGLES updates.


