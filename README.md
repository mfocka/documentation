### Motion Detection Overview

#### Purpose
Firmware for a motion/orientation detection pipeline on STM32H7 hardware, producing altitude/azimuth/zenith angles and thresholded motion events. It combines ST MotionDI with a custom MotionEstimator and integrates with system threads, HAL drivers, and EEPROM-backed configuration.

#### Structure (selected)
- `app/`
  - `src/motion_algorithms/`: MotionDI interface, custom `MotionEstimator`, quaternion utilities, and documentation.
  - `src/commands*.cpp`: Console command implementations to control calibration, thresholds, validation time, and debug output.
  - `thread/accelerometer_thread.cpp`: Sensor polling, FIFO handling, and data path feeding `MotionDetection` at 104 Hz; CSV logging.
  - `hw/`, `Middlewares/`, `rtx_config/`: Board support, ST libraries, and RTOS configuration.
- `bl/`: Bootloader.
- `cube/`: STM32Cube projects and HAL drivers.
- `extern/`, `hapi/`: External libraries/utilities and hardware abstraction.
- `unitTest/`: CppUTest-based tests.

#### Build & Environment
- Toolchain: ARM GCC (or STM32CubeIDE), CMSIS-RTOS2, STM32 HAL for H723/H725.
- Sampling/timing assumptions: 104 Hz IMU (9,615 µs period) baked into filters and validation.
- Typical steps (GNU Make):
  1. Ensure toolchain and Cube HAL packages are installed.
  2. From repo root, build target with `make` (see top-level `Makefile`, `project.mk`).
  3. Flash via J-Link scripts in `app/program.jlink` or production scripts under `tools/` (or simply use CUBE Programmer application)

#### Runtime Controls
- Console commands (examples): `ALCAL`, `ALTH <alt_tenths> <az_tenths>`, `TTC <minutes>`, `MSTATUS`, `PRINTRAW <mask>`.
- CSV-like logs: `RAW_DATA`, `ANGLES`, `QUAT`, `EVENT`, `GYRO_BIAS_MDI`, `REFERENCE`, `CALIBRATION_COMPLETE`, and estimator streams.

See `how_to_use.md` for an in-depth data-flow guide and API references.