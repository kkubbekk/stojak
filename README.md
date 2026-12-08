# ESP32 Dual-Axis Camera Tracker

Embedded C++17 firmware (ESP-IDF v5.1.2) for a dual-axis target-tracking camera stand.  
Receives real-time YOLO bounding-box error offsets and GPS fallback coordinates over BLE (NimBLE), driving a stepper motor (X-axis via TMC2209) and a PWM servo (Y-axis).

## Architecture

* **Decoupled Core Logic (`components/tracker_core`)** – Pure C++17 tracking state machine (`WAIT_FOR_CALIB`, `TRACKING`, `LOST_VISSION`, `ERROR`), deadzone filtering, communication timeout detection, and GPS azimuth calculation behind an `Iaxis` hardware abstraction interface. Builds both as an ESP-IDF component and a standard host CMake library.
* **Hardware Layer (`main/`)** – FreeRTOS control loop, NimBLE GATT service (`components/esp-nimble-cpp`), timer-ISR stepper pulse generator with PD velocity control, TMC2209 UART driver with CRC8, and bounded PWM servo (`20°–160°`).
* **Host-Side Unit Tests (`tests/`)** – GoogleTest suite verifying state transitions, edge cases, and axis commands on PC using a mock `Iaxis` implementation.
* **CI/CD (`.github/workflows/`)** – Automated CMake/CTest unit-test pipeline on `main` and containerized (`espressif/idf:v5.1.2`) firmware release builds on `v*.*.*` tags.

## Build & Run

### Unit Tests (PC)
```bash
cmake -S tests -B build_tests && cmake --build build_tests && ctest --test-dir build_tests --output-on-failure
```

### ESP32 Firmware (ESP-IDF v5.1.2)
```bash
source ~/esp/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```
