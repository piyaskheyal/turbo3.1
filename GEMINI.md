# Turbo 3.1 - Line Follower Robot

## Project Overview

Turbo 3.1 is a high-performance Line Follower Robot firmware built using the PlatformIO ecosystem for the ESP32 (ESP32-DOIT-DEVKIT-V1). The project features a modular architecture with a sophisticated menu system for real-time configuration and algorithm selection.

### Key Features
- **Algorithms:**
    - **LHR (Left Hand Rule):** Standard wall/line following logic.
    - **LHRM (Modified Left Hand Rule):** Advanced logic to handle complex intersections (Plus `+` and T-shapes) efficiently without stopping.
- **User Interface:** Interactive OLED menu (using `GEM` and `U8g2` libraries) for selecting speed profiles, calibrating sensors, and choosing algorithms.
- **Hardware Support:**
    - **Sensors:** 11-channel IR sensor array (multiplexed).
    - **Motors:** Dual DC motor control with PID feedback.
    - **Display:** SH1106 128x64 OLED.

## Architecture

The project is structured following PlatformIO conventions:

- **`src/main.cpp`**: The entry point. Initializes hardware (sensors, motors, OLED), sets up the GEM menu, and handles the main application loop.
- **`lib/`**: Contains modularized components:
    - **`LHR/` & `LHRM/`**: Implementation of line-following algorithms.
    - **`SensorArray/`**: Driver for the 11-sensor array, handling multiplexing and analog reading.
    - **`Motor/`**: Motor driver abstraction.
    - **`Config/`**: Configuration structures for PID constants and speed profiles.
    - **`Frames/`**: Bitmap data for UI elements (e.g., car logo).
- **`platformio.ini`**: Project configuration file specifying the board, framework (Arduino), and library dependencies.

## Building and Running

This project uses **PlatformIO**. Ensure you have the PlatformIO Core (CLI) or IDE extension installed.

### Commands
- **Build Firmware:**
  ```bash
  pio run
  ```
- **Upload to ESP32:**
  ```bash
  pio run --target upload
  ```
- **Serial Monitor:**
  ```bash
  pio device monitor
  ```
  *Note: Baud rate is set to 115200.*

- **Run Tests:**
  ```bash
  pio test
  ```

## Development Conventions

- **Hardware Abstraction:** interact with hardware through the classes in `lib/` (e.g., `SensorArray`, `Motor`) rather than direct pin manipulation in `main.cpp` where possible.
- **Configuration:** PID and speed settings are managed via `Config` structs in `main.cpp`. 
- **State Machines:** The algorithms (`LHR`, `LHRM`) use internal state machines (`FOLLOWING`, `TURNING`, `STOPPED`, etc.) to manage robot behavior. Ensure any logic changes respect these states.
- **Menu System:** The UI is event-driven. The main loop delegates key presses to the `GEM` library when the menu is active.

## Key Files
- `platformio.ini`: Dependency and board configuration.
- `src/main.cpp`: Main logic and menu definitions.
- `lib/LHRM/LHRM.cpp`: "Modified Left Hand Rule" logic, including intersection handling.
- `lib/Config/Config.h`: Definition of the configuration structure.
