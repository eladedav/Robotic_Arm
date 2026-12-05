# Robotic Arm

One repository for the arm: ESP firmware, the NEMA 17 driver board, and the desktop control app.

| Folder | What it is |
|---|---|
| [`firmware/`](firmware/README.md) | ESP32 firmware for the 4-axis arm (HTTP control) |
| [`firmware/encoder-tested/`](firmware/encoder-tested/README.md) | Standalone ESP32-C3 magnetic-encoder test |
| [`Hardware/`](Hardware/README.md) | KiCad project for the joint driver board |
| [`Robotic_gui/`](Robotic_gui/README.md) | PySide6 desktop app and the robot URDF |

Each firmware folder is its own ESP-IDF project, with its own target and `sdkconfig`. Build them from inside that folder, not from the repository root.
