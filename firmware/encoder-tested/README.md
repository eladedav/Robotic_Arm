# Encoder test (ESP32-C3)

Standalone ESP-IDF project that reads one magnetic absolute encoder over SPI and prints a sample once per second. It is not part of the arm firmware.

The protocol matches an AS5048A because that is the part named on the hardware note. Confirm the package marking before treating the angle as correct. Supply voltage, logic level, pull resistors, magnet size, and air gap are still TBD. This firmware does not drive encoder VDD.

## Wiring

| Signal | GPIO |
|---|---:|
| CS | 7 |
| CLK | 6 |
| MOSI | 5 |
| MISO | 4 |

On a typical ESP32-C3 dev board the silk label D4 is GPIO4. On a Seeed XIAO ESP32-C3, D4 is GPIO6. The pin above is the GPIO number in `main/encoder_config.h`.

SPI is mode 1 (CPOL = 0, CPHA = 1), MSB first, 1 MHz. The angle register is 14-bit: degrees = raw / 16384 × 360. A software zero and a direction invert live in `encoder_config.h` and do not program the chip.

A PWM capture module is in the tree (`encoder_pwm.c`) and is not built. The angle formula for PWM is preliminary and is not a datasheet formula.

## Build and flash

From this folder, with ESP-IDF exported:

```bash
idf.py set-target esp32c3
idf.py -p <PORT> flash monitor
```

Exit the monitor with `Ctrl-]`.

## Serial output

One line per second when a sample is accepted:

```text
raw=<0-16383> angle=<deg> vel=<deg/s> agc=<n> mag=<n> ocf=<0|1> cof=<0|1> comp_low=<0|1> comp_high=<0|1>
```

`ocf` is the offset-compensation-finished bit. On a powered AS5048A it defaults to 1, so a line of all zeros means the chip is not driving MISO (unpowered, no common ground, swapped MOSI/MISO, or the GPIO does not match the board silk). Parity, error-flag, and framing failures are printed on their own lines instead of an angle.
