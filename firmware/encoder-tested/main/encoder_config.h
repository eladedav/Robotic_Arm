#pragma once

#include "driver/gpio.h"

/*
 * Standalone encoder test. The active path is SPI.
 *
 * The hardware note names an AS5048A. This firmware speaks that chip's SPI
 * protocol. Confirm the package marking before trusting the angle.
 *
 * Still TBD on this PCB: supply voltage, logic level, external pull resistors,
 * magnet size and air gap. The firmware does not drive VDD.
 */

/* Proposed PWM wire. Confirm this pin on the ESP32-C3 board in use. */
#define ENCODER_PWM_GPIO              GPIO_NUM_4

/* No internal pull. External pull is TBD. */
#define ENCODER_PWM_PULL_UP           GPIO_PULLUP_DISABLE
#define ENCODER_PWM_PULL_DOWN         GPIO_PULLDOWN_DISABLE

/* How often app_main prints a sample. */
#define ENCODER_PWM_REPORT_PERIOD_MS  100

/*
 * Test threshold only, not a datasheet limit.
 * Before a period has been measured, no edge for this long is "signal missing".
 * After a period is known, the timeout grows to three measured periods when
 * that is longer, so a slow PWM is not reported missing in the middle of a pulse.
 */
#define ENCODER_PWM_MISSING_TIMEOUT_US  (100 * 1000)
#define ENCODER_PWM_MISSING_PERIODS     3

/*
 * Preliminary, not a datasheet formula:
 *   angle_deg = 360 * T_high / (T_high + T_low)
 * Replace this once the manufacturer's PWM encoding is known.
 */

/* SPI wiring from the bring-up notes. Confirm against the ESP32-C3 board. */
#define ENCODER_SPI_CS_GPIO           GPIO_NUM_7
#define ENCODER_SPI_CLK_GPIO          GPIO_NUM_6
#define ENCODER_SPI_MOSI_GPIO         GPIO_NUM_5
#define ENCODER_SPI_MISO_GPIO         GPIO_NUM_4

/*
 * AS5048A samples MOSI on the falling clock edge (SPI mode 1).
 * Datasheet minimum clock period is 100 ns (10 MHz). 1 MHz is the test rate.
 */
#define ENCODER_SPI_MODE              1
#define ENCODER_SPI_CLOCK_HZ          (1 * 1000 * 1000)

/* How often app_main prints a sample. */
#define ENCODER_SPI_SAMPLE_PERIOD_MS  1000

/* Software zero and direction. These do not program the chip. */
#define ENCODER_SPI_INVERT_DIRECTION  0
#define ENCODER_SPI_ZERO_DEG          0.0f
