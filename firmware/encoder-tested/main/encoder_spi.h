#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    ENCODER_SPI_OK = 0,
    ENCODER_SPI_BUS,
    ENCODER_SPI_PARITY,
    ENCODER_SPI_CHIP,
} encoder_spi_status_t;

typedef struct {
    encoder_spi_status_t status;
    esp_err_t bus_err;
    uint16_t raw_angle;
    uint16_t angle_frame;
    uint16_t diag_frame;
    uint16_t mag_frame;
    uint16_t errfl;
    float raw_deg;
    float angle_deg;
    float velocity_deg_s;
    bool angle_valid;
    bool parity_ok;
    bool error_flag;
    bool parity_error;
    bool invalid_command;
    bool framing_error;
    bool diag_valid;
    uint8_t agc;
    bool ocf;
    bool cof;
    bool comp_low;
    bool comp_high;
    bool mag_valid;
    uint16_t magnitude;
} encoder_spi_sample_t;

esp_err_t encoder_spi_start(void);
esp_err_t encoder_spi_read(encoder_spi_sample_t *sample);
