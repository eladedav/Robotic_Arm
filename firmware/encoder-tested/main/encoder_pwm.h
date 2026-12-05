#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    ENCODER_PWM_OK = 0,
    ENCODER_PWM_MISSING,
    ENCODER_PWM_INVALID,
} encoder_pwm_status_t;

typedef struct {
    encoder_pwm_status_t status;
    uint32_t high_us;
    uint32_t low_us;
    uint32_t age_ms;
    float frequency_hz;
    float duty_percent;
    float angle_deg;
    bool ever_seen;
} encoder_pwm_sample_t;

/* Capture PWM on ENCODER_PWM_GPIO. Safe to call once from app_main. */
esp_err_t encoder_pwm_start(void);

/* Latest completed period, or a missing/invalid status if that period is unusable. */
void encoder_pwm_read(encoder_pwm_sample_t *sample);
