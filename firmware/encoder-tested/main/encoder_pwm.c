#include "encoder_pwm.h"

#include "encoder_config.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

typedef struct {
    bool primed;
    bool saw_high;
    bool have_period;
    bool ever_seen;
    bool missed_edge;
    int last_level;
    int64_t last_edge_us;
    int64_t period_end_us;
    uint32_t pending_high_us;
    uint32_t high_us;
    uint32_t low_us;
} encoder_pwm_state_t;

static encoder_pwm_state_t s_state;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void encoder_pwm_isr(void *arg)
{
    (void)arg;

    const int level = gpio_get_level(ENCODER_PWM_GPIO);
    const int64_t now = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&s_mux);

    if (!s_state.primed) {
        s_state.primed = true;
        s_state.last_level = level;
        s_state.last_edge_us = now;
        portEXIT_CRITICAL_ISR(&s_mux);
        return;
    }

    const int64_t dt = now - s_state.last_edge_us;
    const bool opposite = (level != s_state.last_level);

    if (!opposite || dt <= 0 || dt > UINT32_MAX) {
        /* Same level twice means an edge was missed. Drop the open period. */
        s_state.missed_edge = true;
        s_state.have_period = false;
        s_state.saw_high = false;
    } else if (s_state.last_level == 1) {
        /* Falling edge closes the HIGH interval. Hold it until LOW closes. */
        s_state.pending_high_us = (uint32_t)dt;
        s_state.saw_high = true;
    } else if (s_state.saw_high) {
        /* Rising edge closes LOW. Publish this pair only; do not mix in an older half. */
        s_state.high_us = s_state.pending_high_us;
        s_state.low_us = (uint32_t)dt;
        s_state.have_period = true;
        s_state.ever_seen = true;
        s_state.missed_edge = false;
        s_state.saw_high = false;
        s_state.period_end_us = now;
    }

    s_state.last_level = level;
    s_state.last_edge_us = now;

    portEXIT_CRITICAL_ISR(&s_mux);
}

esp_err_t encoder_pwm_start(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << ENCODER_PWM_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = ENCODER_PWM_PULL_UP,
        .pull_down_en = ENCODER_PWM_PULL_DOWN,
        .intr_type = GPIO_INTR_ANYEDGE,
    };

    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    return gpio_isr_handler_add(ENCODER_PWM_GPIO, encoder_pwm_isr, NULL);
}

void encoder_pwm_read(encoder_pwm_sample_t *sample)
{
    encoder_pwm_state_t snap;
    const int64_t now = esp_timer_get_time();

    portENTER_CRITICAL(&s_mux);
    snap = s_state;
    portEXIT_CRITICAL(&s_mux);

    sample->high_us = snap.high_us;
    sample->low_us = snap.low_us;
    sample->frequency_hz = 0.0f;
    sample->duty_percent = 0.0f;
    sample->angle_deg = 0.0f;
    sample->age_ms = 0;
    sample->ever_seen = snap.ever_seen;

    int64_t missing_after_us = ENCODER_PWM_MISSING_TIMEOUT_US;
    if (snap.have_period) {
        const int64_t adaptive_us = ((int64_t)snap.high_us + (int64_t)snap.low_us) * ENCODER_PWM_MISSING_PERIODS;
        if (adaptive_us > missing_after_us) {
            missing_after_us = adaptive_us;
        }
    }

    const int64_t edge_age_us = snap.primed ? (now - snap.last_edge_us) : INT64_MAX;
    if (!snap.primed || edge_age_us < 0 || edge_age_us > missing_after_us) {
        sample->status = ENCODER_PWM_MISSING;
        if (edge_age_us > 0 && edge_age_us < INT64_MAX) {
            sample->age_ms = (uint32_t)(edge_age_us / 1000);
        }
        return;
    }

    if (snap.missed_edge) {
        sample->status = ENCODER_PWM_INVALID;
        return;
    }

    if (!snap.have_period) {
        sample->status = ENCODER_PWM_MISSING;
        return;
    }

    const uint64_t period_us = (uint64_t)snap.high_us + snap.low_us;
    if (period_us == 0 || snap.high_us == 0 || snap.low_us == 0) {
        sample->status = ENCODER_PWM_INVALID;
        return;
    }

    const int64_t period_age_us = now - snap.period_end_us;
    sample->status = ENCODER_PWM_OK;
    sample->age_ms = (period_age_us > 0) ? (uint32_t)(period_age_us / 1000) : 0;
    sample->frequency_hz = 1000000.0f / (float)period_us;
    sample->duty_percent = (100.0f * (float)snap.high_us) / (float)period_us;
    sample->angle_deg = (360.0f * (float)snap.high_us) / (float)period_us;
}
