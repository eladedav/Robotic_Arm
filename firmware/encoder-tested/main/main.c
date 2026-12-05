#include "encoder_config.h"
#include "encoder_spi.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <inttypes.h>

static const char *TAG = "encoder_spi";

static void log_diag(const encoder_spi_sample_t *sample)
{
    if (sample->diag_valid) {
        ESP_LOGI(TAG,
                 "diag agc=%u ocf=%d cof=%d comp_low=%d comp_high=%d",
                 sample->agc,
                 sample->ocf,
                 sample->cof,
                 sample->comp_low,
                 sample->comp_high);
    } else {
        ESP_LOGW(TAG, "diag parity error frame=0x%04" PRIx16, sample->diag_frame);
    }

    if (sample->mag_valid) {
        ESP_LOGI(TAG, "magnitude=%" PRIu16, sample->magnitude);
    } else {
        ESP_LOGW(TAG, "magnitude parity error frame=0x%04" PRIx16, sample->mag_frame);
    }
}

static void log_sample(const encoder_spi_sample_t *sample)
{
    switch (sample->status) {
    case ENCODER_SPI_OK:
        ESP_LOGI(TAG,
                 "raw=%" PRIu16 " angle=%.2f deg vel=%.2f deg/s agc=%u mag=%" PRIu16
                 " ocf=%d cof=%d comp_low=%d comp_high=%d",
                 sample->raw_angle,
                 sample->angle_deg,
                 sample->velocity_deg_s,
                 sample->agc,
                 sample->magnitude,
                 sample->ocf,
                 sample->cof,
                 sample->comp_low,
                 sample->comp_high);
        break;
    case ENCODER_SPI_BUS:
        ESP_LOGE(TAG, "SPI transfer failed: %s", esp_err_to_name(sample->bus_err));
        break;
    case ENCODER_SPI_PARITY:
        ESP_LOGW(TAG, "angle parity error frame=0x%04" PRIx16, sample->angle_frame);
        log_diag(sample);
        break;
    case ENCODER_SPI_CHIP:
        ESP_LOGW(TAG,
                 "chip error ef=%d cof=%d raw=%" PRIu16 " frame=0x%04" PRIx16
                 " errfl=0x%04" PRIx16 " parity=%d invalid_cmd=%d framing=%d",
                 sample->error_flag,
                 sample->cof,
                 sample->raw_angle,
                 sample->angle_frame,
                 sample->errfl,
                 sample->parity_error,
                 sample->invalid_command,
                 sample->framing_error);
        if (sample->parity_ok) {
            ESP_LOGW(TAG, "angle not used: %.2f deg", sample->angle_deg);
        }
        log_diag(sample);
        break;
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-C3 AS5048A SPI test");
    ESP_LOGI(TAG, "Confirm the IC marking. The hardware note names AS5048A; the protocol assumes that chip.");
    ESP_LOGI(TAG, "CS GPIO%d  CLK GPIO%d  MOSI GPIO%d  MISO GPIO%d",
             (int)ENCODER_SPI_CS_GPIO,
             (int)ENCODER_SPI_CLK_GPIO,
             (int)ENCODER_SPI_MOSI_GPIO,
             (int)ENCODER_SPI_MISO_GPIO);
    ESP_LOGI(TAG, "SPI mode %d, clock %d Hz. Supply voltage for this PCB is still TBD.",
             ENCODER_SPI_MODE,
             ENCODER_SPI_CLOCK_HZ);

    esp_err_t err = encoder_spi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI start failed: %s", esp_err_to_name(err));
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    while (true) {
        encoder_spi_sample_t sample;
        encoder_spi_read(&sample);
        log_sample(&sample);
        vTaskDelay(pdMS_TO_TICKS(ENCODER_SPI_SAMPLE_PERIOD_MS));
    }
}
