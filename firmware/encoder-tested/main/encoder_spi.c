#include "encoder_spi.h"

#include "encoder_config.h"

#include <inttypes.h>

#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "encoder_spi";

/* Datasheet NOP is a 16-bit dummy of 0x0000, not a read of address 0. */
#define AS5048A_CMD_NOP     0x0000
#define AS5048A_REG_ERRFL   0x0001
#define AS5048A_REG_DIAG    0x3FFD
#define AS5048A_REG_MAG     0x3FFE
#define AS5048A_REG_ANGLE   0x3FFF

#define AS5048A_COUNTS      16384
#define AS5048A_ERR_PARITY  (1u << 2)
#define AS5048A_ERR_COMMAND (1u << 1)
#define AS5048A_ERR_FRAME   (1u << 0)

/* CSn must stay high for at least 350 ns between 16-bit frames. */
#define AS5048A_CS_HIGH_US  2

static spi_device_handle_t s_dev;
static bool s_have_last;
static float s_last_angle_deg;
static int64_t s_last_us;

static uint16_t with_even_parity(uint16_t word)
{
    uint16_t bits = word & 0x7FFF;
    uint16_t folded = bits;

    folded ^= folded >> 8;
    folded ^= folded >> 4;
    folded ^= folded >> 2;
    folded ^= folded >> 1;
    if (folded & 1u) {
        bits |= 0x8000;
    }
    return bits;
}

static bool even_parity_ok(uint16_t word)
{
    uint16_t folded = word;

    folded ^= folded >> 8;
    folded ^= folded >> 4;
    folded ^= folded >> 2;
    folded ^= folded >> 1;
    return (folded & 1u) == 0;
}

static uint16_t read_command(uint16_t address)
{
    return with_even_parity((uint16_t)(0x4000 | (address & 0x3FFF)));
}

static float wrap360(float degrees)
{
    while (degrees < 0.0f) {
        degrees += 360.0f;
    }
    while (degrees >= 360.0f) {
        degrees -= 360.0f;
    }
    return degrees;
}

static float apply_zero_and_direction(float raw_deg)
{
    float angle = raw_deg;

    if (ENCODER_SPI_INVERT_DIRECTION) {
        angle = wrap360(360.0f - angle);
    }
    return wrap360(angle - ENCODER_SPI_ZERO_DEG);
}

static esp_err_t transfer(uint16_t tx, uint16_t *rx)
{
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 16,
    };

    transaction.tx_data[0] = (uint8_t)(tx >> 8);
    transaction.tx_data[1] = (uint8_t)(tx & 0xFF);

    esp_err_t err = spi_device_transmit(s_dev, &transaction);
    if (err != ESP_OK) {
        return err;
    }

    *rx = (uint16_t)(((uint16_t)transaction.rx_data[0] << 8) | transaction.rx_data[1]);
    esp_rom_delay_us(AS5048A_CS_HIGH_US);
    return ESP_OK;
}

static void parse_frame(uint16_t frame, bool *parity_ok, bool *error_flag, uint16_t *data)
{
    *parity_ok = even_parity_ok(frame);
    *error_flag = (frame & 0x4000) != 0;
    *data = frame & 0x3FFF;
}

esp_err_t encoder_spi_start(void)
{
    /* Known AS5048A command words. A mismatch means the parity helper is wrong. */
    const uint16_t angle_cmd = read_command(AS5048A_REG_ANGLE);
    const uint16_t diag_cmd = read_command(AS5048A_REG_DIAG);
    const uint16_t mag_cmd = read_command(AS5048A_REG_MAG);
    const uint16_t errfl_cmd = read_command(AS5048A_REG_ERRFL);
    const uint16_t nop_cmd = AS5048A_CMD_NOP;
    if (angle_cmd != 0xFFFF || diag_cmd != 0x7FFD || mag_cmd != 0x7FFE ||
        errfl_cmd != 0x4001 || nop_cmd != 0x0000 || read_command(0x0000) != 0xC000) {
        ESP_LOGE(TAG,
                 "command check angle=%04" PRIx16 " diag=%04" PRIx16 " mag=%04" PRIx16
                 " errfl=%04" PRIx16 " nop=%04" PRIx16,
                 angle_cmd, diag_cmd, mag_cmd, errfl_cmd, nop_cmd);
        return ESP_ERR_INVALID_STATE;
    }

    const spi_bus_config_t bus = {
        .mosi_io_num = ENCODER_SPI_MOSI_GPIO,
        .miso_io_num = ENCODER_SPI_MISO_GPIO,
        .sclk_io_num = ENCODER_SPI_CLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };

    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return err;
    }

    const spi_device_interface_config_t device = {
        .mode = ENCODER_SPI_MODE,
        .clock_speed_hz = ENCODER_SPI_CLOCK_HZ,
        .spics_io_num = ENCODER_SPI_CS_GPIO,
        .queue_size = 1,
    };

    err = spi_bus_add_device(SPI2_HOST, &device, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t encoder_spi_read(encoder_spi_sample_t *sample)
{
    uint16_t ignored = 0;
    uint16_t angle_frame = 0;
    uint16_t diag_frame = 0;
    uint16_t mag_frame = 0;
    bool angle_parity = false;
    bool diag_parity = false;
    bool mag_parity = false;
    bool angle_ef = false;
    bool diag_ef = false;
    bool mag_ef = false;
    uint16_t angle_data = 0;
    uint16_t diag_data = 0;
    uint16_t mag_data = 0;
    esp_err_t err;

    *sample = (encoder_spi_sample_t){0};

    /* The reply to a command arrives on the next frame. */
    err = transfer(read_command(AS5048A_REG_ANGLE), &ignored);
    if (err == ESP_OK) {
        err = transfer(read_command(AS5048A_REG_DIAG), &angle_frame);
    }
    if (err == ESP_OK) {
        err = transfer(read_command(AS5048A_REG_MAG), &diag_frame);
    }
    if (err == ESP_OK) {
        err = transfer(AS5048A_CMD_NOP, &mag_frame);
    }
    if (err != ESP_OK) {
        sample->status = ENCODER_SPI_BUS;
        sample->bus_err = err;
        s_have_last = false;
        return err;
    }

    parse_frame(angle_frame, &angle_parity, &angle_ef, &angle_data);
    parse_frame(diag_frame, &diag_parity, &diag_ef, &diag_data);
    parse_frame(mag_frame, &mag_parity, &mag_ef, &mag_data);

    sample->angle_frame = angle_frame;
    sample->diag_frame = diag_frame;
    sample->mag_frame = mag_frame;
    sample->parity_ok = angle_parity;
    sample->error_flag = angle_ef || diag_ef || mag_ef;
    sample->raw_angle = angle_data;

    if (diag_parity) {
        sample->diag_valid = true;
        sample->agc = (uint8_t)(diag_data & 0xFF);
        sample->ocf = (diag_data & (1u << 8)) != 0;
        sample->cof = (diag_data & (1u << 9)) != 0;
        sample->comp_low = (diag_data & (1u << 10)) != 0;
        sample->comp_high = (diag_data & (1u << 11)) != 0;
    }
    if (mag_parity) {
        sample->mag_valid = true;
        sample->magnitude = mag_data;
    }

    if (sample->error_flag) {
        uint16_t err_frame = 0;
        bool err_parity = false;
        bool err_ef = false;
        uint16_t err_data = 0;

        err = transfer(read_command(AS5048A_REG_ERRFL), &ignored);
        if (err == ESP_OK) {
            err = transfer(AS5048A_CMD_NOP, &err_frame);
        }
        if (err == ESP_OK) {
            /* One more frame so the sticky error flag is clear before the next sample. */
            err = transfer(AS5048A_CMD_NOP, &ignored);
        }
        if (err != ESP_OK) {
            sample->status = ENCODER_SPI_BUS;
            sample->bus_err = err;
            s_have_last = false;
            return err;
        }

        parse_frame(err_frame, &err_parity, &err_ef, &err_data);
        if (err_parity) {
            sample->errfl = err_data;
            sample->parity_error = (err_data & AS5048A_ERR_PARITY) != 0;
            sample->invalid_command = (err_data & AS5048A_ERR_COMMAND) != 0;
            sample->framing_error = (err_data & AS5048A_ERR_FRAME) != 0;
        }
    }

    if (!angle_parity) {
        sample->status = ENCODER_SPI_PARITY;
        s_have_last = false;
        return ESP_OK;
    }

    sample->raw_deg = ((float)angle_data * 360.0f) / (float)AS5048A_COUNTS;
    sample->angle_deg = apply_zero_and_direction(sample->raw_deg);

    if (sample->cof || sample->error_flag) {
        sample->status = ENCODER_SPI_CHIP;
        sample->angle_valid = false;
        s_have_last = false;
        return ESP_OK;
    }

    sample->status = ENCODER_SPI_OK;
    sample->angle_valid = true;

    const int64_t now = esp_timer_get_time();
    if (s_have_last) {
        float delta = sample->angle_deg - s_last_angle_deg;
        if (delta > 180.0f) {
            delta -= 360.0f;
        } else if (delta < -180.0f) {
            delta += 360.0f;
        }
        const float dt_s = (float)(now - s_last_us) / 1000000.0f;
        if (dt_s > 0.0f) {
            sample->velocity_deg_s = delta / dt_s;
        }
    }
    s_last_angle_deg = sample->angle_deg;
    s_last_us = now;
    s_have_last = true;
    return ESP_OK;
}
