#include "ed_radar.h"
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163_ASCII)
#include "radar/edv163_ascii.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"

#include "ed_log.h"
#include "ed_radar.h"

#ifndef CONFIG_RADAR_PIN_PRESENCE
#define CONFIG_RADAR_PIN_PRESENCE 9
#endif

#define EDV163_ASCII_RG_MIN_CM 8
#define EDV163_ASCII_RG_MAX_CM 800
#define EDV163_ASCII_ANG_MIN   10
#define EDV163_ASCII_ANG_MAX   90
#define EDV163_ASCII_DL_MIN    1
#define EDV163_ASCII_DL_MAX    18000

typedef struct {
    uint16_t rg_cm;
    uint8_t azi_deg;
    uint8_t ele_deg;
    uint16_t dl_100ms;
    uint8_t op;
} edv163_ascii_cfg_t;

struct edv163_ascii {
    SemaphoreHandle_t mutex;
    gpio_num_t presence_gpio;
    edv163_ascii_cfg_t cfg;
};

static const char *TAG = "edv163_ascii";

static uint16_t clamp_u16(uint16_t value, uint16_t min, uint16_t max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

static uint8_t clamp_u8(uint8_t value, uint8_t min, uint8_t max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

static uint16_t max_u16(uint16_t a, uint16_t b)
{
    return (a > b) ? a : b;
}

static ed_err_t edv163_ascii_send_set(const char *cmd, uint32_t value)
{
    char frame[32] = {0};
    int len = snprintf(frame, sizeof(frame), "#set %s %lu\r\n", cmd, (unsigned long)value);
    if (len <= 0 || len >= (int)sizeof(frame)) {
        return ED_ERR_INVALID_ARG;
    }
    return ed_radar_send_data((const uint8_t *)frame, (uint16_t)len);
}

edv163_ascii_t *edv163_ascii_init(void)
{
    edv163_ascii_t *self = (edv163_ascii_t *)calloc(1, sizeof(edv163_ascii_t));
    if (self == NULL) {
        return NULL;
    }

    self->mutex = xSemaphoreCreateMutex();
    if (self->mutex == NULL) {
        free(self);
        return NULL;
    }

    self->presence_gpio = (gpio_num_t)CONFIG_RADAR_PIN_PRESENCE;
    self->cfg.rg_cm = 300;
    self->cfg.azi_deg = 15;
    self->cfg.ele_deg = 15;
    self->cfg.dl_100ms = 1;
    self->cfg.op = 1;

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << self->presence_gpio),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    if (gpio_config(&io_conf) != ESP_OK) {
        vSemaphoreDelete(self->mutex);
        free(self);
        return NULL;
    }

        ED_LOGI(TAG, "EDV163 ASCII init ok, presence_gpio=%d rg=%u azi=%u ele=%u dl=%u op=%u",
            (int)self->presence_gpio, self->cfg.rg_cm, self->cfg.azi_deg, self->cfg.ele_deg, self->cfg.dl_100ms, self->cfg.op);
    return self;
}

void edv163_ascii_deinit(edv163_ascii_t *self)
{
    if (self == NULL) {
        return;
    }
    if (self->mutex) {
        vSemaphoreDelete(self->mutex);
    }
    free(self);
}

ed_err_t edv163_ascii_data_handle(edv163_ascii_t *self)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    uint8_t buf[64] = {0};
    int len = ed_radar_receive_data(buf, sizeof(buf));
    if (len > 0) {
        ED_LOGD(TAG, "rx len=%d", len);
    }
    return ED_OK;
}

uint8_t edv163_ascii_get_delay_presence(edv163_ascii_t *self)
{
    if (self == NULL) {
        return 0;
    }

    int level = gpio_get_level(self->presence_gpio);
    if (self->cfg.op == 0) {
        return (level == 0) ? 1 : 0;
    }
    return (level == 1) ? 1 : 0;
}

ed_err_t edv163_ascii_get_module_info(edv163_ascii_t *self)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    return ED_OK;
}

ed_err_t edv163_ascii_set_detect_distance(edv163_ascii_t *self, uint16_t distance_mm)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    uint16_t rg_cm = clamp_u16((uint16_t)ED_RADAR_MM_TO_PROTO(distance_mm), EDV163_ASCII_RG_MIN_CM, EDV163_ASCII_RG_MAX_CM);

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }
    self->cfg.rg_cm = rg_cm;
    xSemaphoreGive(self->mutex);

    return edv163_ascii_send_set("rg", rg_cm);
}

ed_err_t edv163_ascii_set_azimuth(edv163_ascii_t *self, uint8_t degree)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    degree = clamp_u8(degree, EDV163_ASCII_ANG_MIN, EDV163_ASCII_ANG_MAX);

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }
    self->cfg.azi_deg = degree;
    xSemaphoreGive(self->mutex);

    return edv163_ascii_send_set("azi", degree);
}

ed_err_t edv163_ascii_set_elevation(edv163_ascii_t *self, uint8_t degree)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    degree = clamp_u8(degree, EDV163_ASCII_ANG_MIN, EDV163_ASCII_ANG_MAX);

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }
    self->cfg.ele_deg = degree;
    xSemaphoreGive(self->mutex);

    return edv163_ascii_send_set("ele", degree);
}

ed_err_t edv163_ascii_set_detect_delay_time(edv163_ascii_t *self, uint16_t delay_seconds)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    uint16_t dl_100ms = clamp_u16((uint16_t)(delay_seconds * 10), EDV163_ASCII_DL_MIN, EDV163_ASCII_DL_MAX);

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }
    self->cfg.dl_100ms = dl_100ms;
    xSemaphoreGive(self->mutex);

    return edv163_ascii_send_set("dl", dl_100ms);
}

ed_err_t edv163_ascii_set_output_polarity(edv163_ascii_t *self, uint8_t op)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    op = (op == 0) ? 0 : 1;

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }
    self->cfg.op = op;
    xSemaphoreGive(self->mutex);

    return edv163_ascii_send_set("op", op);
}

ed_err_t edv163_ascii_set_detect_distance_compat(edv163_ascii_t *self, edv163_ascii_channel_range_t channel_data)
{
    uint16_t max_dist_mm = max_u16(channel_data.max_motion_dist, channel_data.max_presence_dist);
    if (max_dist_mm == 0) {
        max_dist_mm = ED_RADAR_PROTO_TO_MM(EDV163_ASCII_RG_MIN_CM);
    }
    return edv163_ascii_set_detect_distance(self, max_dist_mm);
}

ed_err_t edv163_ascii_set_sensitivity_motion(edv163_ascii_t *self, uint8_t door, uint8_t *sensitivity, uint8_t channel_num)
{
    (void)self;
    (void)door;
    (void)sensitivity;
    (void)channel_num;
    ED_LOGW(TAG, "EDV163_ASCII protocol does not support motion sensitivity setting");
    return ED_FAIL;
}

ed_err_t edv163_ascii_set_sensitivity_presence(edv163_ascii_t *self, uint8_t door, uint8_t *sensitivity, uint8_t channel_num)
{
    (void)self;
    (void)door;
    (void)sensitivity;
    (void)channel_num;
    ED_LOGW(TAG, "EDV163_ASCII protocol does not support presence sensitivity setting");
    return ED_FAIL;
}

ed_err_t edv163_ascii_set_radar_onoff(edv163_ascii_t *self, uint8_t onoff)
{
    (void)self;
    (void)onoff;
    ED_LOGW(TAG, "EDV163_ASCII protocol does not support radar on/off command");
    return ED_FAIL;
}

ed_err_t edv163_ascii_factory_reset(edv163_ascii_t *self)
{
    (void)self;
    ED_LOGW(TAG, "EDV163_ASCII protocol does not support factory reset command");
    return ED_FAIL;
}

#endif
