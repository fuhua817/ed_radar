
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "ed_log.h"
#include "ed_radar.h"
#include "radar/edq152.h"
#include "radar/edq152_lp.h"
#include "radar/edv163.h"
#include "radar/edv163_ascii.h"
#include "radar/edv11p.h"

/* --------------------------------------------------------------------------
 * Default configuration (populated from Kconfig)
 * -------------------------------------------------------------------------- */

const ed_radar_config_t ED_RADAR_CONFIG_DEFAULT = {
    .type            = CONFIG_RADAR_DEVICE,
    .use_soft_serial = CONFIG_RADAR_USE_SOFT_SERIAL,
    .uart_num        = CONFIG_RADAR_UART_NUM,
    .pin_tx          = CONFIG_RADAR_PIN_TX,
    .pin_rx          = CONFIG_RADAR_PIN_RX,
    .pin_en          = CONFIG_RADAR_PIN_EN,
    .baudrate        = CONFIG_RADAR_UART_BAUDRATE,
    .buffer_size     = CONFIG_RADAR_UART_BUFFER_SIZE,
};

/* --------------------------------------------------------------------------
 * Internal structure (opaque to application layer)
 * -------------------------------------------------------------------------- */

struct ed_radar_obj_s {
    ed_radar_config_t config;    /**< Creation-time configuration copy. */
    void             *ctx;       /**< Radar-driver-specific object.    */
};

static const char *TAG = "ed_radar";

static ed_radar_raw_rx_cb_t s_raw_rx_cb = NULL;
static void *s_raw_rx_user_ctx = NULL;

/** @brief Cached config pointer for transport-layer functions. */
static const ed_radar_config_t *s_radar_config = &ED_RADAR_CONFIG_DEFAULT;

static bool ed_radar_should_log_rx_frame(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U) {
        return false;
    }

    if (len >= 2U && data[0] == 0x45U && data[1] == 0x44U) {
        return true;
    }

    if (len == 1U) {
        return false;
    }

    return true;
}

static void ed_radar_log_rx_frame(const uint8_t *data, uint16_t len)
{
    if (!ed_radar_should_log_rx_frame(data, len)) {
        return;
    }

    char hex[3 * 32 + 4] = {0};
    uint16_t log_len = (len > 32U) ? 32U : len;
    for (uint16_t i = 0; i < log_len; ++i) {
        snprintf(hex + i * 3, sizeof(hex) - i * 3, "%02X ", data[i]);
    }
    if (len > log_len) {
        snprintf(hex + log_len * 3, sizeof(hex) - log_len * 3, "...");
    }

    /* RX 原始帧为高频调试信息，降为 DEBUG 级别避免刷屏 */
    ED_LOGD(TAG, "RX[%u]: %s", (unsigned)len, hex);
}

/**
 * @brief Register raw UART data receive callback
 * @param cb Callback function
 * @param user_ctx User context pointer
 */


void ed_radar_register_raw_rx_callback(ed_radar_raw_rx_cb_t cb, void *user_ctx)
{
    s_raw_rx_cb = cb;
    s_raw_rx_user_ctx = user_ctx;
}

#if (ED_RADAR_USE_SOFT_SERIAL == 1)
static ed_sws_t* sws_radar;
#endif

/**
 * @brief 使能雷达模块
 * @param state true=使能, false=禁用
 * @return ED_OK成功，其他失败
 * 
 */

/**
 * @brief Enable or disable radar power/hardware
 * @param state true to enable, false to disable
 * @return ED_OK on success, others on failure
 */

ed_err_t ed_radar_enable(bool state)
{
    ed_err_t ret = ED_OK;

    if (!state) {
        /* 断电前将 TX 设为输入高阻, 防止通过 ESD 二极管反灌雷达电源 */
        gpio_reset_pin(s_radar_config->pin_tx);
        gpio_set_direction(s_radar_config->pin_tx, GPIO_MODE_INPUT);
    }

    ret = gpio_set_level(s_radar_config->pin_en, state);

    if (state) {
        /* 重新使能 UART 引脚 */
        uart_set_pin(s_radar_config->uart_num,
                     s_radar_config->pin_tx,
                     s_radar_config->pin_rx,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }

    return ret;
}
/**
 * @brief 发送数据帧
 * @param frame 数据帧
 * @param len 数据长度
 * @return ED_OK成功，其他失败
 * * 该函数用于通过UART或软串口发送数据帧到雷达模块。
 */

/**
 * @brief Send raw data to radar via serial
 * @param frame Pointer to data buffer
 * @param len Length of data to send
 * @return ED_OK on success, others on failure
 */

ed_err_t ed_radar_send_data(const uint8_t *frame, uint16_t len)
{
    
#if(ED_RADAR_USE_SOFT_SERIAL == 0)
    int sent = uart_write_bytes(s_radar_config->uart_num, frame, len);
    if (sent != len)
    {
        ED_LOGE(TAG, "UART send failed: wanted%d, real%d", len, sent);
        return ED_FAIL;
    }
    // 打印发送的帧数据
    {
        static char _hex[256];
        int _max = (len > 80) ? 80 : len;
        for (int i = 0; i < _max; i++) snprintf(_hex + i*3, 4, "%02X ", frame[i]);
        if (len > 80) snprintf(_hex + 80*3, 8, "...");
        ED_LOGD(TAG, "TX[%d]: %s", len, _hex);
    }
#elif (ED_RADAR_USE_SOFT_SERIAL == 1)
    // 使用软串口发送数据
    for (int i = 0; i < len; i++)
    {
        if (ed_sws_write(sws_radar, frame[i]) != ED_OK)
        {
            ED_LOGE(TAG, "Soft serial send failed at byte %d", i);
            return ED_FAIL;
        }
        ED_LOGD(TAG, "sending %02X", frame[i]);
    }
#endif
    return ED_OK;
}

/**
 * @brief 接收数据从radar模块
 * @param data 数据指针
 * @param len 数据长度
 * @return ED_OK成功，其他失败
 * 
 */

/**
 * @brief Receive data from radar via serial
 * @param data Buffer to store received data
 * @param len Maximum length to receive
 * @return Number of bytes received or ED_FAIL
 */

int ed_radar_receive_data(uint8_t *data, uint16_t len)
{
    if (data == NULL)
    {
        ED_LOGE(TAG, "invalid data pointer");
        return 0;
    }
    // 接收数据从IOT模块
#if (ED_RADAR_USE_SOFT_SERIAL == 0)
    // 缩短读超时：便于用“空闲间隙”快速分段调试数据，同时避免非协议/不完整数据长时间卡住。
    int rev_len = uart_read_bytes(s_radar_config->uart_num, data, len, 10 / portTICK_PERIOD_MS);
    if (rev_len < 0)
    {
        ED_LOGE(TAG, "Failed to read data from radar module");
        return 0;
    }
    if (rev_len > 0) {
        ed_radar_log_rx_frame(data, (uint16_t)rev_len);
    }

    if (s_raw_rx_cb != NULL && rev_len > 0) {
        s_raw_rx_cb(data, (uint16_t)rev_len, s_raw_rx_user_ctx);
    }
#elif (ED_RADAR_USE_SOFT_SERIAL == 1)
    // 使用软串口接收数据
    // 这里可以调用软串口的接收函数
    int rev_len = ed_sws_any(sws_radar);
    if(rev_len  <= 0)
    {
        return 0;
    }
    rev_len = (rev_len > len) ? len : rev_len; // 确保不会超过缓冲区长度
    for(int i = 0; i < rev_len; i++)
    {
        data[i] = ed_sws_read(sws_radar);
        ED_LOGD(TAG, "Received data: %02X", data[i]);
    }
    if (rev_len > 0) {
        ed_radar_log_rx_frame(data, (uint16_t)rev_len);
    }

    if (s_raw_rx_cb != NULL && rev_len > 0) {
        s_raw_rx_cb(data, (uint16_t)rev_len, s_raw_rx_user_ctx);
    }
#endif
    return rev_len;
}

/**
 * @brief 初始化雷达模块
 * @param baudrate 波特率
 * @return ED_OK成功，其他失败
 * * 该函数用于初始化雷达模块，包括配置GPIO引脚、设置UART参数等。
 * 
 */

/**
 * @brief Initialize radar instance based on module type
 * @param module Radar module type (e.g., ED_RADAR_DEVICE_EDQ152)
 * @return Pointer to created radar object, NULL on failure
 */

ed_radar_obj_t *ed_radar_creat(const ed_radar_config_t *config)
{
    if (config == NULL) {
        config = &ED_RADAR_CONFIG_DEFAULT;
    }
    s_radar_config = config;

    ed_err_t ret = ED_OK;
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << config->pin_en),
        .pull_down_en = 1,
        .pull_up_en = 0,
    };
    ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ED_LOGE(TAG, "RADAR enable pin config failed");
        return NULL;
    }
    ed_radar_enable(0);

    #if(ED_RADAR_USE_SOFT_SERIAL == 0)
    uart_config_t uart_config = {
        .baud_rate = config->baudrate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
#if defined(CONFIG_IDF_TARGET_ESP32C6)
        .source_clk = (config->uart_num >= 2) ? LP_UART_SCLK_LP_FAST : UART_SCLK_DEFAULT,
#else
        .source_clk = UART_SCLK_DEFAULT,
#endif
    };
    ret = uart_driver_install(config->uart_num, config->buffer_size, config->buffer_size, 0, NULL, 0);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart driver install failed");
        return NULL;
    }
    ret = uart_param_config(config->uart_num, &uart_config);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart params set failed");
        return NULL;
    }
    ret = uart_set_pin(config->uart_num, config->pin_tx, config->pin_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart pins set failed");
        return NULL;
    }
    #elif (ED_RADAR_USE_SOFT_SERIAL == 1)
    sws_radar = ed_sws_creat(config->pin_tx, config->pin_rx, false, config->buffer_size);
    ret |= ed_sws_open(sws_radar, config->baudrate);
    if (ret != ESP_OK) {
        ED_LOGE(TAG, "soft serial open failed");
        return ret;
    }
    #endif

    ed_radar_obj_t *obj = (ed_radar_obj_t *)calloc(1, sizeof(ed_radar_obj_t));
    if (!obj) return NULL;
    obj->config = *config;

    switch(config->type)
    {
        case ED_RADAR_DEVICE_EDQ152:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
            obj->ctx = edq152_init();
            return obj;
        #else
            break;
        #endif
        case ED_RADAR_DEVICE_EDQ152_LP:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152_LP)
            obj->ctx = edq152_lp_init(NULL);
            return obj;
        #else
            break;
        #endif
        case ED_RADAR_DEVICE_EDV163:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
            obj->ctx = edv163_init();
            return obj;
        #else
            break;
        #endif
        case ED_RADAR_DEVICE_EDV163_ASCII:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163_ASCII)
            obj->ctx = edv163_ascii_init();
            return obj;
        #else
            break;
        #endif
        case ED_RADAR_DEVICE_EDV11P:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
            obj->ctx = edv11p_init();
            return obj;
        #else
            break;
        #endif
        case ED_RADAR_DEVICE_UNKNOW:
        default:
            ED_LOGE(TAG, "Radar device type is set to UNKNOW, cannot create radar object");
            break;
    }
    
    ED_LOGE(TAG, "Unknow radar device type, or device not enabled in Kconfig");
    free(obj);
    return NULL;
}

/**
 * @brief Handle and process radar data
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_data_handle(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_data_handle((edq152_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152_LP)
        case ED_RADAR_DEVICE_EDQ152_LP: return edq152_lp_data_handle((edq152_lp_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_data_handle((edv163_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_data_handle((edv11p_t*)obj->ctx);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_data_handle not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Request module information (version, id, etc.)
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_get_module_info(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_get_module_info((edq152_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_get_module_info((edv163_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_module_info((edv11p_t*)obj->ctx);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_module_info not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_work_mode(ed_radar_obj_t *obj, uint8_t *mode)
{
    if (!obj || !obj->ctx || mode == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_work_mode_t radar_mode;
            ed_err_t ret = edv11p_get_work_mode((edv11p_t*)obj->ctx, &radar_mode);
            if (ret == ED_OK) {
                *mode = (uint8_t)radar_mode;
            }
            return ret;
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_work_mode not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Reset radar to factory defaults
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_factory_reset(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_factory_reset((edq152_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_factory_reset((edv163_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_factory_reset((edv11p_t*)obj->ctx);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_factory_reset not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set radar work mode
 * @param obj Pointer to radar object
 * @param mode Target work mode
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_work_mode(ed_radar_obj_t *obj, uint8_t mode)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_work_mode((edv11p_t*)obj->ctx, (edv11p_work_mode_t)mode);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_work_mode not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_report_freq(ed_radar_obj_t *obj, uint16_t *period_ms)
{
    if (!obj || !obj->ctx || period_ms == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_report_freq((edv11p_t*)obj->ctx, period_ms);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_report_freq not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_set_report_freq(ed_radar_obj_t *obj, uint16_t period_ms)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_report_freq((edv11p_t*)obj->ctx, period_ms);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_report_freq not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_install_height(ed_radar_obj_t *obj, uint16_t *mm)
{
    if (!obj || !obj->ctx || mm == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_install_height((edv11p_t*)obj->ctx, mm);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_install_height not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set radar installation height (Z-axis)
 * @param obj Pointer to radar object
 * @param mm Height in millimeters
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_install_height(ed_radar_obj_t *obj, uint16_t mm)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_set_install_height((edv163_t*)obj->ctx, mm);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_install_height((edv11p_t*)obj->ctx, mm);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_install_height not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set radar detection height range
 * @param obj Pointer to radar object
 * @param min_mm Minimum detection height in mm
 * @param max_mm Maximum detection height in mm
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_detect_height(ed_radar_obj_t *obj, uint16_t min_mm, uint16_t max_mm)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_set_detect_height((edv163_t*)obj->ctx, min_mm, max_mm);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_detect_height((edv11p_t*)obj->ctx, min_mm, max_mm);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_detect_height not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_detect_height(ed_radar_obj_t *obj, uint16_t *min_mm, uint16_t *max_mm)
{
    if (!obj || !obj->ctx || min_mm == NULL || max_mm == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_detect_height((edv11p_t*)obj->ctx, min_mm, max_mm);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_detect_height not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set radar detection spatial range
 * @param obj Pointer to radar object
 * @param range Pointer to detection range structure (XYZ boundaries)
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_detect_range(ed_radar_obj_t *obj, ed_radar_detect_range_t *range)
{
    if (!obj || !obj->ctx || !range) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: {
            edv163_detect_range_t r = {
                .motion_x_min = range->motion.x_min,
                .motion_x_max = range->motion.x_max,
                .motion_y_min = range->motion.y_min,
                .motion_y_max = range->motion.y_max,
                .presence_x_min = range->presence.x_min,
                .presence_x_max = range->presence.x_max,
                .presence_y_min = range->presence.y_min,
                .presence_y_max = range->presence.y_max
            };
            return edv163_set_detect_range((edv163_t*)obj->ctx, r);
        }
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_detect_range_t r = {
                .x_min = range->motion.x_min,
                .x_max = range->motion.x_max,
                .y_min = range->motion.y_min,
                .y_max = range->motion.y_max
            };
            return edv11p_set_detect_range((edv11p_t*)obj->ctx, r);
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_detect_range not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_detect_range(ed_radar_obj_t *obj, ed_radar_detect_range_t *range)
{
    if (!obj || !obj->ctx || range == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_detect_range_t radar_range;
            ed_err_t ret = edv11p_get_detect_range((edv11p_t*)obj->ctx, &radar_range);
            if (ret == ED_OK) {
                range->motion.x_min = radar_range.x_min;
                range->motion.x_max = radar_range.x_max;
                range->motion.y_min = radar_range.y_min;
                range->motion.y_max = radar_range.y_max;
                range->presence = range->motion;
            }
            return ret;
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_detect_range not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set multiple shield (ignore) areas
 * @param obj Pointer to radar object
 * @param count Number of areas
 * @param areas Pointer to array of area structures
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_shield_areas(ed_radar_obj_t *obj, uint8_t count, ed_radar_area_t *areas)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: {
            edv163_shield_area_t r_areas[10];
            for (int i = 0; i < count && i < 10; i++) {
                r_areas[i].id = areas[i].id;
                r_areas[i].x_min = areas[i].x_min;
                r_areas[i].x_max = areas[i].x_max;
                r_areas[i].y_min = areas[i].y_min;
                r_areas[i].y_max = areas[i].y_max;
                r_areas[i].z_min = areas[i].z_min;
                r_areas[i].z_max = areas[i].z_max;
            }
            return edv163_set_shield_areas((edv163_t*)obj->ctx, count, r_areas);
        }
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_area_t r_areas[10];
            for (int i = 0; i < count && i < 10; i++) {
                r_areas[i].id = areas[i].id;
                r_areas[i].x_min = areas[i].x_min;
                r_areas[i].x_max = areas[i].x_max;
                r_areas[i].y_min = areas[i].y_min;
                r_areas[i].y_max = areas[i].y_max;
                r_areas[i].min_height = areas[i].z_min; // map z_min to min_height
                r_areas[i].max_height = areas[i].z_max; // map z_max to max_height
            }
            return edv11p_set_shield_areas((edv11p_t*)obj->ctx, count, r_areas);
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_shield_areas not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_shield_areas(ed_radar_obj_t *obj, uint8_t *count, ed_radar_area_t *areas, uint8_t max_areas)
{
    if (!obj || !obj->ctx || count == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_area_t radar_areas[10] = {0};
            ed_err_t ret = edv11p_get_shield_areas((edv11p_t*)obj->ctx,
                                                   count,
                                                   radar_areas,
                                                   (max_areas > 10U) ? 10U : max_areas);
            if (ret == ED_OK && areas != NULL) {
                uint8_t limit = (*count < max_areas) ? *count : max_areas;
                for (uint8_t i = 0; i < limit; ++i) {
                    areas[i].id = radar_areas[i].id;
                    areas[i].x_min = radar_areas[i].x_min;
                    areas[i].x_max = radar_areas[i].x_max;
                    areas[i].y_min = radar_areas[i].y_min;
                    areas[i].y_max = radar_areas[i].y_max;
                    areas[i].z_min = (int16_t)radar_areas[i].min_height;
                    areas[i].z_max = (int16_t)radar_areas[i].max_height;
                }
            }
            return ret;
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_shield_areas not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set multiple induction (focus) areas
 * @param obj Pointer to radar object
 * @param count Number of areas
 * @param areas Pointer to array of area structures
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_induct_areas(ed_radar_obj_t *obj, uint8_t count, ed_radar_area_t *areas)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_area_t r_areas[10];
            for (int i = 0; i < count && i < 10; i++) {
                r_areas[i].id = areas[i].id;
                r_areas[i].x_min = areas[i].x_min;
                r_areas[i].x_max = areas[i].x_max;
                r_areas[i].y_min = areas[i].y_min;
                r_areas[i].y_max = areas[i].y_max;
                r_areas[i].min_height = areas[i].z_min; 
                r_areas[i].max_height = areas[i].z_max; 
            }
            return edv11p_set_induct_areas((edv11p_t*)obj->ctx, count, r_areas);
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_induct_areas not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_induct_areas(ed_radar_obj_t *obj, uint8_t *count, ed_radar_area_t *areas, uint8_t max_areas)
{
    if (!obj || !obj->ctx || count == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_area_t radar_areas[10] = {0};
            ed_err_t ret = edv11p_get_induct_areas((edv11p_t*)obj->ctx,
                                                   count,
                                                   radar_areas,
                                                   (max_areas > 10U) ? 10U : max_areas);
            if (ret == ED_OK && areas != NULL) {
                uint8_t limit = (*count < max_areas) ? *count : max_areas;
                for (uint8_t i = 0; i < limit; ++i) {
                    areas[i].id = radar_areas[i].id;
                    areas[i].x_min = radar_areas[i].x_min;
                    areas[i].x_max = radar_areas[i].x_max;
                    areas[i].y_min = radar_areas[i].y_min;
                    areas[i].y_max = radar_areas[i].y_max;
                    areas[i].z_min = (int16_t)radar_areas[i].min_height;
                    areas[i].z_max = (int16_t)radar_areas[i].max_height;
                }
            }
            return ret;
        }
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_induct_areas not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set target missing detection delay time
 * @param obj Pointer to radar object
 * @param delay_seconds Delay time in seconds
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_detect_delay_time(ed_radar_obj_t *obj, uint16_t delay_seconds)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_set_detect_delay_time((edq152_t*)obj->ctx, delay_seconds);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_set_detect_delay_time((edv163_t*)obj->ctx, delay_seconds);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_target_missing_delay((edv11p_t*)obj->ctx, delay_seconds);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_detect_delay_time not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_detect_delay_time(ed_radar_obj_t *obj, uint16_t *delay_seconds)
{
    if (!obj || !obj->ctx || delay_seconds == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_target_missing_delay((edv11p_t*)obj->ctx, delay_seconds);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_detect_delay_time not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Trigger automatic height measurement
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_trigger_auto_measure_height(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_auto_measure_height((edv163_t*)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_work_mode((edv11p_t*)obj->ctx, EDV11P_PRO_MODE_AUTO_MEASURE);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_trigger_auto_measure_height not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set radar detection sensitivity
 * @param obj Pointer to radar object
 * @param motion Motion sensitivity (typically 0-100)
 * @param presence Presence sensitivity (typically 0-100)
 * @return ED_OK on success, others on failure
 */

ed_err_t ed_radar_set_sensitivity(ed_radar_obj_t *obj, uint8_t motion, uint8_t presence)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: {
            uint8_t m_arr[4] = {motion, motion, motion, motion};
            uint8_t p_arr[4] = {presence, presence, presence, presence};
            ed_err_t ret = edq152_set_sensitivity_motion((edq152_t*)obj->ctx, 1, m_arr, 4);
            if (ret == ED_OK) {
                ret = edq152_set_sensitivity_presence((edq152_t*)obj->ctx, 1, p_arr, 4);
            }
            return ret;
        }
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_sensitivity((edv11p_t*)obj->ctx, motion, presence);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_sensitivity not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_sensitivity(ed_radar_obj_t *obj, uint8_t *motion, uint8_t *presence)
{
    if (!obj || !obj->ctx || motion == NULL || presence == NULL) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_sensitivity((edv11p_t*)obj->ctx, motion, presence);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_sensitivity not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Turn radar RF emission on or off
 * @param obj Pointer to radar object
 * @param onoff 1 means ON, 0 means OFF
 * @return ED_OK on success, others on failure
 */

ed_err_t ed_radar_set_radar_onoff(ed_radar_obj_t *obj, uint8_t onoff)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_set_radar_onoff((edq152_t*)obj->ctx, onoff);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_set_radar_onoff((edv163_t*)obj->ctx, onoff);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_radar_onoff not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Enable or disable radar trigger
 * @param obj Pointer to radar object
 * @param enable 1 means Enable, 0 means Disable
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_trigger_enable(ed_radar_obj_t *obj, uint8_t enable)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_set_trigger_enable((edq152_t*)obj->ctx, enable);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_trigger_enable not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Force reporting no person
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_force_no_person(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_send_custom_frame_with_retry((edq152_t*)obj->ctx);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_force_no_person not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Switch presence detection feature
 * @param obj Pointer to radar object
 * @param enable 1 to enable presence, 0 to disable
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_presence_switch(ed_radar_obj_t *obj, uint8_t enable)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_presence_switch((edv11p_t*)obj->ctx, enable);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_presence_switch not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_set_tx_power(ed_radar_obj_t *obj, uint8_t level)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_tx_power((edv11p_t*)obj->ctx, level);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_tx_power not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_tx_power(ed_radar_obj_t *obj, uint8_t *level)
{
    if (!obj || !obj->ctx || !level) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_tx_power((edv11p_t*)obj->ctx, level);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_tx_power not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_set_target_missing_delay(ed_radar_obj_t *obj, uint16_t delay_s)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_set_target_missing_delay((edv11p_t*)obj->ctx, delay_s);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_target_missing_delay not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

ed_err_t ed_radar_get_target_missing_delay(ed_radar_obj_t *obj, uint16_t *delay_s)
{
    if (!obj || !obj->ctx || !delay_s) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_target_missing_delay((edv11p_t*)obj->ctx, delay_s);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_target_missing_delay not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Set trigger mode (e.g. strong/weak mode)
 * @param obj Pointer to radar object
 * @param mode Mode type
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_trigger_mode(ed_radar_obj_t *obj, uint8_t mode)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
        case ED_RADAR_DEVICE_EDV163: return edv163_set_trigger_mode((edv163_t*)obj->ctx, mode);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_trigger_mode not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Toggle raw energy map output notification
 * @param obj Pointer to radar object
 * @param onoff 1 to turn on, 0 to turn off
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_set_energy_notify_onoff(ed_radar_obj_t *obj, uint8_t onoff)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_set_energy_notify_onoff((edq152_t*)obj->ctx, onoff);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_set_energy_notify_onoff not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Trigger background noise self-learning
 * @param obj Pointer to radar object
 * @param duration_seconds Duration in seconds to learn
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_enter_self_learning(ed_radar_obj_t *obj, uint16_t duration_seconds)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_enter_self_learning((edq152_t*)obj->ctx, duration_seconds);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_enter_self_learning((edv11p_t*)obj->ctx, duration_seconds);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_enter_self_learning not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Force exit from self-learning
 * @param obj Pointer to radar object
 * @param save 1 to save learned data, 0 to discard
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_exit_self_learning(ed_radar_obj_t *obj, uint8_t save)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_force_exit_self_learning((edq152_t*)obj->ctx, save);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_exit_self_learning((edv11p_t*)obj->ctx, save);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_exit_self_learning not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Restore learned parameters
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_restore_self_learning(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_self_learning_reset((edq152_t*)obj->ctx, 1);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_restore_self_learning((edv11p_t*)obj->ctx);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_restore_self_learning not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

/**
 * @brief Get remaining time for self-learning
 * @param obj Pointer to radar object
 * @param remaining_seconds Pointer to store the remaining seconds
 * @return ED_OK on success, others on failure
 */


ed_err_t ed_radar_get_self_learning_status(ed_radar_obj_t *obj, uint16_t *remaining_seconds)
{
    if (!obj || !obj->ctx) return ED_FAIL;
    switch(obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152: return edq152_get_self_learning_time((edq152_t*)obj->ctx, remaining_seconds);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: return edv11p_get_self_learning_status((edv11p_t*)obj->ctx, remaining_seconds);
#endif
        default:
            ED_LOGE(TAG, "ed_radar_get_self_learning_status not supported for device %lu", obj->config.type);
            return ED_FAIL;
    }
}

void *ed_radar_get_ctx(ed_radar_obj_t *obj) {
    if (!obj) return NULL;
    return obj->ctx;
}

/**
 * @brief   获取雷达有人/无人状态
 *
 * @details
 * 不同雷达型号判断逻辑不同：
 * - EDQ152: 通过 edq152_get_delay_presence() 获取延时存在状态
 * - EDV11P: 遍历所有感应区，任一感应区存在目标 (target_count > 0) 即判定有人
 * - 其他: 返回 0
 *
 * @param[in] obj 雷达对象指针
 * @return    1=有人, 0=无人
 */
uint8_t ed_radar_get_presence(ed_radar_obj_t *obj)
{
    if (!obj || !obj->ctx) return 0;
    switch (obj->config.type) {
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
        case ED_RADAR_DEVICE_EDQ152:
            return edq152_get_delay_presence((edq152_t *)obj->ctx);
#endif
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
        case ED_RADAR_DEVICE_EDV11P: {
            edv11p_t *edv11p = (edv11p_t *)obj->ctx;
            /* 检查 fall_state 存在标志 */
            if (edv11p->data.fall_state.presence) {
                return 1;
            }
            /* 遍历所有感应区，任一感应区内存在目标即为有人 */
            for (uint8_t a = 0; a < edv11p->data.area_count && a < 10; a++) {
                if (edv11p->data.areas[a].target_count > 0) {
                    return 1;
                }
            }
            return 0;
        }
#endif
        default:
            return 0;
    }
}
