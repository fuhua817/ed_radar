/**
 * @file ed_radar_protocol_protocol.h
 * @brief EDQ152雷达通信协议头文件
 * @version 2.0
 * @date 2025-07-03
 * 
 * 基于ESP32的EDQ152成品通用协议V2.0实现
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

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
#include "ed_common.h"


#define ED_RADAR_USE_SOFT_SERIAL              CONFIG_RADAR_USE_SOFT_SERIAL

/* 雷达模组型号定义 */
#ifndef ED_RADAR_DEVICE
#define ED_RADAR_DEVICE_UNKNOW                0
#define ED_RADAR_DEVICE_EDQ152                1
#define ED_RADAR_DEVICE_EDQ152_LP             2
#define ED_RADAR_DEVICE_EDV163                3
#define ED_RADAR_DEVICE_EDV163_ASCII          4
#define ED_RADAR_DEVICE_EDV11P                5
#define ED_RADAR_DEVICE                       CONFIG_RADAR_DEVICE
#endif

/* 串口引脚定义 */
#define ED_RADAR_PIN_TX                       CONFIG_RADAR_PIN_TX
#define ED_RADAR_PIN_RX                       CONFIG_RADAR_PIN_RX
#define ED_RADAR_PIN_EN                       CONFIG_RADAR_PIN_EN
#define ED_RADAR_UART_BAUDRATE                CONFIG_RADAR_UART_BAUDRATE
#define ED_RADAR_UART_BUFFER_SIZE             CONFIG_RADAR_UART_BUFFER_SIZE

/* 使用软串口或硬串口时的定义 */
#if (ED_RADAR_USE_SOFT_SERIAL == 0)
#include "driver/uart.h"
#define ED_RADAR_UART_NUM                     CONFIG_RADAR_UART_NUM

#elif (ED_RADAR_USE_SOFT_SERIAL == 1)
#include "ed_software_serial.h"

#endif

/* --------------------------------------------------------------------------
 * 雷达模组串口协议单位转换 (Kconfig: ED_RADAR_PROTO_UNIT)
 * 这里只用于驱动与雷达模组之间的协议编解码，app/事件/对外协议层统一保持 mm。
 * -------------------------------------------------------------------------- */
#ifdef CONFIG_ED_RADAR_PROTO_UNIT_IS_CM
    /* 雷达协议用 cm → app 用 mm: 协议值 * 10 = mm, app mm / 10 = 协议 cm */
    #define ED_RADAR_PROTO_TO_MM(cm_val)   ((int32_t)(cm_val) * 10)
    #define ED_RADAR_MM_TO_PROTO(mm_val)   ((int32_t)(mm_val) / 10)
#else
    /* 雷达协议用 mm → app 用 mm: 无需转换 */
    #define ED_RADAR_PROTO_TO_MM(val)       ((int32_t)(val))
    #define ED_RADAR_MM_TO_PROTO(val)       ((int32_t)(val))
#endif

#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include "radar/edq152.h"

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152_LP)
#include "radar/edq152_lp.h"

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
#include "radar/edv163.h"

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163_ASCII)
#include "radar/edv163_ascii.h"

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
#include "radar/edv11p.h"

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_UNKNOW)
#error "未定义的雷达设备类型，请检查ED_RADAR_DEVICE设置"
#endif

/* 统一的探测范围抽象结构体 */
typedef struct {
    int16_t x_min;
    int16_t x_max;
    int16_t y_min;
    int16_t y_max;
} ed_radar_rect_t;

typedef struct {
    ed_radar_rect_t motion;    /**< 运动检测范围 / 或作为通用检测范围如果无区分 */
    ed_radar_rect_t presence;  /**< 存在检测范围 */
} ed_radar_detect_range_t;

/* 统一的区域设置抽象结构体 */
typedef struct {
    uint8_t id;
    int16_t x_min;
    int16_t x_max;
    int16_t y_min;
    int16_t y_max;
    int16_t z_min;
    int16_t z_max;
} ed_radar_area_t;

/* 统一对象定义声明 */
typedef struct ed_radar_obj_s ed_radar_obj_t;

/* =========================================================================
 * Configuration structure
 * ========================================================================= */

/**
 * @brief Radar module configuration.
 *
 * All fields have corresponding Kconfig options (CONFIG_RADAR_*).
 * Pass &ED_RADAR_CONFIG_DEFAULT to ed_radar_creat() for defaults.
 */
typedef struct {
    uint32_t type;              /**< Radar type (::ED_RADAR_DEVICE_EDQ152, …).   */
    uint8_t  use_soft_serial;   /**< 1 = software UART, 0 = hardware UART.      */
    uint8_t  uart_num;          /**< Hardware UART peripheral number.           */
    int      pin_tx;            /**< GPIO pin for UART TX.                      */
    int      pin_rx;            /**< GPIO pin for UART RX.                      */
    int      pin_en;            /**< GPIO pin for radar enable.                 */
    int      baudrate;          /**< UART baud rate.                            */
    int      buffer_size;       /**< UART RX/TX buffer size in bytes.           */
} ed_radar_config_t;

/** @brief Default radar configuration (from Kconfig / sane defaults). */
extern const ed_radar_config_t ED_RADAR_CONFIG_DEFAULT;

/**
 * @brief Initialize radar instance with the given configuration.
 * @param config  Pointer to configuration; pass &ED_RADAR_CONFIG_DEFAULT
 *                for default values derived from Kconfig.
 * @return Pointer to created radar object, NULL on failure.
 */
ed_radar_obj_t *ed_radar_creat(const ed_radar_config_t *config);

/**
 * @brief Enable or disable radar power/hardware
 * @param state true to enable, false to disable
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_enable(bool state);

/**
 * @brief Send raw data to radar via serial
 * @param frame Pointer to data buffer
 * @param len Length of data to send
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_send_data(const uint8_t *frame, uint16_t len);

/**
 * @brief Receive data from radar via serial
 * @param data Buffer to store received data
 * @param len Maximum length to receive
 * @return Number of bytes received or ED_FAIL
 */
ed_err_t ed_radar_receive_data(uint8_t *data, uint16_t len);

/* 抽象 API 接口集 */
ed_err_t ed_radar_data_handle(ed_radar_obj_t *obj);

/**
 * @brief Request module information (version, id, etc.)
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_get_module_info(ed_radar_obj_t *obj);
ed_err_t ed_radar_get_work_mode(ed_radar_obj_t *obj, uint8_t *mode);

/**
 * @brief Reset radar to factory defaults
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_factory_reset(ed_radar_obj_t *obj);

/**
 * @brief Set radar work mode
 * @param obj Pointer to radar object
 * @param mode Target work mode
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_work_mode(ed_radar_obj_t *obj, uint8_t mode);
ed_err_t ed_radar_get_report_freq(ed_radar_obj_t *obj, uint16_t *period_ms);
ed_err_t ed_radar_set_report_freq(ed_radar_obj_t *obj, uint16_t period_ms);

/**
 * @brief Set radar installation height (Z-axis)
 * @param obj Pointer to radar object
 * @param mm Height in millimeters
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_install_height(ed_radar_obj_t *obj, uint16_t mm);
ed_err_t ed_radar_get_install_height(ed_radar_obj_t *obj, uint16_t *mm);

/**
 * @brief Set radar detection height range
 * @param obj Pointer to radar object
 * @param min_mm Minimum detection height in mm
 * @param max_mm Maximum detection height in mm
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_detect_height(ed_radar_obj_t *obj, uint16_t min_mm, uint16_t max_mm);
ed_err_t ed_radar_get_detect_height(ed_radar_obj_t *obj, uint16_t *min_mm, uint16_t *max_mm);

/**
 * @brief Set radar detection spatial range
 * @param obj Pointer to radar object
 * @param range Pointer to detection range structure (XYZ boundaries)
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_detect_range(ed_radar_obj_t *obj, ed_radar_detect_range_t *range);
ed_err_t ed_radar_get_detect_range(ed_radar_obj_t *obj, ed_radar_detect_range_t *range);

/**
 * @brief Set multiple shield (ignore) areas
 * @param obj Pointer to radar object
 * @param count Number of areas
 * @param areas Pointer to array of area structures
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_shield_areas(ed_radar_obj_t *obj, uint8_t count, ed_radar_area_t *areas);
ed_err_t ed_radar_get_shield_areas(ed_radar_obj_t *obj, uint8_t *count, ed_radar_area_t *areas, uint8_t max_areas);

/**
 * @brief Set multiple induction (focus) areas
 * @param obj Pointer to radar object
 * @param count Number of areas
 * @param areas Pointer to array of area structures
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_induct_areas(ed_radar_obj_t *obj, uint8_t count, ed_radar_area_t *areas);
ed_err_t ed_radar_get_induct_areas(ed_radar_obj_t *obj, uint8_t *count, ed_radar_area_t *areas, uint8_t max_areas);

/**
 * @brief Set target missing detection delay time
 * @param obj Pointer to radar object
 * @param delay_seconds Delay time in seconds
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_detect_delay_time(ed_radar_obj_t *obj, uint16_t delay_seconds);
ed_err_t ed_radar_get_detect_delay_time(ed_radar_obj_t *obj, uint16_t *delay_seconds);

/**
 * @brief Trigger automatic height measurement
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_trigger_auto_measure_height(ed_radar_obj_t *obj);

/**
 * @brief Set radar detection sensitivity
 * @param obj Pointer to radar object
 * @param motion Motion sensitivity (typically 0-100)
 * @param presence Presence sensitivity (typically 0-100)
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_sensitivity(ed_radar_obj_t *obj, uint8_t motion, uint8_t presence);
ed_err_t ed_radar_get_sensitivity(ed_radar_obj_t *obj, uint8_t *motion, uint8_t *presence);


typedef void (*ed_radar_raw_rx_cb_t)(const uint8_t *data, uint16_t len, void *user_ctx);

/**
 * @brief Register raw UART data receive callback
 * @param cb Callback function
 * @param user_ctx User context pointer
 */
void ed_radar_register_raw_rx_callback(ed_radar_raw_rx_cb_t cb, void *user_ctx);


/**
 * @brief Turn radar RF emission on or off
 * @param obj Pointer to radar object
 * @param onoff 1 means ON, 0 means OFF
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_radar_onoff(ed_radar_obj_t *obj, uint8_t onoff);

/**
 * @brief Enable or disable radar trigger
 * @param obj Pointer to radar object
 * @param enable 1 means Enable, 0 means Disable
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_trigger_enable(ed_radar_obj_t *obj, uint8_t enable);

/**
 * @brief Force reporting no person
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_force_no_person(ed_radar_obj_t *obj);

/**
 * @brief Switch presence detection feature
 * @param obj Pointer to radar object
 * @param enable 1 to enable presence, 0 to disable
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_presence_switch(ed_radar_obj_t *obj, uint8_t enable);

/**
 * @brief Set radar transmit power level
 * @param obj Pointer to radar object
 * @param level Transmit power level (0-100)
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_tx_power(ed_radar_obj_t *obj, uint8_t level);

/**
 * @brief Get radar transmit power level
 * @param obj Pointer to radar object
 * @param level Pointer to store the transmit power level (0-100)
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_get_tx_power(ed_radar_obj_t *obj, uint8_t *level);

/**
 * @brief Set target missing detection delay time
 * @param obj Pointer to radar object
 * @param delay_s Delay time in seconds
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_target_missing_delay(ed_radar_obj_t *obj, uint16_t delay_s);

/**
 * @brief Get target missing detection delay time
 * @param obj Pointer to radar object
 * @param delay_s Pointer to store the delay time in seconds
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_get_target_missing_delay(ed_radar_obj_t *obj, uint16_t *delay_s);

/**
 * @brief Set trigger mode (e.g. strong/weak mode)
 * @param obj Pointer to radar object
 * @param mode Mode type
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_trigger_mode(ed_radar_obj_t *obj, uint8_t mode);

/**
 * @brief Toggle raw energy map output notification
 * @param obj Pointer to radar object
 * @param onoff 1 to turn on, 0 to turn off
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_set_energy_notify_onoff(ed_radar_obj_t *obj, uint8_t onoff);

/**
 * @brief Trigger background noise self-learning
 * @param obj Pointer to radar object
 * @param duration_seconds Duration in seconds to learn
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_enter_self_learning(ed_radar_obj_t *obj, uint16_t duration_seconds);

/**
 * @brief Force exit from self-learning
 * @param obj Pointer to radar object
 * @param save 1 to save learned data, 0 to discard
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_exit_self_learning(ed_radar_obj_t *obj, uint8_t save);

/**
 * @brief Restore learned parameters
 * @param obj Pointer to radar object
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_restore_self_learning(ed_radar_obj_t *obj);

/**
 * @brief Get remaining time for self-learning
 * @param obj Pointer to radar object
 * @param remaining_seconds Pointer to store the remaining seconds
 * @return ED_OK on success, others on failure
 */
ed_err_t ed_radar_get_self_learning_status(ed_radar_obj_t *obj, uint16_t *remaining_seconds);

/**
 * @brief Get the delayed presence status from the radar
 * @param obj Pointer to radar object
 * @return 1 = person present, 0 = no person
 */
uint8_t ed_radar_get_presence(ed_radar_obj_t *obj);

#ifdef __cplusplus
}
#endif


void *ed_radar_get_ctx(ed_radar_obj_t *obj);
