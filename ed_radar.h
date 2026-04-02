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
#define ED_RADAR_DEVICE                       CONFIG_RADAR_DEVICE
#endif

/* 串口引脚定义 */
#define ED_RADAR_PIN_TX                       CONFIG_RADAR_PIN_TX
#define ED_RADAR_PIN_RX                       CONFIG_RADAR_PIN_RX
#define ED_RADAR_PIN_EN                       CONFIG_RADAR_PIN_EN

/* 使用软串口或硬串口时的定义 */
#if (ED_RADAR_USE_SOFT_SERIAL == 0)
#include "driver/uart.h"
#define ED_RADAR_UART_NUM                     CONFIG_RADAR_UART_NUM

#elif (ED_RADAR_USE_SOFT_SERIAL == 1)
#include "ed_software_serial.h"

#endif

#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include "radar/edq152.h"
#define ED_RADAR_UART_BAUDRATE                 CONFIG_RADAR_UART_BAUDRATE
#define ED_RADAR_UART_BUFFER_SIZE              CONFIG_RADAR_UART_BUFFER_SIZE

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152_LP)
#include "radar/edq152_lp.h"
#define ED_RADAR_UART_BAUDRATE                 CONFIG_RADAR_UART_BAUDRATE
#define ED_RADAR_UART_BUFFER_SIZE              CONFIG_RADAR_UART_BUFFER_SIZE

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
#include "radar/edv163.h"
#define ED_RADAR_UART_BAUDRATE                 CONFIG_RADAR_UART_BAUDRATE
#define ED_RADAR_UART_BUFFER_SIZE              CONFIG_RADAR_UART_BUFFER_SIZE

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163_ASCII)
#include "radar/edv163_ascii.h"
#define ED_RADAR_UART_BAUDRATE                 CONFIG_RADAR_UART_BAUDRATE
#define ED_RADAR_UART_BUFFER_SIZE              CONFIG_RADAR_UART_BUFFER_SIZE

#elif (ED_RADAR_DEVICE == ED_RADAR_DEVICE_UNKNOW)
#error "未定义的雷达设备类型，请检查ED_RADAR_DEVICE设置"
#endif

void*    ed_radar_creat(uint32_t module);
ed_err_t ed_radar_enable(bool state);
ed_err_t ed_radar_send_data(const uint8_t *frame, uint16_t len);
ed_err_t ed_radar_receive_data(uint8_t *data, uint16_t len);

typedef void (*ed_radar_raw_rx_cb_t)(const uint8_t *data, uint16_t len, void *user_ctx);
void ed_radar_register_raw_rx_callback(ed_radar_raw_rx_cb_t cb, void *user_ctx);


#ifdef __cplusplus
}
#endif