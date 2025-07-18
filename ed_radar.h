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


#define ED_RADAR_USE_SOFT_SERIAL             0

/* 雷达模组型号定义 */
#define ED_RADAR_DEVICE_UNKNOW                0
#define ED_RADAR_DEVICE_EDQ152                1
#ifndef ED_RADAR_DEVICE
#define ED_RADAR_DEVICE                       ED_RADAR_DEVICE_EDQ152
#endif

/* 串口引脚定义 */
#define ED_RADAR_PIN_TX               GPIO_NUM_4
#define ED_RADAR_PIN_RX               GPIO_NUM_6
#define ED_RADAR_PIN_EN               GPIO_NUM_3

/* 使用软串口或硬串口时的定义 */
#if (ED_RADAR_USE_SOFT_SERIAL == 0)
#include "driver/uart.h"
#define ED_RADAR_UART_NUM              UART_NUM_1

#elif (ED_RADAR_USE_SOFT_SERIAL == 1)
#include "ed_software_serial.h"

#endif

#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include "radar/edq152.h"
#define ED_RADAR_UART_BAUDRATE          256000
#define ED_RADAR_UART_BUFFER_SIZE       256


#elif (ED_RADAR_DEVICE == ED_RADAR_UNKNOW)
#error "未定义的雷达设备类型，请检查ED_RADAR_DEVICE设置"
#endif

ed_err_t ed_radar_init(uint32_t module, void* dev);
ed_err_t ed_radar_enable(bool state);
ed_err_t ed_radar_send_data(const uint8_t *frame, uint16_t len);
ed_err_t ed_radar_receive_data(uint8_t *data, uint16_t len);
/**
 * @brief 注册命令处理函数
 * @param cmd 命令字
 * @param handler 处理函数
 * @return 错误码（成功返回ED_OK，其他失败）
 * @note 该函数用于注册特定命令的处理函数，
 * 一般由对应的雷达驱动文件中实现
 * 
 */
ed_err_t ed_radar_data_handle(void);
/**
 * @brief 初始化雷达协议处理器 
 * @return 错误码（成功返回ED_OK，其他失败）
 * @note 该函数用于初始化雷达协议处理器，
 * 包括注册命令处理函数、获取产品信息等，
 * 一般由对应的雷达驱动文件中实现
 * 
 */
ed_err_t ed_radar_protocol_init(void);
/**
 * @brief 获取雷达数据更新状态
 * @return 0: 数据未更新, 1: 数据已更新
 * @note 该函数用于检查雷达数据是否有更新，
 * 一般由对应的雷达驱动文件中实现
 * 
 * */
uint8_t  ed_radar_data_updated(void);
/**
 * @brief 获取雷达所有通道的延时有无人状态
 * @return 0: 无人, 1: 有人
 * @note 该函数用于获取雷达所有通道的延时有无人状态，
 * 只要其中一个通道有人，则返回1，否则返回0。
 * 一般由对应的雷达驱动文件中实现
 */
uint8_t ed_radar_get_delay_presence(void);

#ifdef __cplusplus
}
#endif