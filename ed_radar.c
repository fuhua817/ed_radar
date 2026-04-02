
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

static const char *TAG = "ed_radar";

static ed_radar_raw_rx_cb_t s_raw_rx_cb = NULL;
static void *s_raw_rx_user_ctx = NULL;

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
ed_err_t ed_radar_enable(bool state)
{
    ed_err_t ret = ED_OK;
    ret = gpio_set_level(ED_RADAR_PIN_EN, state);
    return ret;
}
/**
 * @brief 发送数据帧
 * @param frame 数据帧
 * @param len 数据长度
 * @return ED_OK成功，其他失败
 * * 该函数用于通过UART或软串口发送数据帧到雷达模块。
 */
ed_err_t ed_radar_send_data(const uint8_t *frame, uint16_t len)
{
    
#if(ED_RADAR_USE_SOFT_SERIAL == 0)
    int sent = uart_write_bytes(ED_RADAR_UART_NUM, frame, len);
    if (sent != len)
    {
        ED_LOGE(TAG, "UART send failed: wanted%d, real%d", len, sent);
        return ED_FAIL;
    }
    // 打印发送的帧数据
    for (int i = 0; i < len; i++)
    {
        ED_LOGD(TAG, "sending %02X", frame[i]);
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
    int rev_len = uart_read_bytes(ED_RADAR_UART_NUM, data, len, 10 / portTICK_PERIOD_MS);
    if (rev_len < 0)
    {
        ED_LOGE(TAG, "Failed to read data from radar module");
        return 0;
    }
    for(int i = 0; i < rev_len; i++)
    {
        ED_LOGD(TAG, "Received data: %02X", data[i]);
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
void* ed_radar_creat(uint32_t module)
{
    ed_err_t ret = ED_OK;
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << GPIO_NUM_6),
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
        .baud_rate = ED_RADAR_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ret = uart_driver_install(ED_RADAR_UART_NUM, ED_RADAR_UART_BUFFER_SIZE, ED_RADAR_UART_BUFFER_SIZE, 0, NULL, 0);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart driver install failed");
        return NULL;
    }
    ret = uart_param_config(ED_RADAR_UART_NUM, &uart_config);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart params set failed");
        return NULL;
    }
    ret = uart_set_pin(ED_RADAR_UART_NUM, GPIO_NUM_3, GPIO_NUM_4, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ED_OK)
    {
        ED_LOGE(TAG, "uart pins set failed");
        return NULL;
    }
    #elif (ED_RADAR_USE_SOFT_SERIAL == 1)
    // 使用软串口初始化
    sws_radar = ed_sws_creat(ED_RADAR_PIN_TX, ED_RADAR_PIN_RX, false, ED_RADAR_UART_BUFFER_SIZE);
    ret |= ed_sws_open(sws_radar, baudrate);
    if (ret != ESP_OK) {
        ED_LOGE(TAG, "soft serial open failed");
        return ret;
    }
    #endif

    switch(module)
    {
        case ED_RADAR_DEVICE_EDQ152:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
            return edq152_init();
        #endif
        case ED_RADAR_DEVICE_EDQ152_LP:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152_LP)
            return edq152_lp_init(NULL);
        #endif
        case ED_RADAR_DEVICE_EDV163:
        #if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV163)
            return edv163_init();
        #endif
        case ED_RADAR_DEVICE_EDV163_ASCII:
            return edv163_ascii_init();
        case ED_RADAR_DEVICE_UNKNOW:
        default:
            ED_LOGE(TAG, "Unknow radar device type, please check ED_RADAR_DEVICE setting");
            return NULL;
    }
}
