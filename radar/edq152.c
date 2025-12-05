#include "ed_radar.h"
#include "ed_common.h"
#include "ed_log.h"


#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "radar/edq152.h"


static const char *TAG           = "edq152";
 
// EDQ152默认配置结构体
const edq152_t edq152_default_config = {
    .msg_id_counter = 0,    /**< 消息ID计数器 */
    /* 默认配置参数 */
    .config = {
        .protocol_version = 0x20,  // 协议版本，0x20=V2.0
        .vendor_id = 0X4544,       // 厂商ID，"ED"
        .device_id = "EDQ152_VB", // 设备ID字符串
        .firmware_version = "V2.0.0", // 固件版本
        .baudrate = EDQ152_PRO_BAUD_256000, // 默认波特率256000
        .detect_delay = 60,        // 检测延时，单位：秒
        .lock_time = 2,            // 锁定时间，单位：秒
        .channel_count = 1,        // 通道数量
        .install_height = 3.0,    // 安装高度，单位：dm
        .channel_ranges = {
            {
                .channel = 1,             // 通道号
                .min_motion_dist = 600,   // 最小运动检测距离，单位：mm
                .max_motion_dist = 5000,  // 最大运动检测距离，单位：mm
                .min_motion_angle = -90,  // 最小运动检测角度，单位：度
                .max_motion_angle = 90,   // 最大运动检测角度，单位：度
                .min_presence_dist = 600, // 最小存在检测距离，单位：mm
                .max_presence_dist = 5000,// 最大存在检测距离，单位：mm
                .min_presence_angle = -90,// 最小存在检测角度，单位：度
                .max_presence_angle = 90  // 最大存在检测角度，单位：度
            },
            {
                .channel = 2,             // 通道号
                .min_motion_dist = 600,   // 最小运动检测距离，单位：mm
                .max_motion_dist = 5000,  // 最大运动检测距离，单位：mm
                .min_motion_angle = -90,  // 最小运动检测角度，单位：度
                .max_motion_angle = 90,   // 最大运动检测角度，单位：度
                .min_presence_dist = 600, // 最小存在检测距离，单位：mm
                .max_presence_dist = 5000,// 最大存在检测距离，单位：mm
                .min_presence_angle = -90,// 最小存在检测角度，单位：度
                .max_presence_angle = 90  // 最大存在检测角度，单位：度
            },
            {
                .channel = 3,             // 通道号
                .min_motion_dist = 600,   // 最小运动检测距离，单位：mm
                .max_motion_dist = 5000,  // 最大运动检测距离，单位：mm
                .min_motion_angle = -90,  // 最小运动检测角度，单位：度
                .max_motion_angle = 90,   // 最大运动检测角度，单位：度
                .min_presence_dist = 600, // 最小存在检测距离，单位：mm
                .max_presence_dist = 5000,// 最大存在检测距离，单位：mm
                .min_presence_angle = -90,// 最小存在检测角度，单位：度
                .max_presence_angle = 90  // 最大存在检测角度，单位：度
            },
            {
                .channel = 4,             // 通道号
                .min_motion_dist = 600,   // 最小运动检测距离，单位：mm
                .max_motion_dist = 5000,  // 最大运动检测距离，单位：mm
                .min_motion_angle = -90,  // 最小运动检测角度，单位：度
                .max_motion_angle = 90,   // 最大运动检测角度，单位：度
                .min_presence_dist = 600, // 最小存在检测距离，单位：mm
                .max_presence_dist = 5000,// 最大存在检测距离，单位：mm
                .min_presence_angle = -90,// 最小存在检测角度，单位：度
                .max_presence_angle = 90  // 最大存在检测角度，单位：度
            },
        },
        .report_freq = 1,          // 状态上报频率，单位：100ms
        .work_mode = EDQ152_PRO_MODE_NORMAL, // 工作模式，正常
        .radar_freq = 0,           // 雷达频率（预留）
        .trigger_enable = 1,       // 触发使能
        .presence_detect_time = 0, // 存在检测时间，单位：秒
        .force_no_person_30min = 0,// 30分钟无人强制标志
        .debug_mode = 0,           // 调试模式/能量上报开关
        .factory_reset = 0,        // 恢复出厂设置标志
        .motion_threshold = {30,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,15,10,10,10,10,10,8,8,8,8,8,8,8,8,8,8,5,5,5,5,5,5},//运动能量阈值
        .presence_threshold = {50,50,20,15,10,10,10,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5},//存在能量阈值
    },
    .data = {
        .data_changed = 0,         // 数据是否已更新
        .channel_count = 0,        // 当前通道数量
    },
};

/* 缓冲区 */

/**
 * @brief 计算校验和
 * @param frame_buffer 数据指针
 * @param len 数据长度
 * @return 校验和值
 */
uint8_t edq152_checksum(const uint8_t *frame_buffer, uint16_t len)
{
    uint32_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        sum += frame_buffer[i];
    }
    return (uint8_t)(sum & 0xFF);
}

/**
 * @brief 数据转义处理
 * @param src 源数据
 * @param src_len 源数据长度
 * @param dst 目标缓冲区
 * @param dst_len 目标缓冲区长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_escape_data(const uint8_t *src, uint16_t src_len, uint8_t *dst, uint16_t *dst_len)
{
    if (src == NULL || dst == NULL || dst_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint16_t dst_index = 0;
    for (uint16_t i = 0; i < src_len; i++) {
        if (src[i] == EDQ152_PRO_FRAME_TAIL) {
            // 0x0A转义成0x09 0x01
            if (dst_index + 1 >= *dst_len) {
                return ESP_ERR_NO_MEM;
            }
            dst[dst_index++] = 0x09;
            dst[dst_index++] = 0x01;
        } else if (src[i] == 0x09) {
            // 0x09转义成0x09 0x00
            if (dst_index + 1 >= *dst_len) {
                return ESP_ERR_NO_MEM;
            }
            dst[dst_index++] = 0x09;
            dst[dst_index++] = 0x00;
        } else {
            if (dst_index >= *dst_len) {
                return ESP_ERR_NO_MEM;
            }
            dst[dst_index++] = src[i];
        }
    }
    
    *dst_len = dst_index;
    return ED_OK;
}

/**
 * @brief 数据反转义处理
 * @param src 源数据
 * @param src_len 源数据长度
 * @param dst 目标缓冲区
 * @param dst_len 目标缓冲区长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_unescape_data(const uint8_t *src, uint16_t src_len, uint8_t *dst, uint16_t *dst_len)
{
    if (src == NULL || dst == NULL || dst_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint16_t dst_index = 0;
    for (uint16_t i = 0; i < src_len; i++) {
        if (src[i] == 0x09 && (i + 1) < src_len) {
            if (src[i + 1] == 0x01) {
                // 0x09 0x01反转义成0x0A
                if (dst_index >= *dst_len) {
                    return ESP_ERR_NO_MEM;
                }
                dst[dst_index++] = EDQ152_PRO_FRAME_TAIL;
                i++; // 跳过下一个字节
            } else if (src[i + 1] == 0x00) {
                // 0x09 0x00反转义成0x09
                if (dst_index >= *dst_len) {
                    return ESP_ERR_NO_MEM;
                }
                dst[dst_index++] = 0x09;
                i++; // 跳过下一个字节
            } else {
                // 无效转义序列，保持原样
                if (dst_index >= *dst_len) {
                    return ESP_ERR_NO_MEM;
                }
                dst[dst_index++] = src[i];
            }
        } else {
            if (dst_index >= *dst_len) {
                return ESP_ERR_NO_MEM;
            }
            dst[dst_index++] = src[i];
        }
    }
    
    *dst_len = dst_index;
    return ED_OK;
}
/**
 * @brief 更新消息ID计数器
 * @param self edq152_t 结构体指针
 * This function increments the message ID counter and logs the new value.
 */
void edq152_update_msg_id(edq152_t* self)
{
    if (self == NULL) {
        ED_LOGE(TAG, "edq152_update_msg_id: self is NULL");
        return;
    }
    self->msg_id_counter++;
    ED_LOGD(TAG, "Updated message ID to %d", self->msg_id_counter);
}

/**
 * @brief 构建数据帧
 * @param op 操作类型
 * @param cmd 命令字
 * @param frame_buffer 数据指针
 * @param data_len 数据长度
 * @param frame_buf 帧缓冲区
 * @param frame_len 帧长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_pack_data(uint16_t msg_id,  edq152_op_t op, edq152_type_t cmd,const uint8_t *data, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
{
    if (frame_buf == NULL || frame_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint16_t total_len = EDQ152_PRO_MIN_FRAME_LEN + data_len;
    if (total_len > *frame_len) {
        return ESP_ERR_NO_MEM;
    }
    
    uint16_t index = 0;
    uint8_t  tmp_buffer[EDQ152_PRO_MAX_FRAME_LEN];
    
    // 帧头
    tmp_buffer[index++] = EDQ152_PRO_FRAME_HEADER_1;
    tmp_buffer[index++] = EDQ152_PRO_FRAME_HEADER_2;
    
    // 长度
    tmp_buffer[index++] = (total_len >> 8) & 0xFF;
    tmp_buffer[index++] = total_len & 0xFF;
    
    // 消息ID
    tmp_buffer[index++] = ((msg_id) >> 8) & 0xFF;
    tmp_buffer[index++] = (msg_id) & 0xFF;
    
    // 操作类型
    tmp_buffer[index++] = op;
    // TLV type
    tmp_buffer[index++] = cmd;
    // TLV length
    tmp_buffer[index++] = (data_len >> 8) & 0xFF;
    tmp_buffer[index++] = data_len & 0xFF;
    // 数据内容
    if(data != NULL && data_len > 0)
    {
        memcpy(&tmp_buffer[index], data, data_len);
        index += data_len;
    }
    // 计算校验和（不包括帧尾）
    uint8_t checksum = edq152_checksum(tmp_buffer, index);
    tmp_buffer[index++] = checksum;
    //转义
    edq152_escape_data(tmp_buffer, index, frame_buf, frame_len);
    // 帧尾
    frame_buf[(*frame_len)++] = EDQ152_PRO_FRAME_TAIL;
    ED_LOGD(TAG, "Build frame: op=0x%02X, cmd=0x%02X, len=%d", op, cmd, *frame_len);
    return ED_OK;
}

/**
 * @brief 主动发送状态上报
 * @param cmd 命令字
 * @param frame_buffer 数据指针
 * @param data_len 数据长度
 * @param frame_buf 帧缓冲区
 * @param frame_len 帧长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_send_status(edq152_t* self, edq152_type_t cmd, const uint8_t *data, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
{
    ed_err_t ret = ED_OK;
    ret = edq152_pack_data(self->msg_id_counter, EDQ152_PRO_OP_STATUS, cmd, data, data_len, frame_buf, frame_len);
    edq152_update_msg_id(self);
    return ret;
}

/**
 * @brief 发送响应帧
 * @param msg_id 原始消息ID
 * @param cmd 命令字
 * @param frame_buffer 响应数据
 * @param data_len 响应数据长度
 * @param frame_buf 帧缓冲区
 * @param frame_len 帧长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_send_response(uint16_t msg_id, edq152_type_t cmd, const uint8_t *frame_buffer, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
{
    if (frame_buf == NULL || frame_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint16_t total_len = EDQ152_PRO_MIN_FRAME_LEN + data_len;
    if (total_len > *frame_len) {
        return ESP_ERR_NO_MEM;
    }
    
    uint16_t index = 0;
    
    // 帧头
    frame_buf[index++] = EDQ152_PRO_FRAME_HEADER_1;
    frame_buf[index++] = EDQ152_PRO_FRAME_HEADER_2;
    // 长度
    frame_buf[index++] = (total_len >> 8) & 0xFF;
    frame_buf[index++] = total_len & 0xFF;
    // 消息ID（使用原始消息ID）
    frame_buf[index++] = (msg_id >> 8) & 0xFF;
    frame_buf[index++] = msg_id & 0xFF;
    // 操作类型（响应）
    frame_buf[index++] = EDQ152_PRO_OP_REPORT;
    // TLV type
    frame_buf[index++] = cmd;
    // TLV length
    frame_buf[index++] = (data_len >> 8) & 0xFF;
    frame_buf[index++] = data_len & 0xFF;
    // TLV value
    if (frame_buffer != NULL && data_len > 0) {
        memcpy(&frame_buf[index], frame_buffer, data_len);
        index += data_len;
    }
    // 计算校验和
    uint8_t checksum = edq152_checksum(frame_buf, index);
    frame_buf[index++] = checksum;
    // 帧尾
    frame_buf[index++] = EDQ152_PRO_FRAME_TAIL;
    *frame_len = index;
    ED_LOGD(TAG, "Build response frame: msg_id=%d, cmd=0x%02X, len=%d", msg_id, cmd, *frame_len);
    return ED_OK;
}

/**
 * @brief 波特率枚举转换为实际波特率值
 * @param baudrate 波特率枚举
 * @return 实际波特率值
 */
uint32_t edq152_get_baudrate_value(edq152_baudrate_t baudrate)
{
    switch (baudrate) {
        case EDQ152_PRO_BAUD_9600:   return 9600;
        case EDQ152_PRO_BAUD_19200:  return 19200;
        case EDQ152_PRO_BAUD_38400:  return 38400;
        case EDQ152_PRO_BAUD_57600:  return 57600;
        case EDQ152_PRO_BAUD_115200: return 115200;
        case EDQ152_PRO_BAUD_256000: return 256000;
        default:                   return 256000; // 默认返回最高波特率
    }
}
/**
 * @brief 发送命令并等待响应
 * @param op 操作码
 * @param cmd 命令码
 * @param frame_buffer 附加数据
 * @param data_len 附加数据长度
 * @param response 响应数据指针
 * @param resp_len 响应数据长度
 * @param timeout_ms 超时时间（毫秒）
 * * 该函数用于发送命令到雷达模块并等待响应。
 * * 它会构建命令帧，发送到雷达模块，并在指定的超时时间内等待响应。
 * * 如果在超时时间内收到响应，则将响应数据存储到提供的
 */
static ed_err_t edq152_send_command_and_wait(edq152_t* self, uint8_t op, uint8_t cmd,
                                       const uint8_t *data, uint16_t data_len,
                                       uint8_t **response, uint16_t *resp_len,
                                       uint32_t timeout_ms)
{
    uint16_t counter = 0;
    ed_err_t ret = ED_OK;
    uint8_t  frame_buffer[EDQ152_PRO_MAX_FRAME_LEN];
    uint16_t frame_len = EDQ152_PRO_MAX_FRAME_LEN;
    // 构建命令帧
    ret = edq152_pack_data(self->msg_id_counter, op, cmd, data, data_len, frame_buffer, &frame_len);
    edq152_update_msg_id(self);
    if (ret != ED_OK)
    {
        ED_LOGW(TAG, "build command frame failed: %d", ret);
        return ret;
    }
    if (frame_len > 50) {//判断构建的帧长度是否过大
        ED_LOGE(TAG, "frame_len too large (max 50): %u (op=0x%02X, cmd=0x%02X, data_len=%u)", frame_len, op, cmd, data_len);
        return ED_FAIL;
    }
    // 获取消息ID
    self->expected_msg_id = (frame_buffer[4] << 8) | frame_buffer[5];
    // 清除之前的响应
    self->received_response = NULL;
    self->received_response_len = 0;

    // 发送前输出全部数据内容
    {
        char hexstr[256] = {0};
        int offset = 0;
        for (int i = 0; i < frame_len && offset < (int)sizeof(hexstr) - 4; i++) {
            offset += snprintf(hexstr + offset, sizeof(hexstr) - offset, "%02X ", frame_buffer[i]);
        }
        ED_LOGI(TAG, "Send frame data: %s", hexstr);
    }
    // 发送命令
    ret = ed_radar_send_data(frame_buffer, frame_len);
    if (ret != ED_OK)
    {
        ED_LOGW(TAG, "Send command frame failed: %d", ret);
        return ret;
    }
    self->ack_status = 0; /**< 重置ACK状态 */
    ED_LOGI(TAG, "Sent command: op=0x%02X, cmd=0x%02X, len=%d, waiting for response...", op, cmd, frame_len);
    
    // 等待响应
    while(self->ack_status == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(1)); /**< 等待1ms */
        counter++;
        if (counter > timeout_ms) /**< 如果等待超过timeout_ms */
        {
            ED_LOGW(TAG, "ACK not received after %dms", timeout_ms);
            return ED_FAIL; /**< 跳出等待ACK的循环 */
        }
    }
    if (self->received_response != NULL)
    {
        *response = self->received_response;
        *resp_len = self->received_response_len;
        ED_LOGD(TAG, "Received response: %d bytes", *resp_len);
    }
    return ED_OK;
}
/**
 * @brief 发送命令并多次尝试等待响应
 * @param op 操作码
 * @param cmd 命令码
 * @param data 附加数据
 * @param data_len 附加数据长度
 * @param response 响应数据指针
 * @param resp_len 响应数据长度
 * @param timeout_ms 超时时间（毫秒）
 * @param times 重试次数
 * * 该函数用于发送命令到雷达模块并在多次尝试中等待响应。
 * * 它会构建命令帧，发送到雷达模块，并在指定的超时时间内等待响应。
 */
static ed_err_t edq152_send_command_and_wait_several_time(edq152_t* self, uint8_t op, uint8_t cmd,
                                       const uint8_t *data, uint16_t data_len,
                                       uint8_t **response, uint16_t *resp_len,
                                       uint32_t timeout_ms, uint32_t times)
{
    int retry = 0;
    ed_err_t ret = ED_FAIL;
    
    // 尝试获取互斥锁，每次等待1ms，最长等待5000ms
    if (self->tx_mutex != NULL) {
        uint32_t wait_count = 0;
        while (xSemaphoreTake((SemaphoreHandle_t)self->tx_mutex, pdMS_TO_TICKS(1)) != pdTRUE) {
            wait_count++;
            if (wait_count >= 5000) {
                ED_LOGW(TAG, "Failed to acquire tx_mutex after 5000ms");
                return ED_FAIL;
            }
        }
        ED_LOGD(TAG, "Acquired tx_mutex after %ldms", wait_count);
    }
    
    while (retry < times) {
        ret = edq152_send_command_and_wait(self, op, cmd, data, data_len, response, resp_len, timeout_ms);
        if (ret == ED_OK) {
            break;
        }
        retry++;
    }
    
    // 发送完成后等待233ms再释放锁
    if (self->tx_mutex != NULL) {
        vTaskDelay(pdMS_TO_TICKS(233));
        xSemaphoreGive((SemaphoreHandle_t)self->tx_mutex);
        ED_LOGD(TAG, "Released tx_mutex after 233ms delay");
    }
    
    return ret;
}


/**
 * @brief 处理雷达数据
 * @param frame_buffer 数据指针
 * @param len 数据长度
 * @return ESP_OK成功，其他失败
 */
ed_err_t edq152_data_handle(edq152_t* self)
{
    uint16_t counter = 0; // 用于重试计数
    uint16_t total_len = 0;
    uint16_t rev_len = 0;
    uint16_t index = 0;
    uint16_t msg_id = 0;
    uint8_t  op = 0;
    uint8_t  cmd = 0;
    uint16_t tlv_len = 0;
    uint8_t frame_buffer[EDQ152_PRO_MAX_FRAME_LEN] = {0};
    // 检查帧头
    ED_LOGD(TAG, "Start receiving data...");
    while(1)
    {
        rev_len = ed_radar_receive_data(&frame_buffer[0], 1);
        if(frame_buffer[0] == EDQ152_PRO_FRAME_HEADER_1)
        {
            rev_len = ed_radar_receive_data(&frame_buffer[1], 1);
            if(frame_buffer[1] == EDQ152_PRO_FRAME_HEADER_2)
            {
                ED_LOGD(TAG, "Frame header found: %02X %02X", frame_buffer[0], frame_buffer[1]);
                break;
            }
            else
            {
                ED_LOGD(TAG, "Other header found: %02X %02X", frame_buffer[0], frame_buffer[1]);
                vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
                continue;
            }
        }
        else{
            ED_LOGD(TAG, "Wait receiving data...");
        }
        vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
    }
    index += 2; // 跳过帧头
    // 读取数据长度
    rev_len = ed_radar_receive_data(&frame_buffer[index], 2);
    while(rev_len < 2)
    {
        // 如果接收的数据长度小于预期，继续接收
        uint8_t temp_data[2] = {0};
        uint16_t temp_len = ed_radar_receive_data(temp_data, 2 - rev_len);
        if(temp_len <= 0)
        {
            counter++;
            if(counter > 10) // 如果连续5次没有接收到数据，则认为接收失败
            {
                ED_LOGW(TAG, "Failed to read frame_buffer length after multiple attempts");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
            continue;
        }
        memcpy((uint8_t*)&frame_buffer[index] + rev_len, temp_data, temp_len);
        rev_len += temp_len;
        vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
    }
    total_len = (frame_buffer[index] << 8) | (frame_buffer[index+1]); // 获取帧长度
    index += 2; // 跳过长度字段
    ED_LOGD(TAG, "Received frame length: %d", total_len);
    if(total_len < EDQ152_PRO_MIN_FRAME_LEN || total_len > EDQ152_PRO_MAX_FRAME_LEN)
    {
        if (total_len == 9) {
            // 某些模块恢复出厂设置等命令可能返回9字节的特殊帧，做兼容处理
            ED_LOGW(TAG, "Special 9-byte frame received, treat as ACK or ignore. Frame: ");
            char hexstr[32] = {0};
            for (int i = 0; i < 9; i++) {
                char tmp[4];
                snprintf(tmp, sizeof(tmp), "%02X ", frame_buffer[i]);
                strcat(hexstr, tmp);
            }
            ED_LOGW(TAG, "[9B] %s", hexstr);
            // 可根据实际协议决定是否设置ack_status等
            self->ack_status = 1;
            self->received_response = NULL;
            self->received_response_len = 0;
            return ED_OK;
        }
        ED_LOGW(TAG, "Invalid frame length: %d", total_len);
        return ED_FAIL;
    }
    // 读取剩余数据
    rev_len = ed_radar_receive_data(&frame_buffer[index], (total_len - index)); //扣除帧头、长度共四个字节
    while(rev_len < (total_len - index))
    {
        // 如果接收的数据长度小于预期，继续接收
        uint8_t temp_data[EDQ152_PRO_MAX_FRAME_LEN] = {0};
        uint16_t temp_len = ed_radar_receive_data(temp_data, (total_len - index) - rev_len);
        if(temp_len <= 0)
        {
            counter++;
            if(counter > 10) // 如果连续5次没有接收到数据，则认为接收失败
            {
                ED_LOGW(TAG, "Failed to read frame_buffer length after multiple attempts");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
            continue;
        }
        memcpy(&frame_buffer[index] + rev_len, temp_data, temp_len);
        rev_len += temp_len;
        vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
    }
    // 读取帧尾
    if(frame_buffer[total_len - 1] != EDQ152_PRO_FRAME_TAIL)
    {
        ED_LOGW(TAG, "Invalid frame tail: %02X", frame_buffer[total_len - 1]);
        return ED_FAIL;
    }
    // 计算校验和
    if(frame_buffer[total_len - 2] != edq152_checksum(frame_buffer, total_len - 2))
    {
        ED_LOGW(TAG, "Checksum error");
        return ED_FAIL;
    }
     /**< 检查帧信息*/
    msg_id  = (frame_buffer[index++] << 8);
    msg_id |= frame_buffer[index++];
    op      = frame_buffer[index++];
    cmd     = frame_buffer[index++];
    tlv_len = (frame_buffer[index++] << 8);
    tlv_len |= frame_buffer[index++];

    if(cmd != EDQ152_PRO_TYPE_REPORT_DATA)//过滤状态上报的日志
    ED_LOGI(TAG, "Received response: msg_id=%d, op=0x%02X, cmd=0x%02X, len=%d", msg_id, op, cmd, tlv_len);

    // 处理响应
    if (op == EDQ152_PRO_OP_REPORT && (msg_id <= (self->expected_msg_id + 1)) && (msg_id >= (self->expected_msg_id - 1))) //msgid 容错处理
    { // REPORT响应    
        ED_LOGI(TAG, "Received REPORT response data");
        if (tlv_len > 0 && tlv_len <= ED_RADAR_UART_BUFFER_SIZE)
        {           
            memcpy(self->response_buffer, &frame_buffer[index], (uint8_t)tlv_len);
            self->received_response = self->response_buffer;
            self->received_response_len = tlv_len;
            self->ack_status = 1;
            ED_LOGI(TAG, "Ack status set to 1");
        }
        else
        {
            ED_LOGE(TAG, "REPORT response data length invalid: tlv_len=%u, buffer_size=%u", tlv_len, (unsigned)ED_RADAR_UART_BUFFER_SIZE);
        }
    }
    else if (op == EDQ152_PRO_OP_STATUS && cmd == EDQ152_PRO_TYPE_REPORT_DATA )
    { // 主动状态上报
        ED_LOGD(TAG, "Received radar status report data");
        if (tlv_len > 0)
        {
            self->data.channel_count = frame_buffer[index++];
            ED_LOGD(TAG, "Channel count: %d", self->data.channel_count);
            for (int i = 0; i < self->data.channel_count; i++)
            {
                self->data.channels[i].channel = frame_buffer[index++];
                self->data.channels[i].delay_presence = frame_buffer[index++];
                self->data.channels[i].target_state = frame_buffer[index++];
                self->data.channels[i].motion_direction = frame_buffer[index++];
                self->data.channels[i].target_distance = (frame_buffer[index++] << 8);
                self->data.channels[i].target_distance |= frame_buffer[index++];
                self->data.channels[i].target_angle = (int8_t)frame_buffer[index++];
                ED_LOGD(TAG, "Channel%d: Present=%d, Status=%d, Motion=%d, Distance=%dmm, Angle=%d°",
                       self->data.channels[i].channel, self->data.channels[i].delay_presence, 
                       self->data.channels[i].target_state, self->data.channels[i].motion_direction, 
                       self->data.channels[i].target_distance, self->data.channels[i].target_angle);
            }
            self->data.data_changed = 1; /**< 标记数据已更新 */
        }
    }
    else if (op == EDQ152_PRO_OP_STATUS && cmd == EDQ152_PRO_TYPE_DEBUG_DATA )
    { // 主动状态上报能量值
        ESP_LOGD(TAG, "Received radar status report data");
        if (tlv_len > 0)
        {
            for(int i = 0; i < tlv_len; i++)
            {
                self->data.data_energy[i] = (frame_buffer[index++]);
            }
            self->data.data_energy_flag = 1; /**< 标记数据已更新 */
            // 输出能量数组日志
            char energy_str[256] = {0};
            int offset = 0;
            for(int i = 0; i < tlv_len && offset < (int)sizeof(energy_str) - 4; i++) {
                offset += snprintf(energy_str + offset, sizeof(energy_str) - offset, "%d ", self->data.data_energy[i]);
            }
            ED_LOGI(TAG, "Energy array: %s", energy_str);
        }
    }
    else if (op == EDQ152_PRO_OP_REPORT && cmd == EDQ152_PRO_TYPE_FACTORY_RESET) {
        // 处理恢复出厂设置的响应
        ED_LOGI(TAG, "Factory reset command acknowledged");
        self->ack_status = 1; // 设置ACK状态
        self->received_response = NULL;
        self->received_response_len = 0;
    }
    else
    {
        // 其他情况，输出收到的内容（十六进制字符串）
        char hexstr[256] = {0};
        int offset = 0;
        for (int i = 0; i < total_len && offset < (int)sizeof(hexstr) - 4; i++) {
            offset += snprintf(hexstr + offset, sizeof(hexstr) - offset, "%02X ", frame_buffer[i]);
        }
        ED_LOGW(TAG, "[Unhandled] op=0x%02X cmd=0x%02X len=%d, raw: %s", op, cmd, tlv_len, hexstr);
    }
    
    return ED_OK;
}


/**
 * @brief 设置能量值上报开关
 * @param onoff 1 开启，0 关闭
 * @return ED_OK 成功，其他值失败
 * 该函数用于设置能量值上报的开关状态。
 * 如果 onoff 参数不是 0 或 1，则返回错误。
 */
ed_err_t edq152_set_energy_notify_onoff(edq152_t* self, uint8_t onoff)
{
    if (onoff != 0 && onoff != 1) {
        ED_LOGE(TAG, "Invalid onoff value: %d", onoff);
        return ED_FAIL;
    }
    uint8_t frame_buffer[1] = {onoff};
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting energy notify on/off to %d...", onoff);
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_DEBUG_MODE , frame_buffer, sizeof(frame_buffer), &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        self->config.debug_mode = response[0]; // 更新配置
        ED_LOGD(TAG, "Set energy notify on/off successfully: %d", onoff);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set energy notify on/off");
    return ED_FAIL;
}


/**
 * @brief 获取雷达延时有无人状态
 * @return 1 有人，0 无人
 * 
 * 该函数遍历所有通道，检查是否有通道的延时有无人状态为1（表示有人）。
 * 如果找到至少一个通道有人的状态，则返回1，否则返回0。
 */
uint8_t edq152_get_delay_presence(edq152_t* self)
{
    for(int i = 0; i < self->data.channel_count; i++)
    {
        if(self->data.channels[i].delay_presence == 1)
        {
            ED_LOGD(TAG, "Have person detected on channel %d", self->data.channels[i].channel);
            return 1; // 有人
        }
    }
    return 0;
}

/**
 * @brief 设置检测延时
 * @param delay_seconds 延时秒数
 * @return ED_OK 成功，其他值失败W
 */
ed_err_t edq152_set_detect_delay_time(edq152_t* self, uint16_t delay_seconds)
{
    uint8_t frame_buffer[2] = {0};
    uint8_t *response;
    uint16_t resp_len;
    if (delay_seconds < 1) {
        delay_seconds = 1; // 最小延时为1秒
    }
    ED_LOGD(TAG, "Setting detect delay time to %d...", delay_seconds);
    frame_buffer[0] = (delay_seconds >> 8) & 0xFF; // 高字节
    frame_buffer[1] = delay_seconds & 0xFF;
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_DETECT_DELAY, frame_buffer, 2, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        uint16_t new_delay = (response[0] << 8) | response[1];
        self->config.detect_delay = new_delay;
        ED_LOGD(TAG, "Set detection delay successfully: %d seconds", new_delay);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set detect delay time");
    return ED_FAIL;

}

/**
 * @brief 设置检测距离
 * @param distance_m 检测距离（毫米）
 */
ed_err_t edq152_set_detect_distance(edq152_t* self, edq152_channel_range_t channel_data)
{
    if (channel_data.channel < 1 || channel_data.channel > 4) {
        ED_LOGE(TAG, "Invalid channel number: %d", channel_data.channel);
        return ED_FAIL;
    }
    if (channel_data.max_motion_angle < -90 || channel_data.max_motion_angle > 90) {
        ED_LOGE(TAG, "Invalid max_motion_angle: %d ", channel_data.max_motion_angle);
        return ED_FAIL;
    }
    if (channel_data.min_motion_angle < -90 || channel_data.min_motion_angle > 90) {
        ED_LOGE(TAG, "Invalid min_motion_angle: %d ", channel_data.min_motion_angle);
        return ED_FAIL;
    }
    if (channel_data.max_presence_angle < -90 || channel_data.max_presence_angle > 90) {
        ED_LOGE(TAG, "Invalid max_presence_angle: %d ", channel_data.max_presence_angle);
        return ED_FAIL;
    }
    if (channel_data.min_presence_angle < -90 || channel_data.min_presence_angle > 90) {
        ED_LOGE(TAG, "Invalid min_presence_angle: %d ", channel_data.min_presence_angle);
        return ED_FAIL;
    }
    if (channel_data.max_motion_dist > 6000) {
        ED_LOGE(TAG, "Invalid max_motion_dist: %d mm", channel_data.max_motion_dist);
        return ED_FAIL;
    }
    if (channel_data.min_motion_dist > 6000) {
        ED_LOGE(TAG, "Invalid min_motion_dist: %d mm", channel_data.min_motion_dist);
        return ED_FAIL;
    }
    if (channel_data.max_presence_dist > 6000) {
        ED_LOGE(TAG, "Invalid max_presence_dist: %d mm", channel_data.max_presence_dist);
        return ED_FAIL;
    }
    if (channel_data.min_presence_dist > 6000) {
        ED_LOGE(TAG, "Invalid min_presence_dist: %d mm", channel_data.min_presence_dist);
        return ED_FAIL;
    }   
    // 构建命令帧
    uint8_t frame_buffer[13] = {0};
    frame_buffer[0] = channel_data.channel;
    frame_buffer[1] = (channel_data.min_motion_dist >> 8) & 0xFF; // 高字节
    frame_buffer[2] = channel_data.min_motion_dist & 0xFF; // 低字节
    frame_buffer[3] = (channel_data.max_motion_dist >> 8) & 0xFF; // 高字节
    frame_buffer[4] = channel_data.max_motion_dist & 0xFF; // 低字节
    frame_buffer[5] = (uint8_t)channel_data.min_motion_angle;
    frame_buffer[6] = (uint8_t)channel_data.max_motion_angle;
    frame_buffer[7] = (channel_data.min_presence_dist >> 8) & 0xFF; // 高字节
    frame_buffer[8] = channel_data.min_presence_dist & 0xFF; // 低字节
    frame_buffer[9] = (channel_data.max_presence_dist >> 8) & 0xFF; // 高字节
    frame_buffer[10] = channel_data.max_presence_dist & 0xFF; // 低字节
    frame_buffer[11] = (uint8_t)channel_data.min_presence_angle;
    frame_buffer[12] = (uint8_t)channel_data.max_presence_angle;
    uint8_t *response;
    uint16_t resp_len;  
    ED_LOGD(TAG, "Setting detect distance for channel %d", channel_data.channel);
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_CHANNEL_RANGE, frame_buffer, sizeof(frame_buffer), &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    { 
        ED_LOGD(TAG, "Set detect distance successfully for channel %d", channel_data.channel);
        // 更新配置
        self->config.channel_ranges[channel_data.channel - 1].channel = channel_data.channel;
        self->config.channel_ranges[channel_data.channel - 1].max_motion_angle = channel_data.max_motion_angle;
        self->config.channel_ranges[channel_data.channel - 1].min_motion_angle = channel_data.min_motion_angle;
        self->config.channel_ranges[channel_data.channel - 1].max_presence_angle = channel_data.max_presence_angle;  
        self->config.channel_ranges[channel_data.channel - 1].min_presence_angle = channel_data.min_presence_angle;
        self->config.channel_ranges[channel_data.channel - 1].max_motion_dist = channel_data.max_motion_dist;
        self->config.channel_ranges[channel_data.channel - 1].min_motion_dist = channel_data.min_motion_dist;
        self->config.channel_ranges[channel_data.channel - 1].max_presence_dist = channel_data.max_presence_dist;
        self->config.channel_ranges[channel_data.channel - 1].min_presence_dist = channel_data.min_presence_dist;
        ED_LOGI(TAG, "Channel %d: Max Motion Angle=%d, Min Motion Angle=%d, Max Presence Angle=%d, Min Presence Angle=%d, Max Motion Dist=%dmm, Min Motion Dist=%dmm, Max Presence Dist=%dmm, Min Presence Dist=%dmm",
                    channel_data.channel, channel_data.max_motion_angle, channel_data.min_motion_angle,
                    channel_data.max_presence_angle, channel_data.min_presence_angle,
                    channel_data.max_motion_dist, channel_data.min_motion_dist,
                    channel_data.max_presence_dist, channel_data.min_presence_dist);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set detect distance for channel %d", channel_data.channel);
    return ED_FAIL;
}
/**
 * @brief 设置（运动）触发灵敏度
 * @param door 起始通道号
 * @param sensitivity 灵敏度值（1-100）
 * 
 * 该函数用于设置运动触发的灵敏度。
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_set_sensitivity_motion(edq152_t* self, uint8_t door, uint8_t* sensitivity, uint8_t channel_num)
{
    if(door + channel_num > 41)
    {
        ED_LOGE(TAG, "Invalid door number: %d", door);
        return ED_FAIL;
    }
    // 构建命令帧，长度=1(door)+channel_num
    uint8_t *frame_buffer = (uint8_t*)calloc(1 + channel_num, sizeof(uint8_t));
    if (!frame_buffer) {
        ED_LOGE(TAG, "Failed to allocate frame_buffer");
        return ED_FAIL;
    }
    frame_buffer[0] = door; // 通道号
    for(int i = 0; i < channel_num; i++)
    {
        if (sensitivity[i] > 100) 
        {
            sensitivity[i] = 100; // 限制灵敏度值在1-100之间
            ED_LOGW(TAG, "Invalid sensitivity[%d] value: %d, set to 100", i, sensitivity[i]);
        }
        frame_buffer[i+1] = sensitivity[i]; // 灵敏度值 
    }
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting motion sensitivity ");
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_MOTION_THRESHOLD, frame_buffer, 1 + channel_num, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        ED_LOGD(TAG, "Set motion sensitivity successfully for door %d", door);
        // 更新配置
        for(int i = 0; i < channel_num; i++)
        {
            self->config.motion_threshold[(door-1)+i] = sensitivity[i];
            ED_LOGD(TAG, "Door %d: Sensitivity=%d", door+i, sensitivity[i]);
        }
        free(frame_buffer);
        return ED_OK;
    }
    if (ret != ED_OK) {
        ED_LOGW(TAG, "Failed to set motion sensitivity: ret=%d", ret);
    } else if (resp_len < 1) {
        ED_LOGW(TAG, "Failed to set motion sensitivity: response length too short (%u)", resp_len);
    } else {
        ED_LOGW(TAG, "Failed to set motion sensitivity: unknown error");
    }
    free(frame_buffer);
    return ED_FAIL;
}

/**
 * @brief 设置（存在）保持存在的灵敏度
 * @param sensitivity 灵敏度值
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_set_sensitivity_presence(edq152_t* self, uint8_t door, uint8_t* sensitivity, uint8_t channel_num)
{

    if(door + channel_num > 41)
    {
        ED_LOGW(TAG, "Invalid door number: %d", door);
        return ED_FAIL;
    }
    // 构建命令帧，长度=1(door)+channel_num
    uint8_t *frame_buffer = (uint8_t*)calloc(1 + channel_num, sizeof(uint8_t));
    if (!frame_buffer) {
        ED_LOGW(TAG, "Failed to allocate frame_buffer");
        return ED_FAIL;
    }
    frame_buffer[0] = door; // 通道号
    for(int i = 0; i < channel_num; i++)
    {
        if (sensitivity[i] > 100) 
        {
            sensitivity[i] = 100; // 限制灵敏度值在1-100之间
            ED_LOGW(TAG, "Invalid sensitivity[%d] value: %d, set to 100", i, sensitivity[i]);
        }
        frame_buffer[i+1] = sensitivity[i]; // 灵敏度值 
    }
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting motion sensitivity ");
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_PRESENCE_THRESHOLD, frame_buffer, 1 + channel_num, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        ED_LOGI(TAG, "Set presence sensitivity successfully for door %d", door);
        // 更新配置
        for(int i = 0; i < channel_num; i++)
        {
            self->config.presence_threshold[(door-1)+i] = sensitivity[i];
            ED_LOGD(TAG, "Door %d: Sensitivity=%d", door+i, sensitivity[i]);
        }
        free(frame_buffer);
        return ED_OK;
    }
    if (ret != ED_OK) {
        ED_LOGW(TAG, "Failed to set presence sensitivity: ret=%d", ret);
    } else if (resp_len < 1) {
        ED_LOGW(TAG, "Failed to set presence sensitivity: response length too short (%u)", resp_len);
    } else {
        ED_LOGW(TAG, "Failed to set presence sensitivity: unknown error");
    }
    free(frame_buffer);
    return ED_FAIL;
}
/**
 * @brief 获取产品信息
 */
ed_err_t edq152_get_product_info(edq152_t* self)
{
    uint8_t *response;
    uint16_t resp_len;

    ED_LOGI(TAG, "getting product information");
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_GET, EDQ152_PRO_TYPE_PRODUCT_INFO, NULL, 0, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 3)
    {
        self->config.protocol_version = response[0];
        self->config.vendor_id = (response[1] << 8) | response[2];

        ED_LOGD(TAG, "product info: protocol version=0x%02X, manufacture ID=0x%04X",
               self->config.protocol_version, self->config.vendor_id);
        return ED_OK;
    }
    return ED_FAIL;
}

/**
 * @brief 获取模块信息
 */
ed_err_t edq152_get_module_info(edq152_t* self)
{
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Getting module info...");
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_GET, EDQ152_PRO_TYPE_MODULE_INFO, NULL, 0, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 16)
    {
        memcpy(self->config.device_id, response, 9);
        self->config.device_id[9] = '\0';
        memcpy(self->config.firmware_version, &response[10], 6);
        self->config.firmware_version[6] = '\0';

        ED_LOGD(TAG, "Module info: Device ID=%s, Firmware version=%s",
               self->config.device_id, self->config.firmware_version);
        return ED_OK;
    }

    ED_LOGE(TAG, "Failed to get module info");
    return ED_FAIL;
}
/**
 * @brief 设置状态上报频率
 */
ed_err_t edq152_set_report_frequency(edq152_t* self, uint16_t freq_100ms)
{
    uint8_t frame_buffer[2] = {(freq_100ms >> 8) & 0xFF, freq_100ms & 0xFF};
    uint8_t *response;
    uint16_t resp_len;

    ED_LOGD(TAG, "Setting report frequency to %d*100ms...", freq_100ms);
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_REPORT_FREQ, frame_buffer, 2, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 2)
    {
        uint16_t new_freq = (response[0] << 8) | response[1];
        self->config.report_freq = new_freq;

        ED_LOGD(TAG, "Set report frequency successfully: %d*100ms", new_freq);
        return ED_OK;
    }

    ED_LOGE(TAG, "Failed to set report frequency");
    return ED_FAIL;
}

/**
 * @brief 设置工作模式
 */
static ed_err_t edq152_set_work_mode(edq152_t* self, uint8_t mode)
{
    uint8_t frame_buffer[1] = {mode};
    uint8_t *response;
    uint16_t resp_len;

    ED_LOGD(TAG, "Setting work mode to %s...", (mode == 1) ? "Normal" : "Off");
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_WORK_MODE, frame_buffer, 1, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        self->config.work_mode = response[0];

        ED_LOGD(TAG, "Set work mode successfully: %s",
               (self->config.work_mode == 1) ? "Normal" : "Off");
        return ED_OK;
    }

    ED_LOGE(TAG, "Failed to set work mode");
    return ED_FAIL;
}

/**
 * @brief 设置波特率
 * @param baudrate 波特率枚举
 * @return ED_OK 成功，其他值失败
 * * 该函数用于设置雷达模块的波特率。
 * * 它会发送设置波特率的命令，并在成功后更新配置。
 * * 如果设置成功，将返回ED_OK，否则返回ED_FAIL。
 */
ed_err_t edq152_set_baudrate(edq152_t* self, edq152_baudrate_t baudrate)
{
    uint8_t frame_buffer[1] = {baudrate};
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting baudrate to %ld...", edq152_get_baudrate_value(baudrate));
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_BAUDRATE, frame_buffer, 1, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1)
    {
        self->config.baudrate = response[0];
        ED_LOGD(TAG, "Set baudrate successfully: %ld", edq152_get_baudrate_value(self->config.baudrate));
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set baudrate");
    return ED_FAIL;
}

/**
 * @brief 恢复出厂设置
 * @param self edq152_t 结构体指针
 * @return ED_OK 成功，其他值失败
 * 
 * 该函数用于将雷达模块恢复到出厂默认设置。
 * 执行此操作后，所有配置参数将重置为出厂默认值。
 */
ed_err_t edq152_factory_reset(edq152_t* self)
{
    if (self == NULL) {
        ED_LOGE(TAG, "edq152_factory_reset: self is NULL");
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame_buffer[1] = {1}; // 发送1表示执行恢复出厂设置
    uint8_t *response;
    uint16_t resp_len;

    ED_LOGI(TAG, "Performing factory reset...");
    
    // 发送恢复出厂设置命令
    ed_err_t ret = edq152_send_command_and_wait_several_time(self, EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_FACTORY_RESET, frame_buffer, 1, &response, &resp_len, EDQ152_PRO_TIMEOUT_MS, EDQ152_PRO_RETRY_TIMES);
    if (ret != ED_OK && resp_len >= 1) 
    {
        ED_LOGE(TAG, "Factory reset completed failed");
        return ED_FAIL;
    }
    memset(&self->config, 0, sizeof(edq152_config_t)); // 清空当前配置
    memcpy(&self->config, &edq152_default_config, sizeof(edq152_config_t)); // 恢复默认配置
    ED_LOGI(TAG, "Factory reset completed successfully");
    return ED_OK;
}

/**
 * @brief 设置雷达开关状态
 * @param self 设备实例指针
 * @param onoff 1=开，0=关
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_set_radar_onoff(edq152_t* self, uint8_t onoff)
{
    // onoff: 1=开(正常工作模式)，0=关(关闭模式)
    return edq152_set_work_mode(self, onoff ? 1 : 0);
}
/**
 * @brief 初始化EDQ152设备
 * @param dev 设备实例指针
 * @return ED_OK 成功，其他值失败
 * 
 * 该函数用于初始化EDQ152设备实例。
 */
edq152_t* edq152_init(void)
{
    edq152_t* self = malloc(sizeof(edq152_t));
    if (self == NULL) {
        ED_LOGE(TAG, "Failed to allocate memory for EDQ152 device");
        return NULL;
    }
    memcpy(self, &edq152_default_config, sizeof(edq152_t)); // 初始化默认配置
    // 初始化设备实例
    self->msg_id_counter = 1;
    self->expected_msg_id = 0;
    self->received_response = NULL;
    self->received_response_len = 0;
    self->ack_status = 0; /**< 初始化ACK状态 */
    self->response_buffer = malloc(ED_RADAR_UART_BUFFER_SIZE);
    
    if (self->response_buffer == NULL) {
        ED_LOGE(TAG, "Failed to allocate memory for EDQ152 response buffer");
        free(self);
        return NULL;
    }
    
    // 创建发送互斥锁
    self->tx_mutex = (void*)xSemaphoreCreateMutex();
    if (self->tx_mutex == NULL) {
        ED_LOGW(TAG, "Failed to create tx_mutex, continuing without mutex");
    } else {
        ED_LOGI(TAG, "Created tx_mutex for EDQ152 device");
    }
    
    return self;
}
#endif