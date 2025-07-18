#include "ed_radar.h"


#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include <stdlib.h>
#include "ed_common.h"
#include "radar/edq152.h"

const uint8_t EDQ152_MOTION_POWER_THRESHOLD[] =   {30,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,20,15,15,15,15,15,15,15,15,15,15,10,10,10,10,10,10};//运动能量阈值
const uint8_t EDQ152_PRESENCE_POWER_THRESHOLD[] = {100,100,40,30,20,20,20,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10};//存在能量阈值

static const char *TAG           = "edq152";
static uint8_t  ack_status = 0;
/* 缓冲区 */
static uint8_t  response_buffer[ED_RADAR_UART_BUFFER_SIZE];
static uint8_t *received_response = NULL;
static uint16_t received_response_len = 0;
static uint16_t expected_msg_id = 0;

static edq152_t* edq152 = NULL;
/**
 * @brief regist command handle
 * @param cmd 命令字
 * @param handler 处理函数
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_pro_register_cmd_handler(edq152_pro_type_t cmd, edq152_pro_cmd_handler_t handler)
{
    if (handler == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    edq152->protocol.cmd_handlers[cmd] = handler;
    ESP_LOGD(TAG, "regist command handle: 0x%02X", cmd);
    return ED_OK;
}

/**
 * @brief 计算校验和
 * @param frame_buffer 数据指针
 * @param len 数据长度
 * @return 校验和值
 */
uint8_t edq152_pro_checksum(const uint8_t *frame_buffer, uint16_t len)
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
ed_err_t edq152_pro_escape_data(const uint8_t *src, uint16_t src_len, uint8_t *dst, uint16_t *dst_len)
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
ed_err_t edq152_pro_unescape_data(const uint8_t *src, uint16_t src_len, uint8_t *dst, uint16_t *dst_len)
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
 * @brief 构建数据帧
 * @param op 操作类型
 * @param cmd 命令字
 * @param frame_buffer 数据指针
 * @param data_len 数据长度
 * @param frame_buf 帧缓冲区
 * @param frame_len 帧长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_pro_pack_data(edq152_pro_op_t op, edq152_pro_type_t cmd, const uint8_t *data, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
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
    tmp_buffer[index++] = (edq152->protocol.msg_id_counter >> 8) & 0xFF;
    tmp_buffer[index++] = edq152->protocol.msg_id_counter & 0xFF;
    
    // 更新消息ID计数器
    edq152->protocol.msg_id_counter++;
    if (edq152->protocol.msg_id_counter > 0xFFF0) {
        edq152->protocol.msg_id_counter = 1;
    }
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
    uint8_t checksum = edq152_pro_checksum(tmp_buffer, index);
    tmp_buffer[index++] = checksum;
    //转义
    edq152_pro_escape_data(tmp_buffer, index, frame_buf, frame_len);
    // 帧尾
    frame_buf[(*frame_len)++] = EDQ152_PRO_FRAME_TAIL;
    ESP_LOGD(TAG, "Build frame: op=0x%02X, cmd=0x%02X, len=%d", op, cmd, *frame_len);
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
ed_err_t edq152_pro_send_status(edq152_pro_type_t cmd, const uint8_t *data, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
{
    return edq152_pro_pack_data(EDQ152_PRO_OP_STATUS, cmd, data, data_len, frame_buf, frame_len);
}

/**
 * @brief 解析接收到的数据帧
 * @param frame_buffer 接收数据缓冲区
 * @param len 数据长度
 * @param response 响应数据缓冲区指针
 * @param resp_len 响应数据长度指针
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_pro_parse_frame(const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    if (frame_buffer == NULL || len < EDQ152_PRO_MIN_FRAME_LEN) {
        ESP_LOGE(TAG, "Insufficient frame length: %d", len);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 检查帧头
    if (frame_buffer[0] != EDQ152_PRO_FRAME_HEADER_1 || frame_buffer[1] != EDQ152_PRO_FRAME_HEADER_2) {
        ESP_LOGE(TAG, "Frame header error: 0x%02X 0x%02X", frame_buffer[0], frame_buffer[1]);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 检查帧尾
    if (frame_buffer[len - 1] != EDQ152_PRO_FRAME_TAIL) {
        ESP_LOGE(TAG, "Frame tail error: 0x%02X", frame_buffer[len - 1]);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 提取帧长度
    uint16_t frame_len = (frame_buffer[2] << 8) | frame_buffer[3];
    if (frame_len != len) {
        ESP_LOGE(TAG, "Frame length mismatch: expected %d, actual %d", frame_len, len);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 校验和检查
    uint8_t calculated_checksum = edq152_pro_checksum(frame_buffer, len - 2);
    uint8_t received_checksum = frame_buffer[len - 2];
    if (calculated_checksum != received_checksum) {
        ESP_LOGE(TAG, "Checksum error: calculated 0x%02X, received 0x%02X", calculated_checksum, received_checksum);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 提取帧内容
    uint16_t msg_id = (frame_buffer[4] << 8) | frame_buffer[5];
    uint8_t op = frame_buffer[6];
    uint8_t cmd = frame_buffer[7];
    uint16_t tlv_len = (frame_buffer[8] << 8) | frame_buffer[9];
    const uint8_t *tlv_data = (tlv_len > 0) ? &frame_buffer[10] : NULL;
    
    ESP_LOGD(TAG, "Parse frame: msg_id=%d, op=0x%02X, cmd=0x%02X, tlv_len=%d", msg_id, op, cmd, tlv_len);
    
    // 查找命令处理函数
    edq152_pro_cmd_handler_t handler = edq152->protocol.cmd_handlers[cmd];
    if (handler == NULL) {
        ESP_LOGW(TAG, "Unregistered command: 0x%02X", cmd);
        return ESP_ERR_NOT_FOUND;
    }
    
    // 调用命令处理函数
    ed_err_t ret = handler(op, tlv_data, tlv_len, response, resp_len);
    if (ret != ED_OK) {
        ESP_LOGE(TAG, "Command processing failed: 0x%02X, error code: %d", cmd, ret);
        return ret;
    }
    
    ESP_LOGD(TAG, "Command processing success: 0x%02X", cmd);
    return ED_OK;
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
ed_err_t edq152_pro_send_response(uint16_t msg_id, edq152_pro_type_t cmd, const uint8_t *frame_buffer, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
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
    uint8_t checksum = edq152_pro_checksum(frame_buf, index);
    frame_buf[index++] = checksum;
    // 帧尾
    frame_buf[index++] = EDQ152_PRO_FRAME_TAIL;
    *frame_len = index;
    ESP_LOGD(TAG, "Build response frame: msg_id=%d, cmd=0x%02X, len=%d", msg_id, cmd, *frame_len);
    return ED_OK;
}



/**
 * @brief 产品信息命令处理
 * @param op 操作类型
 * @param frame_buffer 输入数据
 * @param len 数据长度
 * @param response 输出响应数据
 */
static ed_err_t edq152_pro_cmd_product_info_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    if (op == EDQ152_PRO_OP_GET) {
        // 返回产品信息
        static uint8_t product_info[3];
        product_info[0] = edq152->config.protocol_version;
        product_info[1] = (edq152->config.vendor_id >> 8) & 0xFF;
        product_info[2] = edq152->config.vendor_id & 0xFF;
        
        *response = product_info;
        *resp_len = sizeof(product_info);
        
        ESP_LOGD(TAG, "Get product info: protocol version=0x%02X, vendor ID=0x%04X", 
                 edq152->config.protocol_version, edq152->config.vendor_id);
    }
    
    return ED_OK;
}

/**
 * @brief 模块信息命令处理
 * @param op 操作类型
 * @param frame_buffer 输入数据
 * @param len 数据长度
 * @param response 输出响应数据
 * @param resp_len 响应数据长度
 * @return 错误码（成功返回ED_OK，其他失败）
 * * 处理模块信息命令，返回设备ID、分隔符和固件版本
 * 
 */
static ed_err_t edq152_pro_cmd_module_info_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    if (op == EDQ152_PRO_OP_GET) {
        // 返回模块信息
        static edq152_pro_module_info_t module_info;
        strcpy(module_info.device_id, edq152->config.device_id);
        module_info.separator = ',';
        strcpy(module_info.firmware_version, edq152->config.firmware_version);
        
        *response = (uint8_t*)&module_info;
        *resp_len = sizeof(module_info);
        
        ESP_LOGD(TAG, "Get module info: Device ID=%s, Firmware version=%s", 
                 edq152->config.device_id, edq152->config.firmware_version);
    }
    
    return ED_OK;
}

/**
 * @brief 波特率命令处理
 */
static ed_err_t edq152_pro_cmd_baudrate_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    static uint8_t baudrate_response;
    
    if (op == EDQ152_PRO_OP_GET) {
        // 返回当前波特率
        baudrate_response = edq152->config.baudrate;
        *response = &baudrate_response;
        *resp_len = 1;
        
        ESP_LOGD(TAG, "Get baudrate: %d", edq152->config.baudrate);
        
    } else if (op == EDQ152_PRO_OP_SET && frame_buffer != NULL && len >= 1) {
        // 设置波特率
        if (frame_buffer[0] <= EDQ152_PRO_BAUD_256000) {
            edq152->config.baudrate = frame_buffer[0];
            baudrate_response = edq152->config.baudrate;
            *response = &baudrate_response;
            *resp_len = 1;
            
            ESP_LOGD(TAG, "Set baudrate: %d", edq152->config.baudrate);
        } else {
            ESP_LOGE(TAG, "Invalid baudrate value: %d", frame_buffer[0]);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    return ED_OK;
}

/**
 * @brief 检测延时命令处理
 */
static ed_err_t edq152_pro_cmd_detect_delay_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    static uint8_t delay_response[2];
    
    if (op == EDQ152_PRO_OP_GET) {
        delay_response[0] = (edq152->config.detect_delay >> 8) & 0xFF;
        delay_response[1] = edq152->config.detect_delay & 0xFF;
        *response = delay_response;
        *resp_len = 2;
        
        ESP_LOGD(TAG, "Get detection delay: %d seconds", edq152->config.detect_delay);
        
    } else if (op == EDQ152_PRO_OP_SET && frame_buffer != NULL && len >= 2) {
        uint32_t new_delay = (frame_buffer[0] << 8) | frame_buffer[1];
        if (new_delay >= 2 && new_delay < 65536) {
            edq152->config.detect_delay = new_delay;
            delay_response[0] = (edq152->config.detect_delay >> 8) & 0xFF;
            delay_response[1] = edq152->config.detect_delay & 0xFF;
            *response = delay_response;
            *resp_len = 2;
            
            ESP_LOGD(TAG, "Set detection delay: %d seconds", edq152->config.detect_delay);
        } else {
            ESP_LOGE(TAG, "Invalid detection delay value: %ld", new_delay);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    return ED_OK;
}

/**
 * @brief 工作模式命令处理
 */
static ed_err_t edq152_pro_cmd_work_mode_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    static uint8_t mode_response;
    
    if (op == EDQ152_PRO_OP_GET) {
        mode_response = edq152->config.work_mode;
        *response = &mode_response;
        *resp_len = 1;
        
        ESP_LOGD(TAG, "Get work mode: %s", 
                 (edq152->config.work_mode == EDQ152_PRO_MODE_NORMAL) ? "Normal" : "Off");
        
    } else if (op == EDQ152_PRO_OP_SET && frame_buffer != NULL && len >= 1) {
        if (frame_buffer[0] <= EDQ152_PRO_MODE_NORMAL) {
            edq152->config.work_mode = frame_buffer[0];
            mode_response = edq152->config.work_mode;
            *response = &mode_response;
            *resp_len = 1;
            
            ESP_LOGD(TAG, "Set work mode: %s", 
                     (edq152->config.work_mode == EDQ152_PRO_MODE_NORMAL) ? "Normal" : "Off");
        } else {
            ESP_LOGE(TAG, "Invalid work mode value: %d", frame_buffer[0]);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    return ED_OK;
}

/**
 * @brief 状态上报频率命令处理
 */
static ed_err_t edq152_pro_cmd_report_freq_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    static uint8_t freq_response[2];
    
    if (op == EDQ152_PRO_OP_GET) {
        freq_response[0] = (edq152->config.report_freq >> 8) & 0xFF;
        freq_response[1] = edq152->config.report_freq & 0xFF;
        *response = freq_response;
        *resp_len = 2;
        
        ESP_LOGD(TAG, "Get report frequency: %d*100ms", edq152->config.report_freq);
        
    } else if (op == EDQ152_PRO_OP_SET && frame_buffer != NULL && len >= 2) {
        uint32_t new_freq = (frame_buffer[0] << 8) | frame_buffer[1];
        if (new_freq >= 1 && new_freq < 65536) {
            edq152->config.report_freq = new_freq;
            freq_response[0] = (edq152->config.report_freq >> 8) & 0xFF;
            freq_response[1] = edq152->config.report_freq & 0xFF;
            *response = freq_response;
            *resp_len = 2;
            
            ESP_LOGD(TAG, "Set report frequency: %d*100ms", edq152->config.report_freq);
        } else {
            ESP_LOGE(TAG, "Invalid report frequency value: %ld", new_freq);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    return ED_OK;
}

/**
 * @brief 出厂设置命令处理
 */
static ed_err_t edq152_pro_cmd_factory_reset_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    static uint8_t reset_response;
    
    if (op == EDQ152_PRO_OP_GET) {
        reset_response = edq152->config.factory_reset;
        *response = &reset_response;
        *resp_len = 1;
        
        ESP_LOGD(TAG, "Get factory reset status: %d", edq152->config.factory_reset);
        
    } else if (op == EDQ152_PRO_OP_SET && frame_buffer != NULL && len >= 1) {
        if (frame_buffer[0] == 1) {
            // 执行出厂设置恢复
            ESP_LOGD(TAG, "Execute factory reset");
            
            // 重置所有配置到默认值
            edq152->config.baudrate = EDQ152_PRO_BAUD_115200;
            edq152->config.detect_delay = 10;
            edq152->config.lock_time = 2;
            edq152->config.channel_count = 1;
            edq152->config.report_freq = 50;
            edq152->config.work_mode = EDQ152_PRO_MODE_NORMAL;
            edq152->config.radar_freq = 0;
            edq152->config.trigger_enable = 1;
            edq152->config.presence_detect_time = 0;
            edq152->config.force_no_person_30min = 0;
            edq152->config.debug_mode = 0;
            edq152->config.factory_reset = 1;
            
            reset_response = edq152->config.factory_reset;
            *response = &reset_response;
            *resp_len = 1;
            
        } else {
            edq152->config.factory_reset = 0;
            reset_response = edq152->config.factory_reset;
            *response = &reset_response;
            *resp_len = 1;
        }
    }
    
    return ED_OK;
}

/**
 * @brief 上报数据命令处理（模拟）
 */
static ed_err_t edq152_pro_cmd_report_data_handler(edq152_pro_op_t op, const uint8_t *frame_buffer, uint16_t len, uint8_t **response, uint16_t *resp_len)
{
    // 这个函数通常用于主动上报，这里提供一个模拟的实现
    static uint8_t report_data[8];
    
    if (op == EDQ152_PRO_OP_STATUS || op == EDQ152_PRO_OP_GET) {
        // 模拟单通道数据上报
        report_data[0] = 1;  // 通道个数
        report_data[1] = 1;  // 通道序号
        report_data[2] = 0;  // 延时有无人状态 (0:无人)
        report_data[3] = 0;  // 目标状态 (0:无人)
        report_data[4] = 0;  // 运动方向 (0:静止)
        report_data[5] = 0;  // 距离高字节
        report_data[6] = 0;  // 距离低字节
        report_data[7] = 0;  // 角度
        
        *response = report_data;
        *resp_len = 8;
        
        ESP_LOGD(TAG, "Report sensor data");
    }
    
    return ED_OK;
}


/**
 * @brief 获取当前配置
 * @return 配置结构体指针
 */
edq152_config_t* edq152_pro_get_config(void)
{
    return &edq152->config;
}

/**
 * @brief 波特率枚举转换为实际波特率值
 * @param baudrate 波特率枚举
 * @return 实际波特率值
 */
uint32_t edq152_pro_get_baudrate_value(edq152_pro_baudrate_t baudrate)
{
    switch (baudrate) {
        case EDQ152_PRO_BAUD_9600:   return 9600;
        case EDQ152_PRO_BAUD_19200:  return 19200;
        case EDQ152_PRO_BAUD_38400:  return 38400;
        case EDQ152_PRO_BAUD_57600:  return 57600;
        case EDQ152_PRO_BAUD_115200: return 115200;
        case EDQ152_PRO_BAUD_256000: return 256000;
        default:                   return 115200;
    }
}

/**
 * @brief 验证帧的完整性
 * @param frame 帧数据
 * @param len 帧长度
 * @return true 有效，false 无效
 */
bool edq152_pro_validate_frame(const uint8_t *frame, uint16_t len)
{
    if (frame == NULL || len < EDQ152_PRO_MIN_FRAME_LEN) {
        return false;
    }
    
    // 检查帧头
    if (frame[0] != EDQ152_PRO_FRAME_HEADER_1 || frame[1] != EDQ152_PRO_FRAME_HEADER_2) {
        return false;
    }
    
    // 检查帧尾
    if (frame[len - 1] != EDQ152_PRO_FRAME_TAIL) {
        return false;
    }
    
    // 检查长度字段
    uint16_t declared_len = (frame[2] << 8) | frame[3];
    if (declared_len != len) {
        return false;
    }
    
    // 检查校验和
    uint8_t calculated_checksum = edq152_pro_checksum(frame, len - 2);
    uint8_t received_checksum = frame[len - 2];
    if (calculated_checksum != received_checksum) {
        return false;
    }
    
    return true;
}

/**
 * @brief 解析上报数据
 * @param frame_buffer TLV数据部分
 * @param len 数据长度
 * @param report_data 解析后的上报数据结构
 * @return ESP_OK 成功，其他值失败
 */
esp_err_t edq152_pro_parse_report_data(const uint8_t *frame_buffer, uint16_t len, edq152_data_t *report_data)
{
    if (frame_buffer == NULL || report_data == NULL || len < 1) {
        return ESP_ERR_INVALID_ARG;
    }
    
    memset(report_data, 0, sizeof(edq152_data_t));
    
    uint16_t idx = 0;
    
    // 读取通道个数
    report_data->channel_count = frame_buffer[idx++];
    
    if (report_data->channel_count > 4) {
        ESP_LOGE(TAG, "Channel count out of range: %d", report_data->channel_count);
        return ESP_ERR_INVALID_ARG;
    }
    
    // 读取各通道数据
    for (uint8_t i = 0; i < report_data->channel_count && idx < len; i++) {
        if (idx + 7 > len) {
            ESP_LOGE(TAG, "Insufficient data length to parse channel %d", i);
            return ESP_ERR_INVALID_ARG;
        }
        
        edq152_pro_channel_data_t *channel = &report_data->channels[i];
        
        channel->channel = frame_buffer[idx++];
        channel->delay_presence = frame_buffer[idx++];
        channel->target_state = frame_buffer[idx++];
        channel->motion_direction = frame_buffer[idx++];
        channel->target_distance = (frame_buffer[idx] << 8) | frame_buffer[idx + 1];
        idx += 2;
        channel->target_angle = (int8_t)frame_buffer[idx++];
        
        ESP_LOGD(TAG, "Channel%d: Present=%d, Status=%d, Direction=%d, Distance=%dmm, Angle=%d°", 
                 channel->channel, channel->delay_presence, channel->target_state,
                 channel->motion_direction, channel->target_distance, channel->target_angle);
    }
    
    return ESP_OK;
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
static ed_err_t edq152_send_command_and_wait(uint8_t op, uint8_t cmd,
                                       const uint8_t *data, uint16_t data_len,
                                       uint8_t **response, uint16_t *resp_len,
                                       uint32_t timeout_ms)
{
    uint16_t counter = 0;
    ed_err_t ret = ED_OK;
    uint8_t  frame_buffer[EDQ152_PRO_MAX_FRAME_LEN];
    uint16_t frame_len = EDQ152_PRO_MAX_FRAME_LEN;
    // 构建命令帧
    ret = edq152_pro_pack_data(op, cmd, data, data_len, frame_buffer, &frame_len);
    if (ret != ED_OK)
    {
        ESP_LOGE(TAG, "build command frame failed: %d", ret);
        return ret;
    }
    // 获取消息ID
    expected_msg_id = (frame_buffer[4] << 8) | frame_buffer[5];
    // 清除之前的响应
    received_response = NULL;
    received_response_len = 0;
    // 发送命令
    ret = ed_radar_send_data(frame_buffer, frame_len);
    if (ret != ED_OK)
    {
        return ret;
    }
    ack_status = 0; /**< 重置ACK状态 */
    // 等待响应
    while(ack_status == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(1)); /**< 等待100ms */
        counter++;
        if (counter > 233) /**< 如果等待超过1秒 */
        {
            ESP_LOGW(TAG, "ACK not received after 233ms"); 
            return ED_FAIL; /**< 跳出等待ACK的循环 */
        }
    }
    if (received_response != NULL)
    {
        *response = received_response;
        *resp_len = received_response_len;
        ESP_LOGD(TAG, "Received response: %d bytes", *resp_len);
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
static ed_err_t edq152_send_command_and_wait_several_time(uint8_t op, uint8_t cmd,
                                       const uint8_t *data, uint16_t data_len,
                                       uint8_t **response, uint16_t *resp_len,
                                       uint32_t timeout_ms, uint32_t times)
{
    int retry = 0;
    ed_err_t ret = ED_FAIL;
    while (retry < times) {
        ret = edq152_send_command_and_wait(op, cmd, data, data_len, response, resp_len, timeout_ms);
        if (ret == ED_OK) {
            return ED_OK;
        }
        retry++;
        if (retry < times) {
            vTaskDelay(pdMS_TO_TICKS(233));
        }
    }
    return ret;
}
/**
 * @brief 获取产品信息
 */
ed_err_t edq152_pro_get_product_info(void)
{
    uint8_t *response;
    uint16_t resp_len;

    ESP_LOGD(TAG, "getting product information");
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_GET, EDQ152_PRO_TYPE_PRODUCT_INFO, NULL, 0, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 3)
    {
        edq152->config.protocol_version = response[0];
        edq152->config.vendor_id = (response[1] << 8) | response[2];

        ESP_LOGD(TAG, "product info: protocol version=0x%02X, manufacture ID=0x%04X",
               edq152->config.protocol_version, edq152->config.vendor_id);
        return ED_OK;
    }
    return ED_FAIL;
}

/**
 * @brief 获取模块信息
 */
static ed_err_t edq152_pro_get_module_info(void)
{
    uint8_t *response;
    uint16_t resp_len;
    ESP_LOGD(TAG, "Getting module info...");
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_GET, EDQ152_PRO_TYPE_MODULE_INFO, NULL, 0, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 16)
    {
        memcpy(edq152->config.device_id, response, 9);
        edq152->config.device_id[9] = '\0';
        memcpy(edq152->config.firmware_version, &response[10], 6);
        edq152->config.firmware_version[6] = '\0';

        ESP_LOGD(TAG, "Module info: Device ID=%s, Firmware version=%s",
               edq152->config.device_id, edq152->config.firmware_version);
        return ED_OK;
    }

    ESP_LOGE(TAG, "Failed to get module info");
    return ED_FAIL;
}

/**
 * @brief 设置检测延时
 */
static ed_err_t edq152_pro_set_detect_delay(uint16_t delay_seconds)
{
    uint8_t frame_buffer[2] = {(delay_seconds >> 8) & 0xFF, delay_seconds & 0xFF};
    uint8_t *response;
    uint16_t resp_len;

    ESP_LOGD(TAG, "Setting detection delay to %d seconds...", delay_seconds);
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_DETECT_DELAY, frame_buffer, 2, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 2)
    {
        uint16_t new_delay = (response[0] << 8) | response[1];
        edq152->config.detect_delay = new_delay;

        ESP_LOGD(TAG, "Set detection delay successfully: %d seconds", new_delay);
        return ED_OK;
    }

    ESP_LOGE(TAG, "Failed to set detection delay");
    return ED_FAIL;
}

/**
 * @brief 设置状态上报频率
 */
static ed_err_t edq152_pro_set_report_frequency(uint16_t freq_100ms)
{
    uint8_t frame_buffer[2] = {(freq_100ms >> 8) & 0xFF, freq_100ms & 0xFF};
    uint8_t *response;
    uint16_t resp_len;

    ESP_LOGD(TAG, "Setting report frequency to %d*100ms...", freq_100ms);
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_REPORT_FREQ, frame_buffer, 2, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 2)
    {
        uint16_t new_freq = (response[0] << 8) | response[1];
        edq152->config.report_freq = new_freq;

        ESP_LOGD(TAG, "Set report frequency successfully: %d*100ms", new_freq);
        return ED_OK;
    }

    ESP_LOGE(TAG, "Failed to set report frequency");
    return ED_FAIL;
}

/**
 * @brief 设置工作模式
 */
static ed_err_t edq152_pro_set_work_mode(uint8_t mode)
{
    uint8_t frame_buffer[1] = {mode};
    uint8_t *response;
    uint16_t resp_len;

    ESP_LOGD(TAG, "Setting work mode to %s...", (mode == 1) ? "Normal" : "Off");
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_WORK_MODE, frame_buffer, 1, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    {
        edq152->config.work_mode = response[0];

        ESP_LOGD(TAG, "Set work mode successfully: %s",
               (edq152->config.work_mode == 1) ? "Normal" : "Off");
        return ED_OK;
    }

    ESP_LOGE(TAG, "Failed to set work mode");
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
ed_err_t edq152_pro_set_baudrate(edq152_pro_baudrate_t baudrate)
{
    uint8_t frame_buffer[1] = {baudrate};
    uint8_t *response;
    uint16_t resp_len;
    ESP_LOGD(TAG, "Setting baudrate to %ld...", edq152_pro_get_baudrate_value(baudrate));
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_BAUDRATE, frame_buffer, 1, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    {
        edq152->config.baudrate = response[0];
        ESP_LOGD(TAG, "Set baudrate successfully: %ld", edq152_pro_get_baudrate_value(edq152->config.baudrate));
        return ED_OK;
    }
    ESP_LOGE(TAG, "Failed to set baudrate");
    return ED_FAIL;
}
/**
 * @brief 初始化雷达命令处理器,注册相关的命令
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_protocol_init(void)
{
    ed_err_t ret = ED_OK;
    memset(&edq152->protocol, 0, sizeof(edq152_cmd_t));
    edq152->protocol.msg_id_counter = 1;
    // regist command handle
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_PRODUCT_INFO, edq152_pro_cmd_product_info_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_MODULE_INFO, edq152_pro_cmd_module_info_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_BAUDRATE, edq152_pro_cmd_baudrate_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_DETECT_DELAY, edq152_pro_cmd_detect_delay_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_WORK_MODE, edq152_pro_cmd_work_mode_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_REPORT_FREQ, edq152_pro_cmd_report_freq_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_FACTORY_RESET, edq152_pro_cmd_factory_reset_handler);
    ret |= edq152_pro_register_cmd_handler(EDQ152_PRO_TYPE_REPORT_DATA, edq152_pro_cmd_report_data_handler);
    if (ret != ED_OK) {
        ESP_LOGE(TAG, "radar protocol command handler registration failed");
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
    // 3. 设置参数
    ret = edq152_pro_set_detect_delay(10); // 设置检测延时10秒
    if (ret != ED_OK)
    {
        ESP_LOGE(TAG, "set detect delay failed");
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
    ret |= edq152_pro_set_report_frequency(1); // 设置上报频率1秒
    if (ret != ED_OK)
    {
        ESP_LOGE(TAG, "set report frequency failed");
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
    ret |=edq152_pro_set_work_mode(1); // 设置正常工作模式
    if (ret != ED_OK)
    {
        ESP_LOGE(TAG, "set work mode failed");
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
    ret |= edq152_pro_set_baudrate(edq152->config.baudrate); // 设置波特率为25600
    if (ret != ED_OK)
    {
        ESP_LOGE(TAG, "set baudrate failed");
    }
    edq152->config.is_connected = true;

    return ret;
}

/**
 * @brief 处理雷达数据
 * @param frame_buffer 数据指针
 * @param len 数据长度
 * @return ESP_OK成功，其他失败
 */
ed_err_t edq152_data_handle(void)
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
    while(1)
    {
        rev_len = ed_radar_receive_data(&frame_buffer[0], 1);
        if(frame_buffer[0] == EDQ152_PRO_FRAME_HEADER_1)
        {
            rev_len = ed_radar_receive_data(&frame_buffer[1], 1);
            if(frame_buffer[1] == EDQ152_PRO_FRAME_HEADER_2)
            {
                ESP_LOGD(TAG, "Frame header found: %02X %02X", frame_buffer[0], frame_buffer[1]);
                break;
            }
            else
            {
                vTaskDelay(pdMS_TO_TICKS(5)); // 等待5ms后重试
                continue;
            }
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
                ESP_LOGE(TAG, "Failed to read frame_buffer length after multiple attempts");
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
    ESP_LOGD(TAG, "Received frame length: %d", total_len);
    if(total_len < EDQ152_PRO_MIN_FRAME_LEN || total_len > EDQ152_PRO_MAX_FRAME_LEN)
    {
        ESP_LOGE(TAG, "Invalid frame length: %d", total_len);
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
                ESP_LOGE(TAG, "Failed to read frame_buffer length after multiple attempts");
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
        ESP_LOGE(TAG, "Invalid frame tail: %02X", frame_buffer[total_len - 1]);
        return ED_FAIL;
    }
    // 计算校验和
    if(frame_buffer[total_len - 2] != edq152_pro_checksum(frame_buffer, total_len - 2))
    {
        ESP_LOGE(TAG, "Checksum error");
        return ED_FAIL;
    }
     /**< 检查帧信息*/
    msg_id  = (frame_buffer[index++] << 8);
    msg_id |= frame_buffer[index++];
    op      = frame_buffer[index++];
    cmd     = frame_buffer[index++];
    tlv_len = (frame_buffer[index++] << 8);
    tlv_len |= frame_buffer[index++];
    ESP_LOGD(TAG, "Received response: msg_id=%d, op=0x%02X, cmd=0x%02X, len=%d", msg_id, op, cmd, tlv_len);
    // 处理响应
    if (op == EDQ152_PRO_OP_REPORT && msg_id == expected_msg_id)
    { // REPORT响应
        if (tlv_len > 0 && tlv_len <= sizeof(response_buffer))
        {
            ESP_LOGD(TAG, "Received REPORT response data");
            memcpy(response_buffer, &frame_buffer[index], (uint8_t)tlv_len);
            received_response = response_buffer;
            received_response_len = tlv_len;
            ack_status = 1;
        }
    }
    else if (op == EDQ152_PRO_OP_STATUS && cmd == EDQ152_PRO_TYPE_REPORT_DATA)
    { // 主动状态上报
        ESP_LOGD(TAG, "Received radar status report data");
        if (tlv_len > 0)
        {
            edq152->data.channel_count = frame_buffer[index++];
            ESP_LOGD(TAG, "Channel count: %d", edq152->data.channel_count);
            for (int i = 0; i < edq152->data.channel_count; i++)
            {
                edq152->data.channels[i].channel = frame_buffer[index++];
                edq152->data.channels[i].delay_presence = frame_buffer[index++];
                edq152->data.channels[i].target_state = frame_buffer[index++];
                edq152->data.channels[i].motion_direction = frame_buffer[index++];
                edq152->data.channels[i].target_distance = (frame_buffer[index++] << 8);
                edq152->data.channels[i].target_distance |= frame_buffer[index++];
                edq152->data.channels[i].target_angle = (int8_t)frame_buffer[index++];
                ESP_LOGD(TAG, "  Channel%d: Present=%d, Status=%d, Motion=%d, Distance=%dmm, Angle=%d°",
                       edq152->data.channels[i].channel, edq152->data.channels[i].delay_presence, 
                       edq152->data.channels[i].target_state, edq152->data.channels[i].motion_direction, 
                       edq152->data.channels[i].target_distance, edq152->data.channels[i].target_angle);
            }
            edq152->data.data_changed = 1; /**< 标记数据已更新 */
        }
    }
    return ED_OK;
}

/**
 * @brief 获取雷达延时有无人状态
 * @return 1 有人，0 无人
 * 
 * 该函数遍历所有通道，检查是否有通道的延时有无人状态为1（表示有人）。
 * 如果找到至少一个通道有人的状态，则返回1，否则返回0。
 */
uint8_t edq152_get_delay_presence(void)
{
    for(int i = 0; i < edq152->data.channel_count; i++)
    {
        if(edq152->data.channels[i].delay_presence == 1)
        {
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
ed_err_t edq152_set_detect_delay_time(uint16_t delay_seconds)
{
    uint8_t frame_buffer[2] = {0};
    uint8_t *response;
    uint16_t resp_len;
    if (delay_seconds < 2) {
        delay_seconds = 2; // 最小延时为2秒
    }
    ESP_LOGD(TAG, "Setting detect delay time to %d...", delay_seconds);
    frame_buffer[0] = (delay_seconds >> 8) & 0xFF; // 高字节
    frame_buffer[1] = delay_seconds & 0xFF;
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_DETECT_DELAY, frame_buffer, 2, &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    {
        edq152->config.detect_delay = delay_seconds;
        ESP_LOGD(TAG, "Set detect delay time successfully: %d", edq152->config.detect_delay);
        return ED_OK;
    }
    ESP_LOGE(TAG, "Failed to set detect delay time");
    return ED_FAIL;

}

/**
 * @brief 设置检测距离
 * @param distance_m 检测距离（毫米）
 */
ed_err_t edq152_set_detect_distance(edq152_pro_channel_range_t channel_data)
{
    if (channel_data.channel < 1 || channel_data.channel > 4) {
        ESP_LOGE(TAG, "Invalid channel number: %d", channel_data.channel);
        return ED_FAIL;
    }
    if (channel_data.max_motion_angle < -90 || channel_data.max_motion_angle > 90) {
        ESP_LOGE(TAG, "Invalid max_motion_angle: %d ", channel_data.max_motion_angle);
        return ED_FAIL;
    }
    if (channel_data.min_motion_angle < -90 || channel_data.min_motion_angle > 90) {
        ESP_LOGE(TAG, "Invalid min_motion_angle: %d ", channel_data.min_motion_angle);
        return ED_FAIL;
    }
    if (channel_data.max_presence_angle < -90 || channel_data.max_presence_angle > 90) {
        ESP_LOGE(TAG, "Invalid max_presence_angle: %d ", channel_data.max_presence_angle);
        return ED_FAIL;
    }
    if (channel_data.min_presence_angle < -90 || channel_data.min_presence_angle > 90) {
        ESP_LOGE(TAG, "Invalid min_presence_angle: %d ", channel_data.min_presence_angle);
        return ED_FAIL;
    }
    if (channel_data.max_motion_dist > 6000) {
        ESP_LOGE(TAG, "Invalid max_motion_dist: %d mm", channel_data.max_motion_dist);
        return ED_FAIL;
    }
    if (channel_data.min_motion_dist > 6000) {
        ESP_LOGE(TAG, "Invalid min_motion_dist: %d mm", channel_data.min_motion_dist);
        return ED_FAIL;
    }
    if (channel_data.max_presence_dist > 6000) {
        ESP_LOGE(TAG, "Invalid max_presence_dist: %d mm", channel_data.max_presence_dist);
        return ED_FAIL;
    }
    if (channel_data.min_presence_dist > 6000) {
        ESP_LOGE(TAG, "Invalid min_presence_dist: %d mm", channel_data.min_presence_dist);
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
    ESP_LOGI(TAG, "Setting detect distance for channel %d", channel_data.channel);
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_CHANNEL_RANGE, frame_buffer, sizeof(frame_buffer), &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    { 
        ESP_LOGI(TAG, "Set detect distance successfully for channel %d", channel_data.channel);
        // 更新配置
        edq152->config.channel_ranges[channel_data.channel - 1].channel = channel_data.channel;
        edq152->config.channel_ranges[channel_data.channel - 1].max_motion_angle = channel_data.max_motion_angle;
        edq152->config.channel_ranges[channel_data.channel - 1].min_motion_angle = channel_data.min_motion_angle;
        edq152->config.channel_ranges[channel_data.channel - 1].max_presence_angle = channel_data.max_presence_angle;  
        edq152->config.channel_ranges[channel_data.channel - 1].min_presence_angle = channel_data.min_presence_angle;
        edq152->config.channel_ranges[channel_data.channel - 1].max_motion_dist = channel_data.max_motion_dist;
        edq152->config.channel_ranges[channel_data.channel - 1].min_motion_dist = channel_data.min_motion_dist;
        edq152->config.channel_ranges[channel_data.channel - 1].max_presence_dist = channel_data.max_presence_dist;
        edq152->config.channel_ranges[channel_data.channel - 1].min_presence_dist = channel_data.min_presence_dist;
        ESP_LOGI(TAG, "Channel %d: Max Motion Angle=%d, Min Motion Angle=%d, Max Presence Angle=%d, Min Presence Angle=%d, Max Motion Dist=%dmm, Min Motion Dist=%dmm, Max Presence Dist=%dmm, Min Presence Dist=%dmm",
                    channel_data.channel, channel_data.max_motion_angle, channel_data.min_motion_angle,
                    channel_data.max_presence_angle, channel_data.min_presence_angle,
                    channel_data.max_motion_dist, channel_data.min_motion_dist,
                    channel_data.max_presence_dist, channel_data.min_presence_dist);
        return ED_OK;
    }
    ESP_LOGE(TAG, "Failed to set detect distance for channel %d", channel_data.channel);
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
ed_err_t edq152_set_sensitivity_motion(uint8_t door, uint8_t* sensitivity, uint8_t channel_num)
{
    if(door + channel_num > 41)
    {
        ESP_LOGE(TAG, "Invalid door number: %d", door);
        return ED_FAIL;
    }
    // 构建命令帧
    uint8_t frame_buffer[13] = {0};
    frame_buffer[0] = door; // 通道号
    for(int i = 0; i < channel_num; i++)
    {
        if (sensitivity[i] > 100) 
        {
            sensitivity[i] = 100; // 限制灵敏度值在1-100之间
            ESP_LOGW(TAG, "Invalid sensitivity[%d] value: %d, set to 100", i, sensitivity[i]);
        }
        frame_buffer[i+1] = sensitivity[i]; // 灵敏度值 
    }
    uint8_t *response;
    uint16_t resp_len;
    ESP_LOGD(TAG, "Setting motion sensitivity ");
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_MOTION_THRESHOLD, frame_buffer, sizeof(frame_buffer), &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    {
        ESP_LOGD(TAG, "Set motion sensitivity successfully for door %d", door);
        // 更新配置
        for(int i = 0; i < channel_num; i++)
        {
            edq152->config.motion_threshold[door+i] = sensitivity[i];
            ESP_LOGD(TAG, "Door %d: Sensitivity=%d", door+i, sensitivity[i]);
        }
        return ED_OK;
    }
    ESP_LOGE(TAG, "Failed to set motion sensitivity"); 
    return ED_FAIL;
}

/**
 * @brief 设置（存在）保持存在的灵敏度
 * @param sensitivity 灵敏度值
 * @return ED_OK 成功，其他值失败
 */
ed_err_t edq152_set_sensitivity_presence(uint8_t door, uint8_t* sensitivity, uint8_t channel_num)
{

    if(door + channel_num > 41)
    {
        ESP_LOGE(TAG, "Invalid door number: %d", door);
        return ED_FAIL;
    }
    // 构建命令帧
    uint8_t frame_buffer[13] = {0};
    frame_buffer[0] = door; // 通道号
    for(int i = 0; i < channel_num; i++)
    {
        if (sensitivity[i] > 100) 
        {
            sensitivity[i] = 100; // 限制灵敏度值在1-100之间
            ESP_LOGW(TAG, "Invalid sensitivity[%d] value: %d, set to 100", i, sensitivity[i]);
        }
        frame_buffer[i+1] = sensitivity[i]; // 灵敏度值 
    }
    uint8_t *response;
    uint16_t resp_len;
    ESP_LOGD(TAG, "Setting motion sensitivity ");
    ed_err_t ret = edq152_send_command_and_wait_several_time(EDQ152_PRO_OP_SET, EDQ152_PRO_TYPE_MOTION_THRESHOLD, frame_buffer, sizeof(frame_buffer), &response, &resp_len, 1000, 3);
    if (ret == ED_OK && resp_len >= 1)
    {
        ESP_LOGD(TAG, "Set motion sensitivity successfully for door %d", door);
        // 更新配置
        for(int i = 0; i < channel_num; i++)
        {
            edq152->config.presence_threshold[door+i] = sensitivity[i];
            ESP_LOGD(TAG, "Door %d: Sensitivity=%d", door+i, sensitivity[i]);
        }
        return ED_OK;
    }
    ESP_LOGE(TAG, "Failed to set motion sensitivity"); 
    return ED_FAIL;
}

/**
 * @brief 初始化EDQ152设备
 * @param dev 设备实例指针
 * @return ED_OK 成功，其他值失败
 * 
 * 该函数用于初始化EDQ152设备实例。
 */
ed_err_t edq152_init(edq152_t* dev)
{
    if (dev == NULL) {
        ESP_LOGE(TAG, "Device pointer is NULL");
        return ESP_ERR_INVALID_ARG;
    }
    // 初始化设备实例
    edq152 = dev;
    edq152->protocol_init = edq152_protocol_init;
    edq152->data_handle = edq152_data_handle;
    edq152->get_delay_presence = edq152_get_delay_presence;
    edq152->set_detect_delay_time = edq152_set_detect_delay_time;
    edq152->set_detect_distance = edq152_set_detect_distance;
    edq152->set_sensitivity_motion = edq152_set_sensitivity_motion;
    edq152->set_sensitivity_presence = edq152_set_sensitivity_presence;

    return ED_OK;

}
#endif