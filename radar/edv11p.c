#include "ed_radar.h"
#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDV11P)
#include "edv11p.h"
#include "ed_log.h"
#include "ed_log.h"
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <arpa/inet.h> // For htons/ntohs if needed, or manual shift

static const char *TAG = "edv11p";

const edv11p_t edv11p_default_config = {
    .msg_id_counter = 0,
    .config = {
        .is_connected = 0,
        .protocol_version = 0,
        .vendor_id = 0,
        .work_mode = EDV11P_PRO_MODE_TRACKING,
        .report_freq = 10,
        .detect_range = { -3000, 3000, -3000, 3000 },
        .detect_height_min = 500,
        .detect_height_max = 2500,
        .install_height = 3000,
        .sensitivity_motion = 10,
        .sensitivity_presence = 10,
        .induct_area_count = 1,
        .shield_area_count = 0,
        .target_missing_delay = 6,
        .presence_switch = 1,
        .tx_power = 4,  /* 16dBm */
        .induct_areas = {
            {
                .id = 1,
                .x_min = -3000,
                .x_max = 3000,
                .y_min = -3000,
                .y_max = 3000,
                .min_height = 500,
                .max_height = 2500,
            },
        },
    },
    .data = {
        .area_count = 0,
    },
    .response_buffer = NULL,
    .received_response = NULL,
    .received_response_len = 0,
    .expected_msg_id = 0,
    .ack_status = 0,
    .tx_mutex = NULL
};

edv11p_t *edv11p_init(void)
{
    edv11p_t *self = (edv11p_t *)calloc(1, sizeof(edv11p_t));
    if (self == NULL) {
        ED_LOGE(TAG, "Failed to allocate memory for target configuration");
        return NULL;
    }
    memcpy(self, &edv11p_default_config, sizeof(edv11p_t));
    return self;
}

static uint8_t edv11p_calculate_checksum(uint8_t *data, uint16_t length)
{
    uint32_t sum = 0;
    for (uint16_t i = 0; i < length; i++) {
        sum += data[i];
    }
    return (uint8_t)(sum % 256);
}

static int edv11p_pack_frame(uint16_t msg_id, uint8_t op, uint8_t type, const uint8_t *value, uint16_t value_len, uint8_t *out_buffer)
{
    int offset = 0;
    out_buffer[offset++] = EDV11P_PRO_FRAME_HEADER_1;
    out_buffer[offset++] = EDV11P_PRO_FRAME_HEADER_2;
    uint16_t total_len = 11 + value_len; // H(2) + Len(2) + MsgId(2) + Op(1) + Type(1) + Tlen(2) + V(len) + CS(1)
    
    out_buffer[offset++] = (total_len >> 8) & 0xFF;
    out_buffer[offset++] = total_len & 0xFF;
    out_buffer[offset++] = (msg_id >> 8) & 0xFF;
    out_buffer[offset++] = msg_id & 0xFF;
    out_buffer[offset++] = op;
    out_buffer[offset++] = type;
    out_buffer[offset++] = (value_len >> 8) & 0xFF;
    out_buffer[offset++] = value_len & 0xFF;
    
    if (value_len > 0 && value != NULL) {
        memcpy(out_buffer + offset, value, value_len);
        offset += value_len;
    }
    
    out_buffer[offset] = edv11p_calculate_checksum(out_buffer, offset);
    offset++;
    
    return offset;
}

static ed_err_t edv11p_send_command_and_wait(edv11p_t *self, uint8_t op, uint8_t type, const uint8_t *value, uint16_t value_len, uint8_t **response, uint16_t *resp_len, uint32_t timeout_ms)
{
    if (self == NULL) return ED_FAIL;

    /* 多任务互斥: 防止 expected_msg_id 被其他任务覆盖导致超时 */
    if (self->tx_mutex == NULL) {
        self->tx_mutex = xSemaphoreCreateMutex();
    }
    if (xSemaphoreTake(self->tx_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ED_FAIL;
    }

    uint8_t frame_buffer[EDV11P_PRO_MAX_FRAME_LEN];
    self->msg_id_counter++;
    uint16_t msg_id = self->msg_id_counter;
    
    int packed_len = edv11p_pack_frame(msg_id, op, type, value, value_len, frame_buffer);
    if (packed_len <= 0) return ED_FAIL;
    
    self->expected_msg_id = msg_id;
    self->expected_type = type;
    self->ack_status = 0;
    self->received_response = NULL;
    self->received_response_len = 0;
    
    ed_err_t err = ed_radar_send_data(frame_buffer, packed_len);
    if (err != ED_OK) {
        ED_LOGE(TAG, "UART TX FAILED");
        self->expected_msg_id = 0;
        self->expected_type = 0;
        xSemaphoreGive(self->tx_mutex);
        return err;
    }

    uint32_t start_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
    while ((xTaskGetTickCount() * portTICK_PERIOD_MS - start_time) < timeout_ms) {
        if (self->ack_status == 1) {
            *response = self->received_response;
            *resp_len = self->received_response_len;
            self->expected_msg_id = 0;
            self->expected_type = 0;
            xSemaphoreGive(self->tx_mutex);
            return ED_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    self->expected_msg_id = 0;
    self->expected_type = 0;
    xSemaphoreGive(self->tx_mutex);
    return ED_FAIL;
}

static ed_err_t edv11p_send_command_and_wait_several_time(edv11p_t *self, uint8_t op, uint8_t type, const uint8_t *value, uint16_t value_len, uint8_t **response, uint16_t *resp_len, uint32_t timeout_ms, uint8_t retry_times)
{
    ed_err_t ret = ED_FAIL;
    for (int i = 0; i < retry_times; i++) {
        ret = edv11p_send_command_and_wait(self, op, type, value, value_len, response, resp_len, timeout_ms);
        if (ret == ED_OK) break;
    }
    if (ret != ED_OK) {
        ED_LOGE(TAG, "Command timeout after %u attempt(s) (type=0x%02X)", (unsigned)retry_times, type);
    }
    return ret;
}

static ed_err_t edv11p_get_value(edv11p_t *self, uint8_t type, uint8_t **response, uint16_t *resp_len)
{
    return edv11p_send_command_and_wait_several_time(self,
                                                     EDV11P_PRO_OP_GET,
                                                     type,
                                                     NULL,
                                                     0,
                                                     response,
                                                     resp_len,
                                                     EDV11P_PRO_TIMEOUT_MS,
                                                     EDV11P_PRO_RETRY_TIMES);
}

static ed_err_t edv11p_parse_area_list(const uint8_t *response,
                                       uint16_t resp_len,
                                       edv11p_area_t *areas,
                                       uint8_t count,
                                       uint8_t max_areas)
{
    uint16_t required_len;
    uint8_t limit;
    uint16_t idx = 0;

    if (response == NULL || (count > 0U && areas == NULL)) {
        return ED_FAIL;
    }

    required_len = (uint16_t)count * 13U;
    if (resp_len < required_len) {
        return ED_FAIL;
    }

    limit = (count < max_areas) ? count : max_areas;
    for (uint8_t i = 0; i < limit; ++i) {
        areas[i].id = response[idx++];
        areas[i].x_min = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
        areas[i].x_max = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
        areas[i].y_min = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
        areas[i].y_max = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
        areas[i].min_height = (uint16_t)ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
        areas[i].max_height = (uint16_t)ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[idx] << 8) | response[idx + 1])); idx += 2;
    }

    return ED_OK;
}

ed_err_t edv11p_data_handle(edv11p_t *self)
{
    if (self == NULL) return ED_FAIL;
    uint8_t  frame_buffer[EDV11P_PRO_MAX_FRAME_LEN];
    uint16_t counter  = 0;
    uint16_t total_len = 0;
    uint16_t rev_len   = 0;
    uint16_t index     = 0;

    /* ---- 1. 搜索帧头 0x45 0x44 ---- */
    while (1) {
        rev_len = ed_radar_receive_data(&frame_buffer[0], 1);
        if (rev_len > 0 && frame_buffer[0] == EDV11P_PRO_FRAME_HEADER_1) {
            rev_len = ed_radar_receive_data(&frame_buffer[1], 1);
            if (frame_buffer[1] == EDV11P_PRO_FRAME_HEADER_2) {
                break;
            }
        }
        if (rev_len <= 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    index += 2;

    /* ---- 2. 读取帧长度 (2 bytes) ---- */
    rev_len = ed_radar_receive_data(&frame_buffer[index], 2);
    while (rev_len < 2) {
        uint8_t temp[2];
        uint16_t temp_len = ed_radar_receive_data(temp, 2 - rev_len);
        counter = 0;
        if (temp_len <= 0) {
            counter++;
            if (counter > 10) {
                ED_LOGE(TAG, "Timeout reading frame length");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        memcpy(&frame_buffer[index] + rev_len, temp, temp_len);
        rev_len += temp_len;
    }
    total_len = (frame_buffer[index] << 8) | frame_buffer[index + 1];
    index += 2;

    if (total_len < EDV11P_PRO_MIN_FRAME_LEN || total_len > EDV11P_PRO_MAX_FRAME_LEN) {
        ED_LOGE(TAG, "Invalid frame length: %d", total_len);
        return ED_FAIL;
    }

    /* ---- 3. 读取剩余数据 (total_len - 4, 因为帧头4字节已读) ---- */
    uint16_t remaining = total_len - 4;
    rev_len = ed_radar_receive_data(&frame_buffer[index], remaining);
    while (rev_len < remaining) {
        uint8_t temp[EDV11P_PRO_MAX_FRAME_LEN];
        uint16_t temp_len = ed_radar_receive_data(temp, remaining - rev_len);
        counter = 0;
        if (temp_len <= 0) {
            counter++;
            if (counter > 10) {
                ED_LOGE(TAG, "Timeout reading frame payload");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        memcpy(&frame_buffer[index] + rev_len, temp, temp_len);
        rev_len += temp_len;
    }

    /* ---- 4. 校验 ---- */
    uint16_t frame_data_len = total_len - 1; /* 不含CS */
    uint8_t  calc_cs = edv11p_calculate_checksum(frame_buffer, frame_data_len);
    uint8_t  recv_cs = frame_buffer[frame_data_len];
    if (calc_cs != recv_cs) {
        ED_LOGE(TAG, "Checksum mismatch: calc=0x%02X recv=0x%02X", calc_cs, recv_cs);
        return ED_FAIL;
    }

    /* 整帧 HEX 打印 */
    {
        static char _hex[256];
        int _max = (total_len > 80) ? 80 : total_len;
        for (int i = 0; i < _max; i++) snprintf(_hex + i*3, 4, "%02X ", frame_buffer[i]);
        if (total_len > 80) snprintf(_hex + 80*3, 8, "...");
        ED_LOGI(TAG, "RX frame[%d]: %s", total_len, _hex);
    }

    /* ---- 5. 解析字段 ---- */
    uint16_t msg_id  = (frame_buffer[4] << 8) | frame_buffer[5];
    uint8_t  op      = frame_buffer[6];
    uint8_t  type    = frame_buffer[7];
    uint16_t tlv_len = (frame_buffer[8] << 8) | frame_buffer[9];
    uint8_t *value   = &frame_buffer[10];
    
    /* 匹配待响应命令 (MSGID 一致则视为 ACK, 含 STATUS 回复) */
    if (msg_id == self->expected_msg_id &&
        self->expected_msg_id != 0 &&
        op == EDV11P_PRO_OP_REPORT &&
        type == self->expected_type) {
        self->ack_status = 1;
        if (self->response_buffer != NULL) {
            free(self->response_buffer);
            self->response_buffer = NULL;
        }
        if (tlv_len > 0) {
            self->response_buffer = (uint8_t *)malloc(tlv_len);
            if (self->response_buffer != NULL) {
                memcpy(self->response_buffer, value, tlv_len);
                self->received_response = self->response_buffer;
                self->received_response_len = tlv_len;
            }
        } else {
            self->received_response = NULL;
            self->received_response_len = 0;
        }
    }

    /* 处理主动状态上报 */
    if (op == EDV11P_PRO_OP_STATUS) {
        if (type == EDV11P_PRO_TYPE_REPORT_TARGET) {
            int idx = 0;
            self->data.area_count = 0;
            uint8_t total_targets = 0;
            while (idx < tlv_len && self->data.area_count < 10) {
                uint8_t aid = value[idx++];
                uint8_t tcnt = value[idx++];
                edv11p_area_state_t *area = &self->data.areas[self->data.area_count];
                area->area_id = aid;
                area->target_count = (tcnt > 10) ? 10 : tcnt;
                total_targets += area->target_count;
                for (int t = 0; t < tcnt; t++) {
                    if (idx + 7 > tlv_len) break;
                    uint8_t tid = value[idx++];
                    int16_t tx = (int16_t)((value[idx] << 8) | value[idx+1]); idx += 2;
                    int16_t ty = (int16_t)((value[idx] << 8) | value[idx+1]); idx += 2;
                    int16_t tz = (int16_t)((value[idx] << 8) | value[idx+1]); idx += 2;
                    if (t < 10) {
                        area->targets[t].target_id = tid;
                        area->targets[t].x = ED_RADAR_PROTO_TO_MM(tx);
                        area->targets[t].y = ED_RADAR_PROTO_TO_MM(ty);
                        area->targets[t].z = ED_RADAR_PROTO_TO_MM(tz);
                    }
                }
                ED_LOGI(TAG, "STATUS target: area=%u, targets=%u", aid, area->target_count);
                self->data.area_count++;
            }
            {
                static uint8_t _last_areas, _last_targets;
                static uint16_t _last_msg;
                if (_last_areas != self->data.area_count ||
                    _last_targets != total_targets ||
                    msg_id < _last_msg) {
                    ED_LOGI(TAG, "STATUS target: msg=%u areas=%u targets=%u", msg_id, self->data.area_count, total_targets);
                    _last_areas = self->data.area_count;
                    _last_targets = total_targets;
                    _last_msg = msg_id;
                }
            }
        } else if (type == EDV11P_PRO_TYPE_REPORT_FALL) {
            if (tlv_len >= 2) {
                static uint8_t _last_p, _last_f;
                static uint16_t _last_m, _heartbeat;
                self->data.fall_state.presence = value[0];
                self->data.fall_state.fall_state = value[1];
                /* 跌倒模式不发送 REPORT_TARGET, 清空 area 避免残留旧目标数据 */
                self->data.area_count = 0;
                if (_last_p != value[0] || _last_f != value[1] || msg_id < _last_m) {
                    ED_LOGI(TAG, "STATUS fall: msg=%u p=%u f=%u", msg_id, value[0], value[1]);
                    _last_p = value[0]; _last_f = value[1]; _last_m = msg_id;
                    _heartbeat = 0;
                } else if (++_heartbeat >= 60) {
                    ED_LOGI(TAG, "STATUS fall: msg=%u p=%u f=%u (heartbeat)", msg_id, value[0], value[1]);
                    _heartbeat = 0;
                }
            }
        } else if (type == EDV11P_PRO_TYPE_REPORT_FALL_TARGET) {
            /* 跌倒目标上报(松下版 0x73): Byte0=目标总数, 每目标6字节: id/state/x(2)/y(2) */
            self->data.area_count = 0;
            if (tlv_len >= 1) {
                uint8_t total = value[0];
                int idx2 = 1;
                uint8_t stored = 0;
                for (uint8_t t = 0; t < total; t++) {
                    if (idx2 + 6 > tlv_len) break;
                    if (stored < EDV11P_FALL_TARGET_MAX) {
                        edv11p_fall_target_t *ft = &self->data.fall_targets[stored];
                        ft->target_id  = value[idx2];
                        ft->fall_state = value[idx2 + 1];
                        int16_t fx = (int16_t)((value[idx2 + 2] << 8) | value[idx2 + 3]);
                        int16_t fy = (int16_t)((value[idx2 + 4] << 8) | value[idx2 + 5]);
                        ft->x = ED_RADAR_PROTO_TO_MM(fx);
                        ft->y = ED_RADAR_PROTO_TO_MM(fy);
                        stored++;
                    }
                    idx2 += 6;
                }
                self->data.fall_target_count = stored;
                /* 同步存在/跌倒汇总状态: 任一目标确认跌倒=2, 否则任一疑似跌倒=1 */
                uint8_t agg = 0;
                for (uint8_t t = 0; t < stored; t++) {
                    if (self->data.fall_targets[t].fall_state == 2) { agg = 2; break; }
                    if (self->data.fall_targets[t].fall_state == 1) { agg = 1; }
                }
                self->data.fall_state.fall_state = agg;
                self->data.fall_state.presence   = (stored > 0) ? 1 : 0;
                ED_LOGI(TAG, "STATUS fall target: msg=%u total=%u stored=%u agg=%u",
                        msg_id, total, stored, agg);
            } else {
                self->data.fall_target_count = 0;
            }
        }
    }

    /* OTA: 雷达主动请求固件数据 (GET 0x83) */
    if (op == EDV11P_PRO_OP_GET && type == EDV11P_PRO_TYPE_OTA_FW_REQUEST) {
        if (self->ota_data_cb && tlv_len >= 4U) {
            uint32_t offset = ((uint32_t)value[0] << 24) | ((uint32_t)value[1] << 16) |
                              ((uint32_t)value[2] << 8) | value[3];
            uint8_t fw_data[512];
            uint16_t fw_len = 0;
            ed_err_t cb_ret = self->ota_data_cb(offset, fw_data, sizeof(fw_data), &fw_len, self->ota_user_ctx);
            if (cb_ret == ED_OK && fw_len > 0U) {
                /* OTA流控: send后等300ms让雷达写flash, 雷达不回报文但等待提供流控 */
                self->msg_id_counter++;
                edv11p_send_command_and_wait_several_time(self,
                    EDV11P_PRO_OP_REPORT, EDV11P_PRO_TYPE_OTA_FW_REQUEST,
                    fw_data, fw_len, NULL, NULL, 300U, 1U);
            } else {
                self->msg_id_counter++;
                edv11p_send_command_and_wait_several_time(self,
                    EDV11P_PRO_OP_REPORT, EDV11P_PRO_TYPE_OTA_FW_REQUEST,
                    NULL, 0U, NULL, NULL, 300U, 1U);
            }
        }
    }

    /* OTA: 雷达上报升级结果 (REPORT 0x84) */
    if ((op == EDV11P_PRO_OP_REPORT || op == EDV11P_PRO_OP_STATUS) &&
        type == EDV11P_PRO_TYPE_OTA_UPGRADE_RESULT) {
        if (self->ota_result_cb && tlv_len >= 1U) {
            self->ota_result_cb(value[0], self->ota_user_ctx);
        }
    }

    return ED_OK;
}

ed_err_t edv11p_get_module_info(edv11p_t *self)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_get_value(self, EDV11P_PRO_TYPE_MODULE_INFO, &response, &resp_len);
    if (ret == ED_OK && resp_len >= 16) {
        memcpy(self->config.device_id, response, 9);
        self->config.device_id[9] = '\0';
        memcpy(self->config.firmware_version, &response[10], 6);
        self->config.firmware_version[6] = '\0';
        self->config.is_connected = 1;
        ED_LOGI(TAG, "Device %s connected, FW: %s", self->config.device_id, self->config.firmware_version);
        return ED_OK;
    }
    return ED_FAIL;
}

ed_err_t edv11p_get_work_mode(edv11p_t *self, edv11p_work_mode_t *mode)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (mode == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_WORK_MODE, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) {
        return ED_FAIL;
    }

    *mode = (edv11p_work_mode_t)response[0];
    self->config.work_mode = *mode;
    return ED_OK;
}

ed_err_t edv11p_factory_reset(edv11p_t *self)
{
    uint8_t frame_buffer[1] = {1};
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_FACTORY_RESET, frame_buffer, 1, &response, &resp_len, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    return ret;
}

ed_err_t edv11p_set_work_mode(edv11p_t *self, edv11p_work_mode_t mode)
{
    uint8_t frame_buffer[1] = {(uint8_t)mode};
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_WORK_MODE, frame_buffer, 1, &response, &resp_len, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.work_mode = mode;
    return ret;
}

ed_err_t edv11p_get_install_height(edv11p_t *self, uint16_t *mm)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (mm == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_INSTALL_HEIGHT, &response, &resp_len);
    if (ret != ED_OK || resp_len < 2U) {
        return ED_FAIL;
    }

    *mm = (uint16_t)ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[0] << 8) | response[1]));
    self->config.install_height = *mm;
    return ED_OK;
}

/**
 * @brief   设置雷达安装高度
 * @param   self EDV11P 实例指针
 * @param   mm   安装高度 (mm)
 * @return  ED_OK 成功，其他失败
 * @note    仅将高度值写入雷达模块，不触发检测距离/范围的自动重算。
 *          探测距离需通过 edv11p_set_detect_range() 独立设置。
 */
ed_err_t edv11p_set_install_height(edv11p_t *self, uint16_t mm)
{
    uint16_t proto_val = ED_RADAR_MM_TO_PROTO(mm);
    uint8_t frame_buffer[2];
    frame_buffer[0] = (proto_val >> 8) & 0xFF;
    frame_buffer[1] = proto_val & 0xFF;
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_INSTALL_HEIGHT, frame_buffer, 2, &response, &resp_len, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.install_height = mm;
    return ret;
}

ed_err_t edv11p_get_detect_height(edv11p_t *self, uint16_t *min_mm, uint16_t *max_mm)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (min_mm == NULL || max_mm == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_DETECT_HEIGHT, &response, &resp_len);
    if (ret != ED_OK || resp_len < 4U) {
        return ED_FAIL;
    }

    *min_mm = (uint16_t)ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[0] << 8) | response[1]));
    *max_mm = (uint16_t)ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[2] << 8) | response[3]));
    self->config.detect_height_min = *min_mm;
    self->config.detect_height_max = *max_mm;
    return ED_OK;
}

ed_err_t edv11p_set_detect_height(edv11p_t *self, uint16_t min_mm, uint16_t max_mm)
{
    uint16_t min_proto = ED_RADAR_MM_TO_PROTO(min_mm);
    uint16_t max_proto = ED_RADAR_MM_TO_PROTO(max_mm);
    uint8_t frame_buffer[4];
    frame_buffer[0] = (min_proto >> 8) & 0xFF;
    frame_buffer[1] = min_proto & 0xFF;
    frame_buffer[2] = (max_proto >> 8) & 0xFF;
    frame_buffer[3] = max_proto & 0xFF;
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_DETECT_HEIGHT, frame_buffer, 4, &response, &resp_len, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) {
        self->config.detect_height_min = min_mm;
        self->config.detect_height_max = max_mm;
    }
    return ret;
}

ed_err_t edv11p_get_detect_range(edv11p_t *self, edv11p_detect_range_t *range)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (range == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_DETECT_RANGE, &response, &resp_len);
    if (ret != ED_OK || resp_len < 8U) {
        return ED_FAIL;
    }

    range->x_min = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[0] << 8) | response[1]));
    range->x_max = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[2] << 8) | response[3]));
    range->y_min = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[4] << 8) | response[5]));
    range->y_max = ED_RADAR_PROTO_TO_MM((int16_t)(((uint16_t)response[6] << 8) | response[7]));
    self->config.detect_range = *range;
    return ED_OK;
}

ed_err_t edv11p_set_detect_range(edv11p_t *self, edv11p_detect_range_t range)
{
    int16_t xmin = ED_RADAR_MM_TO_PROTO(range.x_min);
    int16_t xmax = ED_RADAR_MM_TO_PROTO(range.x_max);
    int16_t ymin = ED_RADAR_MM_TO_PROTO(range.y_min);
    int16_t ymax = ED_RADAR_MM_TO_PROTO(range.y_max);
    uint8_t frame_buffer[8];
    frame_buffer[0] = (xmin >> 8) & 0xFF;
    frame_buffer[1] = xmin & 0xFF;
    frame_buffer[2] = (xmax >> 8) & 0xFF;
    frame_buffer[3] = xmax & 0xFF;
    frame_buffer[4] = (ymin >> 8) & 0xFF;
    frame_buffer[5] = ymin & 0xFF;
    frame_buffer[6] = (ymax >> 8) & 0xFF;
    frame_buffer[7] = ymax & 0xFF;
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_DETECT_RANGE, frame_buffer, 8, &response, &resp_len, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.detect_range = range;
    return ret;
}

ed_err_t edv11p_get_report_freq(edv11p_t *self, uint16_t *period_ms)
{
    uint8_t *response;
    uint16_t resp_len;
    uint16_t protocol_period;
    ed_err_t ret;

    if (period_ms == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_REPORT_FREQ, &response, &resp_len);
    if (ret != ED_OK || resp_len < 2U) {
        return ED_FAIL;
    }

    protocol_period = (uint16_t)(((uint16_t)response[0] << 8) | response[1]);
    self->config.report_freq = protocol_period;
    *period_ms = (uint16_t)(protocol_period * 50U);
    return ED_OK;
}

ed_err_t edv11p_set_report_freq(edv11p_t *self, uint16_t period_ms)
{
    uint16_t protocol_period = (uint16_t)(period_ms / 50U);
    uint8_t frame_buffer[2];
    uint8_t *response;
    uint16_t resp_len;

    frame_buffer[0] = (protocol_period >> 8) & 0xFF;
    frame_buffer[1] = protocol_period & 0xFF;

    ed_err_t ret = edv11p_send_command_and_wait_several_time(self,
                                                             EDV11P_PRO_OP_SET,
                                                             EDV11P_PRO_TYPE_REPORT_FREQ,
                                                             frame_buffer,
                                                             sizeof(frame_buffer),
                                                             &response,
                                                             &resp_len,
                                                             EDV11P_PRO_TIMEOUT_MS,
                                                             EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) {
        self->config.report_freq = protocol_period;
    }
    return ret;
}

static ed_err_t edv11p_get_areas_generic(edv11p_t *self,
                                         uint8_t type_count,
                                         uint8_t type_cfg,
                                         uint8_t *count,
                                         edv11p_area_t *areas,
                                         uint8_t max_areas)
{
    uint8_t *response;
    uint16_t resp_len;
    uint8_t actual_count;
    ed_err_t ret;

    if (count == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, type_count, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) {
        return ED_FAIL;
    }

    actual_count = response[0];
    *count = actual_count;
    if (actual_count == 0U) {
        return ED_OK;
    }

    ret = edv11p_get_value(self, type_cfg, &response, &resp_len);
    if (ret != ED_OK) {
        return ED_FAIL;
    }

    return edv11p_parse_area_list(response, resp_len, areas, actual_count, max_areas);
}

static ed_err_t edv11p_set_areas_generic(edv11p_t *self, uint8_t type_count, uint8_t type_cfg, uint8_t count, edv11p_area_t *areas)
{
    if (count > 10) count = 10;
    // Set count
    uint8_t c_buf[1] = {count};
    uint8_t *resp;
    uint16_t rlen;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, type_count, c_buf, 1, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret != ED_OK) return ret;

    vTaskDelay(pdMS_TO_TICKS(100));

    if (count == 0) return ED_OK;

    // Set configs
    uint16_t buf_len = count * 13; // 13 bytes per area
    uint8_t *buf = (uint8_t *)malloc(buf_len);
    if (!buf) return ED_FAIL;
    int idx = 0;
    for (int i = 0; i < count; i++) {
        buf[idx++] = areas[i].id;
        int16_t xmin = ED_RADAR_MM_TO_PROTO(areas[i].x_min);
        int16_t xmax = ED_RADAR_MM_TO_PROTO(areas[i].x_max);
        int16_t ymin = ED_RADAR_MM_TO_PROTO(areas[i].y_min);
        int16_t ymax = ED_RADAR_MM_TO_PROTO(areas[i].y_max);
        uint16_t hmin = (uint16_t)ED_RADAR_MM_TO_PROTO(areas[i].min_height);
        uint16_t hmax = (uint16_t)ED_RADAR_MM_TO_PROTO(areas[i].max_height);
        buf[idx++] = (xmin >> 8) & 0xFF; buf[idx++] = xmin & 0xFF;
        buf[idx++] = (xmax >> 8) & 0xFF; buf[idx++] = xmax & 0xFF;
        buf[idx++] = (ymin >> 8) & 0xFF; buf[idx++] = ymin & 0xFF;
        buf[idx++] = (ymax >> 8) & 0xFF; buf[idx++] = ymax & 0xFF;
        buf[idx++] = (hmin >> 8) & 0xFF; buf[idx++] = hmin & 0xFF;
        buf[idx++] = (hmax >> 8) & 0xFF; buf[idx++] = hmax & 0xFF;
    }
    ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, type_cfg, buf, buf_len, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    free(buf);
    return ret;
}

ed_err_t edv11p_set_induct_areas(edv11p_t *self, uint8_t count, edv11p_area_t *areas)
{
    ed_err_t ret = edv11p_set_areas_generic(self, EDV11P_PRO_TYPE_INDUCT_AREA_COUNT, EDV11P_PRO_TYPE_INDUCT_AREA_SET, count, areas);
    if (ret == ED_OK) {
        self->config.induct_area_count = count;
        for (int i = 0; i < count && i < 10; i++) {
            self->config.induct_areas[i] = areas[i];
        }
    }
    return ret;
}

ed_err_t edv11p_get_induct_areas(edv11p_t *self, uint8_t *count, edv11p_area_t *areas, uint8_t max_areas)
{
    ed_err_t ret = edv11p_get_areas_generic(self,
                                            EDV11P_PRO_TYPE_INDUCT_AREA_COUNT,
                                            EDV11P_PRO_TYPE_INDUCT_AREA_SET,
                                            count,
                                            areas,
                                            max_areas);
    if (ret == ED_OK) {
        self->config.induct_area_count = *count;
        if (areas != NULL) {
            uint8_t limit = (*count < max_areas) ? *count : max_areas;
            for (uint8_t i = 0; i < limit; ++i) {
                self->config.induct_areas[i] = areas[i];
            }
        }
    }
    return ret;
}

ed_err_t edv11p_set_shield_areas(edv11p_t *self, uint8_t count, edv11p_area_t *areas)
{
    ed_err_t ret = edv11p_set_areas_generic(self, EDV11P_PRO_TYPE_SHIELD_AREA_COUNT, EDV11P_PRO_TYPE_SHIELD_AREA_SET, count, areas);
    if (ret == ED_OK) {
        self->config.shield_area_count = count;
        for (int i = 0; i < count && i < 10; i++) {
            self->config.shield_areas[i] = areas[i];
        }
    }
    return ret;
}

ed_err_t edv11p_get_shield_areas(edv11p_t *self, uint8_t *count, edv11p_area_t *areas, uint8_t max_areas)
{
    ed_err_t ret = edv11p_get_areas_generic(self,
                                            EDV11P_PRO_TYPE_SHIELD_AREA_COUNT,
                                            EDV11P_PRO_TYPE_SHIELD_AREA_SET,
                                            count,
                                            areas,
                                            max_areas);
    if (ret == ED_OK) {
        self->config.shield_area_count = *count;
        if (areas != NULL) {
            uint8_t limit = (*count < max_areas) ? *count : max_areas;
            for (uint8_t i = 0; i < limit; ++i) {
                self->config.shield_areas[i] = areas[i];
            }
        }
    }
    return ret;
}

ed_err_t edv11p_get_sensitivity(edv11p_t *self, uint8_t *motion, uint8_t *presence)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (motion == NULL || presence == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_SENSITIVITY_MOTION, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) {
        return ED_FAIL;
    }
    *motion = response[0];
    self->config.sensitivity_motion = *motion;

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_SENSITIVITY_PRESENCE, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) {
        return ED_FAIL;
    }
    *presence = response[0];
    self->config.sensitivity_presence = *presence;
    return ED_OK;
}

ed_err_t edv11p_set_sensitivity(edv11p_t *self, uint8_t motion, uint8_t presence)
{
    uint8_t m_buf[1] = {motion > 10 ? 10 : motion};
    uint8_t p_buf[1] = {presence > 10 ? 10 : presence};
    uint8_t *resp;
    uint16_t rlen;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_SENSITIVITY_MOTION, m_buf, 1, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) {
        self->config.sensitivity_motion = m_buf[0];
        ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_SENSITIVITY_PRESENCE, p_buf, 1, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
        if (ret == ED_OK) {
            self->config.sensitivity_presence = p_buf[0];
        }
    }
    return ret;
}

ed_err_t edv11p_get_target_missing_delay(edv11p_t *self, uint16_t *delay_s)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (delay_s == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_TARGET_MISSING_DELAY, &response, &resp_len);
    if (ret != ED_OK || resp_len < 2U) {
        return ED_FAIL;
    }

    *delay_s = (uint16_t)(((uint16_t)response[0] << 8) | response[1]);
    self->config.target_missing_delay = *delay_s;
    return ED_OK;
}

ed_err_t edv11p_set_target_missing_delay(edv11p_t *self, uint16_t delay_s)
{
    if (delay_s < 2) delay_s = 2;
    uint8_t buf[2];
    buf[0] = (delay_s >> 8) & 0xFF;
    buf[1] = delay_s & 0xFF;
    uint8_t *resp;
    uint16_t rlen;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_TARGET_MISSING_DELAY, buf, 2, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.target_missing_delay = delay_s;
    return ret;
}

ed_err_t edv11p_get_presence_switch(edv11p_t *self, uint8_t *enable)
{
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret;

    if (enable == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_get_value(self, EDV11P_PRO_TYPE_PRESENCE_SWITCH, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) {
        return ED_FAIL;
    }

    *enable = response[0];
    self->config.presence_switch = *enable;
    return ED_OK;
}

ed_err_t edv11p_set_presence_switch(edv11p_t *self, uint8_t enable)
{
    uint8_t buf[1] = {enable ? 1 : 0};
    uint8_t *resp;
    uint16_t rlen;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_PRESENCE_SWITCH, buf, 1, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.presence_switch = buf[0];
    return ret;
}

ed_err_t edv11p_get_tx_power(edv11p_t *self, uint8_t *level)
{
    uint8_t *response;
    uint16_t resp_len;
    if (!self || !level) return ED_ERR_INVALID_ARG;
    ed_err_t ret = edv11p_get_value(self, EDV11P_PRO_TYPE_TX_POWER, &response, &resp_len);
    if (ret != ED_OK || resp_len < 1U) return ED_FAIL;
    *level = response[0];
    self->config.tx_power = *level;
    return ED_OK;
}

ed_err_t edv11p_set_tx_power(edv11p_t *self, uint8_t level)
{
    uint8_t buf[1];
    uint8_t *resp;
    uint16_t rlen;
    if (!self) return ED_ERR_INVALID_ARG;
    if (level < 1U || level > 4U) return ED_ERR_INVALID_ARG;
    buf[0] = level;
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET, EDV11P_PRO_TYPE_TX_POWER, buf, 1, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, EDV11P_PRO_RETRY_TIMES);
    if (ret == ED_OK) self->config.tx_power = buf[0];
    return ret;
}

/* ── OTA ── */
ed_err_t edv11p_get_ota_version(edv11p_t *self, uint16_t *sw_id)
{
    uint8_t *response;
    uint16_t resp_len;
    if (!self || !sw_id) return ED_ERR_INVALID_ARG;
    ed_err_t ret = edv11p_get_value(self, EDV11P_PRO_TYPE_OTA_VERSION, &response, &resp_len);
    if (ret != ED_OK) return ED_FAIL;
    /* 协议格式: [hw_ver 2B][sw_id 2B][proto_ver 2B] = 6B */
    {
        char _h[64]; int _p = 0;
        for (uint16_t i = 0; i < resp_len && _p < (int)sizeof(_h)-4; i++)
            _p += snprintf(_h + _p, sizeof(_h) - _p, "%02X ", response[i]);
        ED_LOGI(TAG, "OTA version resp[%u]: %s", resp_len, _h);
    }
    if (resp_len >= 6U) {
        uint16_t hw = (uint16_t)(((uint16_t)response[0] << 8) | response[1]);
        uint16_t sw = (uint16_t)(((uint16_t)response[2] << 8) | response[3]);
        uint16_t pv = (uint16_t)(((uint16_t)response[4] << 8) | response[5]);
        ED_LOGI(TAG, "OTA version: hw=0x%04X sw=0x%04X proto=0x%04X", hw, sw, pv);
        *sw_id = sw;
    } else if (resp_len >= 2U) {
        *sw_id = (uint16_t)(((uint16_t)response[0] << 8) | response[1]);
        ED_LOGI(TAG, "OTA version (short): sw_id=0x%04X", *sw_id);
    } else {
        return ED_FAIL;
    }
    return ED_OK;
}

ed_err_t edv11p_set_ota_mtu(edv11p_t *self, uint16_t host_mtu, uint16_t *slave_mtu)
{
    uint8_t buf[2];
    uint8_t *resp;
    uint16_t rlen;
    if (!self) return ED_ERR_INVALID_ARG;
    buf[0] = (uint8_t)((host_mtu >> 8) & 0xFFU);
    buf[1] = (uint8_t)(host_mtu & 0xFFU);
    ed_err_t ret = edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET,
        EDV11P_PRO_TYPE_OTA_SYNC_MTU, buf, 2, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, 1);
    if (ret != ED_OK || rlen < 2U) return ED_FAIL;
    if (slave_mtu) *slave_mtu = (uint16_t)(((uint16_t)resp[0] << 8) | resp[1]);
    return ED_OK;
}

ed_err_t edv11p_set_ota_notify(edv11p_t *self, uint16_t sw_id, uint32_t fw_size, uint32_t crc32)
{
    uint8_t buf[10];
    uint8_t *resp;
    uint16_t rlen;
    if (!self) return ED_ERR_INVALID_ARG;
    buf[0] = (uint8_t)((sw_id >> 8) & 0xFFU);
    buf[1] = (uint8_t)(sw_id & 0xFFU);
    buf[2] = (uint8_t)((fw_size >> 24) & 0xFFU);
    buf[3] = (uint8_t)((fw_size >> 16) & 0xFFU);
    buf[4] = (uint8_t)((fw_size >> 8) & 0xFFU);
    buf[5] = (uint8_t)(fw_size & 0xFFU);
    buf[6] = (uint8_t)((crc32 >> 24) & 0xFFU);
    buf[7] = (uint8_t)((crc32 >> 16) & 0xFFU);
    buf[8] = (uint8_t)((crc32 >> 8) & 0xFFU);
    buf[9] = (uint8_t)(crc32 & 0xFFU);
    return edv11p_send_command_and_wait_several_time(self, EDV11P_PRO_OP_SET,
        EDV11P_PRO_TYPE_OTA_NOTIFY, buf, 10, &resp, &rlen, EDV11P_PRO_TIMEOUT_MS, 1);
}

void edv11p_set_ota_data_callback(edv11p_t *self, edv11p_ota_data_cb_t cb, void *user_ctx)
{
    if (self) { self->ota_data_cb = cb; self->ota_user_ctx = user_ctx; }
}

void edv11p_set_ota_result_callback(edv11p_t *self, edv11p_ota_result_cb_t cb, void *user_ctx)
{
    if (self) { self->ota_result_cb = cb; self->ota_user_ctx = user_ctx; }
}

ed_err_t edv11p_enter_self_learning(edv11p_t *self, uint16_t duration_seconds)
{
    /* EDV11P 雷达不响应 0x30 自学习命令, 改用工作模式 4 (AUTO_MEASURE)。
     * 雷达进入模式 4 后自动学习安装高度, 完成后自动切回之前的工作模式。 */
    (void)duration_seconds;
    ED_LOGI(TAG, "Self-learning: using work mode 4 (AUTO_MEASURE) instead of 0x30");
    return edv11p_set_work_mode(self, EDV11P_PRO_MODE_AUTO_MEASURE);
}

ed_err_t edv11p_exit_self_learning(edv11p_t *self, uint8_t save)
{
    uint8_t buf[1];
    uint8_t *resp;
    uint16_t rlen;

    buf[0] = save ? 1U : 2U;
    return edv11p_send_command_and_wait_several_time(self,
                                                     EDV11P_PRO_OP_SET,
                                                     EDV11P_PRO_TYPE_EXIT_AUTO_LEARN,
                                                     buf,
                                                     sizeof(buf),
                                                     &resp,
                                                     &rlen,
                                                     EDV11P_PRO_TIMEOUT_MS,
                                                     EDV11P_PRO_RETRY_TIMES);
}

ed_err_t edv11p_restore_self_learning(edv11p_t *self)
{
    uint8_t buf[1] = {1};
    uint8_t *resp;
    uint16_t rlen;

    return edv11p_send_command_and_wait_several_time(self,
                                                     EDV11P_PRO_OP_SET,
                                                     EDV11P_PRO_TYPE_REVERT_AUTO_LEARN,
                                                     buf,
                                                     sizeof(buf),
                                                     &resp,
                                                     &rlen,
                                                     EDV11P_PRO_TIMEOUT_MS,
                                                     EDV11P_PRO_RETRY_TIMES);
}

ed_err_t edv11p_get_self_learning_status(edv11p_t *self, uint16_t *remaining_seconds)
{
    uint8_t *resp;
    uint16_t rlen;
    ed_err_t ret;

    if (remaining_seconds == NULL) {
        return ED_FAIL;
    }

    ret = edv11p_send_command_and_wait_several_time(self,
                                                    EDV11P_PRO_OP_GET,
                                                    EDV11P_PRO_TYPE_QUERY_AUTO_LEARN,
                                                    NULL,
                                                    0,
                                                    &resp,
                                                    &rlen,
                                                    EDV11P_PRO_TIMEOUT_MS,
                                                    EDV11P_PRO_RETRY_TIMES);
    if (ret != ED_OK || rlen < 2U) {
        return ED_FAIL;
    }

    *remaining_seconds = (uint16_t)(((uint16_t)resp[0] << 8) | resp[1]);
    return ED_OK;
}

#endif
