#include "ed_radar.h"
#include "ed_common.h"
#include "ed_log.h"

#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "radar/edv163.h"

static const char *TAG = "edv163";

// EDV163 默认配置结构体（与 EDQ152 完全一致，仅 device_id 不同）
const edv163_t edv163_default_config = {
    .msg_id_counter = 0,
    .config = {
        .protocol_version = 0x20,
        .vendor_id = 0X4544,
        .device_id = "EDV163_VB",
        .firmware_version = "V2.0.0",
        .baudrate = EDV163_PRO_BAUD_256000,
        .detect_delay = 60,
        .lock_time = 2,
        .install_height = 3000,
        .report_freq = 1,
        .work_mode = EDV163_PRO_MODE_NORMAL,
        .radar_freq = 0,
        .trigger_enable = 1,
        .presence_detect_time = 0,
        .force_no_person_30min = 0,
        .factory_reset = 0,
        .trigger_mode = 0,
        .detect_height = { .min_height = 0, .max_height = 3000 },
        .detect_range = {
            .motion_x_min = -3000, .motion_x_max = 3000,
            .motion_y_min = -3000, .motion_y_max = 3000,
            .presence_x_min = -3000, .presence_x_max = 3000,
            .presence_y_min = -3000, .presence_y_max = 3000,
        },
        .shield_area_count = 0,
    },
    .data = {
        .data_changed = 0,
        .channel_count = 0,
    },
};

static uint8_t edv163_checksum(const uint8_t *frame_buffer, uint16_t len)
{
    uint32_t sum = 0;
    for (uint16_t i = 0; i < len; i++) {
        sum += frame_buffer[i];
    }
    return (uint8_t)(sum & 0xFF);
}

static ed_err_t edv163_escape_data(const uint8_t *src, uint16_t src_len, uint8_t *dst, uint16_t *dst_len)
{
    if (src == NULL || dst == NULL || dst_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t dst_index = 0;
    for (uint16_t i = 0; i < src_len; i++) {
        if (src[i] == EDV163_PRO_FRAME_TAIL) {
            if (dst_index + 1 >= *dst_len) {
                return ESP_ERR_NO_MEM;
            }
            dst[dst_index++] = 0x09;
            dst[dst_index++] = 0x01;
        } else if (src[i] == 0x09) {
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

static void edv163_update_msg_id(edv163_t *self)
{
    if (self == NULL) {
        ED_LOGE(TAG, "edv163_update_msg_id: self is NULL");
        return;
    }
    self->msg_id_counter++;
    ED_LOGD(TAG, "Updated message ID to %d", self->msg_id_counter);
}

static ed_err_t edv163_pack_data(uint16_t msg_id, edv163_op_t op, edv163_type_t cmd, const uint8_t *data, uint16_t data_len, uint8_t *frame_buf, uint16_t *frame_len)
{
    if (frame_buf == NULL || frame_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t total_len = EDV163_PRO_MIN_FRAME_LEN + data_len;
    if (total_len > *frame_len) {
        return ESP_ERR_NO_MEM;
    }

    uint16_t index = 0;
    uint8_t tmp_buffer[EDV163_PRO_MAX_FRAME_LEN];

    tmp_buffer[index++] = EDV163_PRO_FRAME_HEADER_1;
    tmp_buffer[index++] = EDV163_PRO_FRAME_HEADER_2;

    tmp_buffer[index++] = (total_len >> 8) & 0xFF;
    tmp_buffer[index++] = total_len & 0xFF;

    tmp_buffer[index++] = (msg_id >> 8) & 0xFF;
    tmp_buffer[index++] = msg_id & 0xFF;

    tmp_buffer[index++] = op;
    tmp_buffer[index++] = cmd;
    tmp_buffer[index++] = (data_len >> 8) & 0xFF;
    tmp_buffer[index++] = data_len & 0xFF;

    if (data != NULL && data_len > 0) {
        memcpy(&tmp_buffer[index], data, data_len);
        index += data_len;
    }

    uint8_t checksum = edv163_checksum(tmp_buffer, index);
    tmp_buffer[index++] = checksum;

    edv163_escape_data(tmp_buffer, index, frame_buf, frame_len);
    frame_buf[(*frame_len)++] = EDV163_PRO_FRAME_TAIL;

    ED_LOGD(TAG, "Build frame: op=0x%02X, cmd=0x%02X, len=%d", op, cmd, *frame_len);
    return ED_OK;
}

static ed_err_t edv163_send_command_and_wait(edv163_t *self, uint8_t op, uint8_t cmd,
                                            const uint8_t *data, uint16_t data_len,
                                            uint8_t **response, uint16_t *resp_len,
                                            uint32_t timeout_ms)
{
    uint16_t counter = 0;
    ed_err_t ret = ED_OK;
    uint8_t frame_buffer[EDV163_PRO_MAX_FRAME_LEN];
    uint16_t frame_len = EDV163_PRO_MAX_FRAME_LEN;

    ret = edv163_pack_data(self->msg_id_counter, op, cmd, data, data_len, frame_buffer, &frame_len);
    edv163_update_msg_id(self);
    if (ret != ED_OK) {
        ED_LOGW(TAG, "build command frame failed: %d", ret);
        return ret;
    }

    if (frame_len > 50) {
        ED_LOGE(TAG, "frame_len too large (max 50): %u (op=0x%02X, cmd=0x%02X, data_len=%u)", frame_len, op, cmd, data_len);
        return ED_FAIL;
    }

    self->expected_msg_id = self->msg_id_counter - 1;
    self->received_response = NULL;
    self->received_response_len = 0;

    {
        char hexstr[256] = {0};
        int offset = 0;
        for (int i = 0; i < frame_len && offset < (int)sizeof(hexstr) - 4; i++) {
            offset += snprintf(hexstr + offset, sizeof(hexstr) - offset, "%02X ", frame_buffer[i]);
        }
        ED_LOGI(TAG, "Send frame data: %s", hexstr);
    }

    ret = ed_radar_send_data(frame_buffer, frame_len);
    if (ret != ED_OK) {
        ED_LOGW(TAG, "Send command frame failed: %d", ret);
        return ret;
    }

    self->ack_status = 0;
    ED_LOGI(TAG, "Sent command: op=0x%02X, cmd=0x%02X, len=%d, waiting for response...", op, cmd, frame_len);

    counter = 0;
    while (self->ack_status == 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
        counter++;
        if (counter > timeout_ms) {
            ED_LOGW(TAG, "ACK not received after %dms", timeout_ms);
            return ED_FAIL;
        }
    }

    if (self->received_response != NULL) {
        *response = self->received_response;
        *resp_len = self->received_response_len;
        ED_LOGD(TAG, "Received response: %d bytes", *resp_len);
    }

    return ED_OK;
}

static ed_err_t edv163_send_command_and_wait_several_time(edv163_t *self, uint8_t op, uint8_t cmd,
                                                         const uint8_t *data, uint16_t data_len,
                                                         uint8_t **response, uint16_t *resp_len,
                                                         uint32_t timeout_ms, uint32_t times)
{
    int retry = 0;
    ed_err_t ret = ED_FAIL;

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

    while (retry < (int)times) {
        ret = edv163_send_command_and_wait(self, op, cmd, data, data_len, response, resp_len, timeout_ms);
        if (ret == ED_OK) {
            break;
        }
        retry++;
    }

    if (self->tx_mutex != NULL) {
        vTaskDelay(pdMS_TO_TICKS(233));
        xSemaphoreGive((SemaphoreHandle_t)self->tx_mutex);
        ED_LOGD(TAG, "Released tx_mutex after 233ms delay");
    }

    return ret;
}

ed_err_t edv163_data_handle(edv163_t *self)
{
    uint16_t counter = 0;
    uint16_t total_len = 0;
    uint16_t rev_len = 0;
    uint16_t index = 0;
    uint16_t msg_id = 0;
    uint8_t op = 0;
    uint8_t cmd = 0;
    uint16_t tlv_len = 0;
    uint8_t frame_buffer[EDV163_PRO_MAX_FRAME_LEN] = {0};

    ED_LOGD(TAG, "Start receiving data...");
    while (1) {
        rev_len = ed_radar_receive_data(&frame_buffer[0], 1);
        (void)rev_len;
        if (frame_buffer[0] == EDV163_PRO_FRAME_HEADER_1) {
            (void)ed_radar_receive_data(&frame_buffer[1], 1);
            if (frame_buffer[1] == EDV163_PRO_FRAME_HEADER_2) {
                ED_LOGD(TAG, "Frame header found: %02X %02X", frame_buffer[0], frame_buffer[1]);
                break;
            } else {
                ED_LOGD(TAG, "Other header found: %02X %02X", frame_buffer[0], frame_buffer[1]);
                return ED_FAIL;
            }
        }
        return ED_FAIL;
    }

    index += 2;

    rev_len = ed_radar_receive_data(&frame_buffer[index], 2);
    while (rev_len < 2) {
        uint8_t temp_data[2] = {0};
        uint16_t temp_len = ed_radar_receive_data(temp_data, (uint16_t)(2 - rev_len));
        counter = 0;
        if (temp_len <= 0) {
            counter++;
            if (counter > 10) {
                ED_LOGW(TAG, "Failed to read frame_buffer length after multiple attempts");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        memcpy((uint8_t *)&frame_buffer[index] + rev_len, temp_data, temp_len);
        rev_len += temp_len;
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    total_len = (frame_buffer[index] << 8) | (frame_buffer[index + 1]);
    index += 2;

    ED_LOGD(TAG, "Received frame length: %d", total_len);
    if (total_len < EDV163_PRO_MIN_FRAME_LEN || total_len > EDV163_PRO_MAX_FRAME_LEN) {
        if (total_len == 9) {
            ED_LOGW(TAG, "Special 9-byte frame received, treat as ACK or ignore. Frame: ");
            char hexstr[32] = {0};
            for (int i = 0; i < 9; i++) {
                char tmp[4];
                snprintf(tmp, sizeof(tmp), "%02X ", frame_buffer[i]);
                strcat(hexstr, tmp);
            }
            ED_LOGW(TAG, "[9B] %s", hexstr);
            self->ack_status = 1;
            self->received_response = NULL;
            self->received_response_len = 0;
            return ED_OK;
        }
        ED_LOGW(TAG, "Invalid frame length: %d", total_len);
        return ED_FAIL;
    }

    rev_len = ed_radar_receive_data(&frame_buffer[index], (uint16_t)(total_len - index));
    while (rev_len < (uint16_t)(total_len - index)) {
        uint8_t temp_data[EDV163_PRO_MAX_FRAME_LEN] = {0};
        uint16_t temp_len = ed_radar_receive_data(temp_data, (uint16_t)((total_len - index) - rev_len));
        counter = 0;
        if (temp_len <= 0) {
            counter++;
            if (counter > 10) {
                ED_LOGW(TAG, "Failed to read frame_buffer length after multiple attempts");
                return ED_FAIL;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        memcpy(&frame_buffer[index] + rev_len, temp_data, temp_len);
        rev_len += temp_len;
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (frame_buffer[total_len - 1] != EDV163_PRO_FRAME_TAIL) {
        ED_LOGW(TAG, "Invalid frame tail: %02X", frame_buffer[total_len - 1]);
        return ED_FAIL;
    }

    if (frame_buffer[total_len - 2] != edv163_checksum(frame_buffer, (uint16_t)(total_len - 2))) {
        ED_LOGW(TAG, "Checksum error");
        return ED_FAIL;
    }

    msg_id = (frame_buffer[index++] << 8);
    msg_id |= frame_buffer[index++];
    op = frame_buffer[index++];
    cmd = frame_buffer[index++];
    tlv_len = (frame_buffer[index++] << 8);
    tlv_len |= frame_buffer[index++];

    if (cmd != EDV163_PRO_TYPE_REPORT_DATA) {
        ED_LOGI(TAG, "Received response: msg_id=%d, op=0x%02X, cmd=0x%02X, len=%d", msg_id, op, cmd, tlv_len);
    }

    if (op == EDV163_PRO_OP_REPORT && (msg_id <= (self->expected_msg_id + 1)) && (msg_id >= (self->expected_msg_id - 1))) {
        ED_LOGI(TAG, "Received REPORT response data");
        if (tlv_len > 0 && tlv_len <= ED_RADAR_UART_BUFFER_SIZE) {
            memcpy(self->response_buffer, &frame_buffer[index], (uint8_t)tlv_len);
            self->received_response = self->response_buffer;
            self->received_response_len = tlv_len;
            self->ack_status = 1;
            ED_LOGI(TAG, "Ack status set to 1");
        } else {
            ED_LOGE(TAG, "REPORT response data length invalid: tlv_len=%u, buffer_size=%u", tlv_len, (unsigned)ED_RADAR_UART_BUFFER_SIZE);
        }
    } else if (op == EDV163_PRO_OP_STATUS && cmd == EDV163_PRO_TYPE_REPORT_DATA) {
        ED_LOGD(TAG, "Received radar status report data");
        if (tlv_len > 0) {
            self->data.channel_count = frame_buffer[index++];
            ED_LOGD(TAG, "Channel count: %d", self->data.channel_count);
            for (int i = 0; i < self->data.channel_count; i++) {
                self->data.channels[i].channel = frame_buffer[index++];
                self->data.channels[i].delay_presence = frame_buffer[index++];
                self->data.channels[i].target_state = frame_buffer[index++];
                self->data.channels[i].motion_direction = frame_buffer[index++];
                self->data.channels[i].target_distance = (frame_buffer[index++] << 8);
                self->data.channels[i].target_distance |= frame_buffer[index++];
                self->data.channels[i].target_angle = (int8_t)frame_buffer[index++];
                ED_LOGD(TAG,
                        "Channel%d: Present=%d, Status=%d, Motion=%d, Distance=%dmm, Angle=%d°",
                        self->data.channels[i].channel,
                        self->data.channels[i].delay_presence,
                        self->data.channels[i].target_state,
                        self->data.channels[i].motion_direction,
                        self->data.channels[i].target_distance,
                        self->data.channels[i].target_angle);
            }
            self->data.data_changed = 1;
        }
    } else {
                offset += snprintf(energy_str + offset, sizeof(energy_str) - offset, "%d ", self->data.data_energy[i]);
            }
            ED_LOGI(TAG, "Energy array: %s", energy_str);
        }
    } else if (op == EDV163_PRO_OP_REPORT && cmd == EDV163_PRO_TYPE_FACTORY_RESET) {
        ED_LOGI(TAG, "Factory reset command acknowledged");
        self->ack_status = 1;
        self->received_response = NULL;
        self->received_response_len = 0;
    } else {
        char hexstr[256] = {0};
        int offset = 0;
        for (int i = 0; i < total_len && offset < (int)sizeof(hexstr) - 4; i++) {
            offset += snprintf(hexstr + offset, sizeof(hexstr) - offset, "%02X ", frame_buffer[i]);
        }
        ED_LOGW(TAG, "[Unhandled] op=0x%02X cmd=0x%02X len=%d, raw: %s", op, cmd, tlv_len, hexstr);
    }

    return ED_OK;
}
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1) {
        self->config.debug_mode = response[0];
        ED_LOGD(TAG, "Set energy notify on/off successfully: %d", onoff);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set energy notify on/off");
    return ED_FAIL;
}

uint8_t edv163_get_delay_presence(edv163_t *self)
{
    for (int i = 0; i < self->data.channel_count; i++) {
        if (self->data.channels[i].delay_presence == 1) {
            ED_LOGD(TAG, "Have person detected on channel %d", self->data.channels[i].channel);
            return 1;
        }
    }
    return 0;
}

ed_err_t edv163_set_detect_delay_time(edv163_t *self, uint16_t delay_seconds)
{
    uint8_t frame_buffer[2] = {0};
    uint8_t *response;
    uint16_t resp_len;
    if (delay_seconds < 2) {
        delay_seconds = 2;
    }
    ED_LOGD(TAG, "Setting detect delay time to %d...", delay_seconds);
    frame_buffer[0] = (delay_seconds >> 8) & 0xFF;
    frame_buffer[1] = delay_seconds & 0xFF;
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_DETECT_DELAY,
                                                            frame_buffer,
                                                            2,
                                                            &response,
                                                            &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1) {
        uint16_t new_delay = (response[0] << 8) | response[1];
        self->config.detect_delay = new_delay;
        ED_LOGD(TAG, "Set detection delay successfully: %d seconds", new_delay);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set detect delay time");
    return ED_FAIL;
}

ed_err_t edv163_get_module_info(edv163_t *self)
{
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Getting module info...");
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_GET,
                                                            EDV163_PRO_TYPE_MODULE_INFO,
                                                            NULL,
                                                            0,
                                                            &response,
                                                            &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 16) {
        memcpy(self->config.device_id, response, 9);
        self->config.device_id[9] = '\0';
        memcpy(self->config.firmware_version, &response[10], 6);
        self->config.firmware_version[6] = '\0';
        ED_LOGD(TAG, "Module info: Device ID=%s, Firmware version=%s", self->config.device_id, self->config.firmware_version);
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to get module info");
    return ED_FAIL;
}

static ed_err_t edv163_set_work_mode(edv163_t *self, uint8_t mode)
{
    uint8_t frame_buffer[1] = {mode};
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting work mode to %s...", (mode == 1) ? "Normal" : "Off");
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_WORK_MODE,
                                                            frame_buffer,
                                                            1,
                                                            &response,
                                                            &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1) {
        self->config.work_mode = response[0];
        ED_LOGD(TAG, "Set work mode successfully: %s", (self->config.work_mode == 1) ? "Normal" : "Off");
        return ED_OK;
    }
    ED_LOGE(TAG, "Failed to set work mode");
    return ED_FAIL;
}

ed_err_t edv163_set_radar_onoff(edv163_t *self, uint8_t onoff)
{
    return edv163_set_work_mode(self, onoff ? 1 : 0);
}

ed_err_t edv163_factory_reset(edv163_t *self)
{
    if (self == NULL) {
        ED_LOGE(TAG, "edv163_factory_reset: self is NULL");
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame_buffer[1] = {1};
    uint8_t *response;
    uint16_t resp_len;

    ED_LOGI(TAG, "Performing factory reset...");
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_FACTORY_RESET,
                                                            frame_buffer,
                                                            1,
                                                            &response,
                                                            &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret != ED_OK && resp_len >= 1) {
        ED_LOGE(TAG, "Factory reset completed failed");
        return ED_FAIL;
    }

    memset(&self->config, 0, sizeof(edv163_config_t));
    memcpy(&self->config, &edv163_default_config, sizeof(edv163_config_t));
    ED_LOGI(TAG, "Factory reset completed successfully");
    return ED_OK;
}

ed_err_t edv163_set_install_height(edv163_t *self, uint16_t mm)
{
    uint8_t frame_buffer[2];
    frame_buffer[0] = (mm >> 8) & 0xFF;
    frame_buffer[1] = mm & 0xFF;
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting install height to %u mm...", mm);
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_INSTALL_HEIGHT,
                                                            frame_buffer, 2,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 2) {
        self->config.install_height = mm;
        return ED_OK;
    }
    return ED_FAIL;
}

ed_err_t edv163_set_detect_height(edv163_t *self, uint16_t min_mm, uint16_t max_mm)
{
    uint8_t frame_buffer[4];
    frame_buffer[0] = (min_mm >> 8) & 0xFF;
    frame_buffer[1] = min_mm & 0xFF;
    frame_buffer[2] = (max_mm >> 8) & 0xFF;
    frame_buffer[3] = max_mm & 0xFF;
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Setting detect height min:%u max:%u mm...", min_mm, max_mm);
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_DETECT_HEIGHT,
                                                            frame_buffer, 4,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 4) {
        self->config.detect_height.min_height = min_mm;
        self->config.detect_height.max_height = max_mm;
        return ED_OK;
    }
    return ED_FAIL;
}

ed_err_t edv163_set_detect_range(edv163_t *self, edv163_detect_range_t range)
{
    uint8_t frame_buffer[16];
    frame_buffer[0] = ((uint16_t)range.motion_x_min >> 8) & 0xFF; frame_buffer[1] = (uint16_t)range.motion_x_min & 0xFF;
    frame_buffer[2] = ((uint16_t)range.motion_x_max >> 8) & 0xFF; frame_buffer[3] = (uint16_t)range.motion_x_max & 0xFF;
    frame_buffer[4] = ((uint16_t)range.motion_y_min >> 8) & 0xFF; frame_buffer[5] = (uint16_t)range.motion_y_min & 0xFF;
    frame_buffer[6] = ((uint16_t)range.motion_y_max >> 8) & 0xFF; frame_buffer[7] = (uint16_t)range.motion_y_max & 0xFF;
    frame_buffer[8] = ((uint16_t)range.presence_x_min >> 8) & 0xFF; frame_buffer[9] = (uint16_t)range.presence_x_min & 0xFF;
    frame_buffer[10] = ((uint16_t)range.presence_x_max >> 8) & 0xFF; frame_buffer[11] = (uint16_t)range.presence_x_max & 0xFF;
    frame_buffer[12] = ((uint16_t)range.presence_y_min >> 8) & 0xFF; frame_buffer[13] = (uint16_t)range.presence_y_min & 0xFF;
    frame_buffer[14] = ((uint16_t)range.presence_y_max >> 8) & 0xFF; frame_buffer[15] = (uint16_t)range.presence_y_max & 0xFF;

    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_DETECT_RANGE,
                                                            frame_buffer, 16,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 16) {
        self->config.detect_range = range;
        return ED_OK;
    }
    return ED_FAIL;
}

ed_err_t edv163_auto_measure_height(edv163_t *self)
{
    uint8_t *response;
    uint16_t resp_len;
    ED_LOGD(TAG, "Start auto measure height...");
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_AUTO_MEASURE_HEIGHT,
                                                            NULL, 0,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    return ret;
}

ed_err_t edv163_set_shield_areas(edv163_t *self, uint8_t count, edv163_shield_area_t *areas)
{
    if (count > 10) return ED_FAIL;
    uint16_t len = 1 + count * 13;
    uint8_t *frame_buffer = malloc(len);
    if (!frame_buffer) return ESP_ERR_NO_MEM;

    frame_buffer[0] = count;
    for (int i = 0; i < count; i++) {
        int idx = 1 + i * 13;
        frame_buffer[idx] = areas[i].id;
        frame_buffer[idx+1] = ((uint16_t)areas[i].x_min >> 8) & 0xFF; frame_buffer[idx+2] = (uint16_t)areas[i].x_min & 0xFF;
        frame_buffer[idx+3] = ((uint16_t)areas[i].x_max >> 8) & 0xFF; frame_buffer[idx+4] = (uint16_t)areas[i].x_max & 0xFF;
        frame_buffer[idx+5] = ((uint16_t)areas[i].y_min >> 8) & 0xFF; frame_buffer[idx+6] = (uint16_t)areas[i].y_min & 0xFF;
        frame_buffer[idx+7] = ((uint16_t)areas[i].y_max >> 8) & 0xFF; frame_buffer[idx+8] = (uint16_t)areas[i].y_max & 0xFF;
        frame_buffer[idx+9] = ((uint16_t)areas[i].z_min >> 8) & 0xFF; frame_buffer[idx+10] = (uint16_t)areas[i].z_min & 0xFF;
        frame_buffer[idx+11] = ((uint16_t)areas[i].z_max >> 8) & 0xFF; frame_buffer[idx+12] = (uint16_t)areas[i].z_max & 0xFF;
    }

    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_SHIELD_AREA,
                                                            frame_buffer, len,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= len) {
        self->config.shield_area_count = count;
        for (int i = 0; i < count; i++) {
            self->config.shield_areas[i] = areas[i];
        }
    }
    free(frame_buffer);
    return ret;
}

ed_err_t edv163_set_trigger_mode(edv163_t *self, uint8_t mode)
{
    uint8_t frame_buffer[1] = {mode};
    uint8_t *response;
    uint16_t resp_len;
    ed_err_t ret = edv163_send_command_and_wait_several_time(self,
                                                            EDV163_PRO_OP_SET,
                                                            EDV163_PRO_TYPE_TRIGGER_MODE,
                                                            frame_buffer, 1,
                                                            &response, &resp_len,
                                                            EDV163_PRO_TIMEOUT_MS,
                                                            EDV163_PRO_RETRY_TIMES);
    if (ret == ED_OK && resp_len >= 1) {
        self->config.trigger_mode = response[0];
        return ED_OK;
    }
    return ED_FAIL;
}

edv163_t *edv163_init(void)
{
    edv163_t *self = malloc(sizeof(edv163_t));
    if (self == NULL) {
        ED_LOGE(TAG, "Failed to allocate memory for EDV163 device");
        return NULL;
    }

    memcpy(self, &edv163_default_config, sizeof(edv163_t));

    self->msg_id_counter = 1;
    self->expected_msg_id = 0;
    self->received_response = NULL;
    self->received_response_len = 0;
    self->ack_status = 0;
    self->response_buffer = malloc(ED_RADAR_UART_BUFFER_SIZE);
    if (self->response_buffer == NULL) {
        ED_LOGE(TAG, "Failed to allocate memory for EDV163 response buffer");
        free(self);
        return NULL;
    }

    self->tx_mutex = (void *)xSemaphoreCreateMutex();
    if (self->tx_mutex == NULL) {
        ED_LOGW(TAG, "Failed to create tx_mutex, continuing without mutex");
    } else {
        ED_LOGI(TAG, "Created tx_mutex for EDV163 device");
    }

    return self;
}
