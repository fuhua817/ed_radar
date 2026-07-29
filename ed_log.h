/**
 * @file ed_log.h
 * @brief Logging macros for ed_radar component
 *
 * Self-contained compatibility header: ED_LOGx macros are mapped directly
 * onto the standard ESP-IDF logging macros.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_log.h"

#define ED_LOGE(tag, fmt, ...)  ESP_LOGE(tag, fmt, ##__VA_ARGS__)
#define ED_LOGW(tag, fmt, ...)  ESP_LOGW(tag, fmt, ##__VA_ARGS__)
#define ED_LOGI(tag, fmt, ...)  ESP_LOGI(tag, fmt, ##__VA_ARGS__)
#define ED_LOGD(tag, fmt, ...)  ESP_LOGD(tag, fmt, ##__VA_ARGS__)
#define ED_LOGV(tag, fmt, ...)  ESP_LOGV(tag, fmt, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif
