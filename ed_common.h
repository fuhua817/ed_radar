/**
 * @file ed_common.h
 * @brief Common error type and return codes for ed_radar component
 *
 * Self-contained compatibility header: the error type is mapped onto the
 * standard ESP-IDF esp_err_t so no external common component is required.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"

/** @brief Component error type (compatible with esp_err_t) */
typedef esp_err_t ed_err_t;

#define ED_OK                   ESP_OK                  /**< Success */
#define ED_FAIL                 ESP_FAIL                /**< Generic failure */
#define ED_ERR_INVALID_ARG      ESP_ERR_INVALID_ARG     /**< Invalid argument */
#define ED_ERR_INVALID_STATE    ESP_ERR_INVALID_STATE   /**< Invalid state */

#ifdef __cplusplus
}
#endif
