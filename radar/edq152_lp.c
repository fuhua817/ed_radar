#include "radar/edq152_lp.h"

#include <string.h>
#include <stdlib.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"

#include "ed_log.h"
#include "ed_radar.h"

#ifndef CONFIG_RADAR_PIN_PRESENCE
#define CONFIG_RADAR_PIN_PRESENCE 8
#endif

#ifndef CONFIG_RADAR_PRESENCE_ACTIVE_LEVEL
#define CONFIG_RADAR_PRESENCE_ACTIVE_LEVEL 1
#endif

#ifndef CONFIG_RADAR_PARAM_APPEND_CRLF
#define CONFIG_RADAR_PARAM_APPEND_CRLF 1
#endif

#ifndef CONFIG_RADAR_LP_STOP_ON_ANY_RX
#define CONFIG_RADAR_LP_STOP_ON_ANY_RX 0
#endif

#ifndef CONFIG_RADAR_LP_SUCCESS_TOKEN
#define CONFIG_RADAR_LP_SUCCESS_TOKEN "ok"
#endif

#ifndef CONFIG_RADAR_LP_ERROR_TOKEN
#define CONFIG_RADAR_LP_ERROR_TOKEN "error"
#endif

#define EDQ152_LP_MAX_CMD_LEN 160
#define EDQ152_LP_RX_BUF_LEN 256

static const char *TAG = "edq152_lp";

struct edq152_lp {
    edq152_lp_config_t cfg;

    SemaphoreHandle_t mutex;
    TimerHandle_t retry_timer;

    bool awaiting_resp;
    bool shutting_down;
    uint8_t attempt;
    uint8_t max_retry;
    uint32_t timeout_ms;

    char pending_cmd[EDQ152_LP_MAX_CMD_LEN];

    bool        use_override_tokens;
    const char *override_ok_token;
    const char *override_err_token;

    uint8_t rx_buf[EDQ152_LP_RX_BUF_LEN];
    size_t rx_len;

    ed_err_t last_result;
    bool     last_result_valid;
};

static bool edq152_lp_token_valid(const char *token)
{
    return (token != NULL) && (token[0] != '\0');
}

static const void *edq152_lp_memmem(const void *haystack, size_t haystack_len, const void *needle, size_t needle_len)
{
    if (haystack == NULL || needle == NULL) {
        return NULL;
    }
    if (needle_len == 0 || haystack_len < needle_len) {
        return NULL;
    }

    const uint8_t *h = (const uint8_t *)haystack;
    const uint8_t *n = (const uint8_t *)needle;

    for (size_t i = 0; i + needle_len <= haystack_len; i++) {
        if (h[i] == n[0] && memcmp(&h[i], n, needle_len) == 0) {
            return &h[i];
        }
    }
    return NULL;
}

static void edq152_lp_rx_append(edq152_lp_t *self, const uint8_t *data, size_t data_len)
{
    if (self == NULL || data == NULL || data_len == 0) {
        return;
    }

    if (data_len > sizeof(self->rx_buf)) {
        data_len = sizeof(self->rx_buf);
    }

    size_t free_space = sizeof(self->rx_buf) - self->rx_len;
    if (data_len > free_space) {
        size_t drop = data_len - free_space;
        memmove(self->rx_buf, self->rx_buf + drop, self->rx_len - drop);
        self->rx_len -= drop;
    }

    memcpy(self->rx_buf + self->rx_len, data, data_len);
    self->rx_len += data_len;
}

static ed_err_t edq152_lp_send_now(edq152_lp_t *self);

static ed_err_t edq152_lp_eval_response_locked(edq152_lp_t *self, size_t last_rx_len)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    if (!self->awaiting_resp) {
        return ED_OK;
    }

    // 若本次发送指定了 override token，则仅在 token 匹配时停止，避免噪声数据导致提前停止。
    if (self->use_override_tokens) {
        const char *ok = self->override_ok_token;
        const char *err = self->override_err_token;

        // 若本次 override 未指定任何 token，则按“收到任意数据即成功”处理。
        // 适用于类似 #geta 这类返回多行参数、无明确 ok token 的场景。
        if (!edq152_lp_token_valid(ok) && !edq152_lp_token_valid(err)) {
            if (last_rx_len > 0) {
                return ED_OK;
            }
            return ED_ERR_INVALID_STATE;
        }

        bool has_ok = false;
        bool has_err = false;

        if (edq152_lp_token_valid(err)) {
            size_t err_len = strlen(err);
            has_err = (edq152_lp_memmem(self->rx_buf, self->rx_len, err, err_len) != NULL);
        }

        if (edq152_lp_token_valid(ok)) {
            size_t ok_len = strlen(ok);
            has_ok = (edq152_lp_memmem(self->rx_buf, self->rx_len, ok, ok_len) != NULL);
        }

        if (has_err) {
            return ED_FAIL;
        }
        if (has_ok) {
            return ED_OK;
        }
        return ED_ERR_INVALID_STATE;
    }

    if (self->cfg.stop_on_any_rx) {
        if (last_rx_len > 0) {
            return ED_OK;
        }
        return ED_ERR_INVALID_STATE;
    }

    const char *ok = self->cfg.success_token;
    const char *err = self->cfg.error_token;

    bool has_ok = false;
    bool has_err = false;

    if (edq152_lp_token_valid(err)) {
        size_t err_len = strlen(err);
        has_err = (edq152_lp_memmem(self->rx_buf, self->rx_len, err, err_len) != NULL);
    }

    if (edq152_lp_token_valid(ok)) {
        size_t ok_len = strlen(ok);
        has_ok = (edq152_lp_memmem(self->rx_buf, self->rx_len, ok, ok_len) != NULL);
    }

    if (has_err) {
        return ED_FAIL;
    }
    if (has_ok) {
        return ED_OK;
    }

    return ED_ERR_INVALID_STATE;
}

static ed_err_t edq152_lp_set_param_internal(edq152_lp_t *self,
                                            const char *cmd,
                                            uint32_t timeout_ms,
                                            uint8_t max_retry,
                                            const char *ok_token,
                                            const char *err_token,
                                            bool use_override_tokens)
{
    if (self == NULL || cmd == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    if (timeout_ms == 0) {
        return ED_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        return ED_ERR_INVALID_STATE;
    }

    if (self->shutting_down) {
        xSemaphoreGive(self->mutex);
        return ED_ERR_INVALID_STATE;
    }

    // 若上一轮尚未结束，先停掉旧 timer，避免旧回调影响本次状态
    if (self->retry_timer) {
        (void)xTimerStop(self->retry_timer, 0);
    }

    strncpy(self->pending_cmd, cmd, sizeof(self->pending_cmd) - 1);
    self->pending_cmd[sizeof(self->pending_cmd) - 1] = '\0';

    self->timeout_ms = timeout_ms;
    self->max_retry = (max_retry == 0) ? 1 : max_retry;
    self->attempt = 0;
    self->awaiting_resp = true;
    self->rx_len = 0;
    self->last_result_valid = false;
    self->last_result = ED_ERR_INVALID_STATE;

    self->use_override_tokens = use_override_tokens;
    self->override_ok_token = ok_token;
    self->override_err_token = err_token;

    ed_err_t ret = edq152_lp_send_now(self);
    if (ret != ED_OK) {
        self->awaiting_resp = false;
        xSemaphoreGive(self->mutex);
        return ret;
    }

    (void)xTimerChangePeriod(self->retry_timer, pdMS_TO_TICKS(self->timeout_ms), 0);

    xSemaphoreGive(self->mutex);
    return ED_OK;
}

static bool edq152_lp_cmd_has_newline(const char *cmd)
{
    size_t len = strlen(cmd);
    if (len == 0) {
        return false;
    }
    if (cmd[len - 1] == '\n' || cmd[len - 1] == '\r') {
        return true;
    }
    if (len >= 2 && cmd[len - 2] == '\r' && cmd[len - 1] == '\n') {
        return true;
    }
    return false;
}

static ed_err_t edq152_lp_send_now(edq152_lp_t *self)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    const char *cmd = self->pending_cmd;
    if (cmd[0] == '\0') {
        return ED_ERR_INVALID_ARG;
    }

    // 打印发送的指令
    ED_LOGI(TAG, "Sending LP radar command: %s", cmd);

    if (self->cfg.append_crlf && !edq152_lp_cmd_has_newline(cmd)) {
        char tmp[EDQ152_LP_MAX_CMD_LEN + 2];
        size_t len = strnlen(self->pending_cmd, sizeof(self->pending_cmd));
        if (len + 2 >= sizeof(tmp)) {
            return ED_ERR_NO_MEM;
        }
        memcpy(tmp, cmd, len);
        tmp[len++] = '\r';
        tmp[len++] = '\n';
        return ed_radar_send_data((const uint8_t *)tmp, (uint16_t)len);
    }

    return ed_radar_send_data((const uint8_t *)cmd, (uint16_t)strlen(cmd));
}

static void edq152_lp_retry_timer_cb(TimerHandle_t xTimer)
{
    edq152_lp_t *self = (edq152_lp_t *)pvTimerGetTimerID(xTimer);
    if (self == NULL) {
        return;
    }

    // 定时器回调运行在 timer service task 中。
    // 若 mutex 短时间抢不到，不能直接 return（one-shot timer 会导致重发链路断掉）。
    if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        // 让它尽快再试一次
        (void)xTimerChangePeriod(xTimer, pdMS_TO_TICKS(10), 0);
        return;
    }

    if (self->shutting_down) {
        xSemaphoreGive(self->mutex);
        return;
    }

    if (!self->awaiting_resp) {
        xSemaphoreGive(self->mutex);
        return;
    }

    if (self->attempt >= self->max_retry) {
        self->awaiting_resp = false;
        self->last_result = ESP_ERR_TIMEOUT;
        self->last_result_valid = true;
        if (self->cfg.on_done) {
            self->cfg.on_done(self->cfg.user_ctx, ESP_ERR_TIMEOUT);
        }
        xSemaphoreGive(self->mutex);
        return;
    }

    self->attempt++;
    uint8_t attempt = self->attempt;
    uint8_t max_retry = self->max_retry;

    ed_err_t ret = edq152_lp_send_now(self);
    if (ret != ED_OK) {
        self->awaiting_resp = false;
        self->last_result = ret;
        self->last_result_valid = true;
        if (self->cfg.on_done) {
            self->cfg.on_done(self->cfg.user_ctx, ret);
        }
        xSemaphoreGive(self->mutex);
        return;
    }

    if (self->cfg.on_timeout) {
        self->cfg.on_timeout(self->cfg.user_ctx, attempt, max_retry);
    }

    // xTimerChangePeriod 会同时重新启动 one-shot timer
    (void)xTimerChangePeriod(self->retry_timer, pdMS_TO_TICKS(self->timeout_ms), 0);

    xSemaphoreGive(self->mutex);
}

static edq152_lp_config_t edq152_lp_default_config(void)
{
    edq152_lp_config_t cfg = {
        .presence_gpio = (gpio_num_t)CONFIG_RADAR_PIN_PRESENCE,
        .presence_active_level = (uint8_t)CONFIG_RADAR_PRESENCE_ACTIVE_LEVEL,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .append_crlf = (CONFIG_RADAR_PARAM_APPEND_CRLF != 0),

        .stop_on_any_rx = (CONFIG_RADAR_LP_STOP_ON_ANY_RX != 0),
        .success_token = CONFIG_RADAR_LP_SUCCESS_TOKEN,
        .error_token = CONFIG_RADAR_LP_ERROR_TOKEN,

        .on_timeout = NULL,
        .on_done = NULL,
        .user_ctx = NULL,
    };
    return cfg;
}

edq152_lp_t *edq152_lp_init(const edq152_lp_config_t *cfg)
{
    edq152_lp_t *self = (edq152_lp_t *)calloc(1, sizeof(edq152_lp_t));
    if (self == NULL) {
        return NULL;
    }

    self->cfg = cfg ? *cfg : edq152_lp_default_config();

    self->mutex = xSemaphoreCreateMutex();
    if (self->mutex == NULL) {
        free(self);
        return NULL;
    }

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << self->cfg.presence_gpio),
        .pull_down_en = self->cfg.pull_down_en,
        .pull_up_en = self->cfg.pull_up_en,
    };
    if (gpio_config(&io_conf) != ESP_OK) {
        vSemaphoreDelete(self->mutex);
        free(self);
        return NULL;
    }

    self->retry_timer = xTimerCreate("edq152_lp_retry", pdMS_TO_TICKS(1000), pdFALSE, self, edq152_lp_retry_timer_cb);
    if (self->retry_timer == NULL) {
        vSemaphoreDelete(self->mutex);
        free(self);
        return NULL;
    }

    self->awaiting_resp = false;
    self->shutting_down = false;
    self->pending_cmd[0] = '\0';
    self->rx_len = 0;

    self->last_result = ED_OK;
    self->last_result_valid = false;

    ED_LOGI(TAG, "edq152_lp init: presence_gpio=%d active_level=%u", (int)self->cfg.presence_gpio, (unsigned)self->cfg.presence_active_level);
    return self;
}

void edq152_lp_deinit(edq152_lp_t *self)
{
    if (self == NULL) {
        return;
    }

    if (self->mutex && xSemaphoreTake(self->mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        self->shutting_down = true;
        self->awaiting_resp = false;
        if (self->retry_timer) {
            // 避免后续回调拿到已释放的 self
            vTimerSetTimerID(self->retry_timer, NULL);
        }
        xSemaphoreGive(self->mutex);
    }

    if (self->retry_timer) {
        (void)xTimerStop(self->retry_timer, pdMS_TO_TICKS(50));
        (void)xTimerDelete(self->retry_timer, pdMS_TO_TICKS(50));
    }

    if (self->mutex) {
        vSemaphoreDelete(self->mutex);
    }

    free(self);
}

uint8_t edq152_lp_get_presence(edq152_lp_t *self)
{
    if (self == NULL) {
        return 0;
    }

    int level = gpio_get_level(self->cfg.presence_gpio);
    return (level == (int)self->cfg.presence_active_level) ? 1 : 0;
}

ed_err_t edq152_lp_set_param(edq152_lp_t *self, const char *cmd, uint32_t timeout_ms, uint8_t max_retry)
{
    return edq152_lp_set_param_internal(self, cmd, timeout_ms, max_retry, NULL, NULL, false);
}

ed_err_t edq152_lp_set_param_with_tokens(edq152_lp_t *self,
                                        const char *cmd,
                                        uint32_t timeout_ms,
                                        uint8_t max_retry,
                                        const char *ok_token,
                                        const char *err_token)
{
    return edq152_lp_set_param_internal(self, cmd, timeout_ms, max_retry, ok_token, err_token, true);
}

ed_err_t edq152_lp_data_handle(edq152_lp_t *self)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }

    uint8_t buf[128];
    int len = ed_radar_receive_data(buf, sizeof(buf));
    if (len <= 0) {
        return ED_OK;
    }
    if ((size_t)len > sizeof(buf)) {
        len = sizeof(buf);
    }

    if (xSemaphoreTake(self->mutex, 0) != pdTRUE) {
        return ED_OK;
    }

    if (self->awaiting_resp) {
        edq152_lp_rx_append(self, buf, (size_t)len);
        ed_err_t resp = edq152_lp_eval_response_locked(self, (size_t)len);
        if (resp == ED_OK || resp == ED_FAIL) {
            self->awaiting_resp = false;
            self->last_result = resp;
            self->last_result_valid = true;
            xTimerStop(self->retry_timer, 0);

            // 打印接收到的响应内容
            ED_LOGI(TAG, "Radar response received: %.*s (result=%d)", self->rx_len, self->rx_buf, (int)resp);

            if (self->cfg.on_done) {
                self->cfg.on_done(self->cfg.user_ctx, resp);
            }
            ED_LOGD(TAG, "rx response len=%d, stop retry (result=%d)", len, (int)resp);
        }
    }

    xSemaphoreGive(self->mutex);
    return ED_OK;
}

ed_err_t edq152_lp_wait_done(edq152_lp_t *self, uint32_t wait_ms)
{
    if (self == NULL) {
        return ED_ERR_INVALID_ARG;
    }
    if (wait_ms == 0) {
        return ED_ERR_INVALID_ARG;
    }

    TickType_t start = xTaskGetTickCount();
    TickType_t wait_ticks = pdMS_TO_TICKS(wait_ms);

    while ((xTaskGetTickCount() - start) <= wait_ticks) {
        // 主动处理一次 RX，确保 token 匹配能及时结束重发
        (void)edq152_lp_data_handle(self);

        if (xSemaphoreTake(self->mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            bool busy = self->awaiting_resp;
            bool has_result = self->last_result_valid;
            ed_err_t result = self->last_result;
            xSemaphoreGive(self->mutex);

            if (!busy) {
                return has_result ? result : ED_ERR_INVALID_STATE;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return ESP_ERR_TIMEOUT;
}
