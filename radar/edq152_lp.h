/**
 * @file edq152_lp.h
 * @brief EDQ152 低功耗（柏科串口）协议适配：字符串参数设置 + 超时重发 + GPIO 有无人
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "ed_common.h"

typedef struct edq152_lp edq152_lp_t;

typedef struct {
    gpio_num_t presence_gpio;      /**< 有无人状态输入 IO */
    uint8_t    presence_active_level; /**< 有人时的电平：0/1 */
    gpio_pullup_t pull_up_en;
    gpio_pulldown_t pull_down_en;
    bool       append_crlf;        /**< 发送参数字符串时自动补 \r\n（若字符串末尾未包含换行） */

    /**
     * @brief 应答判定规则
     *
     * - 若 stop_on_any_rx=true：收到任意串口数据就认为本次设置成功并停止重发
     * - 否则：在接收缓存中匹配 success_token / error_token 来判定成功/失败
     *
     * token 为空（NULL 或 ""）时表示不使用该 token。
     */
    bool       stop_on_any_rx;
    const char *success_token;     /**< 例如 "OK" */
    const char *error_token;       /**< 例如 "ERROR" */

    void (*on_timeout)(void *user_ctx, uint8_t attempt, uint8_t max_retry);
    void (*on_done)(void *user_ctx, ed_err_t result);
    void *user_ctx;
} edq152_lp_config_t;

/**
 * @brief 初始化低功耗协议实例
 * @param cfg 可为 NULL，使用默认配置（来自 Kconfig）
 */
edq152_lp_t *edq152_lp_init(const edq152_lp_config_t *cfg);

void edq152_lp_deinit(edq152_lp_t *self);

/**
 * @brief 处理串口接收，用于停止重发。
 *
 * 停止策略由 edq152_lp_config_t 决定：
 * - stop_on_any_rx=true：收到任意数据即停止（视为成功）
 * - stop_on_any_rx=false：匹配 success_token / error_token 来判定成功/失败并停止
 */
ed_err_t edq152_lp_data_handle(edq152_lp_t *self);

/**
 * @brief 读取有无人状态（GPIO 电平）
 * @return 1=有人, 0=无人
 */
uint8_t edq152_lp_get_presence(edq152_lp_t *self);

/**
 * @brief 发送参数设置字符串，带超时重发。
 * @note 收到响应后的停止规则由配置决定（stop_on_any_rx 或 token 匹配）。
 */
ed_err_t edq152_lp_set_param(edq152_lp_t *self, const char *cmd, uint32_t timeout_ms, uint8_t max_retry);

/**
 * @brief 发送参数设置字符串，带超时重发，并按指定 token 判定应答。
 *
 * 适用于“必须等到特定应答后才能继续”的协议（例如先收到 config_enter，再允许继续设置）。
 * - 当 ok_token 匹配到接收缓存时停止重发并返回 ED_OK
 * - 当 err_token 匹配到接收缓存时停止重发并返回 ED_FAIL
 * - 若 token 均未匹配则持续重发直到超时
 *
 * @note token 为空（NULL 或 ""）表示不使用该 token。
 */
ed_err_t edq152_lp_set_param_with_tokens(edq152_lp_t *self,
                                        const char *cmd,
                                        uint32_t timeout_ms,
                                        uint8_t max_retry,
                                        const char *ok_token,
                                        const char *err_token);

/**
 * @brief 阻塞等待上一条 set_param 完成（成功/失败/超时）并返回结果。
 *
 * 该接口主要用于需要“确保重发链路结束”后再做 GPIO 操作等场景。
 * @param wait_ms 最大等待时长（毫秒）
 */
ed_err_t edq152_lp_wait_done(edq152_lp_t *self, uint32_t wait_ms);

#ifdef __cplusplus
}
#endif
