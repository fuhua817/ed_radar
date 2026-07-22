/**
 * @file edv11p.h
 * @brief EDV11P 雷达通信协议/驱动接口
 * @version 1.0
 * @date 2026-05-23
 *
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "ed_radar.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"

#include "ed_common.h"

#define EDV11P_PRO_RETRY_TIMES            3
#define EDV11P_PRO_TIMEOUT_MS             2500

/* 协议常量定义 */
#define EDV11P_PRO_FRAME_HEADER_1         0x45
#define EDV11P_PRO_FRAME_HEADER_2         0x44
#define EDV11P_PRO_MAX_FRAME_LEN          512
#define EDV11P_PRO_MIN_FRAME_LEN          11 // H1(1)+H2(1)+LEN(2)+MSGID(2)+OP(1)+TYPE(1)+TLen(2)+CS(1)

/* 操作类型定义 */
typedef enum {
    EDV11P_PRO_OP_GET         = 0xA0,     /**< 参数获取 */
    EDV11P_PRO_OP_SET         = 0xA1,     /**< 参数设置 */
    EDV11P_PRO_OP_REPORT      = 0xA2,     /**< 被动状态上报，对Get、Set回复 */
    EDV11P_PRO_OP_STATUS      = 0xA3,     /**< 主动状态上报 */
    EDV11P_PRO_OP_TRANSPARENT = 0xA4,     /**< 透传(预留) */
    EDV11P_PRO_OP_ACK         = 0xA9      /**< ACK回复 */
} edv11p_op_t;

/* 命令字类型定义 */
typedef enum {
    EDV11P_PRO_TYPE_PRODUCT_INFO          = 0x01, /**< 产品信息 */
    EDV11P_PRO_TYPE_MODULE_INFO           = 0x02, /**< 雷达模块信息 */
    EDV11P_PRO_TYPE_WORK_MODE             = 0x05, /**< 工作模式 */
    EDV11P_PRO_TYPE_REPORT_FREQ           = 0x10, /**< 设置上报频率 */
    EDV11P_PRO_TYPE_DETECT_RANGE          = 0x20, /**< 检测范围 */
    EDV11P_PRO_TYPE_DETECT_HEIGHT         = 0x21, /**< 检测高度 */
    EDV11P_PRO_TYPE_INSTALL_HEIGHT        = 0x22, /**< 设置挂高 */
    EDV11P_PRO_TYPE_SENSITIVITY_MOTION    = 0x23, /**< 运动灵敏度 */
    EDV11P_PRO_TYPE_SENSITIVITY_PRESENCE  = 0x24, /**< 存在灵敏度 */
    EDV11P_PRO_TYPE_INDUCT_AREA_COUNT     = 0x25, /**< 感应区数量 */
    EDV11P_PRO_TYPE_INDUCT_AREA_SET       = 0x26, /**< 感应区设置 */
    EDV11P_PRO_TYPE_SHIELD_AREA_COUNT     = 0x27, /**< 屏蔽区数量 */
    EDV11P_PRO_TYPE_SHIELD_AREA_SET       = 0x28, /**< 屏蔽区设置 */
    EDV11P_PRO_TYPE_TARGET_MISSING_DELAY  = 0x29, /**< 目标消失延时 */
    EDV11P_PRO_TYPE_PRESENCE_SWITCH       = 0x2A, /**< 存在开关 */
    EDV11P_PRO_TYPE_FACTORY_RESET         = 0x2F, /**< 出厂设置状态 */
    EDV11P_PRO_TYPE_TX_POWER              = 0x40, /**< Tx发射功率 1=12dBm 2=14dBm 3=15dBm 4=16dBm */
    EDV11P_PRO_TYPE_ENTER_AUTO_LEARN      = 0x30, /**< 进入自学习 */
    EDV11P_PRO_TYPE_EXIT_AUTO_LEARN       = 0x31, /**< 退出自学习 */
    EDV11P_PRO_TYPE_REVERT_AUTO_LEARN     = 0x32, /**< 恢复自学习前参数 */
    EDV11P_PRO_TYPE_QUERY_AUTO_LEARN      = 0x33, /**< 查询自学习状态 */
    EDV11P_PRO_TYPE_REPORT_TARGET         = 0x70, /**< 追踪/人数目标上报 */
    EDV11P_PRO_TYPE_REPORT_FALL           = 0x72, /**< 跌倒上报 */
    EDV11P_PRO_TYPE_REPORT_FALL_TARGET    = 0x73, /**< 跌倒目标上报(松下版) */
    EDV11P_PRO_TYPE_OTA_VERSION           = 0x80, /**< 从机版本(OTA) */
    EDV11P_PRO_TYPE_OTA_SYNC_MTU          = 0x81, /**< 同步MTU(OTA) */
    EDV11P_PRO_TYPE_OTA_NOTIFY            = 0x82, /**< OTA通知 */
    EDV11P_PRO_TYPE_OTA_FW_REQUEST        = 0x83, /**< OTA固件内容请求(雷达主动发起) */
    EDV11P_PRO_TYPE_OTA_UPGRADE_RESULT    = 0x84  /**< OTA升级结果上报 */
} edv11p_type_t;

#define EDV11P_OTA_RESULT_SUCCESS  0x01U  /**< OTA升级成功 */
#define EDV11P_OTA_RESULT_FAIL     0x00U  /**< OTA升级失败 */

/** OTA数据回调: 雷达请求offset处的固件数据, 最多max_len, 实际写入out_len */
typedef ed_err_t (*edv11p_ota_data_cb_t)(uint32_t offset, uint8_t *data, uint16_t max_len, uint16_t *out_len, void *user_ctx);
/** OTA结果回调: 雷达上报升级结果 */
typedef void (*edv11p_ota_result_cb_t)(uint8_t result, void *user_ctx);

/* 雷达工作模式 */
typedef enum {
    EDV11P_PRO_MODE_DEBUG         = 0, /**< 调试模式 */
    EDV11P_PRO_MODE_TRACKING      = 1, /**< 追踪/人数统计模式 */
    EDV11P_PRO_MODE_VITAL_SIGNS   = 2, /**< 体征检测模式 */
    EDV11P_PRO_MODE_FALL_DETECT   = 3, /**< 跌倒检测模式 */
    EDV11P_PRO_MODE_AUTO_MEASURE  = 4, /**< 自适应学习(高度)模式 */
    EDV11P_PRO_MODE_RF_OFF        = 5  /**< 关闭雷达射频 */
} edv11p_work_mode_t;

/* 协议帧结构体 */
typedef struct {
    uint16_t header;        /**< 帧头 0x4544 */
    uint16_t length;        /**< 整包数据长度 */
    uint16_t msg_id;        /**< 消息序列号 */
    uint8_t  op;            /**< 操作类型 */
    uint8_t  type;          /**< TLV类型 */
    uint16_t tlv_length;    /**< TLV长度 */
    uint8_t  data[EDV11P_PRO_MAX_FRAME_LEN]; /**< 数据区 */
    uint8_t  checksum;      /**< 校验和 */
} __attribute__((packed)) edv11p_frame_t;


/* 区域坐标范围统一结构体 (内部使用单位 mm) */
typedef struct {
    uint8_t  id;           /**< 区域编号 1~10 */
    int16_t  x_min;        /**< x 最小值 mm */
    int16_t  x_max;        /**< x 最大值 mm */
    int16_t  y_min;        /**< y 最小值 mm */
    int16_t  y_max;        /**< y 最大值 mm */
    uint16_t min_height;   /**< 最小高度 mm */
    uint16_t max_height;   /**< 最大高度 mm */
} __attribute__((packed)) edv11p_area_t;

/* 探测范围结构体 */
typedef struct {
    int16_t x_min;         /**< mm */
    int16_t x_max;         /**< mm */
    int16_t y_min;         /**< mm */
    int16_t y_max;         /**< mm */
} __attribute__((packed)) edv11p_detect_range_t;

/* 目标结构体 */
typedef struct {
    uint8_t  target_id;
    int16_t  x;             /**< mm */
    int16_t  y;             /**< mm */
    int16_t  z;             /**< mm */
} __attribute__((packed)) edv11p_target_t;

/* 感应区动态数据结构体 */
typedef struct {
    uint8_t  area_id;
    uint8_t  target_count;
    edv11p_target_t targets[10]; /**< 这个区里的目标 (暂定最多10个) */
} __attribute__((packed)) edv11p_area_state_t;

/* 跌倒和存在状态 */
typedef struct {
    uint8_t  presence;     /**< 有人/无人 */
    uint8_t  fall_state;   /**< 0:正常 1:疑似跌倒 2:确认跌倒 */
} __attribute__((packed)) edv11p_fall_state_t;

/* 跌倒目标 (松下版 0x73, 无 z 坐标) */
typedef struct {
    uint8_t  target_id;   /**< 目标ID */
    uint8_t  fall_state;  /**< 0:正常 1:疑似跌倒 2:确认跌倒 */
    int16_t  x;           /**< 目标x坐标 mm */
    int16_t  y;           /**< 目标y坐标 mm */
} __attribute__((packed)) edv11p_fall_target_t;

#define EDV11P_FALL_TARGET_MAX  10  /**< 跌倒目标最大数量 */

/* 上报数据 */
typedef struct {
    uint8_t             area_count;          /**< 当前上报了多少个感应区数据 */
    edv11p_area_state_t areas[10];           /**< 追踪结果 */
    edv11p_fall_state_t fall_state;          /**< 跌倒状态 */
    uint8_t             fall_target_count;   /**< 跌倒目标数量 */
    edv11p_fall_target_t fall_targets[EDV11P_FALL_TARGET_MAX]; /**< 跌倒目标列表(0x73) */
} __attribute__((packed)) edv11p_data_t;

/* 默认配置参数 */
typedef struct {
    uint8_t   is_connected;          /**< 是否已连接（1=已连接，0=未连接） */
    uint8_t   protocol_version;      /**< 协议版本号 */
    uint16_t  vendor_id;             /**< 厂商ID */
    char      device_id[16];         /**< 设备ID字符串 */
    char      firmware_version[8];   /**< 固件版本字符串 */
    
    edv11p_work_mode_t work_mode;    /**< 雷达工作模式 */
    uint16_t  report_freq;           /**< 状态上报频率，单位：50ms */
    
    edv11p_detect_range_t detect_range; /**< 总体检测范围 mm */
    uint16_t  detect_height_min;     /**< 总体检测最小高度 mm */
    uint16_t  detect_height_max;     /**< 总体检测最大高度 mm */
    uint16_t  install_height;        /**< 安装高度 mm */
    
    uint8_t   sensitivity_motion;    /**< 运动灵敏度 0~10 */
    uint8_t   sensitivity_presence;  /**< 存在灵敏度 0~10 */
    
    uint8_t   induct_area_count;     /**< 感应区数量 */
    edv11p_area_t induct_areas[10];  /**< 感应区配置 */
    
    uint8_t   shield_area_count;     /**< 屏蔽区数量 */
    edv11p_area_t shield_areas[10];  /**< 屏蔽区配置 */
    
    uint16_t  target_missing_delay;  /**< 目标消失延时 s */
    uint8_t   presence_switch;       /**< 存在开关 0:关闭 1:打开 */
    uint8_t   tx_power;              /**< Tx发射功率 1=12dBm 2=14dBm 3=15dBm 4=16dBm */
} __attribute__((packed)) edv11p_config_t;

/* EDV11P 雷达实例 */
typedef struct {
    uint16_t           msg_id_counter;        /**< 消息ID计数器 */
    edv11p_config_t    config;                /**< 雷达配置参数 */
    edv11p_data_t      data;                  /**< 雷达上报数据 */
    uint8_t           *response_buffer;       /**< 响应缓冲区 */
    uint8_t           *received_response;     /**< 已接收响应数据指针 */
    uint16_t           received_response_len; /**< 已接收响应数据长度 */
    uint16_t           expected_msg_id;       /**< 等待响应的消息ID */
    uint8_t            expected_type;         /**< 等待响应的 TLV 类型 */
    uint8_t            ack_status;            /**< ACK状态标志 */
    void              *tx_mutex;              /**< 发送互斥锁句柄 */

    /* OTA 回调 */
    edv11p_ota_data_cb_t   ota_data_cb;       /**< OTA固件数据回调 */
    edv11p_ota_result_cb_t ota_result_cb;     /**< OTA升级结果回调 */
    void                  *ota_user_ctx;       /**< OTA回调用户上下文 */
} __attribute__((packed)) edv11p_t;

extern const edv11p_t edv11p_default_config;

edv11p_t *edv11p_init(void);
ed_err_t  edv11p_data_handle(edv11p_t *self);
ed_err_t  edv11p_get_module_info(edv11p_t *self);
ed_err_t  edv11p_get_work_mode(edv11p_t *self, edv11p_work_mode_t *mode);
ed_err_t  edv11p_factory_reset(edv11p_t *self);
ed_err_t  edv11p_set_work_mode(edv11p_t *self, edv11p_work_mode_t mode);
ed_err_t  edv11p_get_install_height(edv11p_t *self, uint16_t *mm);
ed_err_t  edv11p_set_install_height(edv11p_t *self, uint16_t mm);
ed_err_t  edv11p_get_detect_height(edv11p_t *self, uint16_t *min_mm, uint16_t *max_mm);
ed_err_t  edv11p_set_detect_height(edv11p_t *self, uint16_t min_mm, uint16_t max_mm);
ed_err_t  edv11p_get_detect_range(edv11p_t *self, edv11p_detect_range_t *range);
ed_err_t  edv11p_set_detect_range(edv11p_t *self, edv11p_detect_range_t range);
ed_err_t  edv11p_get_report_freq(edv11p_t *self, uint16_t *period_ms);
ed_err_t  edv11p_set_report_freq(edv11p_t *self, uint16_t period_ms);
ed_err_t  edv11p_get_induct_areas(edv11p_t *self, uint8_t *count, edv11p_area_t *areas, uint8_t max_areas);
ed_err_t  edv11p_set_induct_areas(edv11p_t *self, uint8_t count, edv11p_area_t *areas);
ed_err_t  edv11p_get_shield_areas(edv11p_t *self, uint8_t *count, edv11p_area_t *areas, uint8_t max_areas);
ed_err_t  edv11p_set_shield_areas(edv11p_t *self, uint8_t count, edv11p_area_t *areas);
ed_err_t  edv11p_get_sensitivity(edv11p_t *self, uint8_t *motion, uint8_t *presence);
ed_err_t  edv11p_set_sensitivity(edv11p_t *self, uint8_t motion, uint8_t presence);
ed_err_t  edv11p_get_target_missing_delay(edv11p_t *self, uint16_t *delay_s);
ed_err_t  edv11p_set_target_missing_delay(edv11p_t *self, uint16_t delay_s);
ed_err_t  edv11p_get_presence_switch(edv11p_t *self, uint8_t *enable);
ed_err_t  edv11p_set_presence_switch(edv11p_t *self, uint8_t enable);
ed_err_t  edv11p_get_tx_power(edv11p_t *self, uint8_t *level);
ed_err_t  edv11p_set_tx_power(edv11p_t *self, uint8_t level);
ed_err_t  edv11p_enter_self_learning(edv11p_t *self, uint16_t duration_seconds);

/* OTA */
ed_err_t  edv11p_get_ota_version(edv11p_t *self, uint16_t *sw_id);
ed_err_t  edv11p_set_ota_mtu(edv11p_t *self, uint16_t host_mtu, uint16_t *slave_mtu);
ed_err_t  edv11p_set_ota_notify(edv11p_t *self, uint16_t sw_id, uint32_t fw_size, uint32_t crc32);
void      edv11p_set_ota_data_callback(edv11p_t *self, edv11p_ota_data_cb_t cb, void *user_ctx);
void      edv11p_set_ota_result_callback(edv11p_t *self, edv11p_ota_result_cb_t cb, void *user_ctx);
ed_err_t  edv11p_exit_self_learning(edv11p_t *self, uint8_t save);
ed_err_t  edv11p_restore_self_learning(edv11p_t *self);
ed_err_t  edv11p_get_self_learning_status(edv11p_t *self, uint16_t *remaining_seconds);

#ifdef __cplusplus
}
#endif
