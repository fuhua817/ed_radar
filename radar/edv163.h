/**
 * @file edv163.h
 * @brief EDV163 雷达通信协议/驱动接口
 * @version 2.0
 * @date 2026-02-09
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

#define EDV163_PRO_RETRY_TIMES            3
#define EDV163_PRO_TIMEOUT_MS             233

/* 协议常量定义 */
#define EDV163_PRO_FRAME_HEADER_1         0x45
#define EDV163_PRO_FRAME_HEADER_2         0x44
#define EDV163_PRO_FRAME_TAIL             0x0A
#define EDV163_PRO_MAX_FRAME_LEN          256
#define EDV163_PRO_MIN_FRAME_LEN          12
#define EDV163_PRO_ESCAPE_BYTE            0x09
#define EDV163_PRO_ESCAPE_0A              0x01
#define EDV163_PRO_ESCAPE_09              0x00

/* 操作类型定义 */
typedef enum {
    EDV163_PRO_OP_GET         = 0xA0,     /**< 参数获取 */
    EDV163_PRO_OP_SET         = 0xA1,     /**< 参数设置 */
    EDV163_PRO_OP_REPORT      = 0xA2,     /**< 被动状态上报，对Get、Set回复 */
    EDV163_PRO_OP_STATUS      = 0xA3,     /**< 主动状态上报 */
    EDV163_PRO_OP_TRANSPARENT = 0xA4,     /**< 透传(预留) */
    EDV163_PRO_OP_ACK         = 0xA9      /**< ACK回复 */
} edv163_op_t;

/* 命令字类型定义 */
typedef enum {
    EDV163_PRO_TYPE_PRODUCT_INFO          = 0x01, /**< 产品信息 */
    EDV163_PRO_TYPE_MODULE_INFO           = 0x02, /**< 雷达模块信息 */
    EDV163_PRO_TYPE_BAUDRATE              = 0x04, /**< 波特率 */
    EDV163_PRO_TYPE_DETECT_DELAY          = 0x11, /**< 检测延时 */
    EDV163_PRO_TYPE_LOCK_TIME             = 0x12, /**< 闭锁时间 */
    EDV163_PRO_TYPE_REPORT_FREQ           = 0x17, /**< 状态上报频率 */
    EDV163_PRO_TYPE_WORK_MODE             = 0x18, /**< 设置雷达工作模式 */
    EDV163_PRO_TYPE_RADAR_FREQ            = 0x19, /**< 雷达频率 */
    EDV163_PRO_TYPE_FORCE_NO_PERSON       = 0x1A, /**< 强制进入无人 */
    EDV163_PRO_TYPE_TRIGGE_ENABLE         = 0x1B, /**< 触发使能 */
    EDV163_PRO_TYPE_PRESENCE_DETECT_TIME  = 0x1C, /**< 无人后持续存在检测时间 */
    EDV163_PRO_TYPE_FORCE_NO_PERSON_30MIN = 0x1D, /**< 30min强制进入无人功能开/关 */
    EDV163_PRO_TYPE_FACTORY_RESET         = 0x1F, /**< 出厂设置状态 */
    EDV163_PRO_TYPE_TRIGGER_MODE          = 0x24, /**< 触发模式 */
    EDV163_PRO_TYPE_INSTALL_HEIGHT        = 0x25, /**< 设置挂高 */
    EDV163_PRO_TYPE_DETECT_HEIGHT         = 0x26, /**< 设置检测高度 */
    EDV163_PRO_TYPE_DETECT_RANGE          = 0x27, /**< 检测范围 */
    EDV163_PRO_TYPE_AUTO_MEASURE_HEIGHT   = 0x28, /**< 自动测高 */
    EDV163_PRO_TYPE_SHIELD_AREA           = 0x29, /**< 屏蔽区设置 */
    EDV163_PRO_TYPE_REPORT_DATA           = 0x81  /**< 上报数据 */
} edv163_type_t;

/* 波特率枚举 */
typedef enum {
    EDV163_PRO_BAUD_9600   = 0,
    EDV163_PRO_BAUD_19200  = 1,
    EDV163_PRO_BAUD_38400  = 2,
    EDV163_PRO_BAUD_57600  = 3,
    EDV163_PRO_BAUD_115200 = 4,
    EDV163_PRO_BAUD_256000 = 5
} edv163_baudrate_t;

/* 雷达工作模式 */
typedef enum {
    EDV163_PRO_MODE_OFF    = 0,       /**< 关闭雷达 */
    EDV163_PRO_MODE_NORMAL = 1        /**< 正常工作 */
} edv163_work_mode_t;

/* 目标状态枚举 */
typedef enum {
    EDV163_PRO_TARGET_NONE    = 0,    /**< 无人 */
    EDV163_PRO_TARGET_STATIC  = 1,    /**< 静止 */
    EDV163_PRO_TARGET_MOVING  = 2     /**< 运动 */
} edv163_target_state_t;

/* 目标运动方向 */
typedef enum {
    EDV163_PRO_MOTION_STATIC      = 0, /**< 静止 */
    EDV163_PRO_MOTION_APPROACHING = 1, /**< 靠近 */
    EDV163_PRO_MOTION_RECEDING    = 2  /**< 远离 */
} edv163_motion_dir_t;

/* 协议帧结构体 */
typedef struct {
    uint16_t header;        /**< 帧头 0x4544 */
    uint16_t length;        /**< 整包数据长度 */
    uint16_t msg_id;        /**< 消息序列号 */
    uint8_t  op;            /**< 操作类型 */
    uint8_t  type;          /**< TLV类型 */
    uint16_t tlv_length;    /**< TLV长度 */
    uint8_t  data[EDV163_PRO_MAX_FRAME_LEN]; /**< 数据区 */
    uint8_t  checksum;      /**< 校验和 */
    uint8_t  tail;          /**< 帧尾 0x0A */
} __attribute__((packed)) edv163_frame_t;

/* 产品信息结构体 */
typedef struct {
    uint8_t  protocol_version;  /**< 协议版本 */
    uint16_t vendor_id;         /**< 厂商ID */
} __attribute__((packed)) edv163_product_info_t;

/* 模块信息结构体 */
typedef struct {
    char device_id[9];         /**< 设备ID "EDV163_VA" */
    char separator;            /**< 分隔符 "," */
    char firmware_version[6];  /**< 固件版本 "V2.0.0" */
} __attribute__((packed)) edv163_module_info_t;

/* 通道状态数据结构体 */
typedef struct {
    uint8_t  channel;           /**< 通道序号 */
    uint8_t  delay_presence;    /**< 通道延时有无人状态 0:无人 1:有人 */
    uint8_t  target_state;      /**< 无人/静止/运动状态 */
    uint8_t  motion_direction;  /**< 目标靠近/远离状态 */
    uint16_t target_distance;   /**< 目标所在距离 mm */
    int8_t   target_angle;      /**< 目标所在角度 degree */
} __attribute__((packed)) edv163_channel_data_t;

/* 上报数据结构体 */
typedef struct {
    uint8_t data_changed;       /**< 通道数据是否改变 */
    uint8_t channel_count;      /**< 通道个数 */
    edv163_channel_data_t channels[40]; /**< 最多40个通道数据 */
} __attribute__((packed)) edv163_data_t;

/* 屏蔽区结构体 */
typedef struct {
    uint8_t id;
    int16_t x_min;
    int16_t x_max;
    int16_t y_min;
    int16_t y_max;
    int16_t z_min;
    int16_t z_max;
} __attribute__((packed)) edv163_shield_area_t;

/* 检测范围结构体 (0x27) */
typedef struct {
    int16_t motion_x_min;
    int16_t motion_x_max;
    int16_t motion_y_min;
    int16_t motion_y_max;
    int16_t presence_x_min;
    int16_t presence_x_max;
    int16_t presence_y_min;
    int16_t presence_y_max;
} __attribute__((packed)) edv163_detect_range_t;

/* 检测高度结构体 (0x26) */
typedef struct {
    uint16_t min_height;
    uint16_t max_height;
} __attribute__((packed)) edv163_detect_height_t;

/* 默认配置参数 */
typedef struct {
    uint16_t  install_height;        /**< 安装高度 mm (1200~5000) */
    uint8_t   is_connected;          /**< 是否已连接（1=已连接，0=未连接） */
    uint8_t   protocol_version;      /**< 协议版本号 */
    uint16_t  vendor_id;             /**< 厂商ID */
    char      device_id[16];         /**< 设备ID字符串 */
    char      firmware_version[8];   /**< 固件版本字符串 */
    edv163_baudrate_t baudrate;      /**< 波特率配置 */
    uint16_t  detect_delay;          /**< 检测延时，单位：秒 */
    uint16_t  lock_time;             /**< 闭锁时间，单位：秒 */
    uint16_t  report_freq;           /**< 状态上报频率，单位：100ms */
    edv163_work_mode_t work_mode;    /**< 雷达工作模式 */
    uint8_t   radar_freq;            /**< 雷达频率（预留） */
    uint8_t   trigger_enable;        /**< 触发使能标志 */
    uint16_t  presence_detect_time;  /**< 无人后持续存在检测时间，单位：秒 */
    uint8_t   force_no_person_30min; /**< 30分钟无人强制进入无人功能开关 */
    uint8_t   factory_reset;         /**< 恢复出厂设置标志 */
    uint8_t   trigger_mode;          /**< 触发模式 0-3 */
    edv163_detect_height_t detect_height; /**< 空间检测高度 mm */
    edv163_detect_range_t detect_range;   /**< 空间检测范围 mm */
    uint8_t   shield_area_count;          /**< 屏蔽区个数 */
    edv163_shield_area_t shield_areas[10];/**< 屏蔽区域配置 (最多10个) */
} __attribute__((packed)) edv163_config_t;

/* EDV163 雷达实例 */
typedef struct {
    uint16_t           msg_id_counter;        /**< 消息ID计数器 */
    edv163_config_t    config;                /**< 雷达配置参数 */
    edv163_data_t      data;                  /**< 雷达上报数据 */
    uint8_t           *response_buffer;       /**< 响应缓冲区 */
    uint8_t           *received_response;     /**< 已接收响应数据指针 */
    uint16_t           received_response_len; /**< 已接收响应数据长度 */
    uint16_t           expected_msg_id;       /**< 等待响应的消息ID */
    uint8_t            ack_status;            /**< ACK状态标志 */
    void              *tx_mutex;              /**< 发送互斥锁句柄 */
} __attribute__((packed)) edv163_t;

extern const edv163_t edv163_default_config;

edv163_t *edv163_init(void);
ed_err_t  edv163_data_handle(edv163_t *self);
uint8_t   edv163_get_delay_presence(edv163_t *self);
ed_err_t  edv163_get_module_info(edv163_t *self);
ed_err_t  edv163_set_detect_delay_time(edv163_t *self, uint16_t delay_seconds);
ed_err_t  edv163_set_radar_onoff(edv163_t *self, uint8_t onoff);
ed_err_t  edv163_factory_reset(edv163_t *self);
ed_err_t  edv163_set_install_height(edv163_t *self, uint16_t mm);
ed_err_t  edv163_set_detect_height(edv163_t *self, uint16_t min_mm, uint16_t max_mm);
ed_err_t  edv163_set_detect_range(edv163_t *self, edv163_detect_range_t range);
ed_err_t  edv163_set_shield_areas(edv163_t *self, uint8_t count, edv163_shield_area_t *areas);
ed_err_t  edv163_auto_measure_height(edv163_t *self);
ed_err_t  edv163_set_trigger_mode(edv163_t *self, uint8_t mode);

#ifdef __cplusplus
}
#endif
