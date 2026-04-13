/**
 * @file edq152_protocol.h
 * @brief EDQ152雷达通信协议头文件
 * @version 2.0
 * @date 2025-07-03
 * 
 * 基于ESP32的EDQ152成品通用协议V2.0实现
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif
#include "ed_radar.h"

#if (ED_RADAR_DEVICE == ED_RADAR_DEVICE_EDQ152)
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "ed_common.h"

#define EDQ152_PRO_RETRY_TIMES            5
#define EDQ152_PRO_TIMEOUT_MS             233

/* 协议常量定义 */
#define EDQ152_PRO_FRAME_HEADER_1         0x45
#define EDQ152_PRO_FRAME_HEADER_2         0x44
#define EDQ152_PRO_FRAME_TAIL             0x0A
#define EDQ152_PRO_MAX_FRAME_LEN          256
#define EDQ152_PRO_MIN_FRAME_LEN          12
#define EDQ152_PRO_ESCAPE_BYTE            0x09
#define EDQ152_PRO_ESCAPE_0A              0x01
#define EDQ152_PRO_ESCAPE_09              0x00

/* 操作类型定义 */
typedef enum {
    EDQ152_PRO_OP_GET         = 0xA0,     /**< 参数获取 */
    EDQ152_PRO_OP_SET         = 0xA1,     /**< 参数设置 */
    EDQ152_PRO_OP_REPORT      = 0xA2,     /**< 被动状态上报，对Get、Set回复 */
    EDQ152_PRO_OP_STATUS      = 0xA3,     /**< 主动状态上报 */
    EDQ152_PRO_OP_TRANSPARENT = 0xA4, /**< 透传(预留) */
    EDQ152_PRO_OP_ACK         = 0xA9      /**< ACK回复 */
} edq152_op_t;

/* 命令字类型定义 */
typedef enum {
    EDQ152_PRO_TYPE_PRODUCT_INFO          = 0x01, /**< 产品信息 */
    EDQ152_PRO_TYPE_MODULE_INFO           = 0x02, /**< 雷达模块信息 */
    EDQ152_PRO_TYPE_BAUDRATE              = 0x04, /**< 波特率 */
    EDQ152_PRO_TYPE_DETECT_DELAY          = 0x11, /**< 检测延时 */
    EDQ152_PRO_TYPE_LOCK_TIME             = 0x12, /**< 闭锁时间 */
    EDQ152_PRO_TYPE_CHANNEL_COUNT         = 0x13, /**< 检测通道数量 */
    EDQ152_PRO_TYPE_CHANNEL_RANGE         = 0x14, /**< 检测通道范围 */
    EDQ152_PRO_TYPE_MOTION_THRESHOLD      = 0x15, /**< 运动阈值 */
    EDQ152_PRO_TYPE_PRESENCE_THRESHOLD    = 0x16, /**< 存在阈值 */
    EDQ152_PRO_TYPE_REPORT_FREQ           = 0x17, /**< 状态上报频率 */
    EDQ152_PRO_TYPE_WORK_MODE             = 0x18, /**< 设置雷达工作模式 */
    EDQ152_PRO_TYPE_RADAR_FREQ            = 0x19, /**< 雷达频率 */
    EDQ152_PRO_TYPE_FORCE_NO_PERSON       = 0x1A, /**< 强制进入无人 */
    EDQ152_PRO_TYPE_TRIGGE_ENABLE        = 0x1B, /**< 触发使能 */
    EDQ152_PRO_TYPE_PRESENCE_DETECT_TIME  = 0x1C, /**< 无人后持续存在检测时间 */
    EDQ152_PRO_TYPE_FORCE_NO_PERSON_30MIN = 0x1D, /**< 30min强制进入无人功能开/关 */
    EDQ152_PRO_TYPE_DEBUG_MODE            = 0x1E, /**< 调试模式 */
    EDQ152_PRO_TYPE_FACTORY_RESET         = 0x1F, /**< 出厂设置状态 */
    EDQ152_PRO_TYPE_ENTER_SELF_LEARNING   = 0x20, /**< 进入自学习状态并设置时长 */
    EDQ152_PRO_TYPE_EXIT_SELF_LEARNING    = 0x21, /**< 强制退出自学习 */
    EDQ152_PRO_TYPE_RESTORE_SELF_LEARNING = 0x22, /**< 自学习参数恢复 */
    EDQ152_PRO_TYPE_GET_SELF_LEARNING_TIME= 0x23, /**< 读取自学习剩余时长 */
    EDQ152_PRO_TYPE_DEBUG_DATA            = 0x80, /**< 调试数据输出 */
    EDQ152_PRO_TYPE_REPORT_DATA           = 0x81  /**< 上报数据 */
} edq152_type_t;

/* 波特率枚举 */
typedef enum {
    EDQ152_PRO_BAUD_9600   = 0,
    EDQ152_PRO_BAUD_19200  = 1,
    EDQ152_PRO_BAUD_38400  = 2,
    EDQ152_PRO_BAUD_57600  = 3,
    EDQ152_PRO_BAUD_115200 = 4,
    EDQ152_PRO_BAUD_256000 = 5
} edq152_baudrate_t;

/* 雷达工作模式 */
typedef enum {
    EDQ152_PRO_MODE_OFF    = 0,       /**< 关闭雷达 */
    EDQ152_PRO_MODE_NORMAL = 1        /**< 正常工作 */
} edq152_work_mode_t;

/* 目标状态枚举 */
typedef enum {
    EDQ152_PRO_TARGET_NONE    = 0,    /**< 无人 */
    EDQ152_PRO_TARGET_STATIC  = 1,    /**< 静止 */
    EDQ152_PRO_TARGET_MOVING  = 2     /**< 运动 */
} edq152_target_state_t;

/* 目标运动方向 */
typedef enum {
    EDQ152_PRO_MOTION_STATIC      = 0, /**< 静止 */
    EDQ152_PRO_MOTION_APPROACHING = 1, /**< 靠近 */
    EDQ152_PRO_MOTION_RECEDING    = 2  /**< 远离 */
} edq152_motion_dir_t;

/* 协议帧结构体 */
typedef struct {
    uint16_t header;        /**< 帧头 0x4544 */
    uint16_t length;        /**< 整包数据长度 */
    uint16_t msg_id;        /**< 消息序列号 */
    uint8_t  op;            /**< 操作类型 */
    uint8_t  type;          /**< TLV类型 */
    uint16_t tlv_length;    /**< TLV长度 */
    uint8_t  data[EDQ152_PRO_MAX_FRAME_LEN]; /**< 数据区 */
    uint8_t  checksum;      /**< 校验和 */
    uint8_t  tail;          /**< 帧尾 0x0A */
} __attribute__((packed)) edq152_frame_t;

/* 产品信息结构体 */
typedef struct {
    uint8_t  protocol_version;  /**< 协议版本 */
    uint16_t vendor_id;         /**< 厂商ID */
} __attribute__((packed)) edq152_product_info_t;

/* 模块信息结构体 */
typedef struct {
    char device_id[9];      /**< 设备ID "EDQ152_VA" */
    char separator;         /**< 分隔符 "," */
    char firmware_version[6]; /**< 固件版本 "V2.0.0" */
} __attribute__((packed)) edq152_module_info_t;

/* 检测通道范围结构体 */
typedef struct {
    uint8_t  channel;           /**< 通道序号 1-4 */
    uint16_t min_motion_dist;   /**< 最小运动检测距离 mm */
    uint16_t max_motion_dist;   /**< 最大运动检测距离 mm */
    int8_t   min_motion_angle;  /**< 最小运动检测角度 degree */
    int8_t   max_motion_angle;  /**< 最大运动检测角度 degree */
    uint16_t min_presence_dist; /**< 最小存在检测距离 mm */
    uint16_t max_presence_dist; /**< 最大存在检测距离 mm */
    int8_t   min_presence_angle; /**< 最小存在检测角度 degree */
    int8_t   max_presence_angle; /**< 最大存在检测角度 degree */
} __attribute__((packed)) edq152_channel_range_t;

/* 通道状态数据结构体 */
typedef struct {
    uint8_t  channel;           /**< 通道序号 */
    uint8_t  delay_presence;    /**< 通道延时有无人状态 0:无人 1:有人 */
    uint8_t  target_state;      /**< 无人/静止/运动状态 */
    uint8_t  motion_direction;  /**< 目标靠近/远离状态 */
    uint16_t target_distance;   /**< 目标所在距离 mm */
    int8_t   target_angle;      /**< 目标所在角度 degree */
} __attribute__((packed)) edq152_channel_data_t;

/* 上报数据结构体 */
typedef struct {
    uint8_t data_changed; /**< 通道数据是否改变 */
    uint8_t channel_count;      /**< 通道个数 */
    edq152_channel_data_t channels[40]; /**< 最多4个通道数据 */
    uint8_t data_energy_flag; /**< 能量值数据是否改变 */
    uint8_t data_energy[80]; /**< 能量值数据 */
} edq152_data_t;

/* 默认配置参数 */
typedef struct {
    float     install_height;       /**< 安装高度 */
    uint8_t   is_connected;           /**< 是否已连接（1=已连接，0=未连接） */
    uint8_t   protocol_version;       /**< 协议版本号 */
    uint16_t  vendor_id;              /**< 厂商ID */
    char      device_id[16];          /**< 设备ID字符串 */
    char      firmware_version[8];    /**< 固件版本字符串 */
    edq152_baudrate_t baudrate;       /**< 波特率配置 */
    uint16_t  detect_delay;           /**< 检测延时，单位：秒 */
    uint16_t  lock_time;              /**< 闭锁时间，单位：秒 */
    uint8_t   channel_count;          /**< 检测通道数量 */
    edq152_channel_range_t channel_ranges[4]; /**< 各通道检测参数（最多4通道） */
    uint8_t   motion_threshold[40];   /**< 运动阈值数组（40点） */
    uint8_t   presence_threshold[40]; /**< 存在阈值数组（40点） */
    uint16_t  report_freq;            /**< 状态上报频率，单位：100ms */
    edq152_work_mode_t work_mode;     /**< 雷达工作模式 */
    uint8_t   radar_freq;             /**< 雷达频率（预留） */
    uint8_t   trigger_enable;         /**< 触发使能标志 */
    uint16_t  presence_detect_time;   /**< 无人后持续存在检测时间，单位：秒 */
    uint8_t   force_no_person_30min;  /**< 30分钟无人强制进入无人功能开关 */
    uint8_t   debug_mode;             /**< 调试模式/能量值上报开关 */               
    uint8_t   factory_reset;          /**< 恢复出厂设置标志 */
} __attribute__((packed)) edq152_config_t;
                                                                

/* edq152雷达实例 */
typedef struct {
    uint16_t           msg_id_counter;        /**< 消息ID计数器，每发一帧自增，用于区分请求/响应 */
    edq152_config_t    config;                /**< 雷达配置参数结构体，包含所有可配置项 */
    edq152_data_t      data;                  /**< 雷达上报数据结构体，保存最新通道数据 */
    uint8_t           *response_buffer;       /**< 响应数据缓冲区指针，存放接收的原始数据 */
    uint8_t           *received_response;     /**< 指向已接收响应数据的指针，便于处理 */
    uint16_t           received_response_len; /**< 已接收响应数据的长度 */
    uint16_t           expected_msg_id;       /**< 等待响应的消息ID，用于匹配ACK/REPORT */
    uint8_t            expected_cmd;          /**< 等待响应的命令字，用于精准匹配REPORT */
    uint8_t            ack_status;            /**< ACK状态标志，0=未收到，1=收到，-1=异常 */
    void              *tx_mutex;              /**< 发送互斥锁句柄 */
} __attribute__((packed)) edq152_t;

/**
 * @brief EDQ152 原始帧回调
 * @details 当驱动在 @ref edq152_data_handle 中收到并拼接出一帧完整数据(按帧头+长度读满)时触发。
 *          该回调在雷达接收任务上下文中被同步调用；回调内应尽量快速返回。
 */
typedef void (*edq152_raw_frame_cb_t)(const uint8_t *frame, uint16_t len, void *user_ctx);

/**
 * @brief 注册/注销 EDQ152 原始帧回调
 * @param cb 回调函数；传 NULL 表示注销
 * @param user_ctx 用户上下文指针，将透传给回调
 */
void edq152_register_raw_frame_callback(edq152_raw_frame_cb_t cb, void *user_ctx);



extern  uint8_t light_different ; // 光照变化标志
extern  uint8_t light_gain ;  //增益系数

extern const edq152_t edq152_default_config; /**< EDQ152默认配置参数结构体声明 */

edq152_t* edq152_init(void); /**< 初始化EDQ152设备 */
ed_err_t edq152_data_handle(edq152_t* self); /**< 数据处理函数 */
uint8_t  edq152_get_delay_presence(edq152_t* self); /**< 获取延时有无人状态函数 */
ed_err_t edq152_get_module_info(edq152_t* self); /**< 获取模组信息函数 */
ed_err_t edq152_set_detect_delay_time(edq152_t* self, uint16_t delay_seconds); /**< 设置检测延时函数 */
ed_err_t edq152_set_presence_detect_time(edq152_t* self, uint16_t seconds); /**< 设置存在延时触发时间函数 */
ed_err_t edq152_set_detect_distance(edq152_t* self, edq152_channel_range_t channel_data); /**< 设置检测距离函数 */
ed_err_t edq152_set_sensitivity_motion(edq152_t* self, uint8_t door, uint8_t* sensitivity, uint8_t channel_num); /**< 设置触发灵敏度函数 */
ed_err_t edq152_set_sensitivity_presence(edq152_t* self, uint8_t door, uint8_t* sensitivity, uint8_t channel_num); /**< 设置持续存在灵敏度函数 */
ed_err_t edq152_set_energy_notify_onoff(edq152_t* self, uint8_t onoff); /**< 设置能量通知开关函数 */
ed_err_t edq152_set_radar_onoff(edq152_t* self, uint8_t onoff); /**< 设置雷达开关状态函数 */
ed_err_t edq152_set_trigger_enable(edq152_t* self, uint8_t enable); /**< 设置雷达触发使能函数 */
ed_err_t edq152_factory_reset(edq152_t* self); /**< 恢复出厂设置函数 */
ed_err_t edq152_send_custom_frame_with_retry(edq152_t* self);/**<发送强制无人状态帧 */

ed_err_t edq152_enter_self_learning(edq152_t* self, uint16_t duration_seconds); /**< 进入自学习状态并设置时长 */
ed_err_t edq152_force_exit_self_learning(edq152_t* self, uint8_t mode); /**< 强制退出自学习 */
ed_err_t edq152_restore_self_learning(edq152_t* self, uint8_t restore); /**< 恢复自学习参数 */
ed_err_t edq152_get_self_learning_time(edq152_t* self, uint16_t* remaining_seconds); /**< 获取自学习剩余时长 */
ed_err_t edq152_get_self_radar_banben(edq152_t* self, uint8_t* radar_banben); /**< 获取雷达版本信息 */
ed_err_t edq152_self_learning_reset(edq152_t* self ,uint8_t mode);/**< 雷达自学习参数恢复默认 */
ed_err_t edq152_get_self_radar_threshold_motion(edq152_t* self, uint8_t* radar_threshold);/**< 获取雷达自学习运动阈值信息 */
ed_err_t edq152_get_self_radar_threshold_presence(edq152_t* self, uint8_t* radar_threshold);/**< 获取雷达自学习存在阈值信息 */
#ifdef __cplusplus
}

#endif

#endif
