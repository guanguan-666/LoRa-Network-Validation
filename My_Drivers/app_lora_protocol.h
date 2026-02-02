/*
 * app_lora_protocol.h
 * LoRa协议定义 - 单片机端
 */

#ifndef _APP_LORA_PROTOCOL_H_
#define _APP_LORA_PROTOCOL_H_

#include <stdint.h>

// ==========================================
// 基础定义
// ==========================================
#define LORA_NET_ID         0xABCD      // 网络ID
#define CAP_DURATION_MS     2000        // CAP时长
#define TIME_SLOT_MS        1000        // 每个时隙1秒

// ==========================================
// 帧类型定义
// ==========================================
typedef enum {
    TYPE_BEACON     = 0x01,   // 信标帧
    TYPE_JOIN_REQ   = 0x02,   // 入网请求
    TYPE_JOIN_ACK   = 0x03,   // 入网响应
    TYPE_DATA_UP    = 0x04,   // 数据上传
    TYPE_CMD_DOWN   = 0x05    // 命令下发
} frame_type_t;

// ==========================================
// 请求类型（优先级）
// ==========================================
typedef enum {
    REQ_TYPE_NORMAL = 0x00,   // 普通请求
    REQ_TYPE_URGENT = 0x01    // 紧急请求（温度异常）
} request_type_t;

// ==========================================
// 通用帧头
// ==========================================
typedef struct {
    uint16_t net_id;          // 网络ID
    uint8_t  type;            // 帧类型
    uint8_t  src_id;          // 源节点ID
    uint8_t  dest_id;         // 目标ID (0xFF=广播)
    uint8_t  seq_num;         // 序列号
    uint8_t  payload_len;     // 载荷长度
} __attribute__((packed)) lora_header_t;

// ==========================================
// Beacon 载荷（信标帧）
// ==========================================
typedef struct {
    uint32_t timestamp;       // 时间戳
    uint16_t cap_slot_len;    // CAP时长（ms）
    uint8_t  active_nodes;    // ? 当前活跃节点数
    uint8_t  total_slots;     // ? 总时隙数
} __attribute__((packed)) payload_beacon_t;

// ==========================================
// Join Request 载荷（入网请求）
// ==========================================
typedef struct {
    uint32_t device_uid;      // 设备唯一ID
    uint8_t  req_type;        // 请求类型（普通/紧急）
    uint8_t  current_err;     // 当前温度误差（°C）
} __attribute__((packed)) payload_join_req_t;

// ==========================================
// Join ACK 载荷（入网响应）
// ==========================================
typedef struct {
    uint8_t assigned_node_id; // 分配的节点ID
    uint8_t assigned_slot;    // 分配的时隙号
    uint8_t assigned_duration;// 分配的持续时间（帧数）
} __attribute__((packed)) payload_join_ack_t;

// ==========================================
// Data Upload 载荷（数据上传）
// ==========================================
typedef struct {
    float current_temp;       // 当前温度
    float current_humidity;   // 当前湿度
    float target_temp;        // 目标温度
    float pid_output;         // PID输出
    uint8_t motor_status;     // 电机状态
} __attribute__((packed)) payload_data_up_t;

// ==========================================
// Command Down 载荷（命令下发）
// ==========================================
typedef struct {
    uint8_t cmd_type;         // 命令类型
    float param_val;          // 参数值
} __attribute__((packed)) payload_cmd_down_t;

#endif /* _APP_LORA_PROTOCOL_H_ */
