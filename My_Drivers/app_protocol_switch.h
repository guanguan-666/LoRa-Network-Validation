/*
 * app_protocol_switch.h
 * 协议切换控制模块头文件
 * 
 * 功能：
 * 1. H-TDMA与ALOHA协议动态切换
 * 2. 协议性能统计
 * 3. 对比分析支持
 */

#ifndef _APP_PROTOCOL_SWITCH_H_
#define _APP_PROTOCOL_SWITCH_H_

#include <stdint.h>

// ==========================================
// 协议类型定义
// ==========================================
typedef enum {
    PROTOCOL_HTDMA = 0,  // H-TDMA协议 (自研)
    PROTOCOL_ALOHA = 1   // Pure ALOHA协议 (对比基准)
} protocol_type_t;

// ==========================================
// 统计事件类型
// ==========================================
typedef enum {
    STATS_TX        = 0,  // 发送事件
    STATS_RX        = 1,  // 接收事件
    STATS_COLLISION = 2,  // 碰撞事件
    STATS_TIMEOUT   = 3   // 超时事件
} stats_event_t;

// ==========================================
// 协议统计结构体
// ==========================================
typedef struct {
    uint32_t tx_count;          // 发送包总数
    uint32_t rx_count;          // 接收包总数
    uint32_t collision_count;   // 碰撞次数
    uint32_t timeout_count;     // 超时次数
    uint32_t success_rate;      // 成功率 (%)
    uint32_t avg_delay_ms;      // 平均延迟 (ms)
    uint32_t start_time;        // 开始时间戳 (tick)
    uint32_t total_bytes;       // 总发送字节数
} protocol_stats_t;

// ==========================================
// 全局变量声明
// ==========================================
extern protocol_stats_t htdma_stats;  // H-TDMA统计数据
extern protocol_stats_t aloha_stats;  // ALOHA统计数据

// ==========================================
// 函数声明
// ==========================================

/**
 * @brief 启动H-TDMA协议
 * @return 0: 成功, -1: 失败
 * @note 会自动停止当前运行的协议
 */
int start_htdma_protocol(void);

/**
 * @brief 启动ALOHA协议
 * @return 0: 成功, -1: 失败
 * @note 会自动停止当前运行的协议
 */
int start_aloha_protocol(void);

/**
 * @brief 停止当前运行的协议
 */
void stop_current_protocol(void);

/**
 * @brief 获取当前运行的协议类型
 * @return 当前协议类型
 */
protocol_type_t get_current_protocol(void);

/**
 * @brief 更新协议统计数据
 * @param event 统计事件类型
 * @note 供LoRa线程调用
 */
void protocol_stats_update(stats_event_t event);

/**
 * @brief 更新发送延迟统计
 * @param delay_ms 延迟时间 (毫秒)
 */
void protocol_stats_update_delay(uint32_t delay_ms);

/**
 * @brief 显示当前协议的统计信息
 */
void show_current_stats(void);

/**
 * @brief 显示两种协议的对比分析
 * @note 用于答辩演示
 */
void show_protocol_comparison(void);

/**
 * @brief 重置统计数据
 * @param protocol 协议类型
 */
void reset_protocol_stats(protocol_type_t protocol);

/**
 * @brief 导出统计数据到CSV格式
 * @param buffer 输出缓冲区
 * @param buf_size 缓冲区大小
 * @return 实际写入字节数
 */
int export_stats_to_csv(char *buffer, int buf_size);

/**
 * @brief 计算协议性能提升百分比
 * @return H-TDMA相对ALOHA的性能提升 (%)
 */
float calculate_performance_gain(void);

// ==========================================
// 内联辅助函数
// ==========================================

/**
 * @brief 获取协议名称字符串
 * @param protocol 协议类型
 * @return 协议名称
 */
static inline const char* protocol_get_name(protocol_type_t protocol) {
    return (protocol == PROTOCOL_HTDMA) ? "H-TDMA" : "ALOHA";
}

/**
 * @brief 检查协议是否正在运行
 * @return 1: 运行中, 0: 已停止
 */
uint8_t is_protocol_running(void);

#endif // _APP_PROTOCOL_SWITCH_H_
