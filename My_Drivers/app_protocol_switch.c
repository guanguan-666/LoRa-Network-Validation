/*
 * app_protocol_switch.c
 * 协议切换控制模块 - 修复版 (解决了线程自杀导致新线程无法创建的问题)
 */

#include <rtthread.h>
#include "app_protocol_switch.h"
#include "app_lora_protocol.h"
#include <string.h> 

// ==========================================
// 全局状态
// ==========================================
static protocol_type_t current_protocol = PROTOCOL_HTDMA;  // 当前协议
static rt_thread_t lora_thread_tid = RT_NULL;              // LoRa线程句柄
static volatile uint8_t protocol_running = 0;              // 运行标志

protocol_stats_t htdma_stats = {0}; 
protocol_stats_t aloha_stats = {0}; 

// ==========================================
// 外部线程入口函数声明
// ==========================================
extern void lora_htdma_thread_entry(void *parameter);  // H-TDMA线程
extern void lora_aloha_thread_entry(void *parameter);  // ALOHA线程

// ==========================================
// 辅助函数
// ==========================================

// 注意: protocol_get_name 的实现已在头文件中 static inline 定义
// 这里不需要写代码

/**
 * @brief 停止当前协议
 */
static void stop_current_protocol(void) {
    if (lora_thread_tid != RT_NULL) {
        
        // ============================================================
        // ? [核心修复] 防止线程"自杀"导致代码中断
        // ============================================================
        // 如果当前正在运行的线程就是 lora_thread (即线程自己在调用切换)，
        // 我们不能在这里 delete 它，否则执行流会立即停止，
        // 导致后面的 rt_thread_create 永远无法执行。
        if (lora_thread_tid == rt_thread_self()) {
            rt_kprintf("[Switch] Self-switch detected. Detaching handle, letting thread exit naturally.\n");
            // 清除全局句柄，但不删除线程
            // 旧线程会在 start_xxx_protocol 返回后，通过 return 自动结束
            lora_thread_tid = RT_NULL;
            protocol_running = 0;
            return; 
        }
        // ============================================================

        // 如果是外部命令（如 FinSH）停止，则强制删除
        rt_kprintf("[Protocol] Stopping current protocol (External)...\n");
        protocol_running = 0;
        
        rt_thread_mdelay(200);
        
        rt_thread_delete(lora_thread_tid);
        lora_thread_tid = RT_NULL;
        
        rt_kprintf("[Protocol] Stopped.\n");
    }
}

/**
 * @brief 启动H-TDMA协议
 */
int start_htdma_protocol(void) {
    // 【核心修改】如果已经在运行 HTDMA，直接返回
    if (get_current_protocol() == PROTOCOL_HTDMA && is_protocol_running()) {
        rt_kprintf("[Protocol] Already running HTDMA. Skipping start.\n");
        return 0;
    }

    // 1. 处理旧线程 (如果是自切换，旧线程还活着)
    stop_current_protocol();
    
    current_protocol = PROTOCOL_HTDMA;
    protocol_running = 1;
    
    // 给 RTOS 调度一点缓冲时间
    rt_thread_mdelay(50);

    // 2. 创建新线程
    lora_thread_tid = rt_thread_create("lora_htdma",
                                      lora_htdma_thread_entry,
                                      RT_NULL,
                                      2048,
                                      15,
                                      10);
    
    if (lora_thread_tid != RT_NULL) {
        rt_thread_startup(lora_thread_tid);
        rt_kprintf("\n");
        rt_kprintf("========================================\n");
        rt_kprintf("  H-TDMA Protocol Started\n");
        rt_kprintf("  - Priority-based slot allocation\n");
        rt_kprintf("  - CSMA/CA collision avoidance\n");
        rt_kprintf("========================================\n");
        return 0;
    }
    
    rt_kprintf("[ERROR] Failed to start H-TDMA!\n");
    return -1;
}

/**
 * @brief 启动ALOHA协议
 */
int start_aloha_protocol(void) {
    // 【核心修改】如果已经在运行 ALOHA，直接返回，不再重启线程
    if (get_current_protocol() == PROTOCOL_ALOHA && is_protocol_running()) {
        rt_kprintf("[Protocol] Already running ALOHA. Skipping start.\n");
        return 0;
    }

    // 1. 处理旧线程 (如果是自切换，旧线程还活着)
    stop_current_protocol();
    
    current_protocol = PROTOCOL_ALOHA;
    protocol_running = 1;
    
    // 给 RTOS 调度一点缓冲时间
    rt_thread_mdelay(50);

    // 2. 创建新线程
    lora_thread_tid = rt_thread_create("lora_aloha",
                                      lora_aloha_thread_entry,
                                      RT_NULL,
                                      2048,
                                      15,
                                      10);
    
    if (lora_thread_tid != RT_NULL) {
        rt_thread_startup(lora_thread_tid);
        rt_kprintf("\n");
        rt_kprintf("========================================\n");
        rt_kprintf("  ALOHA Protocol Started\n");
        rt_kprintf("  - Random access\n");
        rt_kprintf("  - No collision avoidance\n");
        rt_kprintf("========================================\n");
        return 0;
    }
    
    rt_kprintf("[ERROR] Failed to start ALOHA!\n");
    return -1;
}
/**
 * @brief 显示统计对比
 */
void show_protocol_comparison(void) {
    uint32_t htdma_start = (htdma_stats.start_time == 0) ? rt_tick_get() : htdma_stats.start_time;
    uint32_t aloha_start = (aloha_stats.start_time == 0) ? rt_tick_get() : aloha_stats.start_time;

    uint32_t htdma_runtime = (rt_tick_get() - htdma_start) / 1000;
    uint32_t aloha_runtime = (rt_tick_get() - aloha_start) / 1000;
    
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("        Protocol Performance Comparison\n");
    rt_kprintf("========================================\n");
    rt_kprintf("Metric          | H-TDMA    | ALOHA     |\n");
    rt_kprintf("----------------|-----------|-----------|-------\n");
    rt_kprintf("TX Count        | %-9lu | %-9lu |\n", htdma_stats.tx_count, aloha_stats.tx_count);
    rt_kprintf("RX Count        | %-9lu | %-9lu |\n", htdma_stats.rx_count, aloha_stats.rx_count);
    rt_kprintf("Collision       | %-9lu | %-9lu |\n", htdma_stats.collision_count, aloha_stats.collision_count);
    rt_kprintf("Success Rate    | %-8lu%% | %-8lu%% |\n", htdma_stats.success_rate, aloha_stats.success_rate);
    rt_kprintf("Avg Delay (ms)  | %-9lu | %-9lu |\n", htdma_stats.avg_delay_ms, aloha_stats.avg_delay_ms);
    rt_kprintf("Runtime (s)     | %-9lu | %-9lu |\n", htdma_runtime, aloha_runtime);
    rt_kprintf("========================================\n");
    
    if (aloha_stats.collision_count > 0) {
        float collision_reduction = (1.0f - (float)htdma_stats.collision_count / aloha_stats.collision_count) * 100;
        rt_kprintf("H-TDMA collision reduction: %.1f%%\n", collision_reduction);
    }
}

/**
 * @brief 更新统计数据
 */
void protocol_stats_update(stats_event_t event) {
    protocol_stats_t *stats = (current_protocol == PROTOCOL_HTDMA) ? &htdma_stats : &aloha_stats;
    
    switch (event) {
        case STATS_TX:
            stats->tx_count++;
            break;
        case STATS_RX:
            stats->rx_count++;
            break;
        case STATS_COLLISION:
            stats->collision_count++;
            break;
    }
    
    if (stats->tx_count > 0) {
        stats->success_rate = (stats->rx_count * 100) / stats->tx_count;
    }
}


/**
 * @brief 获取当前运行的协议类型
 */
protocol_type_t get_current_protocol(void) {
    return current_protocol;
}

/**
 * @brief 更新发送延迟统计
 */
void protocol_stats_update_delay(uint32_t delay_ms) {
    protocol_stats_t *stats = (current_protocol == PROTOCOL_HTDMA) ? &htdma_stats : &aloha_stats;
    
    if (stats->tx_count > 0) {
        stats->avg_delay_ms = (stats->avg_delay_ms * (stats->tx_count - 1) + delay_ms) / stats->tx_count;
    } else {
        stats->avg_delay_ms = delay_ms;
    }
}

/**
 * @brief 显示当前协议的统计信息
 */
void show_current_stats(void) {
    protocol_stats_t *stats = (current_protocol == PROTOCOL_HTDMA) ? &htdma_stats : &aloha_stats;
    uint32_t runtime = (rt_tick_get() - stats->start_time) / 1000;
    
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("  %s Protocol Statistics\n", protocol_get_name(current_protocol));
    rt_kprintf("========================================\n");
    rt_kprintf("Runtime:        %lu seconds\n", runtime);
    rt_kprintf("TX Count:       %lu\n", stats->tx_count);
    rt_kprintf("RX Count:       %lu\n", stats->rx_count);
    rt_kprintf("Collision:      %lu\n", stats->collision_count);
    rt_kprintf("Success Rate:   %lu%%\n", stats->success_rate);
    rt_kprintf("Avg Delay:      %lu ms\n", stats->avg_delay_ms);
    rt_kprintf("========================================\n");
}

/**
 * @brief 重置统计数据
 */
void reset_protocol_stats(protocol_type_t protocol) {
    if (protocol == PROTOCOL_HTDMA) {
        memset(&htdma_stats, 0, sizeof(htdma_stats));
        htdma_stats.start_time = rt_tick_get();
        rt_kprintf("[Protocol] H-TDMA stats reset.\n");
    } else {
        memset(&aloha_stats, 0, sizeof(aloha_stats));
        aloha_stats.start_time = rt_tick_get();
        rt_kprintf("[Protocol] ALOHA stats reset.\n");
    }
}

/**
 * @brief 导出统计数据到CSV格式
 */
int export_stats_to_csv(char *buffer, int buf_size) {
    int len = 0;
    
    len += rt_snprintf(buffer + len, buf_size - len,
                       "Protocol,TX,RX,Collision,SuccessRate,AvgDelay\n");
    
    len += rt_snprintf(buffer + len, buf_size - len,
                       "H-TDMA,%lu,%lu,%lu,%lu,%lu\n",
                       htdma_stats.tx_count,
                       htdma_stats.rx_count,
                       htdma_stats.collision_count,
                       htdma_stats.success_rate,
                       htdma_stats.avg_delay_ms);
    
    len += rt_snprintf(buffer + len, buf_size - len,
                       "ALOHA,%lu,%lu,%lu,%lu,%lu\n",
                       aloha_stats.tx_count,
                       aloha_stats.rx_count,
                       aloha_stats.collision_count,
                       aloha_stats.success_rate,
                       aloha_stats.avg_delay_ms);
    
    return len;
}

/**
 * @brief 计算协议性能提升百分比
 */
float calculate_performance_gain(void) {
    if (aloha_stats.collision_count == 0) {
        return 0.0f;
    }
    
    float collision_reduction = (1.0f - (float)htdma_stats.collision_count / aloha_stats.collision_count) * 100;
    
    return collision_reduction;
}

/**
 * @brief 检查协议是否正在运行
 */
uint8_t is_protocol_running(void) {
    return protocol_running;
}

// ==========================================
// 新增Finsh命令
// ==========================================
MSH_CMD_EXPORT(show_current_stats, Show current protocol statistics);
MSH_CMD_EXPORT(reset_protocol_stats, Reset protocol statistics);

static void export_csv(int argc, char **argv) {
    char csv_buffer[512];
    int len = export_stats_to_csv(csv_buffer, sizeof(csv_buffer));
    
    rt_kprintf("\n%s\n", csv_buffer);
    rt_kprintf("Total %d bytes exported.\n", len);
}
MSH_CMD_EXPORT(export_csv, Export statistics to CSV format);

static void show_gain(int argc, char **argv) {
    float gain = calculate_performance_gain();
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("  H-TDMA Performance Gain\n");
    rt_kprintf("========================================\n");
    rt_kprintf("Collision Reduction: %.1f%%\n", gain);
    rt_kprintf("========================================\n");
}
MSH_CMD_EXPORT(show_gain, Show H-TDMA performance gain over ALOHA);

// ==========================================
// Finsh 命令接口
// ==========================================
MSH_CMD_EXPORT(start_htdma_protocol, Start H-TDMA protocol);
MSH_CMD_EXPORT(start_aloha_protocol, Start ALOHA protocol);
MSH_CMD_EXPORT(show_protocol_comparison, Show protocol performance comparison);

static void stop_protocol(int argc, char **argv) {
    stop_current_protocol();
}
MSH_CMD_EXPORT(stop_protocol, Stop current protocol);
