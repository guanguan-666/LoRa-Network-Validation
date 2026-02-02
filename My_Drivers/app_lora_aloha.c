/*
 * app_lora_aloha.c
 * Pure ALOHA协议实现 - 自动发送 + 动态间隔 + 远程切换
 */

#include <rtthread.h>
#include "SX1278.h"
#include "app_lora_protocol.h"
#include "app_lora_aloha.h"
#include "app_virtual_temp.h"
#include "app_protocol_switch.h"
#include "bsp_lora.h"
#include "stm32f1xx_hal.h"
#include <stdlib.h>

extern SX1278_t lora;
extern volatile uint8_t is_lora_enable;

// 外部引用温度变量
extern volatile float g_current_temp;
extern volatile float g_target_temp;
extern volatile float g_humidity;

// ==========================================
// ALOHA 全局变量
// ==========================================
static uint8_t aloha_node_id = 0;
static uint8_t aloha_seq_num = 0;
static uint8_t rx_buffer[128];

// ==========================================
// ALOHA 动态参数
// ==========================================
// [修改] 使用全局变量控制发送间隔，默认 5000ms
// 这个变量可以由远程指令 0xA1 更新
volatile uint32_t g_aloha_interval_ms = 5000; 

#define ALOHA_RANDOM_RANGE_MS    2000       // 随机波动 ±2秒
#define ALOHA_MIN_INTERVAL_MS    1000       // 最小间隔 1秒

// ==========================================
// 辅助函数
// ==========================================

#ifdef ALOHA_USE_LBT
static uint8_t Is_Channel_Busy_ALOHA(void) {
    int rssi = SX1278_RSSI_LoRa(&lora);
    return (rssi > -90);
}
#endif

/**
 * @brief ALOHA发送数据
 */
void aloha_send_data(void) {
    uint8_t tx_buf[64];
    lora_header_t *head = (lora_header_t *)tx_buf;
    payload_data_up_t *load = (payload_data_up_t *)(tx_buf + sizeof(lora_header_t));
    
    head->net_id = LORA_NET_ID;
    head->type = TYPE_DATA_UP;
    head->src_id = aloha_node_id;
    head->dest_id = 0x00;
    head->seq_num = aloha_seq_num++;
    head->payload_len = sizeof(payload_data_up_t);
    
    load->current_temp = g_current_temp;
    load->target_temp = g_target_temp;
    load->current_humidity = g_humidity;
    load->pid_output = 0;
    load->motor_status = 0;
    
    uint8_t total_len = sizeof(lora_header_t) + sizeof(payload_data_up_t);
    
    SX1278_LoRaEntryTx(&lora, total_len, 2000);
    SX1278_LoRaTxPacket(&lora, tx_buf, total_len, 2000);
    
    // 简单打印
    int temp_int = (int)g_current_temp;
    int temp_frac = (int)((g_current_temp - temp_int) * 100);
    if (temp_frac < 0) temp_frac = -temp_frac;
    
    rt_kprintf("[ALOHA] TX Data | ID:%d | Seq:%d | Temp: %d.%02d C\n", 
               aloha_node_id, head->seq_num, temp_int, temp_frac);
    
    // 切回接收
    SX1278_LoRaEntryRx(&lora, 64, 2000);
}

/**
 * @brief ALOHA 协议线程入口
 */
void lora_aloha_thread_entry(void *parameter)
{
    int len;
    uint32_t last_tx_time = 0;
    
    // 1. 初始化 LoRa
    if (LoRa_Init() != RT_EOK) {
        rt_kprintf("[ALOHA] LoRa Init Failed!\n");
        return;
    }

    // 2. 生成 Node ID (取 UID 后8位)
    uint32_t uid = HAL_GetUIDw0();
    aloha_node_id = (uint8_t)(uid & 0xFF); 
    if (aloha_node_id == 0) aloha_node_id = 1; // 避免 0

    // 初始化随机数种子
    srand(rt_tick_get() + uid);

    rt_kprintf("\n========================================\n");
    rt_kprintf("  LoRa ALOHA Node Started\n");
    rt_kprintf("  - ID: %d\n", aloha_node_id);
    rt_kprintf("  - Interval: %u ms (Dynamic)\n", g_aloha_interval_ms);
    rt_kprintf("========================================\n\n");
    
    // 确保进入接收模式
    SX1278_LoRaEntryRx(&lora, 64, 2000);
    
    // 首次发送时间随机化
    last_tx_time = rt_tick_get() - g_aloha_interval_ms + (rand() % 2000); 
    
    while (1)
    {
        // 软开关
        if (is_lora_enable == 0) {
            rt_thread_mdelay(200);
            continue;
        }

        // ============================================================
        // 1. 接收处理 (监听 Downlink / 远程切换指令)
        // ============================================================
        // 确保一直处于接收状态 (非阻塞)
        // 如果 SX1278 驱动逻辑里有自动超时，这里再次调用是安全的
        SX1278_LoRaEntryRx(&lora, 64, 2000);
        
        if (SX1278_available(&lora))
        {
            len = SX1278_read(&lora, rx_buffer, sizeof(rx_buffer));
            if (len > 0)
            {
                lora_header_t *pHead = (lora_header_t *)rx_buffer;

                // 处理控制命令
                if (pHead->net_id == LORA_NET_ID && pHead->type == TYPE_CMD_DOWN)
                {
                    // 广播(0xFF) 或 单播
                    if (pHead->dest_id == aloha_node_id || pHead->dest_id == 0xFF) {
                        payload_cmd_down_t *cmd = (payload_cmd_down_t *)(rx_buffer + sizeof(lora_header_t));
                        
                        rt_kprintf("[ALOHA] CMD Recv | Type:0x%02X | Val:%.1f\n", 
                                   cmd->cmd_type, cmd->param_val);
                        
                        // 0x01: 更新温度
                        if (cmd->cmd_type == 0x01) {
                            g_target_temp = cmd->param_val;
                        }
                        // 0xA2: 远程切换到 HTDMA
                        else if (cmd->cmd_type == 0xA2) {
                            // 只有当不是 HTDMA 时才切换 (理论上这里肯定是 ALOHA)
                            if (get_current_protocol() == PROTOCOL_HTDMA) {
                                rt_kprintf(">>> [HTDMA] Already in HTDMA. Ignored.\n");
                            } else {
                                rt_kprintf(">>> [REMOTE] Switching to HTDMA Protocol...\n");
                                start_htdma_protocol(); 
                                return; // 退出当前 ALOHA 线程
                            }
                        }
                        // 0xA1: 更新 ALOHA 参数
                        else if (cmd->cmd_type == 0xA1) {
                            int total_nodes = (int)cmd->param_val;
                            if (total_nodes < 1) total_nodes = 1;
                            
                            // 重新计算间隔
                            uint32_t new_interval = 2200 + (total_nodes * 1000);
                            
                            // 仅当参数变化时打印
                            if (g_aloha_interval_ms != new_interval) {
                                g_aloha_interval_ms = new_interval;
                                rt_kprintf(">>> [ALOHA] Update Interval -> %u ms (Nodes: %d)\n", g_aloha_interval_ms, total_nodes);
                            }
                            
                            // 【核心修复】检查当前状态，防止死循环重启
                            if (get_current_protocol() == PROTOCOL_ALOHA) {
                                // 已经在跑了，只更新了参数，不做任何操作
                                // rt_kprintf(">>> [ALOHA] Mode confirmed. Continue running.\n");
                            } else {
                                // 只有还没跑 ALOHA 时才启动 (理论上跑不到这)
                                start_aloha_protocol();
                            }
                        }
                    }
                }
            }
            // 接收处理完后，迅速恢复接收
            SX1278_LoRaEntryRx(&lora, 64, 2000);
        }
        
        // ============================================================
        // 2. 发送逻辑
        // ============================================================
        uint32_t now = rt_tick_get();
        
        // 使用全局动态间隔
        uint32_t interval = g_aloha_interval_ms;
        
        // 加上随机波动
        int random_offset = (rand() % (ALOHA_RANDOM_RANGE_MS * 2)) - ALOHA_RANDOM_RANGE_MS;
        
        // 防止间隔变成负数或太小
        if ((int)interval + random_offset > ALOHA_MIN_INTERVAL_MS) {
            interval += random_offset;
        } else {
            interval = ALOHA_MIN_INTERVAL_MS;
        }
        
        // 到达发送时间
        if ((now - last_tx_time) >= interval) {
            
            #ifdef ALOHA_USE_LBT
            if (!Is_Channel_Busy_ALOHA()) {
                aloha_send_data();
                last_tx_time = now;
            } else {
                rt_kprintf("[ALOHA] Channel busy, skip.\n");
                last_tx_time = now - interval + 1000; // 退避1秒
            }
            #else
            // 纯ALOHA：直接发送
            // 发送前会自动切 TX，发送完会自动切 RX (在 aloha_send_data 内部)
            aloha_send_data();
            last_tx_time = now;
            
            rt_kprintf("[ALOHA] Next TX in: %u ms\n", interval);
            #endif
            
            // 发送完，确保切回接收 (虽然 aloha_send_data 可能做了，但多做一次无害)
            SX1278_LoRaEntryRx(&lora, 64, 2000);
        }
        
        rt_thread_mdelay(10); 
    }
}
