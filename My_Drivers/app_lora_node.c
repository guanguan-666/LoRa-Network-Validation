/*
 * My_Drivers/app_lora_node.c
 * 阶段 5: 终极稳健版 (手动ID防冲突 + 远程切换 + 三重自愈)
 */

#include <rtthread.h>
#include <main.h>
#include "bsp_lora.h"
#include "app_lora_protocol.h" 
#include "app_protocol_switch.h" 
#include <stdlib.h> 
#include "SX1278.h"
#include "stm32f1xx_hal.h" 


// ============================================================
// 【关键修改】手动设置设备 ID (防止 UID 冲突)
// ============================================================
// 0: 使用 STM32 硬件 UID (自动)
// 1~255: 强制使用此 ID 作为 UID (手动) -> 推荐测试时分别设为 1, 2, 3
#define FORCE_DEVICE_UID    3   

// ============================================================

void Send_Join_Request(void);
int  Send_Sensor_Data(void); 
void Send_Sensor_Data_ALOHA(void); 

volatile uint8_t is_lora_enable = 1; 

// 引入 ALOHA 的全局间隔变量
extern volatile uint32_t g_aloha_interval_ms;

extern volatile float target_temperature;
extern volatile float current_temperature; 
extern volatile float pid_out;             
extern volatile uint8_t motor_state;
extern rt_thread_t tid;
extern uint8_t SX1278_SPIRead(SX1278_t * module, uint8_t addr);
extern SX1278_t lora;

extern volatile float g_current_temp;
extern volatile float g_target_temp;
extern volatile float g_humidity; 

#define MAX_JOIN_RETRIES    3      
#define MIN_BACKOFF_MS      100    
#define MAX_BACKOFF_MS      800   
#define BEACON_TIMEOUT_MS   19000  
#define MAX_MISSED_LIMIT    3      
#define FORCE_RESET_LIMIT   20     
#define MAX_NO_ACK_LIMIT    5      
#define URGENT_THRESHOLD    3.0f
#define GUARD_TIME_MS       30     

typedef enum {
    NODE_STATE_SCANNING = 0, 
    NODE_STATE_JOINING,      
    NODE_STATE_RUNNING,      
    NODE_STATE_OFFLINE       
} node_state_t;

static node_state_t current_state = NODE_STATE_SCANNING;
static uint8_t      rx_buffer[128];
static uint8_t      my_node_id = 0; 
static uint8_t      my_slot_id = 0; 

static uint32_t last_beacon_tick = 0; 
static uint8_t  missed_beacon_cnt = 0; 
static uint8_t  consecutive_no_ack_cnt = 0; 

// [修改] 获取设备 UID 的函数 (支持强制覆盖)
uint32_t Get_Device_UID(void) {
#if FORCE_DEVICE_UID > 0
    // 如果定义了强制 ID，直接返回 (例如 0x00000001)
    // 这样网关就会把你识别为 Node 1 (假设数据库逻辑也是按顺序分配)
    return (uint32_t)FORCE_DEVICE_UID;
#else
    // 否则使用硬件 UID
    // 改进算法：简单相加，避免 XOR 可能导致的归零风险
    return HAL_GetUIDw0() + HAL_GetUIDw1() + HAL_GetUIDw2();
#endif
}

uint32_t Get_Random_Delay(uint32_t min_ms, uint32_t max_ms) {
    uint32_t random = rand() + rt_tick_get(); 
    return min_ms + (random % (max_ms - min_ms));
}

int LoRa_Get_Current_RSSI(void) {
    uint8_t raw_value = SX1278_SPIRead(&lora, 0x1B);
    return (int)raw_value;
}

uint8_t Is_Channel_Busy(void) {
    int current_rssi = LoRa_Get_Current_RSSI();
    int threshold = 75; 
    if (current_rssi > threshold) return 1; 
    return 0; 
}

void System_Soft_Reset(void) {
    rt_kprintf("!!! SYSTEM FAULT - REBOOTING NOW !!!\n");
    rt_thread_mdelay(100);
    __disable_irq(); 
    NVIC_SystemReset(); 
}

// ============================================
// 核心逻辑函数
// ============================================

void Send_Join_Request(void) {
    uint8_t tx_buf[64];
    uint8_t retry_count = 0;
    uint8_t send_success = 0;

    lora_header_t *head = (lora_header_t *)tx_buf;
    payload_join_req_t *req = (payload_join_req_t *)(tx_buf + sizeof(lora_header_t));

    float error = g_current_temp - g_target_temp;
    if(error < 0) error = -error;
    uint8_t request_type = (error > 3.0f) ? REQ_TYPE_URGENT : REQ_TYPE_NORMAL;
    
    head->net_id = LORA_NET_ID;
    head->type   = TYPE_JOIN_REQ;
    head->src_id = my_node_id; 
    head->dest_id = 0x00;      
    head->payload_len = sizeof(payload_join_req_t);
    
    // [修改] 使用新的 UID 获取函数
    uint32_t uid = Get_Device_UID();
    req->device_uid = uid; 
    req->req_type   = request_type;
    req->current_err = (uint8_t)error;
    
    rt_kprintf("Sending Join REQ | UID: 0x%08X\n", uid); 

    uint8_t total_len = sizeof(lora_header_t) + sizeof(payload_join_req_t);
    rt_thread_mdelay(20);

    while (retry_count < MAX_JOIN_RETRIES) {
        if (Is_Channel_Busy()) {
            rt_thread_mdelay(Get_Random_Delay(MIN_BACKOFF_MS, MAX_BACKOFF_MS));
            retry_count++;
            continue; 
        }
        SX1278_LoRaEntryTx(&lora, total_len, 2000);
        SX1278_LoRaTxPacket(&lora, tx_buf, total_len, 2000);
        SX1278_LoRaEntryRx(&lora, 64, 2000);
        send_success = 1;
        break; 
    }
}

/* app_lora_node.c */

int Send_Sensor_Data(void) {
    uint8_t tx_buf[64];
    lora_header_t *head = (lora_header_t *)tx_buf;
    payload_data_up_t *load = (payload_data_up_t *)(tx_buf + sizeof(lora_header_t));
    static uint8_t data_seq_num = 0;
    
    head->net_id = LORA_NET_ID;
    head->type   = TYPE_DATA_UP;
    head->src_id = my_node_id;
    head->dest_id = 0x00;
    head->seq_num = data_seq_num++; 
    head->payload_len = sizeof(payload_data_up_t);

    float g_pid_output = 0.0f;
    uint8_t g_motor_status = 0;

    load->current_temp = g_current_temp;
    load->current_humidity = g_humidity;
    load->target_temp = g_target_temp;
    load->pid_output = g_pid_output;
    load->motor_status = g_motor_status;

    uint8_t total_len = sizeof(lora_header_t) + sizeof(payload_data_up_t);
    
    // 增加打印 ID，方便确认身份
    rt_kprintf("[NODE] ID:%d | Slot:%d | Sending... Temp: %d.%d C\n", 
               my_node_id, my_slot_id, 
               (int)g_current_temp, (int)((g_current_temp - (int)g_current_temp) * 10));
    
    SX1278_LoRaEntryTx(&lora, total_len, 2000);
    SX1278_LoRaTxPacket(&lora, tx_buf, total_len, 2000);
    
    SX1278_LoRaEntryRx(&lora, 64, 2000);
    
    int ack_received = 0;
    uint32_t rx_start = rt_tick_get();
    
    while (rt_tick_get() - rx_start < 500) {
        if (SX1278_available(&lora)) {
            uint8_t ack_buf[64];
            int len = SX1278_read(&lora, ack_buf, sizeof(ack_buf));
            if (len > 0) {
                lora_header_t *ack_head = (lora_header_t *)ack_buf;
                
                if (ack_head->net_id == LORA_NET_ID && 
                    ack_head->type == TYPE_CMD_DOWN && 
                    (ack_head->dest_id == my_node_id || ack_head->dest_id == 0xFF)) 
                {
                    payload_cmd_down_t *cmd = (payload_cmd_down_t *)(ack_buf + sizeof(lora_header_t));
                    
                    rt_kprintf(">>> [CTRL] Recv CMD: 0x%02X. Val:%d.%d\n", 
                               cmd->cmd_type, 
                               (int)cmd->param_val,
                               (int)((cmd->param_val - (int)cmd->param_val)*10));
                    
                    if (cmd->cmd_type == 0x01) {
                        g_target_temp = cmd->param_val;
                    }
                    else if (cmd->cmd_type == 0xA1) {
                        // 【新增】手动模式检查：如果不是遥控模式，忽略切换指令
                        #if (CURRENT_WORK_MODE != MODE_REMOTE_CONTROL)
                            rt_kprintf(">>> [Ignored] CMD 0xA1 received but in MANUAL mode.\n");
                            return 1;
                        #endif

                        int total_nodes = (int)cmd->param_val;
                        if (total_nodes < 1) total_nodes = 1;
                        g_aloha_interval_ms = 2200 + (total_nodes * 1000);
                        
                        // 【核心修改】检查当前是否已经是 ALOHA，防止死循环重启
                        if (get_current_protocol() == PROTOCOL_ALOHA) {
                             rt_kprintf(">>> [ALOHA] Update Interval only -> %u ms\n", g_aloha_interval_ms);
                        } else {
                             rt_kprintf(">>> [REMOTE] Switching to ALOHA... (N:%d)\n", total_nodes);
                             start_aloha_protocol(); 
                        }
                        return 1; 
                    }
                    else if (cmd->cmd_type == 0xA2) {
                        // 【新增】手动模式检查
                        #if (CURRENT_WORK_MODE != MODE_REMOTE_CONTROL)
                            rt_kprintf(">>> [Ignored] CMD 0xA2 received but in MANUAL mode.\n");
                            return 1;
                        #endif

                        // HTDMA 切换指令
                        if (get_current_protocol() == PROTOCOL_HTDMA) {
                            rt_kprintf(">>> [HTDMA] Already in HTDMA. Ignored.\n");
                        } else {
                            rt_kprintf(">>> [REMOTE] Switching to HTDMA...\n");
                            start_htdma_protocol();
                        }
                        return 1;
                    }
                    
                    ack_received = 1; 
                    break;
                }
            }
            SX1278_LoRaEntryRx(&lora, 64, 2000);
        }
        rt_thread_mdelay(5);
    }
    SX1278_LoRaEntryRx(&lora, 64, 2000);
    return ack_received;
}
/* app_lora_node.c */

void lora_htdma_thread_entry(void *parameter)
{
    int len;
    
    // 1. 初始化 LoRa
    if (LoRa_Init() != RT_EOK) return;

    // ============================================================
    // ? [核心修改] 强制重置状态 (防止从 ALOHA 切回来时带有残留状态)
    // ============================================================
    current_state = NODE_STATE_SCANNING; // 必须变回扫描状态
    my_node_id = 0;                      // 清除 ID，触发重新 Join
    my_slot_id = 0;
    missed_beacon_cnt = 0;
    consecutive_no_ack_cnt = 0;
    // ============================================================

    rt_kprintf("\n========================================\n");
    rt_kprintf("[LoRa] H-TDMA Node Started (State Cleared)\n");
    rt_kprintf("========================================\n");

    SX1278_LoRaEntryRx(&lora, 64, 2000);
    last_beacon_tick = rt_tick_get();
    static uint8_t network_active_nodes = 0; 
    
    while (1)
    {
        // 软开关
        if (is_lora_enable == 0) {
            rt_thread_mdelay(200); 
            continue; 
        }

        // ============================================================
        // 1. 接收处理 (监听 Beacon / ACK / 广播指令)
        // ============================================================
        if (SX1278_available(&lora))
        {
            len = SX1278_read(&lora, rx_buffer, sizeof(rx_buffer));
            if (len > 0)
            {
                lora_header_t *pHead = (lora_header_t *)rx_buffer;

                // --------------------------------------------------------
                // A. 处理 Beacon
                // --------------------------------------------------------
                if (pHead->net_id == LORA_NET_ID && pHead->type == TYPE_BEACON)
                {
                    payload_beacon_t *pBeacon = (payload_beacon_t *)(rx_buffer + sizeof(lora_header_t));
                    network_active_nodes = pBeacon->active_nodes;
                    
                    uint32_t superframe_duration_ms = 200 + pBeacon->cap_slot_len + (network_active_nodes * TIME_SLOT_MS);
                    rt_kprintf("[SYNC] Beacon Recv. Nodes:%u | Superframe:%u ms\n", 
                               network_active_nodes, superframe_duration_ms);
                    
                    last_beacon_tick = rt_tick_get();
                    missed_beacon_cnt = 0; 
                    
                    // 状态机流转
                    if (current_state == NODE_STATE_SCANNING) {
                        current_state = NODE_STATE_JOINING;
                    }
                    else if (current_state == NODE_STATE_OFFLINE) {
                        rt_kprintf("[Status] Network Found! Re-Joining...\n");
                        my_node_id = 0; 
                        current_state = NODE_STATE_JOINING;
                        consecutive_no_ack_cnt = 0; 
                    }
                    
                    // JOINING 状态：发送入网请求
                    if (current_state == NODE_STATE_JOINING && my_node_id == 0) {
                        uint32_t start_delay = rand() % 100; 
                        rt_thread_mdelay(start_delay);
                        Send_Join_Request();
                    }
                    
                    // RUNNING 状态：TDMA 发送
                    if (current_state == NODE_STATE_RUNNING) 
                    {
                        // 检查 Slot 是否越界
                        if (my_slot_id > network_active_nodes) {
                            rt_kprintf("[WARN] Slot Mismatch! Me:%d > Active:%d. Re-joining...\n", 
                                       my_slot_id, network_active_nodes);
                            current_state = NODE_STATE_JOINING;
                            my_node_id = 0;
                            my_slot_id = 0;
                            uint32_t backoff = rand() % 1000;
                            rt_thread_mdelay(backoff);
                            continue; 
                        }
                        
                        // 计算等待时间
                        uint32_t wait_ms = 200 + pBeacon->cap_slot_len;
                        if (my_slot_id > 1) wait_ms += (my_slot_id - 1) * TIME_SLOT_MS;
                        wait_ms += GUARD_TIME_MS; 

                        rt_thread_mdelay(wait_ms);
                        
                        // 发送数据
                        if (Send_Sensor_Data() == 1) {
                            consecutive_no_ack_cnt = 0; 
                        } else {
                            consecutive_no_ack_cnt++;
                            rt_kprintf("[WARN] No ACK! Count: %d/%d\n", consecutive_no_ack_cnt, MAX_NO_ACK_LIMIT);
                            
                            if (consecutive_no_ack_cnt >= MAX_NO_ACK_LIMIT) {
                                rt_kprintf("[ERR] Link Dead. Forcing Re-join...\n");
                                current_state = NODE_STATE_JOINING;
                                my_node_id = 0;
                                my_slot_id = 0;
                                consecutive_no_ack_cnt = 0;
                                rt_thread_mdelay(1000 + (rand() % 2000));
                            }
                        }
                    }
                }
                // --------------------------------------------------------
                // B. 处理 Join ACK
                // --------------------------------------------------------
                else if (pHead->net_id == LORA_NET_ID && pHead->type == TYPE_JOIN_ACK)
                {
                    if (current_state == NODE_STATE_JOINING) 
                    {
                        payload_join_ack_t *pAck = (payload_join_ack_t *)(rx_buffer + sizeof(lora_header_t));
                        
                        my_node_id = pAck->assigned_node_id;
                        my_slot_id = pAck->assigned_slot;
                        current_state = NODE_STATE_RUNNING; 
                        consecutive_no_ack_cnt = 0; 
                        rt_kprintf("# JOIN SUCCESS! Node %d (Slot %d) #\n", my_node_id, my_slot_id);
                    }
                }
                // --------------------------------------------------------
                // C. 处理广播切换指令 (0xA1 -> ALOHA)
                // --------------------------------------------------------
                else if (pHead->net_id == LORA_NET_ID && pHead->type == TYPE_CMD_DOWN)
                {
                     if (pHead->dest_id == 0xFF) { 
                        payload_cmd_down_t *cmd = (payload_cmd_down_t *)(rx_buffer + sizeof(lora_header_t));
                        if (cmd->cmd_type == 0xA1) {
                            int total_nodes = (int)cmd->param_val;
                            if (total_nodes < 1) total_nodes = 1;
                            g_aloha_interval_ms = 2200 + (total_nodes * 1000);
                            
                            // 【核心修复】防止重复启动
                            if (get_current_protocol() == PROTOCOL_ALOHA) {
                                // 已经在跑 ALOHA 了，忽略
                            } else {
                                rt_kprintf(">>> [REMOTE] Switching to ALOHA... (N:%d)\n", total_nodes);
                                start_aloha_protocol();
                                return; // 退出 HTDMA 线程
                            }
                        }
                     }
                }
            }
            SX1278_LoRaEntryRx(&lora, 64, 2000);
        }
        
        // ============================================================
        // 2. 看门狗逻辑 (检测 Beacon 超时)
        // ============================================================
        uint32_t dynamic_timeout_ms = BEACON_TIMEOUT_MS;  
        if (network_active_nodes > 0) {
            uint32_t superframe_ms = 200 + CAP_DURATION_MS + (network_active_nodes * TIME_SLOT_MS);
            // 2.0 倍容错
            dynamic_timeout_ms = superframe_ms * 2 + 500; 
        }
        
        if ((rt_tick_get() - last_beacon_tick) > dynamic_timeout_ms)
        {
            missed_beacon_cnt++;
            rt_kprintf("[WARN] Missed Beacon! Count: %d/%d\n", missed_beacon_cnt, MAX_MISSED_LIMIT);
            
            SX1278_LoRaEntryRx(&lora, 64, 2000);
            last_beacon_tick = rt_tick_get(); 

            if (missed_beacon_cnt >= MAX_MISSED_LIMIT)
            {
                if (current_state == NODE_STATE_RUNNING) {
                    rt_kprintf("!!! CONNECTION LOST !!! Switching to OFFLINE.\n");
                    current_state = NODE_STATE_OFFLINE; 
                    network_active_nodes = 0;
                    my_node_id = 0; 
                }
            }
            
            if (missed_beacon_cnt >= FORCE_RESET_LIMIT) {
                System_Soft_Reset();
            }
        }
        
        rt_thread_mdelay(10);
    }
}

// ALOHA 发送函数实现已移至 app_lora_aloha.c
void Send_Sensor_Data_ALOHA(void) { }
