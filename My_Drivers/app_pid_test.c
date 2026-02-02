#include "fuzzyPID.h"
#include "rtthread.h"
#include "bsp_lora.h"
#include <string.h>
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "stm32f1xx_hal.h"
#include "app_lora_protocol.h"
#include "app_pid_test.h"

#define DOF 6
#define LOG_BUFFER_SIZE 200  // 最多保存200条日志
#define PID_TS 0.1f

/* ================================================================
 * 【全局变量】
 * ================================================================ */

volatile float target_temperature = 25.0f; 
volatile float current_temperature = 0.0f;
volatile float pid_out = 0.0f;
volatile uint8_t motor_state = 0;

volatile uint8_t is_matlab_mode = 0;       // 默认关闭 MATLAB 模式
uint8_t rx3_buf[20];                       // 接收缓冲区

// 基础 PID 参数
volatile float g_pid_kp = 6.0537f;
volatile float g_pid_ki = 0.1351f;
volatile float g_pid_kd = 20.0f;

// ----------------------------------------------------------------
// 【新增】模糊控制全局开关与量化因子
// ----------------------------------------------------------------
volatile uint8_t g_use_fuzzy = 0;    // 0:普通PID, 1:模糊PID (通过FinSH切换)
volatile float g_fuzzy_Ke    = 0.03f;  // 误差 E 的缩放系数 (论域 [-3, 3])
volatile float g_fuzzy_Kec   = 0.03f;  // 变化率 EC 的缩放系数
volatile float g_fuzzy_Ku_p  = 0.66f;  // Kp 输出增益
volatile float g_fuzzy_Ku_i  = 0.05f;  // Ki 输出增益
volatile float g_fuzzy_Ku_d  = 0.1f;  // Kd 输出增益

// 调试变量 (用于在Keil或STMStudio里观察)
volatile int   debug_row = 0;
volatile int   debug_col = 0;
volatile float debug_delta_kp = 0.0f;
volatile float debug_delta_ki = 0.0f;

// ----------------------------------------------------------------

static float last_error = 0.0f;
static float integral_sum = 0.0f;
static ComStats_t com_stats = {0, 0, 0, 0, 0, 0};
static float output_sum = 0;

// 日志缓冲相关
static LogEntry_t log_buffer[LOG_BUFFER_SIZE];
static uint8_t log_index = 0;

extern volatile uint8_t is_lora_enable;
extern UART_HandleTypeDef huart3;

/* ================================================================
 * 【旧版 Fuzzy PID 相关数据 (保留供 pid_sim 使用)】
 * ================================================================ */

static int rule_base[][qf_default] = {
        {PB, PB, PM, PM, PS, ZO, ZO},
        {PB, PB, PM, PS, PS, ZO, NS},
        {PM, PM, PM, PS, ZO, NS, NS},
        {PM, PM, PS, ZO, NS, NM, NM},
        {PS, PS, ZO, NS, NS, NM, NM},
        {PS, ZO, NS, NM, NM, NM, NB},
        {ZO, ZO, NM, NM, NM, NB, NB},
        {NB, NB, NM, NM, NS, ZO, ZO},
        {NB, NB, NM, NS, NS, ZO, ZO},
        {NB, NM, NS, NS, ZO, PS, PS},
        {NM, NM, NS, ZO, PS, PM, PM},
        {NM, NS, ZO, PS, PS, PM, PB},
        {ZO, ZO, PS, PS, PM, PB, PB},
        {ZO, ZO, PS, PM, PM, PB, PB},
        {PS, NS, NB, NB, NB, NM, PS},
        {PS, NS, NB, NM, NM, NS, ZO},
        {ZO, NS, NM, NM, NS, NS, ZO},
        {ZO, NS, NS, NS, NS, NS, ZO},
        {ZO, ZO, ZO, ZO, ZO, ZO, ZO},
        {PB, PS, PS, PS, PS, PS, PB},
        {PB, PM, PM, PM, PS, PS, PB}
};

static int mf_params[4 * qf_default] = {
    -3, -3, -2, 0,
    -3, -2, -1, 0,
    -2, -1,  0, 0,
    -1,  0,  1, 0,
     0,  1,  2, 0,
     1,  2,  3, 0,
     2,  3,  3, 0
};

static float fuzzy_pid_params[DOF][pid_params_count] = {
    {0.65f,  0,     0,    0, 0, 0, 1},
    {-0.34f, 0,     0,    0, 0, 0, 1},
    {-1.1f,  0,     0,    0, 0, 0, 1},
    {-2.4f,  0,     0,    0, 0, 0, 1},
    {1.2f,   0,     0,    0, 0, 0, 1},
    {1.2f,   0.05f, 0.1f, 0, 0, 0, 1}
};

/* ================================================================
 * 【新版 11x11 模糊查表数据 (供 HIL 仿真使用)】
 * ================================================================ */
/* ================= Copy Start (app_pid_test.c) ================= */
#define FUZZY_TABLE_SIZE 11

// Kp Adjustment Table (Generated from my_fuzzy)
static const float Fuzzy_Table_Kp[11][11] = {
  { 0.895, -0.105, -0.272, -0.526, -0.667, -0.667, -0.667, -0.666, -0.666, -0.667, -0.667},
  {-0.105, -0.105, -0.256, -0.519, -0.667, -0.667, -0.667, -0.667, -0.667, -0.667, -0.667},
  {-0.212, -0.198, -0.212, -0.392, -0.467, -0.485, -0.467, -0.485, -0.485, -0.478, -0.485},
  {-0.110, -0.114, -0.110, -0.110, -0.200, -0.182, -0.200, -0.182, -0.182, -0.189, -0.182},
  { 0.246,  0.246,  0.246,  0.155,  0.000,  0.000,  0.000,  0.155,  0.246,  0.246,  0.246},
  { 0.895,  0.887,  0.520,  0.139,  0.000,  0.000,  0.000,  0.139,  0.520,  0.887,  0.895},
  { 0.246,  0.246,  0.246,  0.155,  0.000,  0.000,  0.000,  0.155,  0.246,  0.246,  0.246},
  {-0.182, -0.189, -0.182, -0.182, -0.200, -0.182, -0.200, -0.110, -0.110, -0.114, -0.110},
  {-0.485, -0.478, -0.485, -0.485, -0.467, -0.485, -0.467, -0.392, -0.212, -0.198, -0.212},
  {-0.667, -0.667, -0.667, -0.667, -0.667, -0.667, -0.667, -0.519, -0.256, -0.105, -0.105},
  {-0.667, -0.667, -0.666, -0.666, -0.667, -0.667, -0.667, -0.526, -0.272, -0.105,  0.895},
};

// Ki Adjustment Table
static const float Fuzzy_Table_Ki[11][11] = {
  {-0.895, -0.321, -0.223, -0.079,  0.000,  0.000,  0.000, -0.182, -0.400, -0.320,  0.000},
  {-0.887, -0.321, -0.232, -0.082, -0.288, -0.320, -0.298, -0.194, -0.204, -0.137,  0.159},
  {-0.789, -0.349, -0.267, -0.191, -0.289, -0.400, -0.246, -0.142, -0.048, -0.002,  0.282},
  {-0.675, -0.488, -0.490, -0.337, -0.277, -0.182, -0.008,  0.128,  0.228,  0.322,  0.527},
  {-0.667, -0.527, -0.258, -0.008,  0.139,  0.246,  0.367,  0.473,  0.473,  0.500,  0.667},
  {-0.667, -0.508, -0.225,  0.309,  0.696,  0.895,  0.696,  0.586,  0.461,  0.508,  0.667},
  {-0.667, -0.500, -0.171,  0.226,  0.367,  0.246,  0.367,  0.473,  0.527,  0.527,  0.667},
  {-0.527, -0.381, -0.228,  0.128,  0.277,  0.182,  0.277,  0.254,  0.391,  0.382,  0.392},
  {-0.282, -0.118, -0.000,  0.228,  0.333,  0.400,  0.377,  0.328, -0.021, -0.031, -0.030},
  {-0.159, -0.000,  0.118,  0.381,  0.369,  0.320,  0.333,  0.258, -0.031, -0.321, -0.321},
  { 0.000,  0.159,  0.282,  0.527,  0.378,  0.000,  0.000, -0.079, -0.223, -0.321, -0.895},
};

// Kd Adjustment Table
static const float Fuzzy_Table_Kd[11][11] = {
  { 0.000, -0.157, -0.282, -0.573, -0.881, -0.895, -0.881, -0.551, -0.278, -0.147,  0.333},
  { 0.159,  0.002, -0.129, -0.461, -0.731, -0.726, -0.718, -0.512, -0.246, -0.153,  0.174},
  { 0.206,  0.014, -0.146, -0.482, -0.731, -0.692, -0.607, -0.485, -0.200, -0.161,  0.127},
  { 0.081, -0.083, -0.207, -0.463, -0.676, -0.669, -0.474, -0.308, -0.238, -0.158,  0.046},
  { 0.000, -0.165, -0.088, -0.089, -0.021, -0.234, -0.029,  0.104,  0.002, -0.165,  0.000},
  { 0.000, -0.157, -0.021,  0.378,  0.527,  0.333,  0.527,  0.378, -0.021, -0.157,  0.000},
  { 0.000, -0.138,  0.044,  0.200,  0.293,  0.140,  0.293,  0.200,  0.044, -0.138,  0.000},
  { 0.139,  0.085,  0.108,  0.062,  0.153,  0.139,  0.153,  0.140,  0.188,  0.195,  0.139},
  { 0.520,  0.209,  0.124,  0.292,  0.389,  0.384,  0.389,  0.299,  0.336,  0.386,  0.392},
  { 0.887,  0.261,  0.225,  0.349,  0.500,  0.508,  0.473,  0.335,  0.336,  0.322,  0.286},
  { 0.895,  0.726,  0.692,  0.669,  0.667,  0.667,  0.473,  0.288,  0.206,  0.159,  0.000},
};
/* ================= Copy End ================= */

/* ================================================================
 * 【日志缓冲函数】
 * ================================================================ */

void add_log(uint8_t type, uint8_t* data, uint8_t len, float value)
{
    if (log_index >= LOG_BUFFER_SIZE) {
        log_index = 0;
    }
    
    log_buffer[log_index].type = type;
    memcpy(log_buffer[log_index].data, data, len);
    log_buffer[log_index].len = len;
    log_buffer[log_index].value = value;
    log_buffer[log_index].timestamp = rt_tick_get();
    
    log_index++;
}

void show_recent_logs(int count)
{
    if (count > LOG_BUFFER_SIZE) count = LOG_BUFFER_SIZE;
    if (count > log_index) count = log_index;
    
    if (count == 0) {
        rt_kprintf(" No logs\n\n");
        return;
    }
    
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                     Recent Communication Logs (%d num)                 ║\n", count);
    rt_kprintf("╚════════════════════════════════════════════════════════════════════════╝\n\n");
    
    rt_kprintf("| # | type | Raw Data (HEX)                              | Value       |\n");
    rt_kprintf("|---|------|-------------------------------------------|----------|\n");
    
    int start_idx = (log_index >= count) ? (log_index - count) : 0;
    
    for (int i = 0; i < count; i++) {
        int idx = (start_idx + i) % LOG_BUFFER_SIZE;
        LogEntry_t* log = &log_buffer[idx];
        
        const char* type_str = (log->type == 0) ? "RX" : (log->type == 1) ? "TX" : "ERR";
        
        rt_kprintf("| %d | %s | ", i + 1, type_str);
        
        for (uint8_t j = 0; j < log->len; j++) {
            rt_kprintf("%02X ", log->data[j]);
        }
        
        int hex_count = log->len * 3;
        for (int j = hex_count; j < 42; j++) {
            rt_kprintf(" ");
        }
        
        int val_int = (int)log->value;
        int val_dec = (int)((log->value - val_int) * 100);
        if (val_dec < 0) val_dec = -val_dec;
        
        rt_kprintf("| %d.%02d    |\n", val_int, val_dec);
    }
    
    rt_kprintf("|---|------|-------------------------------------------|----------|\n\n");
}

void show_log_stats(void)
{
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                      日志统计信息                                      ║\n");
    rt_kprintf("╚════════════════════════════════════════════════════════════════════════╝\n\n");
    
    uint32_t rx_count = 0, tx_count = 0, err_count = 0;
    float min_val = 999999, max_val = -999999;
    float sum_val = 0;
    
    int total_logs = (log_index >= LOG_BUFFER_SIZE) ? LOG_BUFFER_SIZE : log_index;
    
    for (int i = 0; i < total_logs; i++) {
        LogEntry_t* log = &log_buffer[i];
        
        if (log->type == 0) rx_count++;
        else if (log->type == 1) tx_count++;
        else err_count++;
        
        if (log->value < min_val) min_val = log->value;
        if (log->value > max_val) max_val = log->value;
        sum_val += log->value;
    }
    
    rt_kprintf(" 日志数量:\n");
    rt_kprintf("  总记录数:      %d\n", total_logs);
    rt_kprintf("  接收(RX):   %d\n", rx_count);
    rt_kprintf("  发送(TX):   %d\n", tx_count);
    rt_kprintf("  错误(ERR):  %d\n\n", err_count);
    
    if (total_logs > 0) {
        rt_kprintf("?? 数值统计:\n");
        int min_int = (int)min_val, min_dec = (int)((min_val - min_int) * 100);
        if (min_dec < 0) min_dec = -min_dec;
        rt_kprintf("  最小值:     %d.%02d\n", min_int, min_dec);
        
        int max_int = (int)max_val, max_dec = (int)((max_val - max_int) * 100);
        if (max_dec < 0) max_dec = -max_dec;
        rt_kprintf("  最大值:     %d.%02d\n", max_int, max_dec);
        
        float avg = sum_val / total_logs;
        int avg_int = (int)avg, avg_dec = (int)((avg - avg_int) * 100);
        if (avg_dec < 0) avg_dec = -avg_dec;
        rt_kprintf("  平均值:     %d.%02d\n\n", avg_int, avg_dec);
    }
}

void clear_logs(void)
{
    memset(log_buffer, 0, sizeof(log_buffer));
    log_index = 0;
    rt_kprintf("? 日志已清空\n\n");
}

void print_hex_data(const char* name, uint8_t* data, uint8_t len)
{
    rt_kprintf("%s [%d bytes]: ", name, len);
    for (uint8_t i = 0; i < len; i++) {
        rt_kprintf("%02X ", data[i]);
    }
    rt_kprintf("\n");
}

void update_com_stats(float output)
{
    com_stats.total_tx++;
    
    if (com_stats.total_tx == 1) {
        com_stats.min_output = output;
        com_stats.max_output = output;
    } else {
        if (output < com_stats.min_output) {
            com_stats.min_output = output;
        }
        if (output > com_stats.max_output) {
            com_stats.max_output = output;
        }
    }
    
    output_sum += output;
    com_stats.avg_output = output_sum / com_stats.total_tx; 
}

void print_com_stats(void)
{
    rt_kprintf("\n");
    rt_kprintf("╔════════════════════════════════════════════════════════╗\n");
    rt_kprintf("║                 通讯统计信息                          ║\n");
    rt_kprintf("╚════════════════════════════════════════════════════════╝\n");
    
    rt_kprintf("?? 通讯统计:\n");
    rt_kprintf("  总接收帧数:        %d\n", com_stats.total_rx);
    rt_kprintf("  总发送帧数:      %d\n", com_stats.total_tx);
    rt_kprintf("  错误帧数:        %d\n", com_stats.error_count);
    
    if (com_stats.total_tx > 0) {
        rt_kprintf("  接收率:          %.1f%%\n", 100.0f * (com_stats.total_tx - com_stats.error_count) / com_stats.total_tx);
    }
    
    rt_kprintf("\n?? 输出数据统计:\n");
    rt_kprintf("  最小值:          %.2f\n", com_stats.min_output);
    rt_kprintf("  最大值:           %.2f\n", com_stats.max_output);
    rt_kprintf("  平均值:          %.2f\n", com_stats.avg_output);
    
    rt_kprintf("\n");
}

void reset_com_stats(void)
{
    com_stats.total_rx = 0;
    com_stats.total_tx = 0;
    com_stats.error_count = 0;
    com_stats.min_output = 0;
    com_stats.max_output = 0;
    com_stats.avg_output = 0;
    output_sum = 0;
    
    rt_kprintf("? 通讯统计已重置\n");
}

void reset_pid_state(void)
{
    integral_sum = 0.0f;
    last_error = 0.0f;
    rt_kprintf("? PID 状态已重置 (E=0, I=0)\n");
}
MSH_CMD_EXPORT(reset_pid_state, Reset PID state);

/* ================================================================
 * 【UART3 中断回调函数】 - 【11x11 双线性插值 & 智能抗饱和】
 * ================================================================ */

void PID_UART3_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t head = rx3_buf[0];

    // ============================================================
    // Case A: PID Control Command (0xA5) - 10 byte frame
    // ============================================================
    if (head == 0xA5 && rx3_buf[9] == 0x5A) 
    {
        MatlabRxFrame_t *rx_frame = (MatlabRxFrame_t*)rx3_buf;
        float target = rx_frame->target;
        float current = rx_frame->current;

        // --------------------------------------------------------
        // 1. Calculate Error & Error Change (EC)
        // --------------------------------------------------------
        float error = target - current;
        
        // 计算误差变化率 EC
        float ec = (error - last_error) / PID_TS; 

        // --------------------------------------------------------
        // 2. Fuzzy Logic Adjustment (Kp, Ki, & Kd) - 全参数线性插值
        // --------------------------------------------------------
        float current_kp = g_pid_kp;
        float current_ki = g_pid_ki;
        float current_kd = g_pid_kd;

        if (g_use_fuzzy == 1)
        {
            // (1) 量化输入
            float E_in  = error * g_fuzzy_Ke;
            float EC_in = ec    * g_fuzzy_Kec;

            // (2) 坐标映射 (Mapping to Index 0.0 ~ 10.0)
            float row_f = (E_in  + 3.0f) / 6.0f * (float)(FUZZY_TABLE_SIZE - 1);
            float col_f = (EC_in + 3.0f) / 6.0f * (float)(FUZZY_TABLE_SIZE - 1);

            // 限制范围 (Clamp)
            float max_idx = (float)(FUZZY_TABLE_SIZE - 1);
            if (row_f < 0.0f) row_f = 0.0f; else if (row_f > max_idx) row_f = max_idx;
            if (col_f < 0.0f) col_f = 0.0f; else if (col_f > max_idx) col_f = max_idx;

            // (3) 获取四个临近点的整数索引
            int r0 = (int)row_f;
            int c0 = (int)col_f;
            int r1 = (r0 < FUZZY_TABLE_SIZE - 1) ? r0 + 1 : r0;
            int c1 = (c0 < FUZZY_TABLE_SIZE - 1) ? c0 + 1 : c0;

            // (4) 计算权重 (小数部分)
            float r_rate = row_f - (float)r0;
            float c_rate = col_f - (float)c0;

            // =========================
            // 插值计算 Kp
            // =========================
            float kp_00 = Fuzzy_Table_Kp[r0][c0];
            float kp_01 = Fuzzy_Table_Kp[r0][c1];
            float kp_10 = Fuzzy_Table_Kp[r1][c0];
            float kp_11 = Fuzzy_Table_Kp[r1][c1];

            float kp_interp_r0 = kp_00 * (1.0f - c_rate) + kp_01 * c_rate;
            float kp_interp_r1 = kp_10 * (1.0f - c_rate) + kp_11 * c_rate;
            float kp_final_val = kp_interp_r0 * (1.0f - r_rate) + kp_interp_r1 * r_rate;

            float delta_kp = kp_final_val * g_fuzzy_Ku_p;

            // =========================
            // 插值计算 Ki
            // =========================
            float ki_00 = Fuzzy_Table_Ki[r0][c0];
            float ki_01 = Fuzzy_Table_Ki[r0][c1];
            float ki_10 = Fuzzy_Table_Ki[r1][c0];
            float ki_11 = Fuzzy_Table_Ki[r1][c1];

            float ki_interp_r0 = ki_00 * (1.0f - c_rate) + ki_01 * c_rate;
            float ki_interp_r1 = ki_10 * (1.0f - c_rate) + ki_11 * c_rate;
            float ki_final_val = ki_interp_r0 * (1.0f - r_rate) + ki_interp_r1 * r_rate;

            float delta_ki = ki_final_val * g_fuzzy_Ku_i;

            // =========================
            // 插值计算 Kd (【新增补全】)
            // =========================
            // 务必确保你的文件头部已经复制了 Fuzzy_Table_Kd 数组！
            float kd_00 = Fuzzy_Table_Kd[r0][c0];
            float kd_01 = Fuzzy_Table_Kd[r0][c1];
            float kd_10 = Fuzzy_Table_Kd[r1][c0];
            float kd_11 = Fuzzy_Table_Kd[r1][c1];

            float kd_interp_r0 = kd_00 * (1.0f - c_rate) + kd_01 * c_rate;
            float kd_interp_r1 = kd_10 * (1.0f - c_rate) + kd_11 * c_rate;
            float kd_final_val = kd_interp_r0 * (1.0f - r_rate) + kd_interp_r1 * r_rate;

            float delta_kd = kd_final_val * g_fuzzy_Ku_d;

            // (5) 应用参数 (Kp, Ki, Kd)
            current_kp += delta_kp;
            current_ki += delta_ki;
            current_kd += delta_kd; // 【新增】应用 Kd 调节
            
            // 安全保护
            if (current_kp < 0.0f) current_kp = 0.0f;
            if (current_ki < 0.0f) current_ki = 0.0f;
            if (current_kd < 0.0f) current_kd = 0.0f; // 【新增】防止 Kd 变负

            // (6) 记录调试数据
            debug_row = r0; 
            debug_col = c0;
            debug_delta_kp = delta_kp;
            debug_delta_ki = delta_ki;
        }

        // --------------------------------------------------------
        // 3. Smart Anti-windup (智能积分抗饱和)
        // --------------------------------------------------------
        
        // A. 预计算 P 和 D 项
        float p_out = current_kp * error;
        float d_out = current_kd * (error - last_error) / PID_TS;
        
        // B. 计算当前试图增加的积分量
        float i_inc = current_ki * error * PID_TS;
        
        // C. 预测总输出
        float future_i = integral_sum + i_inc;
        float future_total = p_out + future_i + d_out;
        
        // D. 钳位判断
        int allow_integration = 1;
        
        if (future_total > 1000.0f) {
            if (i_inc > 0.0f) allow_integration = 0; 
        }
        else if (future_total < 0.0f) {
            if (i_inc < 0.0f) allow_integration = 0; 
        }
        
        // E. 执行积分累加
        if (allow_integration) {
            integral_sum += i_inc;
        }
        
        // F. 积分项硬限幅
        if (integral_sum > 1000.0f) integral_sum = 1000.0f;
        else if (integral_sum < -1000.0f) integral_sum = -1000.0f;

        // --------------------------------------------------------
        // 4. Calculate Final Output
        // --------------------------------------------------------
        float i_out = integral_sum;
        float total_out = p_out + i_out + d_out;

        // 5. Store error for next derivative
        last_error = error;
        
        // --------------------------------------------------------
        // 5. Output limit
        // --------------------------------------------------------
        if (total_out > 1000.0f) total_out = 1000.0f;
        else if (total_out < 0.0f) total_out = 0.0f;

        // Build reply frame
        MatlabTxFrame_t tx_frame;
        tx_frame.header = 0xA5;
        tx_frame.output = total_out; 
        tx_frame.tail   = 0x5A;
        
        // Add log
        add_log(0, rx3_buf, 10, target);
        add_log(1, (uint8_t*)&tx_frame, sizeof(MatlabTxFrame_t), current_ki); 
        
        // Update statistics
        update_com_stats(total_out);
        com_stats.total_rx++;
        
        // Send reply
        HAL_UART_Transmit(&huart3, (uint8_t*)&tx_frame, sizeof(MatlabTxFrame_t), 10);
    }
    // ============================================================
    // Case B: Parameter Update Command (0xB6) - 14 byte frame
    // ============================================================
    else if (head == 0xB6 && rx3_buf[13] == 0x5A)
    {
        MatlabParamFrame_t *param_frame = (MatlabParamFrame_t*)rx3_buf;
        
        float new_kp = param_frame->new_kp;
        float new_ki = param_frame->new_ki;
        float new_kd = param_frame->new_kd;
        
        g_pid_kp = new_kp;
        g_pid_ki = new_ki;
        g_pid_kd = new_kd;
        
        // Reset integral state
        integral_sum = 0.0f; 
        last_error = 0.0f;

        add_log(0, rx3_buf, 14, new_kp);
        com_stats.total_rx++;
        
        uint8_t ack_frame[3] = {0xB6, 0xAA, 0x5A};
        HAL_UART_Transmit(&huart3, ack_frame, 3, 10);
    }
    // ============================================================
    // Case C: Checksum error
    // ============================================================
    else
    {
        rt_kprintf("ERROR: Frame check failed (0x%02X)\n", head);
        add_log(2, rx3_buf, 14, 0);
        com_stats.error_count++;
    }

    // Clear overflow flag and restart reception
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    HAL_UART_Receive_IT(&huart3, rx3_buf, 14);
}
/* ================================================================
 * 【Fuzzy PID 测试函数 (保留供仿真用)】
 * ================================================================ */

void print_float(const char* tag, float val)
{
    int integer = (int)val;
    int decimal = (int)((val - integer) * 1000);
    if (decimal < 0) decimal = -decimal;
    rt_kprintf("%s:  %d.%03d\n", tag, integer, decimal);
}

void pid_sim(void) 
{
    rt_kprintf("Start Fuzzy PID Simulation...\n");
    struct PID **pid_vector = fuzzy_pid_vector_init(fuzzy_pid_params, 2.0f, 4, 1, 0, mf_params, rule_base, DOF);
    
    if (pid_vector == NULL) {
        rt_kprintf("Error:  Malloc failed!\n");
        return;
    }

    int control_id = 5; 
    float real = 0;     
    float idea = max_error * 0.9f; 
    bool direct[DOF] = {true, false, false, false, true, true};

    for (int j = 0; j < 1000; ++j) {
        int out = fuzzy_pid_motor_pwd_output(real, idea, direct[control_id], pid_vector[control_id]);
        real += (float)(out - middle_pwm_output) / (float)middle_pwm_output * (float)max_error * 0.1f;
        
        int r_int = (int)real;
        int r_dec = (int)((real - r_int) * 1000);
        if(r_dec < 0) r_dec = -r_dec;

        rt_kprintf("Step %d:  Out=%d, Real=%d.%03d\n", j, out, r_int, r_dec);
        rt_thread_mdelay(20); 
    }

    delete_pid_vector(pid_vector, DOF);
    rt_kprintf("Simulation Finished.\n");
}
MSH_CMD_EXPORT(pid_sim, Run Fuzzy PID Simulation);

void pid_test(void)
{
    rt_kprintf("Starting PID + LoRa Manual Packing Test...\n");
    struct PID **pid_vector = fuzzy_pid_vector_init(fuzzy_pid_params, 2.0f, 4, 1, 0, mf_params, rule_base, DOF);
    if (! pid_vector) return;

    int control_id = 5; 
    float real = 20.0f;
    float idea = max_error * 0.9f; 
    bool direct[DOF] = {true, false, false, false, true, true};
    static uint32_t global_seq = 0; 
    uint8_t tx_buf[10]; 

    for (int j = 0; j < 2000; ++j) {
        int out = fuzzy_pid_motor_pwd_output(real, idea, direct[control_id], pid_vector[control_id]);
        real += 0.01f; 
        if (real > 30.0f) real = 20.0f;

        if (j % 50 == 0) {
            tx_buf[0] = 0xAA;
            tx_buf[1] = 0x01;
            memcpy(&tx_buf[2], &real, 4);
            tx_buf[6] = (uint8_t)(global_seq & 0xFF);
            tx_buf[7] = (uint8_t)((global_seq >> 8) & 0xFF);
            tx_buf[8] = (uint8_t)((global_seq >> 16) & 0xFF);
            tx_buf[9] = (uint8_t)((global_seq >> 24) & 0xFF);

            int r_int = (int)real;
            int r_dec = (int)((real - r_int) * 100);
            if(r_dec<0) r_dec = -r_dec;
            rt_kprintf("[TX] Seq:%d | Temp:%d.%02d\n", global_seq, r_int, r_dec);

            LoRa_Send_Data(tx_buf, 10);
            global_seq++;
        }
        rt_thread_mdelay(20); 
    }

    delete_pid_vector(pid_vector, DOF);
    rt_kprintf("Test Finished.\n");
}
MSH_CMD_EXPORT(pid_test, Run PID Manual Pack);

/* ================================================================
 * 【MATLAB HIL 模式控制】
 * ================================================================ */

void pid_matlab(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: pid_matlab [0/1]\n");
        rt_kprintf("  pid_matlab 1  - Start MATLAB HIL mode\n");
        rt_kprintf("  pid_matlab 0  - Stop MATLAB HIL mode\n");
        return;
    }

    int enable = atoi(argv[1]);

    if (enable) {
        is_lora_enable = 0;
        rt_thread_mdelay(50);
        
        reset_pid_state();
        clear_logs();
        
        HAL_UART_AbortReceive(&huart3);
        __HAL_UART_FLUSH_DRREGISTER(&huart3);
        __HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_RXNE | UART_FLAG_ORE | 
                                       UART_FLAG_IDLE | UART_FLAG_TC);
        memset(rx3_buf, 0, sizeof(rx3_buf));
        
        reset_com_stats();
        
        HAL_StatusTypeDef status = HAL_UART_Receive_IT(&huart3, rx3_buf, 14);
        
        if (status == HAL_OK) {
            is_matlab_mode = 1;
            rt_kprintf("\n╔════════════════════════════════════╗\n");
            rt_kprintf("║   MATLAB HIL Mode STARTED         ║\n");
            rt_kprintf("╚════════════════════════════════════╝\n");
        } else {
            rt_kprintf("[ERROR] UART3 Init Failed (code %d)\n", status);
            is_lora_enable = 1;
        }
        
    } else {
        HAL_UART_AbortReceive_IT(&huart3);
        rt_thread_mdelay(10);
        
        memset(rx3_buf, 0, sizeof(rx3_buf));
        __HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_RXNE | UART_FLAG_ORE);
        
        is_matlab_mode = 0;
        is_lora_enable = 1;
        
        print_com_stats();
        rt_kprintf("\n[System] MATLAB HIL Mode STOPPED.\n");
    }
}
MSH_CMD_EXPORT(pid_matlab, Start/Stop MATLAB HIL Mode);

/* ================================================================
 * 【测试和统计命令】
 * ================================================================ */

void test_uart3(void)
{
    const char* msg = "Hello MATLAB!\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100);
    rt_kprintf("Test message sent to UART3\n");
}
MSH_CMD_EXPORT(test_uart3, Test UART3 TX);

void com_stat_cmd(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: com_stat [show/reset]\n");
        return;
    }
    
    if (strcmp(argv[1], "show") == 0) {
        print_com_stats();
    } else if (strcmp(argv[1], "reset") == 0) {
        reset_com_stats();
    }
}
MSH_CMD_EXPORT(com_stat_cmd, Show/reset communication statistics);

/* ================================================================
 * 【日志查看命令】
 * ================================================================ */

void log_show(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: log_show [count/all/stat/clear]\n");
        return;
    }
    
    if (strcmp(argv[1], "all") == 0) {
        show_recent_logs(LOG_BUFFER_SIZE);
    }
    else if (strcmp(argv[1], "stat") == 0) {
        show_log_stats();
    }
    else if (strcmp(argv[1], "clear") == 0) {
        clear_logs();
    }
    else {
        int count = atoi(argv[1]);
        show_recent_logs(count);
    }
}
MSH_CMD_EXPORT(log_show, Show communication logs);

void log_stat(void)
{
    show_log_stats();
}
MSH_CMD_EXPORT(log_stat, Show log statistics);

void log_clear(void)
{
    clear_logs();
}
MSH_CMD_EXPORT(log_clear, Clear all logs);

/* ================================================================
 * 【新增 FinSH 命令：动态控制模糊参数】
 * ================================================================ */
void fuzzy_ctrl(int argc, char **argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: fuzzy_ctrl [0/1] [Ku_p] [Ku_i] [Ke] [Kec]\n");
        rt_kprintf("  Current: Mode=%d, Ku_p=%.3f, Ku_i=%.3f, Ke=%.3f, Kec=%.3f\n", 
                   g_use_fuzzy, g_fuzzy_Ku_p, g_fuzzy_Ku_i, g_fuzzy_Ke, g_fuzzy_Kec);
        
        // 打印调试信息，确认插值逻辑是否在工作
        int d_Kp_int = (int)debug_delta_kp;
        int d_Kp_dec = (int)((debug_delta_kp - d_Kp_int)*1000); if(d_Kp_dec<0) d_Kp_dec = -d_Kp_dec;
        
        int d_Ki_int = (int)debug_delta_ki;
        int d_Ki_dec = (int)((debug_delta_ki - d_Ki_int)*1000); if(d_Ki_dec<0) d_Ki_dec = -d_Ki_dec;

        rt_kprintf("[Debug] Row:%d, Col:%d | DeltaKp:%d.%03d, DeltaKi:%d.%03d\n", 
                   debug_row, debug_col, d_Kp_int, d_Kp_dec, d_Ki_int, d_Ki_dec);
        return;
    }

    int mode = atoi(argv[1]);
    g_use_fuzzy = (mode == 1) ? 1 : 0;
    
    if (argc >= 3) g_fuzzy_Ku_p = atof(argv[2]);
    if (argc >= 4) g_fuzzy_Ku_i = atof(argv[3]);
    if (argc >= 5) g_fuzzy_Ke   = atof(argv[4]);
    if (argc >= 6) g_fuzzy_Kec  = atof(argv[5]);

    rt_kprintf("Set Fuzzy Mode: %d (Ku_p:%.3f, Ku_i:%.3f, Ke:%.3f)\n", 
               g_use_fuzzy, g_fuzzy_Ku_p, g_fuzzy_Ku_i, g_fuzzy_Ke);
}
MSH_CMD_EXPORT(fuzzy_ctrl, Switch Fuzzy PID Mode & Params);
