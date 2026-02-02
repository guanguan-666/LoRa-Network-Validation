#ifndef __APP_PID_TEST_H__
#define __APP_PID_TEST_H__

#include <stdint.h>
#include <stdbool.h>

/* ================================================================
 * 【数据结构定义】
 * ================================================================ */

#pragma pack(push, 1)

/**
 * @brief LoRa 数据包
 * 用于LoRa通讯时的数据包格式
 */
typedef struct {
    uint8_t  head;      // 帧头
    uint8_t  dev_id;    // 设备 ID
    float    temp;      // 温度值
    uint32_t seq;       // 序列号
} LoraPacket_t;

/**
 * @brief MATLAB 接收帧（PID 控制指令）
 * 帧格式: [0xA5] [target:4字节] [current:4字节] [0x5A]
 * 总大小: 10 字节
 * 
 * MATLAB 周期性发送此帧给 MCU，MCU 根据目标值和当前值计算 PID 输出
 */
typedef struct {
    uint8_t header;     // 帧头 (0xA5)
    float target;       // 目标值 (例如目标温度)
    float current;      // 当前值 (例如当前温度)
    uint8_t tail;       // 帧尾 (0x5A)
} MatlabRxFrame_t;

/**
 * @brief MATLAB 参数帧（PID 参数更新）
 * 帧格式: [0xB6] [Kp:4字节] [Ki:4字节] [Kd:4字节] [0x5A]
 * 总大小: 14 字节
 * 
 * MATLAB 在开始优化或参数更新时发送此帧，MCU 更新 PID 参数
 */
typedef struct {
    uint8_t header;     // 帧头 (0xB6)
    float   new_kp;     // 新的 Kp 值
    float   new_ki;     // 新的 Ki 值
    float   new_kd;     // 新的 Kd 值
    uint8_t tail;       // 帧尾 (0x5A)
} MatlabParamFrame_t;

/**
 * @brief MATLAB 发送帧（PID 输出）
 * 帧格式: [0xA5] [output:4字节] [0x5A]
 * 总大小: 6 字节
 * 
 * MCU 计算完 PID 后，发送此帧给 MATLAB，包含 PID 输出值
 */
typedef struct {
    uint8_t header;     // 帧头 (0xA5)
    float   output;     // PID 输出值
    uint8_t tail;       // 帧尾 (0x5A)
} MatlabTxFrame_t;

#pragma pack(pop)

/* ================================================================
 * 【通讯统计结构体】
 * ================================================================ */

/**
 * @brief 通讯统计信息
 * 用于记录 UART 通讯的各类统计数据
 */
typedef struct {
    uint32_t total_rx;      // 总接收帧数
    uint32_t total_tx;      // 总发送帧数
    uint32_t error_count;   // 错误帧数 (校验失败)
    float min_output;       // 最小输出值
    float max_output;       // 最大输出值
    float avg_output;       // 平均输出值
} ComStats_t;

/* ================================================================
 * 【日志缓冲结构体】
 * ================================================================ */

/**
 * @brief 单条日志条目
 * 用于调试和分析通讯过程
 */
typedef struct {
    uint8_t type;           // 0: RX (接收), 1: TX (发送), 2: ERROR (错误)
    uint8_t data[14];       // 原始数据 (最大 14 字节)
    uint8_t len;            // 实际数据长度
    float value;            // 解析后的关键值 (Target/Current/Output/Kp)
    uint32_t timestamp;     // 时间戳 (从 MCU 启动算起)
} LogEntry_t;

/* ================================================================
 * 【全局变量声明】
 * ================================================================ */

extern volatile float target_temperature;   // 目标温度
extern volatile float current_temperature;  // 当前温度
extern volatile float pid_out;              // PID 输出值
extern volatile uint8_t motor_state;        // 电机状态
extern volatile uint8_t is_matlab_mode;     // 是否在 MATLAB HIL 模式
extern uint8_t rx3_buf[20];                 // UART3 接收缓冲区
extern volatile float g_pid_kp;             // PID 比例系数
extern volatile float g_pid_ki;             // PID 积分系数
extern volatile float g_pid_kd;             // PID 微分系数

/* ================================================================
 * 【日志打印函数】
 * ================================================================ */

/**
 * @brief 打印 HEX 格式的数据
 * @param name: 数据的名称标签
 * @param data: 数据指针
 * @param len: 数据长度
 */
void print_hex_data(const char* name, uint8_t* data, uint8_t len);

/**
 * @brief 打印接收到的帧数据（调试用）
 * @param rx_buf: 接收缓冲区
 * @param len: 数据长度
 * @param frame_type: 帧类型 (0xA5 或 0xB6)
 */
void print_rx_frame(uint8_t* rx_buf, uint8_t len, uint8_t frame_type);

/**
 * @brief 打印发送的帧数据（调试用）
 * @param tx_buf: 发送缓冲区
 * @param len: 数据长度
 */
void print_tx_frame(uint8_t* tx_buf, uint8_t len);

/**
 * @brief 打印错误帧信息
 * @param rx_buf: 接收缓冲区
 * @param len: 数据长度
 */
void print_error_frame(uint8_t* rx_buf, uint8_t len);

/**
 * @brief 更新通讯统计信息
 * @param output: 当前的 PID 输出值
 */
void update_com_stats(float output);

/**
 * @brief 打印通讯统计信息（console 输出）
 */
void print_com_stats(void);

/**
 * @brief 重置统计信息
 */
void reset_com_stats(void);

/* ================================================================
 * 【日志缓冲函数】
 * ================================================================ */

/**
 * @brief 添加一条日志到缓冲区
 * @param type: 日志类型 (0=RX, 1=TX, 2=ERROR)
 * @param data: 原始数据指针
 * @param len: 数据长度
 * @param value: 解析后的值
 */
void add_log(uint8_t type, uint8_t* data, uint8_t len, float value);

/**
 * @brief 显示最近的 N 条日志
 * @param count: 要显示的日志条数
 */
void show_recent_logs(int count);

/**
 * @brief 显示日志统计信息
 */
void show_log_stats(void);

/**
 * @brief 清空所有日志
 */
void clear_logs(void);

/* ================================================================
 * 【串口中断回调函数】
 * ================================================================ */

/**
 * @brief UART3 接收完成中断回调
 * 
 * 此函数处理来自 MATLAB 的两种帧：
 * 
 * 1. 0xA5 控制帧（10字节）：
 *    - MATLAB 发送目标值和当前值
 *    - MCU 计算 PID 输出并回复
 * 
 * 2. 0xB6 参数帧（14字节）：
 *    - MATLAB 发送新的 PID 参数 (Kp, Ki, Kd)
 *    - MCU 更新参数并重置积分状态
 * 
 * @param huart: UART 句柄指针
 */
void PID_UART3_RxCpltCallback(UART_HandleTypeDef *huart);

/* ================================================================
 * 【命令函数】
 * ================================================================ */

/**
 * @brief Fuzzy PID 仿真测试
 */
void pid_sim(void);

/**
 * @brief PID + LoRa 手动打包测试
 */
void pid_test(void);

/**
 * @brief MATLAB HIL 模式启动/停止
 * @param argc: 参数个数
 * @param argv: 参数数组 (argv[1] = "0"停止 或 "1"启动)
 */
void pid_matlab(int argc, char **argv);

/**
 * @brief UART3 测试 - 发送测试消息
 */
void test_uart3(void);

/**
 * @brief 通讯统计命令处理
 * @param argc: 参数个数
 * @param argv: 参数数组 (argv[1] = "show" 或 "reset")
 */
void com_stat_cmd(int argc, char **argv);

/**
 * @brief 日志显示命令处理
 * @param argc: 参数个数
 * @param argv: 参数数组
 *   - log_show [count] : 显示最近 count 条日志
 *   - log_show all     : 显示所有日志
 *   - log_show stat    : 显示统计信息
 *   - log_show clear   : 清空日志
 */
void log_show(int argc, char **argv);

/**
 * @brief 显示日志统计信息
 */
void log_stat(void);

/**
 * @brief 清空日志
 */
void log_clear(void);

/**
 * @brief 重置 PID 状态
 * 清零积分累计和上一次误差
 */
void reset_pid_state(void);

#endif /* __APP_PID_TEST_H__ */
