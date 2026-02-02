/*
 * app_motor_ctrl.h
 * 步进电机控制线程头文件
 * 
 * 功能：
 * 1. PID温度控制
 * 2. 步进电机状态管理
 * 3. 硬件在环仿真支持
 */

#ifndef _APP_MOTOR_CTRL_H_
#define _APP_MOTOR_CTRL_H_

#include <stdint.h>

// ==========================================
// 电机状态定义
// ==========================================
typedef enum {
    MOTOR_STOP    = 0,  // 停止
    MOTOR_FORWARD = 1,  // 正转 (制冷)
    MOTOR_REVERSE = 2,  // 反转 (制热)
    MOTOR_FAULT   = 3   // 故障
} motor_state_t;

// ==========================================
// 全局变量声明 (外部可访问)
// ==========================================
extern volatile uint8_t g_motor_state;      // 电机当前状态
extern volatile int32_t g_motor_position;   // 电机位置 (累计步数)
extern volatile float   g_pid_output;       // PID输出值 (-100 ~ +100)

// ==========================================
// 函数声明
// ==========================================

/**
 * @brief 初始化并启动电机控制线程
 * @return 0: 成功, -1: 失败
 */
int motor_ctrl_init(void);

/**
 * @brief 使能/禁用自动控制
 * @param enable 1: 使能, 0: 禁用
 */
void motor_set_auto_enable(uint8_t enable);

/**
 * @brief 手动控制电机移动
 * @param steps 步数 (正数: 正转, 负数: 反转)
 */
void motor_manual_move(int32_t steps);

/**
 * @brief 设置PID参数
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 */
void motor_set_pid(float kp, float ki, float kd);

/**
 * @brief 复位电机位置
 */
void motor_reset_position(void);

/**
 * @brief 获取电机状态字符串
 * @param state 电机状态枚举值
 * @return 状态描述字符串
 */
const char* motor_get_state_string(motor_state_t state);

#endif // _APP_MOTOR_CTRL_H_
