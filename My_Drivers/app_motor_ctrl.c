/*
 * app_motor_ctrl.c
 * 步进电机控制线程 - 硬件在环仿真
 */

#include <rtthread.h>
#include "app_motor_ctrl.h"
#include "app_virtual_temp.h"
#include <stdlib.h> 
// ==========================================
// 全局变量
// ==========================================
volatile uint8_t g_motor_state = MOTOR_STOP;  // 电机状态
volatile int32_t g_motor_position = 0;        // 电机位置(步数)
volatile float g_pid_output = 0.0f;           // PID输出

// ==========================================
// 内部变量
// ==========================================
static uint8_t motor_enable = 0;  // 电机使能标志
static float kp = 2.0f, ki = 0.1f, kd = 0.5f;  // PID参数
static float integral = 0.0f, last_error = 0.0f;

/**
 * @brief PID控制器
 */
static float pid_calculate(float current, float target) {
    float error = target - current;
    
    // 积分项 (限幅防止饱和)
    integral += error;
    if (integral > 100.0f) integral = 100.0f;
    if (integral < -100.0f) integral = -100.0f;
    
    // 微分项
    float derivative = error - last_error;
    last_error = error;
    
    // PID计算
    float output = kp * error + ki * integral + kd * derivative;
    
    // 输出限幅 (-100 ~ +100)
    if (output > 100.0f) output = 100.0f;
    if (output < -100.0f) output = -100.0f;
    
    return output;
}

/**
 * @brief 控制线程主函数
 */
static void motor_ctrl_thread_entry(void *param) {
    rt_kprintf("[Motor] Control Thread Started (Finsh mode).\n");
    rt_kprintf("[Motor] Use 'motor_start' to enable auto control.\n");
    
    while (1) {
        if (motor_enable) {
            // 计算PID输出
            g_pid_output = pid_calculate(g_current_temp, g_target_temp);
            
            // 根据PID输出控制电机
            if (g_pid_output > 5.0f) {
                // 需要制冷 (正转)
                g_motor_state = MOTOR_FORWARD;
                g_motor_position += (int32_t)(g_pid_output / 10);
            } else if (g_pid_output < -5.0f) {
                // 需要制热 (反转)
                g_motor_state = MOTOR_REVERSE;
                g_motor_position += (int32_t)(g_pid_output / 10);
            } else {
                // 温度在范围内 (停止)
                g_motor_state = MOTOR_STOP;
            }
            
            // 打印控制状态 (每5秒)
            static int print_cnt = 0;
            if (++print_cnt >= 5) {
                rt_kprintf("[Motor] Temp: %.2f -> %.2f | PID: %.1f | State: %d | Pos: %ld\n",
                           g_current_temp, g_target_temp, g_pid_output, 
                           g_motor_state, g_motor_position);
                print_cnt = 0;
            }
        }
        
        rt_thread_mdelay(1000);  // 1秒控制周期
    }
}

/**
 * @brief 启动控制线程
 */
int motor_ctrl_init(void) {
    rt_thread_t tid;
    
    tid = rt_thread_create("motor",
                           motor_ctrl_thread_entry,
                           RT_NULL,
                           1024,
                           18,  // 优先级18
                           10);
    
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
        return 0;
    }
    
    return -1;
}

/**
 * @brief 使能/禁用自动控制
 */
void motor_set_auto_enable(uint8_t enable) {
    motor_enable = enable;
    
    if (enable) {
        rt_kprintf("[Motor] Auto control ENABLED.\n");
    } else {
        rt_kprintf("[Motor] Auto control DISABLED.\n");
        g_motor_state = MOTOR_STOP;
    }
}

/**
 * @brief 手动控制电机移动
 */
void motor_manual_move(int32_t steps) {
    if (motor_enable) {
        rt_kprintf("[Motor] Cannot manual move while auto control is ON.\n");
        rt_kprintf("[Motor] Use 'motor_stop' first.\n");
        return;
    }
    
    g_motor_position += steps;
    
    if (steps > 0) {
        g_motor_state = MOTOR_FORWARD;
        rt_kprintf("[Motor] Manual FORWARD %ld steps. Position: %ld\n", steps, g_motor_position);
    } else if (steps < 0) {
        g_motor_state = MOTOR_REVERSE;
        rt_kprintf("[Motor] Manual REVERSE %ld steps. Position: %ld\n", -steps, g_motor_position);
    }
    
    // 模拟运动后停止
    rt_thread_mdelay(100);
    g_motor_state = MOTOR_STOP;
}

/**
 * @brief 设置PID参数
 */
void motor_set_pid(float new_kp, float new_ki, float new_kd) {
    kp = new_kp;
    ki = new_ki;
    kd = new_kd;
    
    // 重置积分项，避免参数改变后的积分饱和
    integral = 0.0f;
    last_error = 0.0f;
    
    rt_kprintf("[Motor] PID updated: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
}

/**
 * @brief 复位电机位置
 */
void motor_reset_position(void) {
    g_motor_position = 0;
    integral = 0.0f;
    last_error = 0.0f;
    
    rt_kprintf("[Motor] Position reset to 0.\n");
}

/**
 * @brief 获取电机状态字符串
 */
const char* motor_get_state_string(motor_state_t state) {
    switch (state) {
        case MOTOR_STOP:    return "STOP";
        case MOTOR_FORWARD: return "FORWARD";
        case MOTOR_REVERSE: return "REVERSE";
        case MOTOR_FAULT:   return "FAULT";
        default:            return "UNKNOWN";
    }
}

// ==========================================
// 新增Finsh命令
// ==========================================
static void motor_reset(int argc, char **argv) {
    motor_reset_position();
}
MSH_CMD_EXPORT(motor_reset, Reset motor position to zero);

static void motor_status(int argc, char **argv) {
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("  Motor Control Status\n");
    rt_kprintf("========================================\n");
    rt_kprintf("Auto Control:   %s\n", motor_enable ? "ENABLED" : "DISABLED");
    rt_kprintf("Motor State:    %s\n", motor_get_state_string((motor_state_t)g_motor_state));
    rt_kprintf("Position:       %ld steps\n", g_motor_position);
    rt_kprintf("PID Output:     %.2f\n", g_pid_output);
    rt_kprintf("PID Params:     Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
    rt_kprintf("Current Temp:   %.2f°C\n", g_current_temp);
    rt_kprintf("Target Temp:    %.2f°C\n", g_target_temp);
    rt_kprintf("Temp Error:     %.2f°C\n", g_current_temp - g_target_temp);
    rt_kprintf("========================================\n");
}
MSH_CMD_EXPORT(motor_status, Show motor control status);


// ==========================================
// Finsh 命令接口
// ==========================================
MSH_CMD_EXPORT(motor_ctrl_init, Start motor control thread);

static void motor_start(int argc, char **argv) {
    motor_enable = 1;
    rt_kprintf("[Motor] Auto control ENABLED.\n");
}
MSH_CMD_EXPORT(motor_start, Enable motor auto control);

static void motor_stop(int argc, char **argv) {
    motor_enable = 0;
    g_motor_state = MOTOR_STOP;
    rt_kprintf("[Motor] Auto control DISABLED.\n");
}
MSH_CMD_EXPORT(motor_stop, Disable motor auto control);

static void motor_manual(int argc, char **argv) {
    if (argc < 2) {
        rt_kprintf("Usage: motor_manual <steps>\n");
        rt_kprintf("  Positive: Forward, Negative: Reverse\n");
        return;
    }
    
    int steps = atoi(argv[1]);
    g_motor_position += steps;
    rt_kprintf("[Motor] Manual move %d steps. Position: %ld\n", 
               steps, g_motor_position);
}
MSH_CMD_EXPORT(motor_manual, Manual motor control);

static void set_pid(int argc, char **argv) {
    if (argc < 4) {
        rt_kprintf("Usage: set_pid <kp> <ki> <kd>\n");
        rt_kprintf("Current: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
        return;
    }
    
    kp = atof(argv[1]);
    ki = atof(argv[2]);
    kd = atof(argv[3]);
    
    rt_kprintf("[Motor] PID updated: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
}
MSH_CMD_EXPORT(set_pid, Set PID parameters);
