/*
 * app_virtual_temp.c
 * 虚拟温度模拟线程 - 基于热力学模型
 * 
 * 模拟4个温度点：
 * 1. T_ambient - 环境温度 (外界)
 * 2. T_return  - 回风温度 (货物区)
 * 3. T_supply  - 送风温度 (制冷后)
 * 4. T_evap    - 蒸发器温度 (制冷源)
 */

#include <rtthread.h>
#include <stdlib.h>
#include <math.h>
#include "app_virtual_temp.h"
#include "app_motor_ctrl.h"

// ==========================================
// 全局温度变量 (4个测点)
// ==========================================
volatile float g_temp_ambient = 30.0f;  // 环境温度
volatile float g_temp_return  = 22.0f;  // 回风温度
volatile float g_temp_supply  = 18.0f;  // 送风温度
volatile float g_temp_evap    = 5.0f;   // 蒸发器温度

// 兼容原有代码
volatile float g_current_temp = 22.0f;  // 指向回风温度(控制目标)
volatile float g_target_temp  = 20.0f;  // 目标温度
volatile float g_humidity     = 65.0f;  // 湿度
volatile uint8_t g_motor_status = 0; 
// ==========================================
// 物理参数常量
// ==========================================
#define THERMAL_MASS         500.0f   // 热容量 (J/K) - 集装箱+货物
#define HEAT_LEAK_COEFF      2.0f     // 漏热系数 (W/K)
#define COOLING_POWER_MAX    1500.0f  // 最大制冷功率 (W)
#define AIR_FLOW_RATE        0.5f     // 风量系数 (kg/s)
#define AIR_SPECIFIC_HEAT    1005.0f  // 空气比热 (J/kg·K)
#define EVAP_EFFICIENCY      0.85f    // 蒸发器效率

// ==========================================
// 模拟参数
// ==========================================
static temp_mode_t current_mode = TEMP_MODE_CONSTANT;
static uint32_t mode_start_tick = 0;
static float sim_time_step = 1.0f;  // 模拟步长 (秒)

// ==========================================
// 热力学计算函数
// ==========================================

/**
 * @brief 计算环境漏热功率
 * @param T_inside 内部温度 (回风温度)
 * @param T_outside 外部温度 (环境温度)
 * @return 漏热功率 (W)，正值表示从外界吸热
 */
static float calculate_heat_leak(float T_inside, float T_outside) {
    // Q = k × A × ΔT / d
    // 简化为: Q = HEAT_LEAK_COEFF × ΔT
    return HEAT_LEAK_COEFF * (T_outside - T_inside);
}

/**
 * @brief 计算制冷功率
 * @param motor_power 电机功率百分比 (0-100)
 * @return 制冷功率 (W)，正值表示从内部移除热量
 */
static float calculate_cooling_power(float motor_power) {
    // 制冷功率 = 电机功率 × 最大制冷功率 × 效率
    if (motor_power < 0) motor_power = 0;
    if (motor_power > 100) motor_power = 100;
    
    return (motor_power / 100.0f) * COOLING_POWER_MAX * EVAP_EFFICIENCY;
}

/**
 * @brief 更新蒸发器温度
 * @param cooling_power 当前制冷功率 (W)
 */
static void update_evaporator_temp(float cooling_power) {
    // 蒸发器温度取决于制冷功率
    // 功率越大，蒸发器温度越低
    
    float base_evap_temp = -10.0f;  // 最低蒸发温度
    float max_evap_temp = 15.0f;    // 停机时的蒸发温度
    
    // 功率从0到最大，蒸发器从15°C降到-10°C
    float power_ratio = cooling_power / COOLING_POWER_MAX;
    g_temp_evap = max_evap_temp - power_ratio * (max_evap_temp - base_evap_temp);
    
    // 限制蒸发器温度范围
    if (g_temp_evap < -15.0f) g_temp_evap = -15.0f;
    if (g_temp_evap > 20.0f) g_temp_evap = 20.0f;
}

/**
 * @brief 更新送风温度
 */
static void update_supply_temp(void) {
    // 送风温度 = 蒸发器温度 + 换热温差
    // 换热温差取决于风量和蒸发器效率
    
    float heat_exchange_delta = 10.0f;  // 典型换热温差
    
    // 如果蒸发器很冷，送风温度也会更低
    g_temp_supply = g_temp_evap + heat_exchange_delta;
    
    // 但送风温度不能低于蒸发器，也不能高于回风
    if (g_temp_supply < g_temp_evap) g_temp_supply = g_temp_evap + 2.0f;
    if (g_temp_supply > g_temp_return - 2.0f) {
        g_temp_supply = g_temp_return - 2.0f;
    }
}

/**
 * @brief 更新回风温度 (核心控制目标)
 * @param heat_leak 环境漏热 (W)
 * @param cooling_power 制冷功率 (W)
 */
static void update_return_temp(float heat_leak, float cooling_power) {
    // 能量平衡方程：
    // m × c × ΔT = (Q_leak - Q_cooling) × Δt
    
    float net_heat = heat_leak - cooling_power;  // 净热量变化 (W)
    
    // 温度变化 = 净热量 × 时间步长 / 热容量
    float delta_T = (net_heat * sim_time_step) / THERMAL_MASS;
    
    g_temp_return += delta_T;
    
    // 物理约束
    if (g_temp_return < g_temp_supply + 2.0f) {
        g_temp_return = g_temp_supply + 2.0f;  // 回风不能低于送风
    }
    if (g_temp_return > g_temp_ambient - 1.0f) {
        g_temp_return = g_temp_ambient - 1.0f;  // 回风不能高于环境
    }
    
    // 更新控制用的当前温度
    g_current_temp = g_temp_return;
}

/**
 * @brief 更新湿度 (简化模型)
 */
static void update_humidity(void) {
    // 简化模型：温度越低，相对湿度越高
    // 实际应该用露点温度计算
    
    g_humidity = 90.0f - (g_temp_return - 10.0f) * 2.0f;
    
    if (g_humidity < 30.0f) g_humidity = 30.0f;
    if (g_humidity > 95.0f) g_humidity = 95.0f;
}

// ==========================================
// 模拟模式函数
// ==========================================

/**
 * @brief 恒温模式 - 环境温度稳定
 */
static void mode_constant_ambient(float base_temp) {
    // 环境温度稳定，有小幅波动
    float noise = ((rand() % 100) - 50) / 50.0f;  // ±1°C
    g_temp_ambient = base_temp + noise;
}

/**
 * @brief 白天升温模式 - 模拟太阳辐射
 */
static void mode_daytime_heating(void) {
    // 环境温度从25°C逐渐升高到35°C，周期60秒
    uint32_t elapsed_sec = (rt_tick_get() - mode_start_tick) / 1000;
    float phase = (elapsed_sec % 60) * 2.0f * 3.14159f / 60.0f;
    
    g_temp_ambient = 30.0f + 5.0f * sin(phase);  // 25-35°C正弦变化
}

/**
 * @brief 夜间降温模式
 */
static void mode_night_cooling(void) {
    // 环境温度从20°C降到10°C
    uint32_t elapsed_sec = (rt_tick_get() - mode_start_tick) / 1000;
    
    if (elapsed_sec < 120) {
        g_temp_ambient = 20.0f - (elapsed_sec / 120.0f) * 10.0f;
    } else {
        g_temp_ambient = 10.0f + ((rand() % 100) - 50) / 100.0f;
    }
}

/**
 * @brief 极端高温模式 - 测试紧急制冷
 */
static void mode_extreme_heat(void) {
    g_temp_ambient = 45.0f;  // 极端高温
}

/**
 * @brief 极端低温模式 - 测试防冻
 */
static void mode_extreme_cold(void) {
    g_temp_ambient = -20.0f;  // 极端低温
}

/**
 * @brief 阶跃模式 - 测试响应速度
 */
static void mode_step_change(void) {
    uint32_t elapsed_sec = (rt_tick_get() - mode_start_tick) / 1000;
    
    if ((elapsed_sec / 30) % 2 == 0) {
        g_temp_ambient = 20.0f;
    } else {
        g_temp_ambient = 35.0f;
    }
}

// ==========================================
// 主模拟线程
// ==========================================

/**
 * @brief 虚拟温度线程主函数
 */
static void virtual_temp_thread_entry(void *param) {
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("  Virtual Temperature Simulator\n");
    rt_kprintf("  Based on Thermodynamic Model\n");
    rt_kprintf("========================================\n");
    rt_kprintf("Temperature Points:\n");
    rt_kprintf("  1. Ambient    (环境温度)\n");
    rt_kprintf("  2. Return Air (回风温度) ← Control Target\n");
    rt_kprintf("  3. Supply Air (送风温度)\n");
    rt_kprintf("  4. Evaporator (蒸发器温度)\n");
    rt_kprintf("========================================\n");
    
    while (1) {
        // 1. 根据模式更新环境温度
        switch (current_mode) {
            case TEMP_MODE_CONSTANT:
                mode_constant_ambient(30.0f);
                break;
            case TEMP_MODE_LINEAR_RISE:
                mode_daytime_heating();
                break;
            case TEMP_MODE_LINEAR_FALL:
                mode_night_cooling();
                break;
            case TEMP_MODE_SINE_WAVE:
                mode_daytime_heating();
                break;
            case TEMP_MODE_STEP:
                mode_step_change();
                break;
            case TEMP_MODE_EMERGENCY:
                mode_extreme_heat();
                break;
        }
        
        // 2. 获取电机控制输出 (PID输出转换为功率百分比)
        extern volatile float g_pid_output;
        float motor_power = fabs(g_pid_output);  // 取绝对值，0-100
        
        // 3. 计算热力学参数
        float heat_leak = calculate_heat_leak(g_temp_return, g_temp_ambient);
        float cooling_power = calculate_cooling_power(motor_power);
        
        // 4. 更新各个温度点
        update_evaporator_temp(cooling_power);
        update_supply_temp();
        update_return_temp(heat_leak, cooling_power);
        update_humidity();
        
        // 5. 每20秒打印一次详细信息
        static int debug_cnt = 0;
        if (++debug_cnt >= 20) {
            rt_kprintf("\n[ThermoSim] ================\n");
            
            // 转换浮点数为整数显示
            rt_kprintf("  Ambient:    %d.%02d C (wai jie)\n", 
                       (int)g_temp_ambient, 
                       (int)((g_temp_ambient - (int)g_temp_ambient) * 100));
            
            rt_kprintf("  Return:     %d.%02d C (kong zhi) <- Target: %d.%02d C\n", 
                       (int)g_temp_return, 
                       (int)((g_temp_return - (int)g_temp_return) * 100),
                       (int)g_target_temp,
                       (int)((g_target_temp - (int)g_target_temp) * 100));
            
            rt_kprintf("  Supply:     %d.%02d C (song feng)\n", 
                       (int)g_temp_supply, 
                       (int)((g_temp_supply - (int)g_temp_supply) * 100));
            
            rt_kprintf("  Evaporator: %d.%02d C (zheng fa)\n", 
                       (int)g_temp_evap, 
                       (int)((g_temp_evap - (int)g_temp_evap) * 100));
            
            rt_kprintf("  Heat Leak:  %d W\n", (int)heat_leak);
            rt_kprintf("  Cooling:    %d W (%d%%)\n", (int)cooling_power, (int)motor_power);
            rt_kprintf("  Humidity:   %d%%\n", (int)g_humidity);
            
            debug_cnt = 0;
        }
        
        // 6. 每秒更新一次
        rt_thread_mdelay(1000);
    }
}

/**
 * @brief 启动虚拟温度线程
 */
int virtual_temp_init(void) {
    rt_thread_t tid;
    
    tid = rt_thread_create("v_temp",
                           virtual_temp_thread_entry,
                           RT_NULL,
                           2048,  // 增加栈大小，因为计算较多
                           20,
                           10);
    
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
        return 0;
    }
    
    rt_kprintf("[ERROR] Virtual temp thread creation failed!\n");
    return -1;
}

/**
 * @brief 设置温度模式
 */
void virtual_temp_set_mode(temp_mode_t mode, float base_temp) {
    current_mode = mode;
    mode_start_tick = rt_tick_get();
    
    const char *mode_names[] = {
        "CONSTANT", "DAYTIME", "NIGHT", 
        "SINE_WAVE", "STEP", "EXTREME_HEAT"
    };
    
    rt_kprintf("[ThermoSim] Mode: %s\n", mode_names[mode]);
}

/**
 * @brief 手动设置环境温度
 */
void set_ambient_temp(float temp) {
    g_temp_ambient = temp;
    rt_kprintf("[ThermoSim] Ambient set to %.2f°C\n", temp);
}

// ==========================================
// Finsh 命令
// ==========================================
MSH_CMD_EXPORT(virtual_temp_init, Start thermodynamic temperature simulator);

static void set_temp_mode(int argc, char **argv) {
    if (argc < 2) {
        rt_kprintf("Usage: set_temp_mode <mode>\n");
        rt_kprintf("  0: CONSTANT     - 恒定环境温度\n");
        rt_kprintf("  1: DAYTIME      - 白天升温 (25-35°C)\n");
        rt_kprintf("  2: NIGHT        - 夜间降温 (20-10°C)\n");
        rt_kprintf("  3: SINE_WAVE    - 正弦波动\n");
        rt_kprintf("  4: STEP         - 阶跃变化\n");
        rt_kprintf("  5: EXTREME_HEAT - 极端高温 (45°C)\n");
        return;
    }
    
    int mode = atoi(argv[1]);
    if (mode >= 0 && mode <= 5) {
        virtual_temp_set_mode((temp_mode_t)mode, 30.0f);
    }
}
MSH_CMD_EXPORT(set_temp_mode, Set temperature simulation mode);

static void show_temp(int argc, char **argv) {
    rt_kprintf("\n");
    rt_kprintf("========================================\n");
    rt_kprintf("  Temperature Status (4 Points)\n");
    rt_kprintf("========================================\n");
    rt_kprintf("Ambient:    %.2f°C  (环境温度)\n", g_temp_ambient);
    rt_kprintf("Return:     %.2f°C  (回风温度) ← Control\n", g_temp_return);
    rt_kprintf("Supply:     %.2f°C  (送风温度)\n", g_temp_supply);
    rt_kprintf("Evaporator: %.2f°C  (蒸发器温度)\n", g_temp_evap);
    rt_kprintf("----------------------------------------\n");
    rt_kprintf("Target:     %.2f°C\n", g_target_temp);
    rt_kprintf("Error:      %.2f°C\n", g_temp_return - g_target_temp);
    rt_kprintf("Humidity:   %.1f%%\n", g_humidity);
    rt_kprintf("========================================\n");
    
    // 检查温度关系是否符合物理定律
    if (g_temp_evap < g_temp_supply && 
        g_temp_supply < g_temp_return && 
        g_temp_return < g_temp_ambient) {
        rt_kprintf("? Temperature relationship: VALID\n");
    } else {
        rt_kprintf("? Temperature relationship: INVALID!\n");
    }
}
MSH_CMD_EXPORT(show_temp, Show all 4 temperature points);

static void set_ambient(int argc, char **argv) {
    if (argc < 2) {
        rt_kprintf("Usage: set_ambient <temp>\n");
        rt_kprintf("Current: %.2f°C\n", g_temp_ambient);
        return;
    }
    
    float temp = atof(argv[1]);
    set_ambient_temp(temp);
}
MSH_CMD_EXPORT(set_ambient, Set ambient temperature manually);

static void set_target(int argc, char **argv) {
    if (argc < 2) {
        rt_kprintf("Usage: set_target <temp>\n");
        rt_kprintf("Current: %.2f°C\n", g_target_temp);
        return;
    }
    
    g_target_temp = atof(argv[1]);
    rt_kprintf("[Control] Target set to %.2f°C\n", g_target_temp);
}
MSH_CMD_EXPORT(set_target, Set target temperature);
