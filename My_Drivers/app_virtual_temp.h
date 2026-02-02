#ifndef _APP_VIRTUAL_TEMP_H_
#define _APP_VIRTUAL_TEMP_H_

#include <stdint.h>

// 温度模拟模式
typedef enum {
    TEMP_MODE_CONSTANT = 0,     // 恒定环境温度
    TEMP_MODE_LINEAR_RISE,      // 白天升温
    TEMP_MODE_LINEAR_FALL,      // 夜间降温
    TEMP_MODE_SINE_WAVE,        // 正弦波动
    TEMP_MODE_STEP,             // 阶跃变化
    TEMP_MODE_EMERGENCY         // 极端高温
} temp_mode_t;

// ==========================================
// 4个温度测点 (全局变量)
// ==========================================
extern volatile float g_temp_ambient;   // 环境温度
extern volatile float g_temp_return;    // 回风温度 (控制目标)
extern volatile float g_temp_supply;    // 送风温度
extern volatile float g_temp_evap;      // 蒸发器温度

// 兼容原有代码
extern volatile float g_current_temp;   // = g_temp_return
extern volatile float g_target_temp;    // 目标温度
extern volatile float g_humidity;       // 相对湿度

// 函数声明
int virtual_temp_init(void);
void virtual_temp_set_mode(temp_mode_t mode, float base_temp);
void set_ambient_temp(float temp);

#endif
