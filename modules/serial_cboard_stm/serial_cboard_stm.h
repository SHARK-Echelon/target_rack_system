#ifndef SERIAL_CBOARD_STM_H
#define SERIAL_CBOARD_STM_H

#include <stdint.h>
#include "bsp_usart.h"
#include "dji_motor.h"

// 与 ESP 端一致的数据格式
typedef struct {
    uint16_t angle;       // report value: (angle / ref_scale) cast to 16-bit (previously encoder 0-8191)
    int16_t speed;        // rpm
    int16_t current;      // raw
    uint8_t temperature;  // C
    uint8_t motor_id;
} motor_status_t;

typedef struct {
    int16_t target_speed;
    int16_t target_position;
    uint8_t control_mode; // 0 speed, 1 position
    uint8_t motor_id;
} motor_command_t;

// Note: Test mode removed — STM will report actual motor measurements only.

// 初始化: 注册 USART6,开始接收
void serial_cboard_init(void);

// 在主循环中周期调用,负责周期性发送两个电机状态到 ESP
void serial_cboard_tick(void);

// 非阻塞获取最新命令, 返回 0 表示无命令, 1 表示有命令
int serial_cboard_get_latest_command(uint8_t motor_id, motor_command_t *out);

// 注册电机实例 — 以便模块可以驱动真实电机
// 注意: 参数顺序 m1 -> 视为 serial motor id 1, m2 -> serial motor id 2
// 推荐在应用中按顺序传递 (yaw / GM6020) first as m1 and (chassis / M3508) second as m2
void serial_cboard_register_motors(DJIMotorInstance *m1, DJIMotorInstance *m2);

// NOTE: soft enable/disable control removed. Motor actuation is always allowed.

// control whether serial commands are applied to motors — when disabled commands are parsed but not applied
void serial_cboard_set_accept_commands(uint8_t enable);
uint8_t serial_cboard_get_accept_commands(void);

// 获取自动模式范围配置 (min_pct, max_pct)
void serial_cboard_get_auto_range(uint8_t *min_pct, uint8_t *max_pct);

#endif // SERIAL_CBOARD_STM_H
