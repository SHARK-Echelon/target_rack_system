#include "serial_cboard_stm.h"
#include "bsp_usart.h"
#include "dji_motor.h"
#include "usart.h"
#include "bsp_log.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "main.h"

static USARTInstance *usart6_instance = NULL;
static DJIMotorInstance *drv_motor1 = NULL; // map to serial motor id 1
static DJIMotorInstance *drv_motor2 = NULL; // map to serial motor id 2
static float last_ref[2] = {0.0f, 0.0f};
static motor_status_t motor1;
static motor_status_t motor2;
static motor_command_t last_cmds[2];
static volatile uint8_t last_cmd_flag[2] = {0,0};
// When 0: ignore applying incoming serial commands (used for startup reset). When 1: apply normally.
static volatile uint8_t serial_accept_commands = 1;
// 自动模式范围配置（百分比）
static volatile uint8_t auto_range_min = 20;
static volatile uint8_t auto_range_max = 80;

static uint8_t calc_cksum(const uint8_t *payload, size_t len)
{
    uint32_t s = 0;
    for (size_t i = 0; i < len; ++i) s += payload[i];
    return (uint8_t)(s & 0xFF);
}

// parse incoming frame payload as motor_command_t array
static void process_payload_as_commands(const uint8_t *payload, size_t payload_len)
{
    // 检查是否为自动模式范围配置命令 (0xF0)
    if (payload_len >= 4 && payload[0] == 0xF0) {
        auto_range_min = payload[1];
        auto_range_max = payload[2];
        // payload[3] reserved
        return; // 配置命令处理完毕
    }
    
    const size_t per = 6; // target_speed(2) target_pos(2) mode(1) id(1)
    size_t count = payload_len / per;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t *p = payload + i*per;
        motor_command_t cmd;
        cmd.target_speed = (int16_t)((uint16_t)p[0] << 8 | p[1]);
        cmd.target_position = (int16_t)((uint16_t)p[2] << 8 | p[3]);
        cmd.control_mode = p[4];
        cmd.motor_id = p[5];
        // store latest
        uint8_t idx = (cmd.motor_id == motor1.motor_id) ? 0 : ((cmd.motor_id == motor2.motor_id) ? 1 : 0);
        last_cmds[idx] = cmd;
        last_cmd_flag[idx] = 1;

        // Test mode removed: do not update motor simulated statuses here.

        // Apply ref to mapped motors (always enabled)
        {
            DJIMotorInstance *inst = NULL;
            if (cmd.motor_id == motor1.motor_id) inst = drv_motor1;
            else if (cmd.motor_id == motor2.motor_id) inst = drv_motor2;
                if (inst) {
                    // If serial command application is disabled (e.g., in startup reset), skip applying refs
                    if (!serial_accept_commands) {
                        // still update last_cmds flag so callers can read the latest command if needed
                        continue;
                    }
                    // If this is the chassis motor (drv_motor2) and the incoming command is a speed command,
                    // switch the motor to SPEED_LOOP and use a ref_scale appropriate for speed control (1.0).
                    // This mirrors how yaw motor is handled (yaw uses SPEED_LOOP and ref_scale=1.0).
                    if (inst == drv_motor2 && cmd.control_mode == 0) {
                        DJIMotorOuterLoop(inst, SPEED_LOOP);
                        inst->motor_controller.ref_scale = 1.0f;
                    } else if (inst == drv_motor2 && cmd.control_mode == 1) {
                        // position command: restore to angle outer loop and keep a larger scale if needed
                        DJIMotorOuterLoop(inst, ANGLE_LOOP);
                        inst->motor_controller.ref_scale = 180.0f;
                    }
                // compute target ref (convert slider units to motor PID units)
                float target_ref;
                if (cmd.control_mode == 0) { // speed
                    // sliders and UI use rpm, PID expects deg/s (1 rpm = 6 deg/s)
                    target_ref = (float)cmd.target_speed * 6.0f;
                } else { // position
                    // slider position in counts 0..8191 -> convert to degrees for PID
                    target_ref = ((float)cmd.target_position) * 360.0f / 8191.0f;
                    // clamp degrees
                    if (target_ref < 0.0f) target_ref = 0.0f;
                    if (target_ref > 360.0f) target_ref = 360.0f;
                }
                if (cmd.motor_id == motor1.motor_id) {
                    inst->motor_controller.ref_scale = 1.0f;
                } else {
                    inst->motor_controller.ref_scale = 180.0f;
                }

                // Persistent direction handling for M3508 in speed mode:
                // Record direction based on angular position and apply absolute value * direction.
                if (cmd.control_mode == 0 && inst->motor_type == M3508) {
                    float rscale = inst->motor_controller.ref_scale;
                    float range_min_pct = auto_range_min / 100.0f;
                    float range_max_pct = auto_range_max / 100.0f;
                    float THRESH_LOW = 360.0f * rscale * range_min_pct;
                    float THRESH_HIGH = 360.0f * rscale * range_max_pct;
                    float total_angle = inst->measure.total_angle;
                    if (total_angle >= THRESH_HIGH) {
                        inst->speed_dir = -1;
                    } else if (total_angle <= THRESH_LOW) {
                        inst->speed_dir = 1;
                    }
                    target_ref = fabsf(target_ref) * (float)inst->speed_dir;
                }

                // ramp: limit step to 200 per call (units: RPM->deg/s or degrees)
                uint8_t id_idx = (cmd.motor_id == motor1.motor_id) ? 0 : 1;
                float prev = last_ref[id_idx];
                float max_step = 200.0f;
                float delta = target_ref - prev;
                if (delta > max_step) delta = max_step;
                if (delta < -max_step) delta = -max_step;
                float applied = prev + delta;

                DJIMotorSetRef(inst, applied);
                last_ref[id_idx] = applied;
            }
        }
    }
}

// module callback invoked by bsp_usart when DMA/IDLE receive completes
static void usart6_module_callback(void)
{
    if (!usart6_instance) return;
    uint8_t *buf = usart6_instance->recv_buff;
    if (!buf) return;
    // scan only the bytes that were actually received (bsp_usart filled last_recv_size)
    const uint8_t HDR0 = 0xAA;
    const uint8_t HDR1 = 0x55;
    size_t max = usart6_instance->last_recv_size;
    if (max == 0) return;
    for (size_t idx = 0; idx + 4 <= max; ++idx) {
        if (buf[idx] == HDR0 && buf[idx+1] == HDR1) {
            uint8_t paylen = buf[idx+2];
            size_t framelen = (size_t)paylen + 4;
            if (idx + framelen > max) break; // incomplete in buffer
            const uint8_t *payload = buf + idx + 3;
            uint8_t cks = buf[idx + 3 + paylen];
            if (calc_cksum(payload, paylen) != cks) {
                // checksum mismatch, skip this header
                continue;
            }
            // we have a valid command frame — treat payload as motor_command_t array
            // Treat any payload as commands (ignore single-byte enable/disable opcodes)
            process_payload_as_commands(payload, paylen);
            // log the parsed commands for debugging
            for (size_t j = 0; j < paylen/6; ++j) {
                const uint8_t *q = payload + j*6;
                int16_t spd = (int16_t)((uint16_t)q[0] << 8 | q[1]);
                int16_t pos = (int16_t)((uint16_t)q[2] << 8 | q[3]);
                uint8_t mode = q[4];
                uint8_t id = q[5];
                LOGINFO("[serial_cboard_stm] parsed cmd: id=%d spd=%d pos=%d mode=%d", id, spd, pos, mode);
            }
            // Do not echo a simulated response here; serial updates will be provided by serial_cboard_tick().
            // skip processed
            idx += framelen - 1;
        }
    }
    // note: bsp_usart will re-enable DMA and clear buffer after callback
}

void serial_cboard_register_motors(DJIMotorInstance *m1, DJIMotorInstance *m2)
{
    drv_motor1 = m1;
    drv_motor2 = m2;
    if (drv_motor1) LOGINFO("[serial_cboard_stm] drv_motor1 registered type=%d", drv_motor1->motor_type);
    if (drv_motor2) LOGINFO("[serial_cboard_stm] drv_motor2 registered type=%d", drv_motor2->motor_type);
}

// NOTE: soft enable/disable removed: motors are assumed to be enabled by default. No-op functions removed.

void serial_cboard_init(void)
{
    // initialize motor ids
    motor1.motor_id = 1;
    motor2.motor_id = 2;
    motor1.angle = 0; motor1.speed = 0; motor1.current = 0; motor1.temperature = 30;
    motor2.angle = 0; motor2.speed = 0; motor2.current = 0; motor2.temperature = 30;

    USART_Init_Config_s cfg = {0};
    cfg.recv_buff_size = USART_RXBUFF_LIMIT;
    cfg.usart_handle = &huart6;
    cfg.module_callback = usart6_module_callback;
    usart6_instance = USARTRegister(&cfg);
    LOGINFO("[serial_cboard_stm] USART6 registered, recv size=%d", cfg.recv_buff_size);
}

void serial_cboard_set_accept_commands(uint8_t enable)
{
    serial_accept_commands = enable ? 1 : 0;
    LOGINFO("[serial_cboard_stm] set_accept_commands=%d", serial_accept_commands);
}

uint8_t serial_cboard_get_accept_commands(void)
{
    return serial_accept_commands;
}

void serial_cboard_tick(void)
{
    if (!usart6_instance || !usart6_instance->usart_handle) return;
    static uint32_t last = 0;
    uint32_t now = HAL_GetTick();
    if (now - last < 200) return;
    last = now;
    // Update motor status from real motor instances (if present)
    if (drv_motor1) {
        DJI_Motor_Measure_s *m = &drv_motor1->measure;
        // report multi-turn angle divided by motor's ref_scale (angle / ref_scale)
        // Note: angle is in degrees (total_angle). Cast to int16_t then store into the 16-bit field.
        float report_pos = m->total_angle / drv_motor1->motor_controller.ref_scale;
        motor1.angle = (uint16_t)((int16_t)report_pos);
        // convert deg/s to rpm: rpm = deg/s * 60/360 = deg/s / 6
        motor1.speed = (int16_t)(m->speed_aps / 6.0f);
        motor1.current = (int16_t)(m->real_current);
        motor1.temperature = m->temperature;
    }
    if (drv_motor2) {
        DJI_Motor_Measure_s *m = &drv_motor2->measure;
        // report multi-turn angle divided by motor's ref_scale (angle / ref_scale)
        float report_pos = m->total_angle / drv_motor2->motor_controller.ref_scale  / 360 * 8191.0f;
        motor2.angle = (uint16_t)((int16_t)report_pos);
        motor2.speed = (int16_t)(m->speed_aps / 6.0f);
        motor2.current = (int16_t)(m->real_current);
        motor2.temperature = m->temperature;
    }

    uint8_t payload[16];
    // motor1
    payload[0] = (uint8_t)((motor1.angle >> 8) & 0xFF);
    payload[1] = (uint8_t)(motor1.angle & 0xFF);
    payload[2] = (uint8_t)((uint16_t)motor1.speed >> 8);
    payload[3] = (uint8_t)((uint16_t)motor1.speed & 0xFF);
    payload[4] = (uint8_t)((uint16_t)motor1.current >> 8);
    payload[5] = (uint8_t)((uint16_t)motor1.current & 0xFF);
    payload[6] = motor1.temperature;
    payload[7] = motor1.motor_id;
    // motor2
    payload[8] = (uint8_t)((motor2.angle >> 8) & 0xFF);
    payload[9] = (uint8_t)(motor2.angle & 0xFF);
    payload[10] = (uint8_t)((uint16_t)motor2.speed >> 8);
    payload[11] = (uint8_t)((uint16_t)motor2.speed & 0xFF);
    payload[12] = (uint8_t)((uint16_t)motor2.current >> 8);
    payload[13] = (uint8_t)((uint16_t)motor2.current & 0xFF);
    payload[14] = motor2.temperature;
    payload[15] = motor2.motor_id;

    uint8_t frame[16 + 4];
    frame[0] = 0xAA; frame[1] = 0x55; frame[2] = 16;
    memcpy(frame + 3, payload, 16);
    frame[3 + 16] = calc_cksum(payload, 16);
    HAL_UART_Transmit(usart6_instance->usart_handle, frame, (uint16_t)(16 + 4), 100);
}

int serial_cboard_get_latest_command(uint8_t motor_id, motor_command_t *out)
{
    uint8_t idx = (motor_id == motor1.motor_id) ? 0 : ((motor_id == motor2.motor_id) ? 1 : 0);
    if (last_cmd_flag[idx]) {
        if (out) *out = last_cmds[idx];
        last_cmd_flag[idx] = 0;
        return 1;
    }
    return 0;
}

void serial_cboard_get_auto_range(uint8_t *min_pct, uint8_t *max_pct)
{
    if (min_pct) *min_pct = auto_range_min;
    if (max_pct) *max_pct = auto_range_max;
}
