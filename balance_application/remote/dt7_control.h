#ifndef DT7_CONTROL_H
#define DT7_CONTROL_H

#include "dt7_remote_read.h"

#define DT7_COMPETITION_TOGGLE_KEY KEY_PRESSED_OFFSET_R

typedef enum
{
    DT7_GIMBAL_OFF = 0,
    DT7_GIMBAL_MANUAL,
    DT7_GIMBAL_AUTO
} dt7_gimbal_mode_t;

typedef enum
{
    DT7_SHOOT_BLOCKED = 0,
    DT7_SHOOT_NORMAL,
    DT7_SHOOT_COMPETITION
} dt7_shoot_mode_t;

/* 0x307 data[4]：行驶模式、爬阶档位、超电、遥控有效、拨轮方向。 */
enum
{
    DT7_DRIVE_NO_FOLLOW = 2,
    DT7_DRIVE_FOLLOW = 3,
    DT7_CAN_DRIVE_SHIFT = 6,
    DT7_CAN_CLIMB_SHIFT = 4,
    DT7_CAN_CAP_REQUEST = 1U << 3,
    DT7_CAN_DBUS_VALID = 1U << 2,
    DT7_CAN_DIAL_POSITIVE = 1,
    DT7_CAN_DIAL_NEGATIVE = 2,
    DT7_CAN_STOP = 1U << 0,  // data[5]
    DT7_CAN_FORMAT = 0x01   // data[7]
};

typedef struct
{
    int8_t forward;       // data[0]，左杆纵轴
    int8_t lateral;       // data[1]，左杆横轴
    int8_t right_forward; // data[2]，右杆纵轴
    int8_t right_lateral; // data[3]，右杆横轴
    uint8_t status_flags; // data[4]
    uint8_t stop_request; // data[5]
} dt7_chassis_command_t;

typedef struct
{
    RC_ctrl_t input;
    dt7_gimbal_mode_t gimbal_mode;
    dt7_shoot_mode_t shoot_mode;
    dt7_chassis_command_t chassis;
} dt7_control_snapshot_t;

// 由底盘发包任务更新，云台和发射任务分别读取同一份快照。
void dt7_update_control_snapshot(void);
void dt7_read_control_snapshot(dt7_control_snapshot_t *snapshot);

#endif
