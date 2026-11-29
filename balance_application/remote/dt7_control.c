#include "dt7_control.h"
#include "main.h"

#include <stdbool.h>

#define DT7_LINK_TIMEOUT_MS 100U        // 从最后一帧有效 DBUS 开始计时
#define DT7_SELECTION_STABLE_MS 30U    // 换档后所需的有效帧时间跨度
#define DT7_CLIMB_HOLD_MS 200U

// 死区和拨轮阈值使用减去中值 1024 后的通道量。
#define DT7_DRIVE_DEADBAND 10
#define DT7_JOINT_STICK_DEADBAND 100
#define DT7_THUMBWHEEL_DIRECTION_THRESHOLD 300
#define DT7_THUMBWHEEL_CENTER_BAND 100
#define DT7_SUPERCAPACITOR_REQUEST_THRESHOLD 300
#define DT7_CAN_AXIS_MAX 127

#define DT7_CHANNEL_RIGHT_X 0U
#define DT7_CHANNEL_RIGHT_Y 1U

typedef struct
{
    uint32_t selection_started_at_ms;
    uint32_t last_frame_received_at_ms;
    uint8_t left_switch;
    uint8_t right_switch;
    bool left_motion_ready;
    bool right_motion_ready;
    bool shoot_ready;
} dt7_mode_selection_t;

static dt7_mode_selection_t mode_selection;
static bool climb_hold_active;
static uint32_t last_climb_frame_at_ms;
static uint8_t last_climb_right_switch;
static volatile dt7_control_snapshot_t latest_control_snapshot;

static bool is_centered(int16_t value, int16_t deadband)
{
    return value >= -deadband && value <= deadband;
}

static int8_t scale_axis(int16_t value, int16_t deadband)
{
    const int32_t full_scale = RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET;
    int32_t magnitude = value < 0 ? -(int32_t)value : value;

    if (magnitude <= deadband)
    {
        return 0;
    }
    // 用相同的正反满杆幅值映射到 CAN 有符号字节，忽略通道边缘的超量程。
    magnitude = (magnitude * DT7_CAN_AXIS_MAX + full_scale / 2) / full_scale;
    if (magnitude > DT7_CAN_AXIS_MAX)
    {
        magnitude = DT7_CAN_AXIS_MAX;
    }
    return (int8_t)(value < 0 ? -magnitude : magnitude);
}

static int8_t scale_joint_forward(int16_t value)
{
    const int32_t full_scale = RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET;
    const int32_t travel = full_scale - DT7_JOINT_STICK_DEADBAND;
    int32_t magnitude = value < 0 ? -(int32_t)value : value;

    if (magnitude <= DT7_JOINT_STICK_DEADBAND)
    {
        return 0;
    }
    // 摆臂从死区边沿平滑起步，满杆仍为最大速度请求。
    magnitude = (magnitude - DT7_JOINT_STICK_DEADBAND) * DT7_CAN_AXIS_MAX / travel;
    if (magnitude > DT7_CAN_AXIS_MAX)
    {
        magnitude = DT7_CAN_AXIS_MAX;
    }
    return (int8_t)(value < 0 ? -magnitude : magnitude);
}


int tem_selection_stable=0;
int tem_yuntai_dy7_chassis_dail=0;
dt7_chassis_command_t *tem_command;
int tem_is_left_motion_ready_num=0;
/*
 * 左上选自瞄并保留原发射入口；左中选手动云台。
 * 左下时左杆始终开麦轮，右上与右下分别控制前后臂，右中用右杆控制云台。
 */
static void build_control_snapshot(const dt7_received_frame_t *received_frame,
                                   uint32_t now_ms, dt7_control_snapshot_t *next_snapshot)
{
    const uint8_t left_switch = received_frame->input.rc.s[DT7_SWITCH_LEFT];
    const uint8_t right_switch = received_frame->input.rc.s[DT7_SWITCH_RIGHT];
    const int16_t forward = received_frame->input.rc.ch[DT7_CHANNEL_LEFT_Y];
    const int16_t lateral = received_frame->input.rc.ch[DT7_CHANNEL_LEFT_X];
    const int16_t right_forward = received_frame->input.rc.ch[DT7_CHANNEL_RIGHT_Y];
    const int16_t right_lateral = received_frame->input.rc.ch[DT7_CHANNEL_RIGHT_X];
    const int16_t thumbwheel = received_frame->input.rc.ch[DT7_CHANNEL_THUMBWHEEL];
    const bool climb_selected = switch_is_down(left_switch);
    const bool left_changed = mode_selection.left_switch != left_switch;
    const bool frame_gap = received_frame->received_at_ms - mode_selection.last_frame_received_at_ms >= DT7_LINK_TIMEOUT_MS;
    bool hold_climb;
    bool selection_stable=0;
    dt7_chassis_command_t *const command = &next_snapshot->chassis;

    // 默认停车；短暂的爬阶换档和无效帧允许臂持位，但摇杆量为零。
    command->stop_request = DT7_CAN_STOP;
    if (now_ms - received_frame->received_at_ms >= DT7_LINK_TIMEOUT_MS)
    {
        climb_hold_active = false;
        mode_selection = (dt7_mode_selection_t){0};
        return;
    }
    if (received_frame->valid && climb_selected)
    {
        climb_hold_active = true;
        last_climb_frame_at_ms = received_frame->received_at_ms;
        last_climb_right_switch = right_switch;
    }
    else if (now_ms - last_climb_frame_at_ms >= DT7_CLIMB_HOLD_MS)
    {
        climb_hold_active = false;
    }
    hold_climb = climb_hold_active && (!received_frame->valid || !climb_selected);
    if (hold_climb)
    {
        // 短暂掉帧时保留上次爬阶档位，底盘选组继续记忆，摇杆和拨轮量为零。
        command->status_flags = (DT7_DRIVE_NO_FOLLOW << DT7_CAN_DRIVE_SHIFT) |
                                (last_climb_right_switch << DT7_CAN_CLIMB_SHIFT) | DT7_CAN_DBUS_VALID;
        command->stop_request = 0;
    }
    if (!received_frame->valid)
    {
        mode_selection = (dt7_mode_selection_t){0};
        return;
    }

    command->status_flags |= DT7_CAN_DBUS_VALID;
    // 拨轮状态独立于摇杆许可和档位；换档持位帧的拨轮量保持为零。
    if (!hold_climb && received_frame->thumbwheel_valid)
    {
        if (thumbwheel > DT7_THUMBWHEEL_DIRECTION_THRESHOLD)
        {
            command->status_flags |= DT7_CAN_DIAL_POSITIVE;
        }
        else if (thumbwheel < -DT7_THUMBWHEEL_DIRECTION_THRESHOLD)
        {
            command->status_flags |= DT7_CAN_DIAL_NEGATIVE;
        }
    }
    next_snapshot->input = received_frame->input;
    next_snapshot->gimbal_mode = DT7_GIMBAL_MANUAL;

    if (left_changed || mode_selection.right_switch != right_switch || frame_gap)
    {
        mode_selection.selection_started_at_ms = received_frame->received_at_ms;
        mode_selection.left_switch = left_switch;
        mode_selection.right_switch = right_switch;
        // 爬阶期间切右拨杆只重置右杆许可，左杆继续控制麦轮。
        if (left_changed || !climb_selected || frame_gap)
        {
            mode_selection.left_motion_ready = false;
        }
        mode_selection.right_motion_ready = false;
        mode_selection.shoot_ready = false;
    }
    mode_selection.last_frame_received_at_ms = received_frame->received_at_ms;
    selection_stable = received_frame->received_at_ms - mode_selection.selection_started_at_ms >= DT7_SELECTION_STABLE_MS;

    if (climb_selected)
    {
        const bool joint_selected = !switch_is_mid(right_switch);

        // 爬阶档位编码与右拨杆一致：上 01，中 11，下 10。
        command->status_flags |= (DT7_DRIVE_NO_FOLLOW << DT7_CAN_DRIVE_SHIFT) |
                                 (right_switch << DT7_CAN_CLIMB_SHIFT);
        command->stop_request = 0;
        next_snapshot->input.mouse.x = 0;
        next_snapshot->input.mouse.y = 0;
        if (selection_stable &&
            is_centered(right_forward, DT7_DRIVE_DEADBAND) &&
            is_centered(right_lateral, DT7_DRIVE_DEADBAND))
        {
            mode_selection.right_motion_ready = true;
        }
        if (joint_selected || !mode_selection.right_motion_ready)
        {
            // 保留云台 IMU 稳姿，摇杆换到摆臂时冻结云台角度指令。
            next_snapshot->input.rc.ch[DT7_CHANNEL_RIGHT_X] = 0;
            next_snapshot->input.rc.ch[DT7_CHANNEL_RIGHT_Y] = 0;
        }
        if (mode_selection.right_motion_ready)
        {
            command->right_forward = joint_selected ? scale_joint_forward(right_forward) :
                                     scale_axis(right_forward, DT7_DRIVE_DEADBAND);
            command->right_lateral = scale_axis(right_lateral, DT7_DRIVE_DEADBAND);
        }
    }
    else
    {
        const bool competition_selected = switch_is_up(left_switch) && switch_is_up(right_switch);

        if (!selection_stable || hold_climb)
        {
            return;
        }
        if (switch_is_up(left_switch))
        {
            // 发射许可等拨轮回中、鼠标左键及比赛按键释放。
            if (!competition_selected || next_snapshot->input.mouse.press_r == 1U)
            {
                next_snapshot->gimbal_mode = DT7_GIMBAL_AUTO;
            }
            if (is_centered(thumbwheel, DT7_THUMBWHEEL_CENTER_BAND) &&
                next_snapshot->input.mouse.press_l == 0U &&
                (next_snapshot->input.key.v & DT7_COMPETITION_TOGGLE_KEY) == 0U)
            {
                mode_selection.shoot_ready = true;
            }
            if (mode_selection.shoot_ready)
            {
                next_snapshot->shoot_mode = competition_selected ? DT7_SHOOT_COMPETITION : DT7_SHOOT_NORMAL;
            }
        }
        if (switch_is_up(right_switch))
        {
            return;
        }
    }

    if (selection_stable &&
        is_centered(forward, DT7_DRIVE_DEADBAND) &&
        is_centered(lateral, DT7_DRIVE_DEADBAND))
    {
        
        tem_is_left_motion_ready_num++;
        mode_selection.left_motion_ready = true;
    }
    if (!climb_selected)
    {
        if (!mode_selection.left_motion_ready)
        {
            return;
        }
        command->status_flags |= (switch_is_mid(right_switch) ? DT7_DRIVE_FOLLOW : DT7_DRIVE_NO_FOLLOW)
                                 << DT7_CAN_DRIVE_SHIFT;
        if (switch_is_mid(right_switch) && thumbwheel > DT7_SUPERCAPACITOR_REQUEST_THRESHOLD)
        {
            command->status_flags |= DT7_CAN_CAP_REQUEST;
        }
        command->right_forward = scale_axis(right_forward, DT7_DRIVE_DEADBAND);
        command->right_lateral = scale_axis(right_lateral, DT7_DRIVE_DEADBAND);
        command->stop_request = 0;
    }
    // if (mode_selection.left_motion_ready)
    // {
        tem_yuntai_dy7_chassis_dail++;
        tem_command=command;
        command->forward = scale_axis(forward, DT7_DRIVE_DEADBAND);
        command->lateral = scale_axis(lateral, DT7_DRIVE_DEADBAND);
    // }
}

void dt7_update_control_snapshot(void)
{
    dt7_received_frame_t received_frame;
    dt7_control_snapshot_t next_snapshot = {0};
    uint32_t saved_interrupt_mask;

    dt7_read_received_frame(&received_frame);
    build_control_snapshot(&received_frame, HAL_GetTick(), &next_snapshot);

    // 在短临界区内发布整份快照，任务读到的档位和摇杆量属于同一轮判定。
    saved_interrupt_mask = __get_PRIMASK();
    __disable_irq();
    latest_control_snapshot = next_snapshot;
    __set_PRIMASK(saved_interrupt_mask);
}

void dt7_read_control_snapshot(dt7_control_snapshot_t *snapshot)
{
    const uint32_t saved_interrupt_mask = __get_PRIMASK();
    __disable_irq();
    *snapshot = latest_control_snapshot;
    __set_PRIMASK(saved_interrupt_mask);
}
