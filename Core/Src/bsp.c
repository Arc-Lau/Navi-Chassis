/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "../../User_Algorithm/user_coord.h"


/* 主循环注册表 --------------------------------------------------------------*/
void (*loop_event[MAX_LOOP_EVENT])(void) = {0};
uint8_t loop_event_num = 0;

void LOOP_EVENT_Handle(void) {
    for (uint8_t event_index = 0 ; event_index < loop_event_num ; event_index++) {
        loop_event[event_index]();
    }
}

/* JScope ------------------------------------------------------------------*/
JScope_Transmit_t jscope_transmit = {0};
uint8_t JScope_RTT_UpBuffer[BUFFER_SIZE_UP] = {0};

/* 接口定义 --------------------------------------------------------------------*/

// 调试串口
UART_DRIVES user_debug_uart = {0};

// 状态灯
LED_DRIVES user_red_led = {0};
LED_DRIVES user_green_led = {0};

// can 总线
CAN_DRIVES user_can_1 = {0};
CAN_DRIVES user_can_2 = {0};
NaviHeading chassis_heading;
NaviState can_chassis_condition;
#define LINK_BOOT_MS       500U
#define LINK_MAX_GAP_MS      6U  // nominal command interval is 2 ms
#define LINK_CONFIRM_FRAMES 10U
#define LINK_CENTER_BAND    20

typedef struct {
    int16_t spin, vx, vy;  // translation in mm/s
    uint32_t ms;
    int32_t yaw;           // accumulated in the selected frame's native units
    uint8_t valid, streak;
} CommandSource;

volatile ChassisMode chassis_mode = CHASSIS_BOOT;
static volatile CommandSource direct, navigation;
static volatile uint32_t heartbeat_ms, heartbeat_uptime;
static volatile uint8_t heartbeat_live, board_seen, nav_restart;
static uint32_t boot_ms;
static volatile uint8_t link_ready, motors_seen;
static volatile uint32_t motor_ms[8];
// Debugger probes: compare the accepted CAN2 input with CAN1 Yaw feedback.
volatile NaviRemote chassis_remote;
volatile uint32_t yaw_feedback_count, yaw_feedback_ms;

static void WheelFeedback(void *context) {
    const CAN_Rx_Msg *rx = &((CAN_DRIVES *)context)->rx_msg;
    if (rx->IDE != CAN_ID_STD || rx->RTR != CAN_RTR_DATA || rx->DLC != 8) return;
    if (rx->StdId == GM6020_FEEDBACK_BASE_ID + 5U) {
        yaw_feedback_ms = HAL_GetTick();
        ++yaw_feedback_count;
        return; // Yaw is independent of the eight odometry motors.
    }
    if (rx->StdId < 0x201 || rx->StdId > 0x208) return;
    unsigned index = rx->StdId - 0x201;
    motor_ms[index] = HAL_GetTick();
    motors_seen |= 1U << index;
}

static void RecordCommand(volatile CommandSource *source, int16_t spin, int16_t yaw,
                          int16_t vx, int16_t vy, uint32_t now, uint8_t qualifies) {
    if (!qualifies || !source->valid || now - source->ms > LINK_MAX_GAP_MS)
        source->streak = 0;
    if (qualifies && source->streak < LINK_CONFIRM_FRAMES) ++source->streak;
    if (!source->valid || now - source->ms >= NAVI_COMMAND_TIMEOUT_MS) source->yaw = 0;
    source->spin = spin;
    source->vx = vx;
    source->vy = vy;
    source->yaw += yaw;
    source->ms = now;
    source->valid = 1;
}

static void MotionRx(void *context) {
    const CAN_Rx_Msg *rx = &((CAN_DRIVES *)context)->rx_msg;
    if (rx->IDE != CAN_ID_STD || rx->RTR != CAN_RTR_DATA) return;
    const uint32_t now = HAL_GetTick();
    if (rx->DLC != 8) {
        if (rx->StdId == CAN_REMOTE_CONTROL_ID) direct.streak = 0;
        if (rx->StdId == CAN_CHASSIS_MOTION_ID) navigation.streak = 0;
        return;
    }
    if (rx->StdId == CAN_NAVI_HEARTBEAT_ID) {
        NaviHeartbeat beat;
        memcpy(&beat, rx->Data, 8);
        if (beat.magic != NAVI_HEARTBEAT_MAGIC ||
            (board_seen && beat.uptime_ms == heartbeat_uptime)) return;
        if (!heartbeat_live || now - heartbeat_ms >= NAVI_HEARTBEAT_TIMEOUT_MS ||
            beat.uptime_ms - heartbeat_uptime >= NAVI_HEARTBEAT_TIMEOUT_MS) {
            navigation.valid = 0;
            navigation.streak = 0;
            nav_restart = 1;  // A restarted H743 may already send 0x201 before the next tick.
        }
        heartbeat_ms = now;
        heartbeat_uptime = beat.uptime_ms;
        board_seen = heartbeat_live = 1;
    } else if (rx->StdId == CAN_REMOTE_CONTROL_ID) {
        NaviRemote raw;
        memcpy(&raw, rx->Data, 8);
        if (abs(raw.spin) > 660 || abs(raw.yaw) > 660 ||
            abs(raw.forward) > 660 || abs(raw.right) > 660) {
            direct.streak = 0;
            return;
        }
        const uint8_t centered = abs(raw.spin) <= LINK_CENTER_BAND &&
            abs(raw.yaw) <= LINK_CENTER_BAND && abs(raw.forward) <= LINK_CENTER_BAND &&
            abs(raw.right) <= LINK_CENTER_BAND;
        chassis_remote = raw;
        // Neutral qualification is only for the handover. Keep 0x200 Yaw at
        // full resolution and never reinterpret it as a 0x201 angular step.
        if (centered && chassis_mode == CHASSIS_WAIT_CENTER) raw = (NaviRemote){0};
        RecordCommand(&direct, raw.spin, raw.yaw, Navi_AxisMmps(raw.right),
                      Navi_AxisMmps(raw.forward), now, centered && chassis_mode == CHASSIS_WAIT_CENTER);
    } else if (rx->StdId == CAN_CHASSIS_MOTION_ID) {
        NaviMotion cmd;
        memcpy(&cmd, rx->Data, 8);
        if (abs(cmd.spin) > 660 || abs(cmd.yaw_step) > 330 ||
            abs(cmd.vx) > 1200 || abs(cmd.vy) > 1200) {
            navigation.streak = 0;
            return;
        }
        const uint8_t ready = heartbeat_live && now - heartbeat_ms < NAVI_HEARTBEAT_TIMEOUT_MS &&
                              direct.valid && now - direct.ms < NAVI_COMMAND_TIMEOUT_MS;
        RecordCommand(&navigation, cmd.spin, cmd.yaw_step, cmd.vx, cmd.vy, now, ready);
    }
}

// Called with interrupts masked. No mode may reuse yaw increments from another tick.
static uint8_t SelectMotion(uint32_t now, uint8_t wheels_ok, CommandSource *cmd) {
    if (nav_restart && chassis_mode == CHASSIS_NAVIGATION) chassis_mode = CHASSIS_WAIT_NAV;
    nav_restart = 0;
    if (now - heartbeat_ms >= NAVI_HEARTBEAT_TIMEOUT_MS) heartbeat_live = 0;
    if (now - direct.ms >= NAVI_COMMAND_TIMEOUT_MS || !wheels_ok) direct.valid = 0;
    if (now - navigation.ms >= NAVI_COMMAND_TIMEOUT_MS || !wheels_ok) navigation.valid = 0;
    if (!heartbeat_live || !navigation.valid || !direct.valid) navigation.streak = 0;

    if (chassis_mode == CHASSIS_BOOT && now - boot_ms >= LINK_BOOT_MS)
        chassis_mode = board_seen ? CHASSIS_WAIT_NAV : CHASSIS_DIRECT;

    volatile CommandSource *source = NULL;
    if (chassis_mode != CHASSIS_BOOT) {
        // If only 0x201 is arriving, do not bypass avoidance on a partial link.
        if (heartbeat_live || navigation.valid) {
            if (heartbeat_live && navigation.valid && direct.valid &&
                (chassis_mode == CHASSIS_NAVIGATION || navigation.streak >= LINK_CONFIRM_FRAMES)) {
                chassis_mode = CHASSIS_NAVIGATION;
                source = &navigation;
            } else {
                chassis_mode = CHASSIS_WAIT_NAV;
            }
        } else {
            if (chassis_mode == CHASSIS_NAVIGATION || chassis_mode == CHASSIS_WAIT_NAV) {
                direct.streak = 0;
                chassis_mode = CHASSIS_WAIT_CENTER;
            }
            if (chassis_mode == CHASSIS_WAIT_CENTER && direct.valid &&
                direct.streak >= LINK_CONFIRM_FRAMES) chassis_mode = CHASSIS_DIRECT;
            if (chassis_mode == CHASSIS_DIRECT && direct.valid) source = &direct;
        }
    }
    if (source) *cmd = *source;
    direct.yaw = navigation.yaw = 0;
    return source != NULL;
}

void Chassis_LinkInit(void) {
    boot_ms = HAL_GetTick();
    CAN_RegisterCallback(&user_can_1, WheelFeedback);
    CAN_RegisterCallback(&user_can_2, MotionRx);
    link_ready = 1;
}

void Chassis_Tick(void) {
    const uint32_t now = HAL_GetTick();
    if (!link_ready || (now & 1U)) return;
    CommandSource cmd = {0};
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t fresh = motors_seen == 0xff;
    for (unsigned i = 0; i < 8; ++i)
        if (now - motor_ms[i] >= 20U) fresh = 0;
    const uint8_t enabled = SelectMotion(now, fresh, &cmd);
    __set_PRIMASK(mask);

    static uint8_t previous_valid;
    if (fresh) {
        SwerveChassis_InverseKinematics(&user_swerve_chassis);
        const uint32_t dt = now - chassis_heading.sample_ms;
        if (previous_valid && dt <= 10U) {
            chassis_heading.heading_deg = Math_WrapAngleDeg(chassis_heading.heading_deg +
                user_swerve_chassis.omega_current * (0.001f * RAD_TO_DEG_FACTOR) * dt);
        }
        chassis_heading.sample_ms = now;
        CAN_Send(&user_can_2, CAN_GYROSCOPE_ID, (uint8_t *)&chassis_heading, 8);
    }
    previous_valid = fresh;
    const float omega = fresh ? user_swerve_chassis.omega_current : 0.0f;
    const uint8_t is_direct = chassis_mode == CHASSIS_DIRECT;
    // The original 0x200 and 0x201 handlers use different yaw units and
    // opposite wheel-omega compensation. Integrate each received delta once.
    const float step = is_direct ? cmd.yaw * 0.00035f : cmd.yaw / 600.0f;
    if (enabled) {
        gimbal_respect_chassis_angle += (is_direct ? omega : -omega) * 0.1925f - step;
    }
    if (fresh) {
        can_chassis_condition.vx_current = (int16_t)(user_swerve_chassis.vx_current * 1000.0f);
        can_chassis_condition.vy_current = (int16_t)(user_swerve_chassis.vy_current * 1000.0f);
        can_chassis_condition.gimbal_respect_chassis_angle = gimbal_respect_chassis_angle;
        CAN_Send(&user_can_2, CAN_CHASSIS_CONDITION_ID, (uint8_t *)&can_chassis_condition, 8);
    }
    static uint8_t active;
    if (!enabled) {
        // On link loss release all current outputs instead of feeding stale wheel data to PID.
        if (active) {
            const uint8_t zero[8] = {0};
            CAN_Send(&user_can_1, C6x0_CURRENT_CONTROL_ID_1, zero, 8);
            CAN_Send(&user_can_1, GM6020_CURRENT_CONTROL_ID_1, zero, 8);
            CAN_Send(&user_can_1, GM6020_CURRENT_CONTROL_ID_2, zero, 8);
        }
        return;
    }
    active = 1;
    CartesianCoord_Point input = {cmd.vx / 1000.0f, cmd.vy / 1000.0f, 0}, move;
    RotateZ_Cartesian(&input, -gimbal_respect_chassis_angle, &move);
    const float spin_limit = 0.8f * TWO_PI;
    float spin = is_direct ? cmd.spin * 0.015f : cmd.spin * spin_limit / 660.0f;
    if (spin > spin_limit) spin = spin_limit;
    if (spin < -spin_limit) spin = -spin_limit;
    SwerveChassis_Kinematics(&user_swerve_chassis, move.x, move.y, spin);
    SwerveChassis_Set_Motor_Target(&user_swerve_chassis);
    DJI_Motor_Set_State(&YAW_GM6020, gimbal_respect_chassis_angle + omega * (is_direct ? 10.0f : -13.0f));
    DJI_Motor_Old_Execute(&user_can_1);
    DJI_Motor_Execute(&user_can_1);
    if (!is_direct) gimbal_respect_chassis_angle -= step * 0.5f;
}

// 蜂鸣器
BUZZER_DRIVES user_buzzer_1 = {0};

// 启动音乐
STARTUP_MUSIC_DRIVES user_startup_music = {0};
SysTick_Task user_startup_music_task = {0};

// PID 控制器
PID_Controller FR_M3508_PID = {0};
PID_Controller FL_M3508_PID = {0};
PID_Controller RR_M3508_PID = {0};
PID_Controller RL_M3508_PID = {0};

// LADRC 控制器
LADRC_Controller YAW_GM6020_LADRC = {0};

// 大疆电机
DJI_MOTOR_DRIVES FR_M3508 = {0};
DJI_MOTOR_DRIVES FL_M3508 = {0};
DJI_MOTOR_DRIVES RR_M3508 = {0};
DJI_MOTOR_DRIVES RL_M3508 = {0};

// 大疆电机
DJI_MOTOR_OLD_DRIVES FR_GM6020 = {0};
DJI_MOTOR_OLD_DRIVES FL_GM6020 = {0};
DJI_MOTOR_OLD_DRIVES RR_GM6020 = {0};
DJI_MOTOR_OLD_DRIVES RL_GM6020 = {0};

DJI_MOTOR_DRIVES YAW_GM6020 = {0};

// 舵轮底盘
SwerveChassisState user_swerve_chassis = {0};

// 云台相对于底盘的多圈角度 单位：度
float gimbal_respect_chassis_angle = 0.0f;

// 陀螺仪
HWT906_DRIVES user_gyroscope_1 = {0};