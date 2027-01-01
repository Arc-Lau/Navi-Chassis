#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include <stdint.h>

// 上电零初始化。里程计坐标轴与首次有效采样时的底盘解算坐标轴重合。
typedef struct {
    float x_m, y_m;
    float heading_deg;          // 与 CAN2 0x202 同向，范围 [-180, 180]
    uint32_t sample_ms;         // 最近一次有效轮组反馈的底盘时刻
    uint8_t valid;              // 轮组反馈有效，不代表没有累计漂移
} ChassisOdometry;

// 速度为底盘系 m/s 和 rad/s。反馈中断时保留位姿，恢复首帧只重建时间基准。
void Odometry_Update(ChassisOdometry *odom, uint32_t now_ms, uint8_t fresh,
                     float vx_mps, float vy_mps, float omega_rad_s);

#endif
