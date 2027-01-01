#include "../odometry.h"
#include "../../User_Algorithm/user_coord.h"

// 与原底盘航向积分的最大允许采样间隔一致。
#define ODOM_MAX_INTERVAL_MS 10U

void Odometry_Update(ChassisOdometry *odom, uint32_t now_ms, uint8_t fresh,
                     float vx_mps, float vy_mps, float omega_rad_s) {
    if (!fresh) {
        odom->valid = 0;
        return;
    }

    // 无符号差值允许 HAL_GetTick() 回绕。长间隔不使用当前速度补算。
    const uint32_t dt_ms = now_ms - odom->sample_ms;
    if (odom->valid && dt_ms > 0U && dt_ms <= ODOM_MAX_INTERVAL_MS) {
        const float dt_s = 0.001f * dt_ms;
        const float delta_deg = omega_rad_s * (0.001f * RAD_TO_DEG_FACTOR) * dt_ms;
        // 先求区间中点再折返航向，避免跨越 ±180° 时中点跳到 0°。
        float sin_mid, cos_mid;
        arm_sin_cos_f32(odom->heading_deg + 0.5f * delta_deg, &sin_mid, &cos_mid);
        odom->x_m += (vx_mps * cos_mid - vy_mps * sin_mid) * dt_s;
        odom->y_m += (vx_mps * sin_mid + vy_mps * cos_mid) * dt_s;
        odom->heading_deg = Math_WrapAngleDeg(odom->heading_deg + delta_deg);
    }
    odom->sample_ms = now_ms;
    odom->valid = 1;
}
