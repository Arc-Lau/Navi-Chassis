#include "../User_Application/odometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void near_value(float actual, float expected, float tolerance) {
    assert(fabsf(actual - expected) <= tolerance);
}

int main(void) {
    ChassisOdometry odom = {0};
    Odometry_Update(&odom, 1000, 1, 1, 0, 1);
    assert(odom.valid && odom.x_m == 0 && odom.heading_deg == 0);
    for (unsigned i = 1; i <= 500; ++i)
        Odometry_Update(&odom, 1000 + i * 2, 1, 1, -0.5f, 0);
    near_value(odom.x_m, 1, 0.0001f);
    near_value(odom.y_m, -0.5f, 0.0001f);

    // Quarter turn in place, then translate along the rotated body X axis.
    const float quarter_turn = 1.570796327f;
    for (unsigned i = 1; i <= 500; ++i)
        Odometry_Update(&odom, 2000 + i * 2, 1, 0, 0, quarter_turn);
    near_value(odom.heading_deg, 90, 0.002f);
    near_value(odom.x_m, 1, 0.0001f);
    near_value(odom.y_m, -0.5f, 0.0001f);
    Odometry_Update(&odom, 3010, 1, 1, 0, 0);
    near_value(odom.y_m, -0.49f, 0.0001f);

    // Both rotation directions, crossing the heading wrap at half a circle.
    for (int direction = -1; direction <= 1; direction += 2) {
        odom = (ChassisOdometry){0};
        Odometry_Update(&odom, 0, 1, 0, 0, 0);
        for (unsigned i = 1; i <= 2000; ++i) {
            Odometry_Update(&odom, 2 * i, 1, quarter_turn, 0, direction * quarter_turn);
            assert(fabsf(odom.heading_deg) <= 180);
            if (i == 500) {
                near_value(odom.x_m, 1, 0.0002f);
                near_value(odom.y_m, direction, 0.0002f);
            }
        }
        near_value(odom.x_m, 0, 0.0003f);
        near_value(odom.y_m, 0, 0.0003f);
        near_value(odom.heading_deg, 0, 0.01f);
    }

    odom = (ChassisOdometry){0};
    Odometry_Update(&odom, UINT32_MAX - 1U, 1, 0, 0, 0);
    Odometry_Update(&odom, 0, 1, 1, 0, 0);
    near_value(odom.x_m, 0.002f, 1e-6f);
    Odometry_Update(&odom, 2, 0, 10, 10, 10);
    assert(!odom.valid && odom.sample_ms == 0);
    Odometry_Update(&odom, 4, 1, 10, 10, 10);
    Odometry_Update(&odom, 4, 1, 10, 10, 10);
    Odometry_Update(&odom, 20, 1, 10, 10, 10);
    Odometry_Update(&odom, 22, 1, 1, 0, 0);
    near_value(odom.x_m, 0.004f, 1e-6f);
    assert(odom.valid && odom.y_m == 0 && odom.heading_deg == 0);
    puts("Odometry tests passed");
    return 0;
}
