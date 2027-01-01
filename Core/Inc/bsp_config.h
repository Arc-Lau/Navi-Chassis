#ifndef USER_BSP_CONFIG_H
#define USER_BSP_CONFIG_H

/* 全局配置 ------------------------------------------------------------------*/


/* 正方形舵轮底盘。半径为相邻舵轴间距除以 sqrt(2)，单位为米。 */
#define CHASSIS_STEER_SPACING_M     0.305f
#define CHASSIS_WHEELBASE_RADIUS_M  (CHASSIS_STEER_SPACING_M * 0.7071067812f)
#define CHASSIS_WHEEL_RADIUS_M      (0.116f / 2.0f)
#define CHASSIS_DRIVE_RATIO         (3591.0f / 187.0f)  /* M3508 P19 原装减速箱直驱 */
/* 按四轮反解角速度的符号校正。方向对应本车俯视实测结果。 */
#define CHASSIS_OMEGA_SCALE_POS     1.0232f  /* 正值，顺时针 */
#define CHASSIS_OMEGA_SCALE_NEG     1.0103f  /* 负值，逆时针 */

/* 接口定义 ------------------------------------------------------------------*/
#define MAX_SYSTICK_TASK      (32)        /* 滴答定时器最大任务数量 */

#define UART_NUM              (5)         /* 开发板的 UART 总数 */
#define UART_CALLBACK_NUM     (8)         /* 最大回调函数数量 */

#define CAN_NUM               (2)         /* 开发板的 CAN 总数 */
#define CAN_CALLBACK_NUM      (8)         /* 最大回调函数数量 */

#define ADC_NUM               (3)         /* 开发板的 ADC 总数 */
#define ADC_CHANNEL_MAX       (16)        /* 单个 ADC 的最大通道数 */
#define ADC_CALLBACK_NUM      (8)         /* 最大回调函数数量 */

#define DJI_MOTOR_NUM         (16)        /* 大疆电机最大挂载数量 */

#define STP23_NUM             (5)         /* 最多可挂载的 STP23 单点激光测距传感器数量 该传感器需要独占串口 所以通常不会超过总串口数量 */
#define STP23_CALLBACK_NUM    (8)         /* STP23 单点激光测距模块每个实例的最大回调函数数量 */


/* 全局结构体 ----------------------------------------------------------------*/


#endif // USER_BSP_CONFIG_H
