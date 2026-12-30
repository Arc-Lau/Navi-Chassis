# 大疆A板基础框架

该项目为RoboMaster大赛，昆明理工大学昆蓬南冥战队的大疆A板的基础框架。

## Navi 底盘

上电先等待 500 ms。未接 H743 时使用云台的 0x200 遥控直连，直连不提供避障。运行中导航板掉线时先停机，遥控器四项回中后才可直连。接回 H743 后自动恢复导航。详见[状态、心跳与台架测试](../NaviBoard-H743/README.md#导航与遥控直连自动切换)。工程引用上一级的 [NaviCan.h](../NaviCan.h)。

直连排查时先架空车轮，确认 `chassis_mode == CHASSIS_DIRECT`。NDJ6 拨轮上电先回中，无需切换开关。右摇杆横向动作时看 `chassis_remote.yaw`，拨轮动作时看 `chassis_remote.spin`。这两项是底盘收到的 0x200 前四字节解码结果。旋转目标看 `user_swerve_chassis.omega_target`，云台目标和输出看 `YAW_GM6020_LADRC.set` 与 `.out`。CAN1 的 0x209 反馈应让 `yaw_feedback_count` 持续递增，`yaw_feedback_ms` 记录最近一次反馈时刻。0x2FE 前两字节为 Yaw 电流指令。

### 底盘几何与航向校准

本车的前后和左右舵轴间距均为 312 mm。中心到舵轴距离为 312 / √2 ≈ 220.617 mm。轮径为 114 mm，M3508 P19 原装减速箱按 3591 / 187 计算，假定输出轴到车轮之间没有额外变速。参数集中在 [bsp_config.h](Core/Inc/bsp_config.h)，同时用于速度指令和里程计反馈。若有额外传动，需将其计入总减速比。激光安装半径 297 mm 在 NaviStudio 设置。

更换参数后，先架空检查轮组方向，再低速验证直行和原地旋转。车体静止时在 NaviStudio 点云页将累计转角归零，对准地面标记分别正反转一圈，绝对值应接近 360°。若有偏差，记录实际圈数和累计读数，核对传动比、转向零点、轮胎打滑和电机反馈连续性。航向已经由底盘解算，上位机不再额外乘比例系数。

## 硬件平台

- **MCU**: STM32F427IIH6 (180MHz, Cortex-M4)

## 项目结构

```
├── Core/                           # 框架使用时主要关注下面四个文件即可
│   ├── Inc/
│   │   └── bsp.h                   # 在此处声明要使用的模块
│   └── Src/
│       ├── bsp.c                   # 在此处用零初始化（零填充）模块
│       ├── main.c                  # 主程序，用 Init 函数真正初始化（而非零填充）模块
│       └── stm32f4xx_it.c          # 中断处理
├── Drivers/
│   └── CMSIS/
│       └── DSP/                    # DSP 数学库
├── SEGGER_RTT/
│   ├── SEGGER_RTT.c/h              # RTT 核心功能
│   └── user_JScope_Transmit.c/h    # JScope 数据传输
├── User_Algorithm/
│   │   ├── user_coord.c/h          # 坐标变换
│   │   └── user_fir.c/h            # FIR 滤波器
│   └── User_Controller/
│       ├── user_pid.c/h            # 位置式 PID
│       ├── user_inc_pid.c/h        # 增量式 PID
│       ├── user_adrc.c/h           # 自抗扰控制器
│       ├── user_ladrc.c/h          # 线性自抗扰控制器
│       └── user_cascade.c/h        # 串级控制器
├── User_Application/
│   └── swerve_chassis.c/h          # 舵轮底盘控制
├── User_Architect/
│   ├── user_codec.c/h              # 编解码工具
│   ├── user_delay.c/h              # 延时功能
│   ├── user_queue.c/h              # 无锁队列
│   └── user_ring_buffe.c/h         # 环形缓冲区
├── User_Drives/
│   ├── user_adc.c/h                # ADC 采集
│   ├── user_can.c/h                # CAN 总线
│   ├── user_dji_bus.c/h            # DBUS 遥控器协议
│   ├── user_led.c/h                # LED 控制
│   ├── user_pwm.c/h                # PWM 输出
│   ├── user_uart.c/h               # UART 通信
│   └── User_Motor/                 # 电机驱动模块
│       └── user_dji_motor.c/h      # 大疆电机驱动
└── User_Lib/
    └── user_music.h                # 启动音乐
```

## 许可证

本项目基于 STMicroelectronics 提供的 HAL 库开发。
