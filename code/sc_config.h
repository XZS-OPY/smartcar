/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SC_CONFIG_H
#define SC_CONFIG_H

/* 单有刷电机 P21.2 DIR / P21.4 PWM，舵机 P33.9。上电锁定，回中后按 K3 解锁。 */
#define SC_MOTOR_ENABLE       1      /* 0 = 仅监测，禁用驱动及舵机 PWM */
#define SC_MOTOR_DIR          0      /* 前进时的 DIR 电平，倒车时取反 */
#define SC_MAX_DUTY           2000   /* 满量程 10000，前进上限 20% */
#define SC_REVERSE_DUTY       1500   /* 倒车上限 15% */
#define SC_DIRECTION_PAUSE_MS 20u   /* 换向前保持零 PWM 的最短时间 */
#define SC_SERVO_CENTER_US    1500
#define SC_SERVO_RANGE_US     550
#define SC_SERVO_MIN_US  950         //舵机转向下限
#define SC_SERVO_MAX_US  2050        //舵机转向上限
#define SC_STEER_SIGN         1      /* 正的控制量应使车左转 */
#define SC_GYRO_SIGN          1      /* 左转时屏幕 Yaw 应增加 */
#define SC_SCREEN_114         0      /* 0 = IPS200 SPI，1 = IPS114 SPI */

/* SBUS：实测通道中位、方向和开关。辅助通道取值 3..6，设 0 禁用该键。 */
#define SC_RC_STEER_CENTER    992
#define SC_RC_THROTTLE_CENTER 992
#define SC_RC_SPAN            820
#define SC_RC_STEER_SIGN      1
#define SC_RC_THROTTLE_SIGN   1
#define SC_RC_RECORD_CH       3      /* 开始 / 结束 */
#define SC_RC_MARK_CH         4      /* 立即采样并标记 */
#define SC_RC_UNDO_CH         5      /* 撤销上一个标记 */
#define SC_RC_SAVE_CH         6      /* 停车后写入 Flash */
#define SC_RC_SWITCH_LOW      1300
#define SC_RC_SWITCH_HIGH     1500
#define SC_RC_TIMEOUT_MS      150u
#define SC_NEUTRAL_MS         250u
#define SC_REPLAY_HOLD_MS     1000u
#define SC_CONTROL_MS         10u
#define SC_CONTROL_TIMEOUT_MS 80u

/* 仅 IMU。时间轴上同时保存实际输出和相对航向，不推算米制坐标。 */
#define SC_SAMPLE_MS          50u
#define SC_ROUTE_MAX          672u
#define SC_YAW_KP             0.012f /* 每度误差对应的转向修正 */
#define SC_YAW_TRIM_MAX       0.30f
#define SC_YAW_ABORT_DEG      40.0f
#define SC_FLASH_ENABLE       1      /* 仅显式保存时写入，非本版本数据不覆盖 */
#define SC_ROUTE_SLOT_A       10
#define SC_ROUTE_SLOT_B       11

#if SC_MAX_DUTY > 10000 || SC_MAX_DUTY <= 0 || SC_RC_SPAN <= 0
#error Check motor or SBUS settings
#endif
#if SC_REVERSE_DUTY > 10000 || SC_REVERSE_DUTY <= 0 || SC_DIRECTION_PAUSE_MS < SC_CONTROL_MS || (SC_MOTOR_DIR != 0 && SC_MOTOR_DIR != 1)
#error Check reverse duty, direction pause and forward DIR level
#endif
#if SC_RC_SWITCH_LOW >= SC_RC_SWITCH_HIGH || SC_SAMPLE_MS < SC_CONTROL_MS || SC_ROUTE_MAX < 3
#error Check switch thresholds and route sampling
#endif
#if SC_FLASH_ENABLE && (SC_ROUTE_SLOT_A == SC_ROUTE_SLOT_B || SC_ROUTE_SLOT_A < 0 || SC_ROUTE_SLOT_B < 0 || SC_ROUTE_SLOT_A >= 12 || SC_ROUTE_SLOT_B >= 12)
#error Select two distinct TC264 DFlash pages in the range 0..11
#endif
#endif
