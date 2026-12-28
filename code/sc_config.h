#ifndef SC_CONFIG_H
#define SC_CONFIG_H
/* 智能车集中配置。首次上电保持驱动输出禁用；所有假设必须实车确认。 */
#define SC_MOTOR_ENABLE 0         /* 确认驱动线序、舵机限位、编码器和场地安全后才改为1 */
#define SC_ENCODER_ENABLE 0       /* 未确认实际编码器，先禁止里程推算 */
#define SC_FLASH_ENABLE 0         /* 确认 DFlash 10/11 页无其他用途后才允许写入 */
#define SC_SCREEN_114 0           /* 0=IPS200 SPI; 1=IPS114 SPI */
#define SC_COMPETITION 0          /* 正式比赛设为1，禁用遥控数据接收 */
#define SC_GPS_BAUD 9600          /* DX-GP21-A实际波特率待核实 */
#define SC_ENCODER_M_PER_COUNT 0.001f /* 示例值，实测一圈距离/计数后修改 */
#define SC_ENCODER_SIGN 1
#define SC_GYRO_SIGN 1
#define SC_STEER_SIGN 1
#define SC_RC_STEER_SIGN 1
#define SC_RC_THROTTLE_SIGN 1
#define SC_RC_OVERRIDE_ENABLE 0 /* 确认CH3开关映射后启用自主接管 */
#define SC_RC_CENTER 992         /* SBUS常见标称值，须在屏幕实测校准 */
#define SC_RC_SPAN 820
#define SC_RC_TIMEOUT_MS 150
#define SC_SERVO_CENTER_US 1500
#define SC_SERVO_RANGE_US 250    /* 保守限位，实际转向需架空校准 */
#define SC_MAX_DUTY 2000         /* PWM_DUTY_MAX=10000，初始限制20% */
#define SC_MAX_SPEED 0.35f       /* m/s，低速调试目标 */
#define SC_RECORD_SPACING 0.15f  /* m */
#define SC_ROUTE_MAX 200
#define SC_ROUTE_SLOT_A 10
#define SC_ROUTE_SLOT_B 11
#define SC_PI 3.14159265358979323846f
#endif
