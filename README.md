# smartcar

第 22 届全国大学生智能汽车竞赛「凌空飞渡」R 车模 TC264 地面调试/自主路径参考工程。

## 工程结构

保留逐飞 TC264 原开源库及 ADS 工程结构；新增功能代码均放在 `code/`。进入 ADS 后刷新工程并执行 Build Project（不是 Debug/烧录）。原作者署名及 GPL-3.0-or-later 许可见 libraries/doc/GPL3_permission_statement.txt；新增模块采用相同许可。第三方 SDK 和库保留原许可声明。

| 文件 | 功能 |
|---|---|
| sc_config.h | 模型、限幅、采点距离、存储页、校准及安全开关 |
| sc_board.c/h | 与逐飞库衔接：IMU、GPS、单路 SBUS RX、编码器、PWM、屏幕、按键、Flash |
| sc_serial.c/h | 25 字节 SBUS 6 通道解析、丢帧/失控标志、NMEA RMC 校验与解析 |
| sc_route.c/h | 相对坐标里程计、采点、插入、删除、坐标微调、CRC32 |
| sc_control.c/h | 路径点顺序跟踪、航向比例/速度 PID 与限幅 |
| sc_app.c/h | 模式管理、按键界面、录制、编辑、回放、参数、调车 |
| user/cpu0_main.c / user/isr.c | 原工程入口调用和定时/UART2/UART3 中断转发 |
| tests/core_test.c.txt | 电脑端 C99 测试（.txt 防止 ADS 把测试 main 编进车载固件） |

## 连接（逐飞 TC264 V2.6 原理图）

| 设备 | 信号 |
|---|---|
| IMU660RA | SPI0: P20.11 SCK / P20.14 MOSI / P20.12 MISO / P20.13 CS |
| GPS DX-GP21-A | UART3 P15.7 RX（接模块 TX）；P15.6 TX 可不接；波特率配置默认 9600，尚未核对实物 |
| 逐飞 2.4G 枪式遥控器 | 原库 uart_receiver 明确使用 SBUS 100000、8E2、25 字节帧；接收机 TX → UART2 P10.6 RX，电源、共地；P10.5 TX 不接，不占 6 个 GPIO |
| 3003 前轮舵机 | P33.9 PWM 50 Hz，中值 1500 us、初始范围 ±250 us（需台架校准） |
| 有刷电机 | 默认假设单电机，P5: P21.2 DIR / P21.4 PWM（ATOM0_CH2），实际线序及正方向待确认 |
| 编码器 | 默认假设 P11：P33.7 A / P33.6 B（TIM2）正交编码器；实际型号、计数方向和每计数距离待确认 |
| SPI 屏 | SPI2 P15.3 SCK / P15.5 MOSI / P15.1 RST / P15.0 DC / P15.2 CS / P15.4 BL；默认 IPS200，若实际为 IPS114 修改 SC_SCREEN_114 |
| 按键 | K1=P20.6，K2=P20.7，K3=P11.2，K4=P11.3，低电平有效 |

接收机原库的声明与实现是协议依据；实际器件信号电平、供电、电机与编码器的插口线序必须以实物/说明书确认。主板 RX 接接收机 TX，并共地，不能将5V信号直接接到不耐受的输入。调试时先断开驱动板电源和舵机，不要将未确认方向的电机带负载运行。

## 初次使用

默认 SC_MOTOR_ENABLE=0、SC_ENCODER_ENABLE=0、SC_FLASH_ENABLE=0：未确认配置时禁止电机输出、里程录制以及擦写 Flash。先看 Monitor 的 IMU、GPS、遥控 CH1/2 数据；静止上电约 1 秒用于陀螺仪零偏校准。确认编码器 P11 接线、计数正负和距离标定后，设置 SC_ENCODER_ENABLE=1。每计数距离=车轮一圈实际行驶距离 / 实际计数，不能直接采用示例值。确认电机 DIR/PWM、有刷驱动有效电平和舵机机械限位后才启用输出，必须在封闭场地低速验证，手边保留物理断电开关。代码开关不能代替硬件急停。

Flash 设计将 DFlash 第10、11逻辑页作为双槽：写入新槽、读取验证 CRC、保留旧槽，断电后选择最新有效记录。确认设备上没有历史数据使用这些页，再打开 SC_FLASH_ENABLE，并实测保存、关电、重启加载。禁止运行时擦写。点数上限 200；采点默认每 0.15m，约 30m 量级路线（由间距调整）；不能保证复刻精度。

## 界面和操作

英文菜单以适配逐飞库内置 ASCII 字体，中文注释和本说明解释功能。
- Menu：K1/K2 上下，K3 进入；K4 返回或停止。
- Monitor：航向、速度、GPS 与遥控状态、通道数值，K3 清零当前相对坐标。
- Record：K3 开始，推车或有效遥控调车采点；K3/K4 停止；K1 保存；K2 恢复之前路线。默认不用 GPS，坐标 X 为起跑方向、Y 为左侧。
- Edit：K3 切换 Select、X、Y、insert、delete、save、clear；K1/K2 选点或 ±5cm；插入/删除/确认/清除用 K2，K4 取消未确认编辑；起始点固定。保存失败时只保留 RAM。
- Replay：将车放回相同起点和朝向，K3 显式启动、K4 停止；显示当前目标、偏差、速度。终点、过大偏差、时序故障和目标超时停止。
- Settings：K3 切换速度、采点间距、转向 Kp、舵机中值、GPS 修正和速度 PID；K1/K2 调整；默认 GPS 修正关闭。该版设置不写入 Flash。
- Manual：K3 启动手动调试，遥控油门回中位后才接管，K4 停止。自动模式独立于遥控；只有 SC_RC_OVERRIDE_ENABLE=1 且确认 CH3 开关映射后才允许临时手动接管；失联清除旧油门并恢复已启动的有效自主路径。纯手动失联停车。SC_COMPETITION=1 时不开启接收机串口。

GPS 修正为可选、低增益局部校正；普通 GNSS 有米级误差，航向/里程漂移不可避免。实际回放必须校准并留足安全距离。本版只做地面路径记录/回放基础，不含视觉锥桶检测、坡道/翼控制、自主跨越或绕行策略的完整赛场实现；无实物和完整赛题条件不得宣称参赛可用。

## 规则和参考来源

- 总则（仍修订）：https://blog.csdn.net/zhuoqingjoking97298/article/details/171017946
- 凌空飞渡答疑：https://blog.csdn.net/zhuoqingjoking97298/article/details/171081620
- 专项赛题：https://blog.csdn.net/zhuoqingjoking97298/article/details/171080086 （当前未能取得正文，应以官方最终发布为准）
- 器件列表：https://blog.csdn.net/zhuoqingjoking97298/article/details/171411637
- 逐飞 TC264 开源库及 V2.6 主板原理图：https://gitee.com/seekfree/TC264_Library
- 逐飞遥控器资料：https://gitee.com/seekfree/Gun_Remote

R 车模、常规 GNSS、IMU 使用须符合当年规则；RTK、比赛中无线控制不允许。现有 3003 舵机、普通电机和通用主板仅用于调试，正式比赛限定配件、自制主板、过程留痕及赛题最终要求必须由参赛队伍复核。本次采用 AI 辅助开发，需保留自主设计、验证、改进记录。

## 验证

使用 Windows MinGW GCC 运行 `powershell -ExecutionPolicy Bypass -File tests/run_core_tests.ps1`，测试纯算法、路线读写数据校验、点插删改、里程推算、路径跟踪、SBUS 标志与 NMEA 校验。ADS TASKING 目标编译、板上存储、屏幕、无线、导航与实车性能须另行验证。未烧录、未启动车辆。

本次实际验证：MinGW GCC 两组测试通过（路线/CRC/里程/跟踪/SBUS/NMEA；模拟模式切换、无遥控自主运行、失联回归自主）。板级模块采用模拟逐飞 API 做默认与启用分支 C99 语法检查通过。真实 TASKING 编译器独立运行被非商业许可限制；ADS 无界面构建又遇到 Workbench 初始化错误，因此尚无本版 TC264 ELF，不能直接烧录旧 Debug 产物。请在原 ADS 图形界面刷新并 Build Project。