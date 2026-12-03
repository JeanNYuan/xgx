> 2026-12-02更新：原8号总线夹爪已停用，改为PD15 / TIM4_CH4 SG90，800μs夹紧、2000μs松开。以下涉及8号舵机的历史操作不再使用；当前见[SG90整车调试](SG90夹爪整车调试.md)。

> 文档整理于2026-12-02。下文源码、固件和脚本路径均相对于STM32_ElectricControl工程根目录。当前总入口见[工程README](../../README.md)，整车任务见[联调说明](../联调/整车视觉联调与动作组.md)。

> 当前单机构页支持ROBOT_CAN，以及空闲时的ROBOT_MISSION；完整任务请使用ROBOT_MISSION和整车联调页。同一串口先断开再换页。

# XGX 开发与调试

打开本目录 xgx.code-workspace，或在 VS Code 直接打开 STM32_ElectricControl 文件夹。
本工程使用已安装的 Keil ARMClang 编译，EmberProbe 负责下载、运行、断点和变量监视。

## 改代码、编译与烧录

1. 在 VS Code 修改代码并保存。
2. 打开左侧“运行和调试”，在顶部下拉框选择需要的固件。
3. 按 F5。对应 preLaunchTask 会先编译该目标，再让 EmberProbe 下载匹配的 ELF 并加载同一文件中的调试符号。
4. 程序会停在 main，再按一次 F5 继续运行。串口上位机需要 MCU 正在运行才能收到反馈。
5. 修改代码后结束本次调试，再按 F5 走新一轮编译、下载。编译失败时下载流程会中止。

Ctrl+Shift+B 会弹出固件选择菜单，只执行编译。
需要全量重编译时，用“终端 → 运行任务 → 重新编译所选固件”。
固件路径从 MDK-ARM/xiaogongxun.uvprojx 读取。
Keil CLI 默认路径是 D:\Keil_v5\UV4\UV4.exe。

| 目标 | 功能 | 固件 AXF |
| --- | --- | --- |
| ROBOT_CAN | 底盘、龙门架、云台手动调试，USART1 上位机 | MDK-ARM/robot_can/xiaogongxun_robot.elf |
| ZDT42_VISION | USART3 接视觉，USART1 接调试上位机 | MDK-ARM/zdt42_vision/xiaogongxun_vision.elf |
| ZDT42_CAN1 | 上电自动前后左右自检 | MDK-ARM/zdt42_can1/xiaogongxun_zdt42.elf |
| CAN_TEST_16M | 16 MHz 时钟的 CAN 发帧测试 | MDK-ARM/can_test_16m/xiaogongxun_can_test_16m.elf |
| xiaogongxun | 168 MHz 时钟的 CAN 发帧测试 | MDK-ARM/xiaogongxun/xiaogongxun.elf |

目前机构调试选择 ROBOT_CAN。USART1 上位机由 ROBOT_CAN 和 ZDT42_VISION 两个目标提供。
在 EmberProbe 面板自行选择固件时，烧录和监视变量使用同一个 ELF，编译后刷新符号。
“附加”配置只连接当前程序，适合确认板上固件与所选 AXF 一致后使用。

## USART1 专用调试接线

| USB-TTL | F407 |
| --- | --- |
| TXD | PB7 / USART1_RX |
| RXD | PB6 / USART1_TX |
| GND | GND |

使用 3.3 V 电平，115200、8 数据位、无校验、1 停止位。
视觉独立接 USART3 的 PB10 TX / PB11 RX。
USB-TTL 只占串口，EmberProbe 通过 SWD 连接探针，两者可以同时使用。
连接上位机前，关闭串口助手等正在占用同一 COM 口的程序。

## 上位机

双击 DebugHost/打开上位机.cmd，或执行 VS Code 任务“打开串口上位机”。
启动器会优先选择 Edge 或 Chrome。页面所有资源均在本地。
点击“连接设备”，在浏览器弹出的窗口里选择实际连接 PB6/PB7 的 USB-TTL 端口。
收到状态后页面会显示运行固件、控制来源和设备时间，随后开放控制按钮。

- 底盘按住方向按钮运动，松开、窗口失焦或切换页面时发送停车。
  速度刷新间隔为 100 ms，最多一条指令等待应答，避免积压运动命令。
  握手、速度与停车命令若未收到应答，每隔 150 ms 用原序号重试，最多两次；固件按序号重放回执，不重复执行。
  释放按键、失焦、设备复位或断开串口会取消未完成的速度请求及重试。
  MCU 对手动速度设置有 500 ms 指令有效期，超时目标归零。
- 龙门架选择 5 或 6 号轴，先使能，再设置相对或绝对脉冲目标并单次发送。
  命令接受结果、CAN 指令 ACK 和到位次数分别查看。
- 云台先使能，收到状态后可将反馈位置填入目标，再设置目标 rad 与正的速度上限 rad/s。
- ZDT42_VISION 默认进入视觉模式。先点“切换手动”才能手动控制机构。
  点“切换视觉循迹”后由视觉帧控制底盘。
- PID 页面可从反馈读取当前 Kp/Ki/Kd 并应用新参数。参数存在 RAM 中，复位恢复源码默认值。
- “全部失能”与 KEY0 都会锁存失能六台 Emm 与 DM4310，复位后恢复控制入口。
  Esc 键也会发送全部失能请求。
- 曲线显示所选电机的反馈，CAN 状态以 10 Hz 打包到上位机。
  这个上报频率与电机自身反馈的更新频率不同，表中“距上次反馈”反映数据新鲜度。
- CSV 导出最近 10 分钟反馈，Emm 行的位置和速度单位为度、RPM，DM4310 行为 rad、rad/s。
- 串口命令包含 CRC16 和 32 位序号，设备缓存近期回执，重复序号不会再次执行。
  位置、使能、控制模式等机构命令仍只发送一次，应答超时后需要先核对反馈再决定下一步。
  页面通信记录区显示应答延迟和重试次数。串口错误合计包含收帧错误、CRC 错误和发送中断恢复次数。
  `debug_uart.tx_errors` 记录发送恢复，`ack_replays` 记录回执重放，`telemetry_skipped` 记录为回执保留队列而跳过的状态帧。
  调试器停在断点时固件不能处理串口请求，应先继续运行再操作上位机。

龙门架位移仍以脉冲为单位。毫米换算、机械回零和行程限位按实际机构标定。
串口断开后，龙门架与云台已接受的位置目标仍由驱动器执行。
电机速度和位置参数受对应固件、细分与驱动器设置影响。

## CAN 与监视变量

CAN1 通过 PA12 TX / PA11 RX 接收发模块，1 Mbps，地址 1～4 是底盘，5/6 是龙门架。
底盘实际轮位按车头朝前：左前 3、左后 4、右前 2、右后 1。
四轮方向补偿按实车测试校正：前进时 1/2 为负 RPM、3/4 为正 RPM。
上位机仍按车体坐标发送：vx 正为前进，vy 正为左移，omega 正为左转；轴修正在底盘轮速换算中统一处理，视觉与自检也沿用该约定。
按地址 1、2、3、4 排列，前进的 RPM 符号为 `--++`，左移为 `----`，左转为 `+--+`；反向按钮对应整体取反。
CAN2 通过 PB13 TX / PB12 RX 接收发模块，1 Mbps，DM4310 ID 为 1，使用位置速度模式。
DM 特殊命令默认发往 ID 1，位置速度帧发往 0x101，反馈 ID 由首帧状态识别并显示。
旧版 DM 固件若要求特殊命令带模式偏移，可在 dm4310.h 的 DM4310_SPECIAL_ID 配置。

EmberProbe 搜索并展开以下变量即可交叉检查页面状态。

- robot_can，包括 request、accepted、commands、vision_enabled、disable_latched。
- debug_uart，包括 rx_bytes、rx_errors、crc_errors、valid_commands、tx_dropped。
- zdt42_status[0]～[5]、zdt42_results[0]～[5]、zdt42_bus。
- dm4310，包括 state、online、position_rad、feedback_id。
- 视觉目标中的 line_follow，包括 error_px、steer、pid_updates、pid_dt_ms、kp、ki、kd。

原有 robot_can.request 调试入口继续可用，先写参数，最后单次写 request。

| request | 动作 |
| --- | --- |
| 1 / 2 | 使能 / 失能 address 指定的 5 或 6 号电机 |
| 3 / 4 | 相对当前位置 / 绝对零点位置，填 position_pulses、speed_rpm、acceleration |
| 5 / 6 / 7 | 云台使能 / 位置速度目标 / 失能，目标填 gimbal_rad、gimbal_speed_rad_s |
| 8 | 全部锁存失能 |
| 9 / 10 | 手动底盘速度 / 停车，填 chassis_vx、chassis_vy、chassis_omega |
| 11 / 12 | 切换手动 / 视觉 |
| 13 | 更新 PID，依次借用 chassis_vx、chassis_vy、chassis_omega 传 Kp、Ki、Kd |

accepted=1 表示固件接受并处理了请求，实际电机状态由反馈确认。
相对运动不会自动重发。绝对坐标使用驱动器建立的零点。
已做全目标 Keil 编译、固件串口回放和浏览器模拟串口测试，实板接线与执行待实机验证。


## EmberProbe 与 Keil 固件兼容

VS Code 编译任务先由 Keil 生成原始 AXF/HEX，再自动生成同目录同名 ELF。ELF 保留调试信息、代码和初始数据，只规范加载段的地址描述。EmberProbe 面板请选 ELF；直接在 Keil 内编译后，应再运行 VS Code 编译任务更新 ELF。编译失败时不要继续烧录残留的旧文件。

## 底盘缓启动加速度在线调整

上位机“底盘”页增加独立的缓启动加速度输入、应用按钮、设备读取按钮和回读确认。
单位 mm/s²，范围20～1000，默认120。60更柔和，240更快；直行升到80 mm/s约需1.3、0.7、0.3秒（对应60、120、240）。
调整会先退出视觉并停车；输入后点击“应用加速度”，等待“已回读确认”再按住运动按钮测试。
设备当前值独立显示；“读取设备”将近期设备回读填入输入框。收到命令ACK但没有匹配参数回读时，不显示成功。
该参数在RAM中生效，复位恢复源码默认120。松键、停车、超时停车、KEY0失能仍不等待软件斜坡。
复用已有action19和version2配置回读；本次只更新上位机，已有当前支持缓启动的固件不必重烧。
旧上位机先断开，再Ctrl+F5刷新。浏览器模拟验证了参数编码、先停车、回读确认、旧值保护、越界输入及超时处理，尚未实机调试本次界面。

## 当前速度设置：取消软件速度上限

底盘上位机的平移速度输入取消600 mm/s上限，旋转输入取消1.8 rad/s上限；固件同时移除相同的拒绝条件和解算后的单轮600 mm/s等比缩放。
纯旋转输入20按20 rad/s传入并解算，按当前几何参数对应单轮约1548 RPM；软件不再改成小速度。实际车速仍取决于机械尺寸、驱动器设置与负载，不保证仅凭目标值实测就达到20。
缓启动保留：默认120 mm/s²时达到上述旋转目标约需40.5秒，设置1000时约4.9秒；重复按住指令不会重置斜坡。松键停车、500ms指令超时停车和KEY0锁存失能保持。
云台位置速度模式取消应用代码中30 rad/s速度上限，正的有限float速度按原值编码发送；位置范围保持不变。协议编码参照官方SDK control_Pos_Vel：https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py 。电机本身参数和硬件性能仍生效。
Emm速度/位置指令按当前X42S手册5.3.7与5.3.12为0～3000 RPM，所以该协议边界继续保留，龙门架仍为1～3000 RPM。底盘会在接受目标前核对全部轮速，包含混合运动和转弯补偿；任一轮超过协议范围便停车拒绝，返回ACK=-6并在页面显示原因，不缩小目标执行。
验证了20 rad/s、2000 mm/s目标经串口原样传输与底盘轮速、云台50 rad/s CAN载荷、越界/NaN/浮点溢出拒绝，以及方向、软启动、停车、心跳、回读与应答逻辑。
ROBOT_CAN、ZDT42_VISION、ZDT42_CAN1均重新编译生成适用于EmberProbe的ELF。需烧录新ELF；上位机断开后Ctrl+F5刷新。本次未实际烧录或进行电机测试。

## K230循迹：前进与旋转向量叠加

当前循迹固件为 ZDT42_VISION，烧录 MDK-ARM/zdt42_vision/xiaogongxun_vision.elf。BLOCK_ONLY_TEST默认改为0，恢复USART3上的K230循迹；上电发送$RUN并等有效像素误差帧及四个底盘电机就绪后运动。ROBOT_CAN继续用于手动机构调试。
K230的0x22帧仍传error_px(-320～320)，不是电机轮速或归一化舵量。F407本地PID、角速度低通滤波和串口CRC保持；PID输出范围仍按现有控制参数为±1.8 rad/s，不改变上位机手动速度的放开设置。
循迹目标现在为vx=180 mm/s、vy=0、omega=PID滤波输出；误差右偏(正)给顺时针负omega，误差左偏(负)给逆时针正omega。
移除了循迹层的大偏差降到90 mm/s逻辑，以及底盘层为避免内轮停转而抬高vx的turn boost。180 mm/s前进分量与旋转轮速分量直接相加，原有轮位、电机方向和手动六方向映射保持。
在当前经装配调整的映射中，轮位顺序FL3/RL4/FR2/RR1：前进分量为[vx,vx,vx,vx]，旋转分量为[-k*omega,-k*omega,+k*omega,+k*omega]，k=243.2mm；相加后再按电机正负方向转换RPM。不同轮速是叠加的输出结果。紧弯允许部分轮子减速到0或反转，不再凭空增加前进速度。
四轮统一加速度斜坡、Emm协议3000 RPM越界拒绝、停车和KEY0锁存失能保持。短时断流保留上一目标、连续2秒断流停车，十字只计数和丢线直走行为保持。
上位机从物块模式切换循迹时，先退出物块控制并停止相关轴，避免两套视觉同时接管。
EmberProbe选同一循迹ELF并刷新符号后，展开line_follow：target_vx_mm_s应为180，target_vy_mm_s应为0，target_omega_rad_s随左右偏差变化正负，command_errors正常为0。这些是上次接受的循迹目标，位于四轮加速度斜坡之前；切到手动后应以实际底盘目标为准。急停/长时断流会清零循迹目标。
验证：串口CRC帧到PID、向量叠加、四轮缓启动及电机发送的完整模拟链路通过；模式交接、旧手动方向与20 rad/s目标回归通过；三个相关Keil目标0错误0警告，ELF通过EmberProbe加载及HEX内容比对。尚未实际烧录或验证车上弯道效果。
