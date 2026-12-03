> 最新夹爪预设：1600μs夹紧、2500μs松开。固件、统一上位机快捷按钮及新动作组预设已同步；需重新烧录ROBOT_MISSION并Ctrl+F5刷新。已有旧动作组请自行将夹紧步骤改为1600μs后重新下发。验证：Tests/Gripper1600/verification.json。

> 当前上位机修复：新增组不继承旧组离线故障提示；物理运行前准备所需5/6号轴，等待新使能反馈。5～12组新增/复制/运行回归已通过。已有上一版世界坐标固件时仅需刷新页面。见[新增动作组说明](Docs/联调/新增动作组与离线提示.md)；验证 Tests/NewGroups/verification.json。

> 当前更新：动作组新增DM世界角度（°）和5号高度z / 6号半径r（mm）步骤，支持示教、预演、单步、整组及旧rad步骤转换。需重新烧录ROBOT_MISSION并刷新上位机。见[动作组世界坐标调试](Docs/联调/动作组世界坐标调试.md)；最新验证 Tests/WorldGroups/verification.json。

> 2026-12-03当前更新：DM目标限位[-5,-1] rad；-3.14 rad为正后方180°，控制值增大为逆时针。新增世界角度及6号半径/5号高度标定、视觉只读查询。必须重新烧录ROBOT_MISSION并刷新上位机。见[坐标与视觉接口](Docs/联调/圆柱坐标与视觉接口.md)。最新验证：Tests/Polar/verification.json。

> 当前DM4310已取消加速度规划，直接发送位置/速度目标；本次需要重新烧录并刷新上位机。自动使能、模式切换及设零保留。见[当前云台控制说明](Docs/设备/DM4310直接位置速度控制.md)。最新验证：Tests/DmDirect/verification.json。

> 2026-12-03上位机更新：DM4310和7号转盘运动前自动使能，等待新反馈确认后再运动；动作组单步/运行也支持，预演不使能。仅刷新上位机，无需重新烧录。见[自动使能说明](Docs/设备/运动前自动使能.md)。

> 2026-12-03控制模式更新：上电默认手动；上位机可选手动、仅循迹、视觉自动流程。返回手动会取消自动恢复计时，动作组完成后保持停车。需重新烧录ROBOT_MISSION并刷新页面。见[模式切换说明](Docs/联调/控制模式切换与调试.md)。最新验证：Tests/ControlModes/verification.json。

> SG90最新预设：夹紧1500μs、松开2500μs。重新烧录ROBOT_MISSION并Ctrl+F5刷新上位机。已有动作组旧脉宽需自行更新；当前验证记录见Tests/GripperPresets/verification.json。


> 2026-12-02参数更新：默认值已按实测截图设置，云台增加“当前位置设零”。本次需要重新烧录ROBOT_MISSION并刷新上位机，详见[默认参数与云台零点](Docs/设备/默认参数与云台零点.md)。

> 当前夹爪为PD15的SG90：1500μs夹紧、2500μs松开。统一烧录ROBOT_MISSION，用“打开工程调试.cmd”调全部机构；SG90_TEST仅保留作独立测试。

# XGX STM32F407 当前工程

更新：2026-12-02，统一上位机与独立动作组版本。当前开发目录为本文件所在STM32_ElectricControl；旧电控备份已收进Archives/STM32_ElectricControl.bak，仅供追溯。

## 当前使用入口

在本工程根目录双击 **打开工程调试.cmd**，或VS Code运行任务“打开统一工程调试上位机”。同一页面包含：

- 单机构调试：底盘、5/6龙门架、DM云台、7号转盘、SG90夹爪，八个反馈设备及SG90本地PWM状态、曲线和CSV。
- 动作组调试：示教、保存/导入/导出、单步、预演和运行当前动作组。
- 页面顶部共用“开始/继续循迹”“暂停循迹”，只连接一次USART1串口。

旧mission.html及DebugHost/历史入口中的兼容脚本会进入同一页面。当前先调通循迹和几套动作组；色环、物块库存及完整取放流程留待下一阶段。

## 编译与烧录

1. VS Code打开[xgx.code-workspace](xgx.code-workspace)，Ctrl+Shift+B → ROBOT_MISSION。
2. 构建成功后，EmberProbe选择 **MDK-ARM/robot_mission/xiaogongxun_mission.elf** 烧录并运行；监视变量也使用此ELF。
3. 上位机断开串口后Ctrl+F5刷新，再连接设备；核对运行固件ROBOT_MISSION与持续增加的设备时间。

本次修改包含F407逻辑，必须重新烧录本次固件。上电待命，点击开始才循迹，不自动执行动作组。

| Target | ELF输出 | 用途 |
|---|---|---|
| ROBOT_MISSION | MDK-ARM/robot_mission/xiaogongxun_mission.elf | 当前推荐：循迹＋独立动作组＋全部单机构调试 |
| ROBOT_CAN | MDK-ARM/robot_can/xiaogongxun_robot.elf | 仅单机构调试；不支持本次独立动作组入口 |
| ZDT42_VISION | MDK-ARM/zdt42_vision/xiaogongxun_vision.elf | 旧独立循迹，可能上电进入循迹 |
| ZDT42_CAN1 | MDK-ARM/zdt42_can1/xiaogongxun_zdt42.elf | 底盘自检，调试前核对main中的配置 |
| CAN_TEST_16M / xiaogongxun | 各自MDK-ARM子目录 | CAN发帧测试 |

## 当前动作组流程

**开始循迹 → 暂停 → 示教/运行当前组 → 完成后保持停车 → 手动继续循迹。** 点击运行或预演时，F407也会自动暂停循迹。只需配置当前组，不必填满12组；只有组内用到的机构需要就绪。

初始显示4组，可扩展至12组，每组最多16步。龙门架位置采用绝对脉冲，需先确认每转脉冲数；云台用rad，舵机用角度。示教读取实时反馈，不虚构抓取位置。每次运行会下发当前组并核对设备RAM摘要。浏览器草稿不等于设备Flash：断电后重新下发，重要动作请导出JSON。

SG90夹爪步骤按设定时间完成，没有角度/力矩反馈，可追加人工确认。停止动作组保留夹持PWM；KEY0/全部失能关闭PWM并锁存，需复位恢复。

## 接线

- USART1 PB6 TX、PB7 RX，115200 8N1：USB-TTL TX接PB7，RX接PB6，GND共地，3.3V逻辑。
- USART3 PB10 TX、PB11 RX：循迹K230；USART2 PA2 TX、PA3 RX：夹爪视觉，后续对接。
- CAN1 PA12 TX、PA11 RX，1Mbps：1右后、2右前、3左前、4左后、5/6龙门架。
- CAN2 PB13 TX、PB12 RX，1Mbps：DM4310 ID1，位置速度模式。
- UART5 PC12 TX / PD2 RX：ID7 HX-06L转盘；PD15 / TIM4_CH4：SG90夹爪（1500μs夹紧，2500μs松开）。USART6 PC6/PC7暂空闲。

现有K230的普通$RUN和9字节循迹帧仍可使用。当前K230会忽略$STOP；F407暂停后不执行循迹帧，并持续清理暂停期间输入，恢复时取新帧。当前独立循迹忽略色环事件，不要求先改V3完整流程协议。

## 文档与验证

- [统一上位机和动作组操作](Docs/联调/统一上位机与动作组调试.md)
- [单机构操作](Docs/设备/ROBOT_CAN调试.md)、[舵机接线](Docs/设备/舵机接线与上位机调试.md)、[编译依赖](Docs/设备/编译依赖说明.md)
- Docs/联调中的V3视觉协议、完整取放说明及视觉交付包是下一阶段预案，当前不作为调试前置要求。
- Tests/UnifiedHost记录本次浏览器模拟、协议、原生C测试及固件构建结果；没有代替实车动作验证。

Core/Drivers为源码与库；MDK-ARM保留Keil工程和各Target输出；DebugHost是统一本地上位机；Docs/历史与Logs/历史构建供追溯。目录、引脚、轮序、CAN协议和既有EmberProbe探针配置保持原位。

## 文件统一存放

电控源码、Keil工程、固件、上位机、启动脚本和资料统一放在本工程目录。

| 位置 | 内容 |
|---|---|
| 打开工程调试.cmd | 日常上位机唯一推荐入口 |
| xgx.code-workspace / .vscode | VS Code、编译、EmberProbe配置 |
| Core / Drivers / MDK-ARM | 源码、库、Keil工程与固件 |
| DebugHost | 统一上位机；历史入口子目录保留旧脚本 |
| Docs/交接说明.md | 当前交接与使用入口 |
| Docs/交付资料 | 视觉协议交付压缩包（后续阶段预案） |
| Archives/STM32_ElectricControl.bak | 旧电控工程备份；不是当前开发和烧录目录 |

K230视觉源码仍独立保留在同级K230目录；Git和工具元数据保持原位。本次只整理文件与入口，没有修改Core/Drivers/Keil配置或固件，无需仅为整理目录重新烧录。

## SG90独立PWM测试

PD15使用TIM4_CH4。编译SG90_TEST，EmberProbe烧录 **MDK-ARM/sg90_test/sg90_test.elf** 并运行，打开工程根目录“打开SG90测试.cmd”。USART1 PB6/PB7、115200 8N1。支持脉宽、频率和目标角度调节；上电默认不输出。详见[接线与测试操作](Docs/设备/SG90测试.md)。

这是独立测试固件，测试后烧录ROBOT_MISSION回到整车联调。SG90用外部约5V供电并与板子共地，不能接12V。

## 当前夹爪更新

SG90已接入整车ROBOT_MISSION与ROBOT_CAN：PD15 / TIM4_CH4，50Hz，1500μs夹紧、2500μs松开；原8号总线夹爪停用。使用统一上位机的“SG90夹爪”标签和动作组type5步骤。详见[SG90整车调试](Docs/设备/SG90夹爪整车调试.md)。当前调全部机构请烧ROBOT_MISSION，不用SG90_TEST。

## 7号转盘串口迁移

当前7号HX-06L转盘改用UART5：PC12 TX接BusLinker RX，PD2 RX接BusLinker TX，GND共地，115200 8N1。PC10/PC11旧路线在整车程序中保持输入、不启用UART4。恢复整车调试烧录ROBOT_MISSION，详见[UART5接线](Docs/设备/7号转盘UART5接线.md)。

动作组默认1～4，名称由用户填写，不预设取放流程；改名不改变编号或步骤。后续程序按固定编号调用。只修改当前上位机时，无需重新烧录固件。
