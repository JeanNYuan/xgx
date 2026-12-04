# XGX 本轮优化与验证（2026-12-04）

本轮基于上传压缩包的实际源码；旧说明文件不用于推断当前运行行为。
工作顺序：K230 运行链路 → 回放验证 → F407 视觉/循线链路 → 原生与交叉构建。

## K230

| 位置 | 职责 |
| --- | --- |
| line_follow/line_config.py | 原有循线阈值、ROI、采样与时序参数 |
| line_follow/line_logic.py | 不依赖硬件的采样、阈值和位置跟踪 |
| line_follow/line_protocol.py | AA55 编码、CRC 与二进制接收 |
| line_follow/ring_telemetry.py | 独立的圆环事件去抖、重发与编号 |
| line_follow/line_runtime.py | 串口、感知与流水线调度 |
| line_follow/app.py | 兼容原有 App 和 Proto/run_refcar 导入入口 |
| line_follow/boot.py | 可选无屏启动入口，沿用原上传启动脚本的通道配置 |
| block_detect/vision_detection.py | 原物块/圆环检测器，校准值与选择规则保留 |
| block_detect/vision_logic.py | 会话与各阶段跟踪状态，目标选择改为单遍遍历 |
| block_detect/vision_transport.py | 有长度边界的 ASCII 命令接收 |
| block_detect/main.py | 相机、显示、UART 与资源生命周期 |

主要收益：去掉逐帧目标候选列表；缓存 ROI 和图像尺寸；无显示物块模式避免整帧
copy；处理器实例各自持有跟踪状态；超长/非法串口行丢弃到行末，不接受其尾部伪帧。
新无屏 boot 不再创建没人使用的 640×480 ARGB8888 OSD 缓冲，避免 1,228,800 字节
原始像素缓冲分配；这不是对真机可用内存的实测。

实际无屏流水线返回 ndarray，原自适应阈值代码遇到缺少 width()/height() 会反复
抛异常并退回 60。本轮保持这个真实输出，缓存“不支持该 API”的结论，减少重复异常。
不会未经实车验证就把这一段改成新的自适应曝光/阈值策略。

K230 的旧 block_detect/app.py GUI 替代程序、reference、Android 工程没有改写。
本轮覆盖当前实际运行的 line_follow/app.py 和 block_detect/main.py 入口及其依赖；
不是把旧 GUI 中不同分辨率、协议和算法强行替换成另一套行为。

## F407

- 两路视觉 UART 共用 uart_rx_buffer.h 的单生产者/单消费者缓冲实现；保持原容量、
  ISR/主循环职责和每轮快照消费规则。
- vision_protocol.c 改为有范围检查、无堆分配的字段解析；正常报文兼容原有三种格式。
  对越界会话、巨整数、超长行与伪帧尾部做严格拒绝。
- 循线的输入会话和 PID 运行状态分别收进 LineInput/LineControl；共用 RUN 命令构造。
- 自动流程收进 AutomaticFlow；启动等待、机构动作、恢复找环有独立处理入口。
- 抓取步骤内部状态收进 StepExecution；公开遥测布局、PID、轮序、方向、速度、
  机械标定、动作顺序和等待时长保持不变。
- 修正 Mission_Command/PolarAlign_Command 的指针与数组声明不一致警告。
- 未改写 CAN 电机底层、上位机和独立 SG90/UART4 测试逻辑。

## 验证结果

- 原有 17 项 Python 测试通过；新增 17 项优化/资源生命周期测试通过。
- K230：6,000 帧物块/会话回放、4,000 帧位置过滤回放、250 帧合成图采样对照，
  加上 CRC/包序号回绕、圆环去抖/重发、ndarray 回退等测试，输出与上传源码一致。
- F407：6,439 行流程与执行器轨迹、943 行抓取轨迹与上传源码逐行一致。
- 150,000 条正常视觉协议报文与旧解析器对照一致；数值溢出、缓冲回绕/满载、
  超长报文尾部拒绝和恢复测试通过。
- 原生 C 使用 -Wall -Wextra -Werror；当前实现运行 AddressSanitizer/UBSan。
  容器受跟踪，LeakSanitizer 不适用，单独关闭其检测；本轮协议解析不使用堆分配。
- GCC 12.2.1 / binutils 2.40 / Newlib 3.3：工程全部 9 个目标编译、链接通过。
  剩余 27 条警告为 ST HAL 的同三处未使用参数在九个目标重复出现。
- ROBOT_MISSION：Flash 区 100,664 字节，RAM 区 21,248 字节（含 GNU 脚本预留堆栈），
  相比同工具链原源码各增加 16 字节；本轮不宣称体积变小或实板帧率已提高。
- 真实光照、运动模糊、CanMV SDK 内存与相机驱动、串口负载、实板帧率和机器人运动
  尚未验证。GCC 产物不与 Keil ARMClang 逐字节等价。

复现验证（仓库根目录，安装 host gcc 与 Python）：

```sh
python3 -B STM32_ElectricControl/Tests/Optimization/run.py
python3 STM32_ElectricControl/GCC/install_toolchain.py /absolute/arm-toolchain
export ARM_GCC_BIN=/absolute/arm-toolchain/root/usr/bin
python3 -B STM32_ElectricControl/Tests/Optimization/run.py --cross
```

完整日志和结构化结果见 STM32_ElectricControl/Tests/Optimization。

## 部署顺序

1. 先备份两张 SD 卡。循线卡更新整个 K230/line_follow 目录到 apps/line_follow；
   物块卡更新整个 K230/block_detect 到 apps/block_detect。此次拆分了依赖文件，
   不能只覆盖单个 app.py 或 main.py。
2. 原循线卡根启动程序从 app 导入 Proto/run_refcar 的方式仍兼容。
   如需使用省去 OSD 缓冲的新入口，把 K230/deploy/line/main.py 作为循线卡根 main.py；
   它沿用现有 configs/sys_config.json、ybUtils、nncase_runtime 等板载依赖。
   物块卡对应 K230/deploy/block/main.py。
3. 先确认 K230 的黄框、目标颜色、dx/dy、丢线标志与原版一致，再更新电控。
4. 使用原 Keil 工程重新构建当前实际烧录的目标，或构建 GCC 验证目标。
   本次没有运行 Keil；仓库以前的 MDK-ARM 输出仍属于历史版本，不能当成本轮新固件。
5. 先架空轮子确认停止、方向、使能，再低速验证第二物块与红环；最后恢复原速度。

## 保留的行为与后续需要真机证据的事项

本轮优化不擅自重写未经实车标定的识别政策：

- MiddleTracker 在长时间丢失后仍按原规则重新计数，同一物体重现存在被二次计数的可能。
- F407 单独复位而 K230 不复位时，双方复用 session=1 的旧会话边界问题仍需后续握手设计。
- 红环的颜色宽松回退保持原行为，因此仍可能接受同色实心块；本轮没有靠更严阈值
  来换取表面上的“误检修复”，避免影响行驶时模糊/裁剪圆环的已有识别能力。
- PICKUP_WAIT_TRAY_HEIGHT 的未标定托盘高度停留保持不变，不会自动伪造 PICKUP_DONE。

上述四项属于后续行为修正范围；应先采集对应真机场景再分别改动、验证。
