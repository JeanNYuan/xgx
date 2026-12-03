# UART4 / PC10-PC11 回环诊断

当前现场：整车7号TX与timeouts持续增加，rx_bytes=0、rx_errors=0；huart4为BUSY_RX、RxXferCount=1。用户已断开BusLinker的TX/RX并直接短接PC10、PC11，仍无RX。本测试隔离整车、外部驱动板和舵机，尚未据此确定具体故障。

保持BusLinker TX/RX断开，仅F407 PC10与PC11短接。编译UART4_TEST，EmberProbe烧录并运行MDK-ARM/uart4_test/uart4_test.elf。该固件不启动CAN、SG90和任何机构。监视变量也选择这个ELF，搜索展开uart4_test。

复位自动执行：phase1为GPIO高低电平各测10次；phase2为UART4轮询收发0x55共20次；phase3持续中断接收0x55。约3秒后phase应为3。

首先看gpio_low_ok和gpio_high_ok，正常均10；poll_rx_ok正常20；irq_rx_ok正常持续增加。只需发uart4_test展开截图。

- GPIO测试失败：优先核对实际排针、短接线、板载连接/外部负载和GPIO电平，尚不能直接判芯片损坏。
- GPIO通过、轮询失败：继续结合AF、CR1/BRR等寄存器查UART复用及外设。
- 轮询通过、中断失败：查NVIC/中断入口/接收重装。
- 三项均通过：再回整车检查运行时配置和接收处理；不判定为舵机故障。

如需串口日志，PB6接USB-TTL RX、PB7接TX，GND共地，115200 8N1，用普通串口助手；本测试不是整车上位机协议。UART4_TX固定0x55，每250ms一次，便于示波器测PC10。可核对ST原厂AF表：https://www.st.com/resource/en/datasheet/stm32f405rg.pdf。

测试后恢复整车烧录MDK-ARM/robot_mission/xiaogongxun_mission.elf。原整车控制源码及固件保持原位，本次未自动操作实物。
