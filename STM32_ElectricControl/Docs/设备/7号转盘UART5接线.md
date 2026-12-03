# 当前7号转盘：UART5

7号HX-06L转盘改用UART5，115200、8N1。转盘ID仍为7，协议不变；SG90夹爪仍接PD15 / TIM4_CH4，800μs夹紧、2000μs松开。

| F407 | BusLinker V3.0 TTL侧 |
|---|---|
| PC12 / UART5_TX | RX |
| PD2 / UART5_RX | TX |
| GND | GND |

拆掉之前PC10与PC11的短接线，BusLinker原两根信号线改接以上引脚。BusLinker保持Servo↔TTL通路。按模块标签区分TTL RX/TX；不要把单线舵机总线直接当成F407的RX/TX。转盘原供电安排保持，SG90仍用独立约5V并共地。

VS Code Ctrl+Shift+B选择ROBOT_MISSION；EmberProbe烧录并运行MDK-ARM/robot_mission/xiaogongxun_mission.elf。此时恢复整车，不能继续使用UART4_TEST固件。打开“打开工程调试.cmd”，Ctrl+F5刷新重连，7号卡片应显示UART5 PC12/PD2。

连接后应看到hiwonder_servo[0].rx_bytes、received增加，再出现位置、电压、力矩和模式回读。调试串口仍为USART1 PB6/PB7；CAN、SG90和循迹串口没有换线。

如仍无RX，请保留现场看huart5、hiwonder_servo[0]；不要再看huart4作为当前转盘状态。当前只绕开旧路线，PC10/PC11是否损坏尚未确认。旧UART4_TEST诊断代码保留，但整车不启用UART4、PC10/PC11设回输入。

映射按ST原厂数据手册核对：PC12为UART5_TX，PD2为UART5_RX，AF8。https://www.st.com/resource/en/datasheet/stm32f405rg.pdf
