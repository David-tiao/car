# Car-linux OpenMV H7 Plus
唯一正式程序：[openmv_all](../openmv_all/)（dev/stm32-linux）。同一 Git SHA 与 STM32 配对，V4，UART3 115200 8N1。禁止使用旧 redownload/OpenMV 三文件目录或 V5。

部署：备份相机原程序，在现场安全授权后将以下四文件放到 OpenMV 启动盘根目录：
- [main.py](../openmv_all/main.py)：视觉入口
- [config.py](../openmv_all/config.py)：标定配置
- [serial.py](../openmv_all/serial.py)：V4串口
- [tools.py](../openmv_all/tools.py)：视觉算法和显示

不复制旧 utils.py。未标定禁止比赛运动。正式主机测试从仓库根运行 `python3 algorithm/openmv/tests/__init__.py`；实机 NOT_RUN。

[最小标定](../../../STM32F4/docs/CAR_LINUX_CALIBRATION.md) · [V4协议](CAR_LINUX_V4_PROTOCOL.md) · [联合测试](../../../STM32F4/docs/CAR_LINUX_JOINT_TEST.md)

## 独立俯仰舵机测试（非比赛入口）
实物照片为 MV LCD Rev6，上方 SERVO3 丝印 P9/+5V/GND；H7 Plus 的 P9 仅GPIO，不能用 pyb.Servo(3)。[servo_test.py](../tests/servo_test.py) 默认 MODE=P9_GPIO，软件模拟约50Hz，SG90普通位置舵机1000/1500/2000µs 两轮（每位置2秒），结束拉低。仅台架空载；不运行 LCD/摄像头/UART，不能据此证明实时共存。备选 NATIVE_P7/NATIVE_P8 仅裸板、断电拆LCD后使用。
断电检查 P9 与信号脚连通、没有其他输出驱动或按键短接；不按扩展板按键。断开 STM32 四线插头和车体动力。用独立符合舵机额定电压电流的稳压电源供舵机，信号P9、地共接；独立电源正极不接扩展板5V/USB/3.3V，需分离舵机供电线，避免电源互相反灌。板载5V供电能力未核实，不直接整插通电。SG90标称4.8V，使用合适的独立稳压电源；确认具体舵机支持3.3V信号和1000–2000µs，拆下舵盘/连杆负载；未知行程或连续旋转型不要执行此位置测试。若不动，先检查供电、共地、P9实测脉冲和舵机本体，不再扩大脉宽。IDE手动运行，不保存为main.py；卡死、异响、发热立即断电。
主机语法、900个模拟GPIO脉冲及P7/P8模拟指令序列PASS，板端脉宽/转动/LCD并行NOT_RUN。软件PWM可能受USB/中断/图像处理影响，不接正式状态机。参考[H7 Plus引脚表](https://docs.openmv.io/dev/openmvcam/quickref/openmv-cam-h7-plus.html)。

### SG90 不动作诊断
下方 SERVO 丝印疑似 P1，实际连通性尚待断电确认。新增 P1_GPIO（P1 软件脉冲）及 P1_LEVEL/P9_LEVEL（各5秒低/高电平，重复2轮）。仅在确认对应信号脚且无其他驱动/按键冲突后执行；电平模式必须完全拔掉舵机，测量信号对GND约0/3.3V。先量舵机供电、再查信号，不再扩大脉宽。P1 非原生 Servo 引脚，不能使用 NATIVE_P7 替代。主机 Python 语法和六模式模拟 PASS；板端电压、PWM及转动 NOT_RUN。正式视觉程序不变。
