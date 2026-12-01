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
[servo_test.py](../tests/servo_test.py)：断电取下 LCD 扩展板、断开 STM32 和机构负载，仅测试独立的普通位置舵机。P7 接信号（Servo(1)，备选 P8/Servo(2)）；舵机用符合额定电压电流的独立稳压电源，电源负极、舵机 GND、OpenMV GND 共地，电源正极只接舵机，不接 OpenMV 3.3V 或 USB 5V。确认舵机支持 50Hz、1400–1600µs 及 3.3V 控制信号。通电后用 IDE 打开测试文件并手动运行，不保存为 main.py。三秒后执行两轮小幅摆动，最后回1500µs；结束或停止可能仍保持PWM，先断舵机电源再改线。卡死、异响、发热立即切断舵机电源。
P7/P8 与标准 LCD 扩展板冲突，本测试不证明 LCD 共存，不得带标准 LCD 执行。官方 [Servo](https://docs.openmv.io/dev/library/pyb.Servo.html) / [LCD](https://docs.openmv.io/v5.0.1/openmvcam/shields/lcd-shield.html)。主机语法及模拟脉宽序列 PASS，实机 NOT_RUN。正式 openmv_all 四文件、UART 和标定门不变。
