# Car-linux OpenMV H7 Plus
唯一正式程序：[openmv_all](../openmv_all/)（dev/stm32-linux）。同一 Git SHA 与 STM32 配对，V4，UART3 115200 8N1。禁止使用旧 redownload/OpenMV 三文件目录或 V5。

部署：备份相机原程序，在现场安全授权后将以下四文件放到 OpenMV 启动盘根目录：
- [main.py](../openmv_all/main.py)：视觉入口
- [config.py](../openmv_all/config.py)：标定配置
- [serial.py](../openmv_all/serial.py)：V4串口
- [tools.py](../openmv_all/tools.py)：视觉算法和显示

不复制旧 utils.py。未标定禁止比赛运动。正式主机测试从仓库根运行 `python3 algorithm/openmv/tests/__init__.py`；实机 NOT_RUN。

[最小标定](../../../STM32F4/docs/CAR_LINUX_CALIBRATION.md) · [V4协议](CAR_LINUX_V4_PROTOCOL.md) · [联合测试](../../../STM32F4/docs/CAR_LINUX_JOINT_TEST.md)

## 独立 SG90 测试（非比赛入口）
[servo_test.py](../tests/servo_test.py)：按 [固件5.0.0 Servo文档](https://docs.openmv.io/v5.0.0/library/pyb.Servo.html) 和 [官方PWM教程](https://docs.openmv.io/dev/openmvcam/tutorial/hardware/pwm/servos.html) 重写。断电拆下LCD扩展板、断开STM32、舵机脱离机械连杆。独立额定稳压电源供SG90，与OpenMV共地，信号接裸板P7。不要把独立电源正极接USB/3.3V/VIN。默认 MODE="SERVO"、CHANNEL=1；CHANNEL=2对应P8，MODE="PWM"为硬件PWM对照。确认舵机支持3.3V信号及1000–2000µs。IDE手动运行，不覆盖main.py；结束或卡死、发热、异响先断舵机电源。
H7 Plus仅P7/P8支持原生Servo，MV LCD Rev6的P1/P9接口不支持该接口；第三方板实际线路与供电未验证。旧GPIO测试保留于Git历史，不再作为默认。主机语法及四种模式模拟PASS，实机/LCD共存NOT_RUN，正式比赛程序不变。
