# Car-linux OpenMV H7 Plus
唯一正式程序：[openmv_all](../openmv_all/)（dev/stm32-linux）。同一 Git SHA 与 STM32 配对，V4，UART3 115200 8N1。禁止使用旧 redownload/OpenMV 三文件目录或 V5。

部署：备份相机原程序，在现场安全授权后将以下四文件放到 OpenMV 启动盘根目录：
- [main.py](../openmv_all/main.py)：视觉入口
- [config.py](../openmv_all/config.py)：标定配置
- [serial.py](../openmv_all/serial.py)：V4串口
- [tools.py](../openmv_all/tools.py)：视觉算法和显示

不复制旧 utils.py。未标定禁止比赛运动。正式主机测试从仓库根运行 `python3 algorithm/openmv/tests/__init__.py`；实机 NOT_RUN。

[最小标定](../../../STM32F4/docs/CAR_LINUX_CALIBRATION.md) · [V4协议](CAR_LINUX_V4_PROTOCOL.md) · [联合测试](../../../STM32F4/docs/CAR_LINUX_JOINT_TEST.md)
