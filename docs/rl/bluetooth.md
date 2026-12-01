# BT10 蓝牙调试（只读 v1）

参考 [上游固定版本](https://github.com/Wangdachang888/GongChuangSai/tree/857380442b68d37cd837603ae1d4d5780d85a575) 的 tools/BT10_BLE_RECEIVER.md、tools/bt10_ble_receiver.py、Hardware/bsp_ulog.c、viewer/README.md 和 docs/README_ULOG_VIEW.md。未发现适用于上游网页的许可证；不复制其源码，按公开协议原创实现。RL 当前 bsp_ulog.c 没有新版 PID Burst，不改变固件、UART 或控制权。上游调参、PWM 扫描、IndexedDB、文本 PID Burst、自动采集命令未迁移。

启动 RL 工作树本机服务：`python3 sim2real/server.py --host 127.0.0.1 --port 8081`，访问 http://127.0.0.1:8081/bluetooth.html。左侧导航蓝牙调试。Chromium Web Bluetooth + Linux BlueZ 兼容性需要实测。用户手动选择 BT10，FFE0 服务、FFE1 通知，不访问 FFE2，不发送任何应用层指令。若固件未主动发送数据或未启用高频采集，相关数据流为空。断开不停车。与 ROS2、HRL 和控制接口隔离。

ULog43 ASCII；PID 二进制 A5 5A 01，kind1/2 36B、kind3 16B、kind4 20B，LE，CRC16 CCITT-FALSE；分别实时轮速、缓存轮速、电压、I 项。每个流最后1000帧，横轴采样序号，时间跳变断线；错误计数非丢包统计。里程计不是真值，通道映射需核对实车版本。内存原始字节缓冲16MiB，上限后只显示，BIN 仅保存前缀，可离线导入；ULog43 CSV 可导入，暂不导出解析 CSV。刷新/关闭不持久化，导入或新连接前先保存。

验证：13 项 JavaScript 检查 PASS（CRC标准向量、5种分片、混合四类帧、坏CRC恢复、空字段、超长垃圾及恢复、ID、无写指令、导航）。语法编译通过。真实浏览器、BLE、实际吞吐、固件兼容及完整前端回归 NOT_RUN。测试为模拟数据，不代表实车。
