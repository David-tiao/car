# Car-linux OpenMV / STM32F4 (V4)

Car-linux 联调资料：[V4三类协议](CAR_LINUX_V4_PROTOCOL.md) / [标定表](../../../STM32F4/docs/CAR_LINUX_CALIBRATION.md) / [联合调试](../../../STM32F4/docs/CAR_LINUX_JOINT_TEST.md)。

Paired competition firmware in dev/stm32-linux. Copy the four files in
[openmv_all](../openmv_all/) to the OpenMV boot drive only during joint
commissioning. UART3, 115200, 8N1, existing framed V4 XOR protocol.
No Pi, lidar or additional camera. Never use V5 with this mission executor.

- Existing QR session protocol remains unchanged; scan ACK/IDLE closes the scan.
- `OBSERVE,session,request,mode,color,ring,slot` requests a fresh observation.
- `OBSERVED,session,request,mode,status,u,v` returns a measured QVGA point.
  Status 0=not found/stable yet, 1=observed, 2=calibration missing.
  IDs must match; repeated requests are idempotent.
- Modes 1 raw orbit pickup slot, 2 stationary target at actual close pose,
  3 empty ring, 4 rough color, 5 storage color, 6 tray color, 7 empty tray,
  8 single stack base, 9 upper stack top, 10 blue home.
- `OBS_END,session,request` ends observation; `PROGRESS,session,picks,places,done`
  updates the task display from STM32's verified events, never from arm completion alone.

TODO_CALIBRATION: actual field and tray poses, color LAB thresholds, pickup pixel
targets, close ROI, tray windows/empty LAB, covered ring windows and disjoint
single/stack radius ranges. None refuses confirmation. The camera moves with
the lift and gripper; calibration must be per repeatable observation pose.
Top-down stack-height evidence is only usable if real image measurements separate
one and two layers. No tests or hardware validation performed yet.
