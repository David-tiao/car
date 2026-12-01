# Car-linux V4 通信协议：物理量、控制量、反馈量
2026-11-30，适用于 CL-SW-REV-001 整改后的成套 STM32/OpenMV。三类按字段语义划分，不是三条串口。STM32唯一运动与任务调度者，OpenMV仅观测/显示。

## 物理层
OpenMV UART3 P4 TX→STM32 PD9 RX、P5 RX←PD8 TX，共地；115200 baud、8N1，板卡TTL电平实际核对。帧 `@SEQ,LEN,BODY*XX\n`：SEQ 0..65535递增回绕，LEN为BODY ASCII字节数（STM32上限128），XX为从SEQ至BODY末尾字节异或的两位十六进制，非CRC。@重同步，LF结束。裸R为扫码重同步兼容字节，不是普通控制帧。以下只写BODY。
源码：[vision.c](../../../STM32F4/Hardware/vision.c)、[vision.h](../../../STM32F4/Hardware/vision.h)、[serial.py](../openmv_all/serial.py)、[main.py](../openmv_all/main.py)。

## 1. 物理量（测量值、单位、坐标）
| 字段 | 消息/方向 | 单位/范围 | 含义 |
|---|---|---|---|
| u,v | OBSERVED / MV→F4 | px，0..319/0..239 | 当前观测点，mode1为固定轨道抓取位，mode7为空槽背景验证后的窗中心 |
| cx,cy | POS / MV→F4（兼容） | px | 目标像素中心 |
| dx,dy | POS / MV→F4；ARRIVED / F4→MV（兼容） | px | 观测中心减目标中心 |
| cx,cy,r | AREA_OK / MV→F4（旧JOB40） | px | 盘心和半径；电控无专用处理，非主流程 |

u右v下，左上原点，RGB565/QVGA。status非1时(0,0)为占位，不得作为有效坐标。当前主流程**不传**米制目标坐标、盘角速度、深度、半径或曝光时间戳。STM32本地量 x/y(m)、yaw(rad)、vx/vy(m/s)、omega(rad/s)、J(px/m)、目标像素(px)、步进脉冲/Hz、舵机deg/deg/s等不是当前UART字段。步进/舵机软件命令不等于真实位置测量。物理量换算见[标定表](../../../STM32F4/docs/CAR_LINUX_CALIBRATION.md)。

## 2. 控制量（STM32→OpenMV）
| BODY | 语义 |
|---|---|
| PING,session,token | 每200 ms探测；扫码前session=0，之后沿用扫码会话 |
| STATUS | 查询当前状态 |
| 裸R + JOB,1,session | 新扫码，非零16位会话 |
| OBSERVE,session,request,mode,color,ring,slot | 指定观察目标，重复同一完整请求幂等 |
| OBS_END,session,request | 停止指定观察，等待同一会话和请求的退出确认 |
| CANCEL,QR,session | 结束未读码的本次停靠；ACK,CANCEL,session 后才可驶向下个搜索点 |
| CANCEL | 取消当前观察并回IDLE |
| RESET | 清视觉任务并回IDLE，不代表机械回零 |
| JOB,code[,tol_x,tol_y]、ALIGN,ring,session、STEP_DONE,step,flag、ARRIVED,RING,ring,dx,dy,session,count | 历史接口，非本轮主流程；不得与主流程混用 |

session/request=1..65535，独立于线帧SEQ；request本场递增。color=0无指定、1红2黄3蓝4绿5黑6浅蓝；需要颜色的模式取1..6。ring=0无指定或1..3；slot=0..2车载槽号，不是环号。
| mode | 对象 |
|---|---|
| 1 OBS_RAW_SLOT | 盘固定抓取位，不表示物料停稳 |
| 2 OBS_RAW_CLOSE | 实际低位指定色静止料顶 |
| 3 OBS_EMPTY_RING | 指定空数字环 |
| 4 OBS_ROUGH_COLOR | 粗加工指定色/环 |
| 5 OBS_STORE_COLOR | 暂存指定色/环 |
| 6 OBS_TRAY_COLOR | 指定槽有指定色 |
| 7 OBS_TRAY_EMPTY | 指定槽为空 |
| 8 OBS_STACK_BASE | 单层同色底座 |
| 9 OBS_STACK_TOP | 双层同色顶部 |
| 10 OBS_HOME | 蓝区，接口存在但返航主流程未调用 |

## 3. 反馈量（状态、确认、任务结果）
| BODY | 方向 | 含义 |
|---|---|---|
| READY,IDLE,boot | MV→F4 | 上电代号；新代号使在途比赛故障，同代重复公告不重置序号 |
| PONG,session,token,boot | MV→F4 | 当期探测的回执；会话和挑战号均匹配才刷新在线时间 |
| ACK,JOB,1,session | MV→F4 | 仅确认当前非零扫码会话 |
| QR,code,session | MV→F4 | 15字符四组三位数+分隔；第一批色/位置、第二批色/粗加工位置；两批颜色集合一致 |
| ACK,QR,session | F4→MV | 任务码已接收；重复同一码不重复建计划 |
| DONE,QR,session | MV→F4 | 在转为空闲后回复；同会话的重复ACK,QR可以重新取得终结结果 |
| ACK,OBS_END,session,request | MV→F4 | 对端已退出指定观察，同一退出可重复确认 |
| OBSERVED,session,request,mode,status,u,v | MV→F4 | 三标识匹配，status=0未找到/不稳、1确认、2缺少标定；u/v属于物理量 |
| PROGRESS,session,picks,places,done | F4→MV | 已确认抓/放0..12，done=0/1；相机应用累计值并更新显示后回执 |
| ACK,PROGRESS,session,picks,places,done | MV→F4 | 精确回显累计值和完成位；最终确认后 STM32 才进入 DONE |
| ERR,reason / LOST,kind,... / TIMEOUT / IDLE | MV→F4 | 故障/丢失/超时/空闲，按各状态处理 |
| STATUS,state、ACK,ALIGN,ring,session | MV→F4 | 状态/兼容确认；STATUS,state当前电控无专用解析 |

启动前需收到匹配的 PONG。运行中距上一次有效回执达到 1000 ms，或对端上电代号变化，协调器锁存链路故障。STATUS 回复自身状态。扫码未读出合法任务时最多停靠三点；启动 ACK 缺失、协议 ERR 或通信静默使比赛停车。

非零会话的扫码终结把“已退出”和“已完成”合并在一个 DONE,QR,session 中。ACK,QR、CANCEL,QR、OBS_END 和 PROGRESS 使用同一组字段重传，每 150 ms 重试，总确认期限 1600 ms。相机保留最近已退出的观测请求和已结束的扫码会话。收到退出确认前，底盘、视角或机械状态不进入依赖这次观测的下一步。观测样本有效期仍为 450 ms，退出确认过晚会拒绝使用旧样本。进度每次确认后推进任务索引，最终确认丢失不会重做抓放或再次计数。

V4 帧版本标识沿用现有配置，部署时应从同一提交取 STM32 固件和 openmv_all。兼容的零会话扫码仍使用旧终结格式。
