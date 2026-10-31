# Upper3.0 双轴固件迁移

依据本地 `../source/Upper3.0.pdf`、`../source/Encoder3.1-2804.pdf` 和旧版
`../source/Upper2-board.pdf` 核对。用户所述 `Encoder3.1.pdf` 实际文件名带 `-2804`。
CAN 参考项目实际位置为 `F:/ARM/work/cool_robot_arm/cool_robot_arm`。

## 硬件与引脚

仅保留 A（3510，11 极对）和 B（2804，7 极对）。电阻、KV、电感、PID 默认值沿用迁移前
工作区的 A/B 配置；C 对象、采样、FOC、故障、零位及命令全部删除。

| 信号 | Upper2 / 原代码 GPIO | Upper3 GPIO |
|---|---:|---:|
| A PWM U/V/W | 9/10/11 | 9/10/11 |
| B PWM U/V/W | 12/13/14 | 12/13/14 |
| A nSLEEP / nFAULT | 41/42 | 41/42 |
| B nSLEEP / nFAULT | 39/40 | 39/40 |
| SSI SCK / MISO | 4/6 | 4/6 |
| MOSI（编码器未接入） | 5 | 5 |
| A 编码器 CSA | 17 | 17 |
| B 编码器 CSB | 35 | **38** |
| A 电流 U/V | 1/2 | 1/2 |
| B 电流 U/V | 7/8 | 7/8 |
| AD12 电压采样 | 18 | 18 |
| LED1 / LED2 | 45/3 | **21/47** |
| CAN1 TX / RX | 无 | **15/16** |

新图中 A 编码器并入主板。B 的 H2/CN1：1=VDD、2=CSB、3=SCK、4=MISO、5=GND、
6/7/8=OUTB_U/V/W，9/10 未连接。两个 MT6701 仍使用 SSI，初始化读取前先将两个 CS 拉高。
电流采样仍为 INA240A2、20mΩ、50V/V。

不再占用 GPIO35～37、45～46，删除旧版“检测到 PSRAM 就停机”的检查。
默认验证构建仍使用 PSRAM Disabled；如启用 N16R8 的 OPI PSRAM，应另行上板验证。

驱动电源由新图 +12V 稳压轨供电，`POWER_SUPPLY_VOLTAGE` 由 15 改为 12V，
`FOC_VOLTAGE_LIMIT_MAX` 由 14 改为 12V。AD12 仍是 56kΩ/10kΩ 分压，监测 +12V，
不是入口 +24V。若实际修改了电源反馈电阻，应按实测同步更新配置。

## nSLEEP 与启动

ENA/ENB 外部电阻改为下拉：**LOW=休眠，HIGH=唤醒，极性没有反转**。
两只 BLDCDriver3PWM 的 enable 引脚现在关联 nSLEEP，SimpleFOC disable 会同时拉低驱动。
先保持 nSLEEP LOW，再配置零占空 PWM；需要电机初始化/校准时由 SimpleFOC 唤醒。
校准结束后立即休眠，A 校准完成后也不会在等待 B 校准期间持续输出。
通信初始化完成后，A/B 均初始化及唤醒成功才执行 ALL0，按当前 Upper2.0 的启动流程设置机械零位目标；任一失败，两轴休眠。
初始化失败的轴保持休眠，WAKE 返回失败；排除硬件问题后重启重新校准，不对未完成初始化的
驱动或电流采样对象直接调用 initFOC。

零位和 PID 的 A/B NVS 键保持兼容，旧 C 数据不再读取或使用。旧三轴 coord_mask 只取 A/B 位。
串口速度循环脚本也已改为仅控制 A/B。

## CAN MIT 协议（2026-10-08 更新）

硬件文本转发链路已由用户确认成功。A/B 现在按 Joint1～3 的编号规则使用达妙兼容
MIT 报文，所有 ID 按十六进制理解：

| 节点 | 控制 Slave ID | 反馈 Master ID |
|---|---|---|
| Joint1/2/3 | 0x01/0x02/0x03 | 0x11/0x12/0x13 |
| A / 3510 / Joint4 | **0x04** | **0x14** |
| B / 2804 / Joint5 | **0x05** | **0x15** |

不是把控制帧发到反馈 ID 0x14/0x15。配置位于 Config.h，经典 CAN 1Mbps、标准数据帧、DLC=8。
STM32 Can_fd_config 已有全标准 ID 转发，不需要改桥固件。

MIT 8 字节控制布局与 devices/DM_CAN.py 的 controlMIT 完全一致：

| Byte | 内容 |
|---|---|
| 0/1 | position[15:8] / position[7:0] |
| 2 | velocity[11:4] |
| 3 | velocity[3:0]（高半字节） / kp[11:8]（低半字节） |
| 4 | kp[7:0] |
| 5 | kd[11:4] |
| 6 | kd[3:0]（高半字节） / torque[11:8]（低半字节） |
| 7 | torque[7:0] |

线性量化范围：position ±12.5rad（16bit），velocity ±30rad/s（12bit），
kp 0～500（12bit），kd 0～5（12bit），torque ±10N.m（12bit）。
这些是与 DM4310 主机一致的**报文量程**，不是 Upper 电机的物理输出能力。
kp 单位 Nm/rad，kd 单位 Nm·s/rad。字段编码为
`u = floor((clamp(x,min,max)-min)/(max-min)*(2^bits-1))`，解码为
`x = min + u/(2^bits-1)*(max-min)`；位置的两个字节先高后低，参数 value 的四字节为小端。

MIT 控制在每个 FOC 周期计算：

```
tau = kp * (p_target - p_measured) + kd * (v_target - v_measured) + tau_ff
Iq = clamp(tau / Kt, -Ifoc, +Ifoc)
```

使用 FOC 电流闭环，不把 Nm 直接当成 A。速度目标仍受 A_MAX_VEL/B_MAX_VEL 限制。
2026-10-16 起，位置是相对 NVS 零位的累计多圈轴角，正负方向连续；位置误差直接相减，
不再折返到 [-pi,pi]。零位、方向和主机 sign/offset 必须在实际轴上核对。
标准 MIT 的位置量程仍为 [-12.5,12.5]rad，超出范围的反馈会饱和，不会回绕；
文本 STAT?/STATA?/STATB? 与 ZH? 可以读取完整累计角度；ENC? 保留原始单圈读数。
MOTOR_A_TORQUE_CONSTANT / MOTOR_B_TORQUE_CONSTANT 是可配置的 Nm/Iq(A) 换算系数，
默认仅按 9.5493/KV 估算（约 0.2122 / 0.0434）。这不是标定后的实际轴力矩，
报文 torque 反馈也只是 measured Iq × Kt 的估算值；需要实测后调整。

标准反馈 8 字节：Byte0 高4位=使能状态（0休眠/未就绪，1使能），低4位=Slave ID；
Byte1～2=16bit位置，Byte3和Byte4高4位=12bit速度，Byte4低4位和Byte5=12bit估算力矩；
Byte6～7=0（本板无对应温度传感器，不能解释成实测0℃）。收到普通控制帧或特殊命令后
返回一次反馈；0x7FF 的 CC 可主动查询。不需要周期广播才能读取。

特殊命令前7字节均为 FF，最后字节：FC使能、FD失能、FE设置当前轴零位、FB清除故障锁存。
CAN 会话默认未使能，普通 MIT 目标必须先收到 FC；开机的本地位置保持不等于 CAN 授权。
FD、本地 SLEEP/WAKE、置零会清除旧 MIT 目标和授权，重新使用 CAN 需要再次 FC。
初始化失败不能通过 FC 绕过。清故障不会自动唤醒。CAN FE 置零及 AA 保存仅要求目标轴休眠；FE 先更新 RAM，AA 登记保存请求，
待两轴均休眠后写入 Flash，等待期间断电会丢失未保存数据。它们没有独立成功应答，普通反馈不能当作保存/置零确认。

发到 0x7FF 的参数/状态操作：

| 操作 | 数据（以 A 为例） |
|---|---|
| 查询状态 | 04 00 CC 00 00 00 00 00 |
| 读模式 RID10 | 04 00 33 0A 00 00 00 00 |
| 设置 MIT 模式 | 04 00 55 0A 01 00 00 00 |
| 保存已设置零位 | 04 00 AA 00 00 00 00 00 |

RID10 支持1=MIT、2=POS_VEL、3=VEL、4=Torque_Pos；不支持值返回实际模式。
有效模式变更失能本轴并清旧目标，随后需要 FC；重复写当前模式不重新使能。参数读/写应答发到轴的反馈 ID，数据为
[SlaveID_L, SlaveID_H, 33或55, RID, value小端4字节]，兼容现有 switchControlMode 的启动检查。
这里 RID10 表示二进制 CAN 协议配置，不能查询串口/BLE/WiFi 当前选中的运动模式。
支持读取 RID7 Master ID、RID8 Slave ID、RID10模式（uint32），RID21/22/23报文量程（float32）。
ID、量程不支持远程写入；其他寄存器不返回虚构的成功应答。save 保存已有零位相位及 RID10，
不实现完整达妙参数表、CSP 模式或固件升级。详见 DAMIAO_COMPAT.md。

### 2026-10-09 复核：与 01/02/03 的差异及限制

比较依据是本地 `DM_CAN.py` 和机器人配置；未取得 01/02/03 内部固件，不能据此证明
它们的机械响应、故障策略和 Upper 完全相同。原三个节点及 Upper 均按 DM4310 报文量程登记。

| 项目 | 原 Joint1/2/3 | Upper A/B |
|---|---|---|
| 控制/反馈 ID（十六进制） | 01/11、02/12、03/13 | 04/14、05/15 |
| MIT 控制与位置/速度/力矩反馈位布局 | DM_CAN.py 标准布局 | 相同 |
| FC/FD/FE、7FF CC、MIT 模式选择 | 原主机提供对应方法 | 已实现兼容路径 |
| 其他控制模式 | 主机支持 POS_VEL、VEL、Torque_Pos | 已实现模式2/3/4相同字节格式，保留本板物理限制 |
| 位置行为 | 主机编码量程 ±12.5rad，内部行为需查原电机固件 | 累计多圈，误差直接相减；反馈编码超 ±12.5rad 饱和 |
| 速度目标 | 主机编码量程 ±30rad/s | 解码后夹到 ±6.28rad/s，并非实际速度保护 |
| 力矩 | 主机编码量程 ±10Nm | 按估算 Kt 转 Iq，默认限流 ±0.5A |
| 参数 | 主机提供较完整参数表 | 读 7/8/10/21/22/23；写模式1～4；AA延迟保存零位和模式 |
| 温度与错误状态 | 主机当前只读取 p/v/tau | 温度字节 0 表示缺少测量，状态仅 0/1，无完整错误码 |

本次修复 `ENABLE_CAN=0` 分支的重复发送函数和对已屏蔽 TWAI 变量的引用；新增真实
MIT 处理函数的状态转换测试和 CAN 关闭分支编译测试。测试环境替换硬件对象，不连接实际板。

仍需注意：

- **没有 MIT 通信超时停机**。单纯断线且尚未进入 bus-off 时仍可能保持最后目标。检测到 bus-off 后，
  当前 CAN MIT 轴失能并清除授权，恢复后须重新 FC；文本控制轴不因此被接管。
  原驱动参数表含 RID9 TIMEOUT，但 Upper 未实现，原三个电机当前 TIMEOUT 值也未读取。
- 原 `ENABLE_FAULT_CHECK=0` 保留，nFAULT/电压保护默认关闭。失能需实际收到 FD 或本地 SLEEP。
- 开机完成 FOC 后，A/B 均成功时按当前 Upper2.0 自动 ALL0；CAN 普通目标须先 FC，
  本地 WAKE 不代替 CAN 的 FC。原主机的模式设置→FC 流程仍可用。
- `wakeAxis` 的 10ms 等待和 FE/AA 的 NVS 写入在主循环内执行，会暂停两轴 FOC。
  避免运行中反复使能、置零、保存；未做高频负载和实时性实测。
- 主机 `robot.py` 当前只对位置做 sign/offset 换算，dq/tau_ff 原样下发。新配置 A/B 的 sign=-1，
  若调用方提供的是关节坐标速度/力矩，需要一致转换；直接用 DM_CAN.py 时则全部使用电机坐标。
  Joint5 的 offset=pi 也须实测核对；多圈坐标不再在 ±pi 处跳变。
- 新五轴配置的 A/B kp/kd/tau_bias 初始均为 0，不会形成位置保持。旧 `set_wrist_joint_angles`
  依赖已关闭的 Upper 串口入口，调用者应改为
  `send_mit_commands` 的 motor_id=4/5，而非仅更换 YAML 后继续调用旧接口。
- 12bit 力矩量化步长为 20/4095≈0.004884Nm，对低力矩 B 电机比较粗。默认 Kt 估算下
  A/B 的 ±0.5A 分别约对应 ±0.1061Nm/±0.02170Nm，不代表实测输出能力。
  2026-10-19 起，位置/速度/力矩命令的两个中心码按精确 0 处理，消除标准线性解码的零值偏置；
  这是指令入口的小死区（位置约 ±0.000191rad、速度约 ±0.007326rad/s、力矩约 ±0.002442Nm）。
  其他码与所有反馈仍使用标准线性编解码，反馈零值读数仍可能有半个量化步长误差。FD 才是失能。

串口助手测试（桥 COM 口，921600 8N1，发送文本并加换行）：

```
TX,7FF,0400CC0000000000   # A 查询：应返回 RX,14,...
TX,7FF,0500CC0000000000   # B 查询：应返回 RX,15,...
TX,004,FFFFFFFFFFFFFFFC   # A 使能
TX,005,FFFFFFFFFFFFFFFC   # B 使能
TX,004,FFFFFFFFFFFFFFFD   # A 失能
TX,005,FFFFFFFFFFFFFFFD   # B 失能
```

发送时移除行末的 # 注释。二进制 USB-CAN 30字节封装可继续直接用原 DM_CAN.py。
主机按 Motor(DM_Motor_Type.DM4310, 0x04, 0x14) 和 (...,0x05,0x15) 登记节点；
这里 DM4310 仅选择编解码量程，不表示实际电机型号。
新增 config/cool_robot_arm_motor_can5.yaml 位于 cool_robot_arm 工程中，包含5个节点，
关闭旧 upper_foc 串口后端；必须显式选择这份配置。原始默认配置未覆盖。
Joint4/5 的 MIT kp/kd/tau 默认设为0，需在电流限幅内分别调试；原三轴增益不能直接搬到
这两台小电机。带固定六关节假设的运动/轨迹脚本还需按五关节任务调整。

旧 0x590/0x591 文本诊断通道继续可用，USB/BLE/WiFi 文本命令也继续可用；
同一轴最近一次有效控制命令决定使用 MIT 还是原文本运动模式。

## CAN 文本诊断通道

参考项目 `devices/upper_foc_board.py` 是旧三轴 **ASCII 串口**后端；
`devices/DM_CAN.py` 是达妙电机协议，经专有 USB 转 CAN 串口封装发送。921600 是该适配器
串口速率，不能当作 CAN 总线速率。参考项目没有定义 UpperFoc 的 CAN ID 或文本封装。
`motor-control-routine/Python_demo/u2canfd/damiao.py` 示例使用 1Mbps 仲裁段、5Mbps 数据段。

初次迁移新增的 UpperFoc 文本封装仍保留在 0x590/0x591。
当前正式运动控制采用上节的达妙兼容 MIT 通道；桥源码与用户硬件测试已确认经典 CAN 1Mbps 路径。
ESP32-S3 内置 TWAI 不支持 CAN-FD，不能直接接入正在发送 FD 帧的同一总线。
依据：[Espressif ESP32-S3 TWAI 文档](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32s3/api-reference/peripherals/twai.html)。

`Config.h` 中可配置：

| 参数 | 默认值 | 含义 |
|---|---|---|
| ENABLE_CAN | 1 | 启用原生 TWAI + SIT1051 |
| CAN_BITRATE | 1000000 | 支持 1000000 / 500000 / 250000 |
| CAN_COMMAND_ID | 0x590 | 主机发给本板，11 位标准数据帧 |
| CAN_REPLY_ID | 0x591 | 本板回复和广播，11 位标准数据帧 |
| CAN_FRAGMENT_TIMEOUT_MS | 100 | 接收分片最大间隔 |
| CAN_TX_TIMEOUT_MS | 500 | 每条待发送消息的入队/发送等待上限 |

0x590/0x591 是本次新增的本地约定，需要与主机和现场其他节点统一，**不是**从参考工程
提取出的 ID。文本 `HELLO 5090` 不变；十进制 5090 超出标准 CAN ID 范围，不能直接作为 ID。
仅允许一个主机向本板连续发送分片；一条命令发完再发下一条。

## CAN 分片格式

每个 CAN 帧 DLC 为 3～8，最多携带 6 个 UTF-8 文本字节。

| 字节 | 含义 |
|---|---|
| data[0] bit7 | START：新消息首片 |
| data[0] bit6 | END：本消息末片 |
| data[0] bit5..0 | 序号：首片为 0，随后递增，模 64 |
| data[1] | 消息号，主机每条命令递增（模 256） |
| data[2..DLC-1] | 文本数据，无 NUL、无填充；无需 CR/LF |

单帧 `STAT?`，消息号 1：`C0 01 53 54 41 54 3F`，DLC=7，CAN ID=0x590。
`PA1.234`，消息号 2：第一帧 `80 02 50 41 31 2E 32 33`，第二帧 `41 02 34`。
本板把完整文本交给与 USB/BLE/WiFi 相同的 `handleCommand(..., 3)`。

回复使用同样格式，消息号由本板独立生成，不回显请求消息号；回复与广播共享 0x591，
主机需要解析文本识别响应。命令最多 192 字节，回复最多 2048 字节。
重复/缺失/乱序分片、消息号不一致、NUL、溢出和超时都会丢弃正在拼接的命令，
后续必须从新 START 开始。完整命令的重复发送不做去重，因此不要自动重试 D 位移命令。
单帧丢失后不会执行收到的命令后缀。

收发均使用零等待 TWAI 调用，每次主循环最多读取 4 帧、执行 1 条 CAN 命令并提交 1 帧。
TX 应用队列最多 8 条消息，满队列/超时会丢弃消息，可通过 USB 的 `COM?` 查看统计。
CAN bus-off 时失能当前 CAN MIT 轴、清理待发送消息与接收状态并启动恢复；
恢复后不重放应用队列、不自动恢复 CAN 授权。
CAN 故障不自动改变电机目标，运动超时停车策略尚未定义。
通讯栈非阻塞并不意味着 NVS 写入、WAKE 延时等命令本身是硬实时操作。

主机示例工具 `upper_can.py` 使用 python-can：

```powershell
python -m pip install python-can
python upper_can.py --interface slcan --channel COM21 'STAT?'
```

按实际适配器修改 interface/channel；示例不会自动打开或控制本地硬件。
达妙专有 USB 转 CAN 串口协议不是 slcan；MIT 控制可使用参考项目的 `DM_CAN.py` 后端，
并选择新增的 `cool_robot_arm_motor_can5.yaml` 配置。接线为 CANH/CANL/GND；仅在总线端点闭合
SW2 接入板载 R13=120Ω 终端电阻。

## 命令与其他修正

支持原 A/B 命令：PA/PB、VA/VB、DA/DB、TA/TB，单位分别为 rad、rad/s、rad、A（Iq）。
SLEEP/WAKE、ZERO!/ZERO?、ALL0、VPID/PPID、VF/IF 及状态查询均只作用于 A/B。
STATA?/STATB?、ENC?、CUR?、COM?、FAULT?、LIMIT? 保留，C 命令返回错误。
所有通道拒绝非法数值、NaN、Inf，PID 拒绝负增益；USB/WiFi 接收长度受限且不会执行溢出后缀。
BLE 回调通过 FreeRTOS 队列把命令交给主循环，避免与 FOC 并发修改电机对象。
WiFi OFF=0、ROUTER=1，修正原来两个宏同为 1 的错误，广播设备名统一 Upper3.0-FOC。

原有 `ENABLE_FAULT_CHECK=0` 保留，当前 nFAULT/电压保护默认未启用。
### 按当前 Upper2.0 对齐（2026-10-17）

参考 `F:/ARM/work/UpperFoc/Upper2.0` 当前代码，使用相同的 MODE2/16bit SSI 读取，
解码为 `(word >> 1) & 0x3FFF`；`zerohero_angle.h` 和 `position_limits.h` 直接沿用参考实现。
编码器用整数圈数加单圈角形成连续角度，退出校准不清圈数，失能时仍持续采样。

零位采用与参考代码相同的两层坐标：Flash 保存 [0,2pi) 单圈零位相位，RAM 保存本次启动
选定的最近等效多圈零位。相对位置 = shaftAngle - runtimeHome，绝对目标 = runtimeHome + target。
这使 +2pi、0、-2pi 成为三个不同目标，运行中不会反复选最近圈。
读取格式变化后使用与参考代码相同的 `zh_ssi` NVS 命名空间，不读取旧 MODE0 的 `zero` 零位；
首次烧录后需按当前机构重新执行 ZA!/ZB! 或 ZERO!。不硬编码 Upper2.0 的具体机械零位角。

默认软限位同步参考代码：A [-7.2,4.3]rad，B [-2pi,2pi]rad。实际机构需重新核对这些范围。
PA/PB 限制累计位置目标，DA/DB 在当前累计位置增加位移后限幅；不再采用前版 ±100 圈范围。
在/超出边界时，速度、电流力矩及 CAN MIT 的向外输出切换为边界位置保持/制动，
向内输出允许恢复。保持/制动受电流和电压能力限制，不是物理急停或绝对防缠线保护。
CAN MIT 也使用同一运行时零位和软限位，报文仍为 DM4310 编码量程 ±12.5rad，ID 保持 04/14、05/15。

移植参考调试接口：

- `ZH?`：显示单圈角、累计角、原始圈数、方向、电角零位、相对位置和控制圈数。
- `ALIMIT<lower,upper>`：A 轴范围只在 RAM 修改；要求 SLEEPA、方向已知、范围有效且包含当前位置，重启恢复默认。
- `REBASEA+1` / `REBASEA-1` / `REBASEB+1` / `REBASEB-1`：仅在对应轴休眠时平移一次运行坐标，
  要求平移后的相对位置在范围内；同步平移目标，不写 Flash、不唤醒电机。
- `ENC?` 与 Upper2.0 一样仍返回原始单圈角；多圈诊断使用 `ZH?` 或状态位置字段。

Upper3.0 保留自身双轴引脚、3510/2804 参数、显式 nSLEEP 控制、初始化失败禁用、CAN/BLE/WiFi/USB 通道。
没有引入参考工程中保留的 C 轴兼容对象。CAN 特有控制和边界保护的衔接是本板适配部分。
MT6701 为单圈绝对编码器，软件圈数仅在持续供电且持续采样时有效，断电不能恢复累计圈数；
跨采样角位移应小于半圈，长时间阻塞期间的旋转无法可靠统计。

## 验证

此前两轴文本 CAN 默认配置已完整编译通过（退出码 0）：程序占用 798557 / 3145728 字节（25%），
全局变量占用 36220 / 327680 字节（11%）。C++ CAN 分片回归及 6 项 Python 测试通过，
`git diff --check` 通过。编译日志为 `tmp/build-final.log`，固件位于 `tmp/build/`。

使用本地 Arduino-ESP32 3.3.10、本仓库 UpperIpcStack 和修改版 SimpleFOC（不能换成未含本项目 API 的
其他副本）。构建命令：

```powershell
& 'F:/ARM/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe' compile --fqbn 'esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled' --libraries ./libraries --build-path ./tmp/build .
g++ -std=c++11 -Wall -Wextra -Werror tests/can_transport_test.cpp -o tmp/can_transport_test.exe
./tmp/can_transport_test.exe
python -m unittest discover -s tests -p 'test_*.py'
```

C++ 回归覆盖正常分片、重复末片、丢片、跨消息拼接、坏 DLC、NUL、溢出、超时计时回绕和
长消息序号回绕。Python 回归覆盖主机编码/解码及引脚映射和 C 轴清理。
用户已完成硬件链路测试。本次新增 MIT 协议尚未烧录上板验证；新增的 C++ 编解码与电流限幅
测试通过，复核后 13 项 Python 测试通过，其中使用实际 `DM_CAN.py` 验证 A/B 命令及反馈兼容性，
并覆盖实际 MIT 处理函数的模式应答、使能/失能、初始化失败、限流、零位及非法请求。
2026-10-09 的 MIT 版本完整编译通过（退出码 0）：程序 801721 / 3145728 字节（25%），全局变量
36588 / 327680 字节（11%）；日志与固件仍位于上述 `tmp/` 路径。
力矩常数、控制增益和总线故障恢复仍需在实际机构上验证。

2026-10-16 多圈版本：15 项 Python 测试及 C++ MIT 编解码/限流断言通过。
新增测试直接执行真实 Encoder.ino、Zero.ino、位置控制函数和 MIT 处理函数，
仅替换硬件接口，覆盖正反转跨圈、校准切换连续、两轴计数独立、失能采样、
多圈目标/反馈、置零、重启零位对齐及旧原始零位迁移。未进行本次版本的硬件烧录。

2026-10-17 对齐版：15 项 Python 测试通过，覆盖 MODE2/16bit 编码器、多圈坐标、
零位相位保存、启动选圈、ALIMIT/REBASE 拒绝条件及速度/力矩/MIT 边界保持和向内恢复。
完整 ESP32-S3 构建通过（退出码 0）：程序 806077 字节（25%），全局变量 36612 字节（11%）。
构建日志：`tmp/upper2-alignment-build.log`；固件：`tmp/build/Upper3.0.ino.bin`。尚未烧录上板。

### DAMIAO-like CAN 重整（2026-10-19，仅代码修改）

多圈 SSI、RAM/Flash 零位和软限位继续以当前 Upper2.0 为参考；本次补齐位置/位移接口
的有限数值检查，位移限幅使用相同的 boundedPosition。编码器硬件读取和 A/B 默认行程范围未改变。
MIT 编解码、逐轴使能授权、普通控制、特殊命令及 7FF 参数操作分别处理。
位置误差仍直接相减，不做单圈折返；所有 MIT 输出仍由共用的软限位和 Ifoc 约束。
置零或清空 MIT 时同时清除旧 current_sp，避免旧原点目标或旧电流设定继续输出。

桥接文本示例（CAN ID 为十六进制，每行以换行结束）：

```text
TX,004,FFFFFFFFFFFFFFFD
TX,005,FFFFFFFFFFFFFFFD
TX,004,FFFFFFFFFFFFFFFE
TX,005,FFFFFFFFFFFFFFFE
TX,7FF,0400550A01000000
TX,7FF,0500550A01000000
TX,004,FFFFFFFFFFFFFFFC
TX,005,FFFFFFFFFFFFFFFC
TX,004,7FFF7FF0000007FF
TX,005,7FFF7FF0000007FF
TX,7FF,0400CC0000000000
TX,7FF,0500CC0000000000
```

前两行先失能两轴，之后 FE 在当前机械位置置零；仅在实际希望改变零位时发送 FE。
中间选择 MIT 并 FC 使能，中心码控制帧给出精确零 p/v/tau 和零增益，末尾 CC 查询反馈。
停止时再次对两轴发送 FD。A/B 控制 ID 为 04/05，反馈为 14/15；Classic CAN 1Mbps、标准帧、DLC8。

本次只修改源码和对应测试源码，未调用 Arduino/g++，未运行会触发 C++ 编译的 Python 测试，
未烧录、未连接硬件。仅做文本差异、引用关系和 Python 测试源码语法检查；此前构建结果不代表本次版本。

2026-10-19：Joint4/5扩展为模式1～4统一达妙报文接口；本次未编译/上板。详见 DAMIAO_COMPAT.md。


### 2026-10-24：重新对齐当前 Upper2.0 底层

- Encoder.ino 与 Upper2.0 相同，仅移除 sensorC 对象；MODE2、1MHz、16bit，(word>>1)&0x3FFF。
- 连续角为 full_rotations*2PI+单圈角；标定退出不清累计圈数。上电仅从零位相位选本次最近等效零位，不恢复历史圈数。
- zerohero_angle.h 及 BLDCMotor.cpp、Sensor.cpp、FOCMotor.cpp、CurrentSense.cpp、InlineCurrentSense.cpp、ESP32 ADC实现与参考源码核对一致；恢复电流对齐检查及中点/终点/移动量日志。
- A位置PID默认值改为16/0/0，PID NVS命名空间改为与参考一致的zh_pid_ssi。原pid命名空间未删除，但不再加载；同一命名空间已有值仍覆盖默认值。
- A/B每次启动明确重新标定方向和电角零位，B电流采样skip_align=true与参考一致；它只跳过电流相序/增益对齐，不跳过编码器方向和电角零位标定。
- 新增驱动、电流采样、initFOC阶段结果日志；initFOC是电角度正反扫描，A/B机械扫描量约2PI/11及2PI/7，不是机械整圈。
- 保留Upper3硬件引脚、C轴移除、nSLEEP下拉适配和CAN接口。实际母线供电已由用户确认为12V，POWER_SUPPLY_VOLTAGE和默认VF为12V；VF配置上限及VON_MAX为15V，上限不等于实际供电。
- 仅源码及静态检查，未编译、烧录或运行电机；无法凭源码确认实机不转的根因。

### 2026-10-24：电流采样故障定位与校零修复（后续实机记录）

- 两套工程各自使用本地 `libraries/Simple_FOC` 2.4.0；ADC、InlineCurrentSense 和电流换算源码相同。
- 原固件 B 休眠反馈约 -1.72A。保持 nSLEEP 低进行校零后，A/B 的换算偏置约 1.576V，休眠反馈恢复到几毫安。
- 接入 B 电机，三路 MCU 输入同步为 50% PWM 时，两路原始 ADC 同时到 4095；三路全低或休眠时正常。
- 断开 B 电机后，同样的 PWM 测试不再饱和，反馈回到零点附近。证明异常依赖电机接入，不能认定 FOC 换算公式或 ADC 库版本是根因；尚须核查三相接线、桥输出及负载相关的模拟干扰。
- 新增 UpperCurrentSense：在桥休眠时获取偏置，拒绝偏置落在异常范围；同一组 FOC 样本出现 ADC 饱和/无效值时锁存错误。
- 正常初始化/唤醒前检查三相相同电压下的零电流，异常则拒绝进入闭环；运行时错误停止两轴。CLEARFAULT 不会抹掉采样故障，修复后须重启重新校零。
- B 不再沿用另一块板的 skip_align=true；恢复电流相序/极性校验。保护支持对齐过程中对采样引脚和增益的重映射。
- CUR? 对无效采样明确返回 INVALID；ADC? 可读取原始值、偏置、引脚映射和采样错误，FAULT? 显示采样错误。INIT_DIAGNOSTIC_ONLY=2 时跳过电机扫描并禁止 WAKE/CAN FC。
- 诊断日志：tmp/current_before_fix.log、tmp/current_adc_baseline.log、tmp/current_pwm_check.log、tmp/current_no_motor.log。
- 主机 18 项测试通过，涵盖校零/饱和锁存、对齐重映射、真实控制循环、真实唤醒入口及诊断超时；ESP32-S3 固件已编译、烧录并校验通过。
- 实机修复后交替查询 CUR?/STAT? 20 轮：A 两路最大绝对值 4.9mA，B 6.2mA；诊断模式下 WAKE/WAKEB 被拒绝。日志 tmp/current_fix_verified_boot.log、tmp/current_fix_interleaved_adc.log。
- 用户复测：150kΩ/150kΩ/150kΩ 是断开电机后的板侧阻抗；电机线间电阻为 6.2Ω/6.4Ω/6.2Ω，基本对称。不能将板侧阻抗解释为电机开路。
- 断开 B 电机后，限时全高测试三路输出用户实测均约 12V；软件 45 秒超时自动休眠已由串口日志确认。50% PWM 输出测试亦完成超时关闭，等待用户平均电压读数。
- 当前仍为 INIT_DIAGNOSTIC_ONLY=2，不执行电机扫描或正常闭环；电机接入后为何出现满量程反馈尚未完全定位，不能宣称整机闭环故障已排除。
- 后续有效窗口复测：B 三相断开，50% PWM 时板侧 U/V/W 对 GND 为 6V/6V/0V；之前不确定测量时刻的 1.4V/1.4V/0V 不作为有效 PWM 证据。全高静态时三路均约 12V，MCU GPIO12/13/14 的同步 PWM 已验证。
- 因此需重点检查 W 相从 GPIO14、NB_W、U2 IN3(23脚) 到 OUT3(9脚) 的动态输出链路，以及 EN3(22脚) 和供电。相同 PWM 下 W 相保持低电位可产生真实电流，进而污染旧的通电校零；不能用修改 ADC 换算系数掩盖该问题。
- 为避免测量窗口过短，诊断静态输出窗口已延长为 120 秒，保留零电流检查、nFAULT 检查、SLEEP 立即停止及超时自动休眠。
- 用户怀疑螺丝接触短路后，空载复测 U/V/W 均为 6.02V；但用户接回 B 后，短时同占空比测试仍复现 GPIO7/8 均为 4095。新保护实际锁存 ADC_SATURATED，结束后保持休眠；日志 tmp/current_b_reconnected_zero_vector.log。
- 因此不能以空载 6.02V 三路一致宣称负载故障已修复；后续需确认螺丝处理及绕组/相线对机壳或地的绝缘。电机规格书注明定子端螺钉旋入不超过 4mm、转子端不超过 3mm。
- 用户测得三相到外壳表面均超量程，但到螺孔约 3.9Ω/2.4Ω/3.3Ω。需在全部取下安装螺丝、脱离支架后，仅接触螺孔入口裸金属复测；若仍为低阻，则绕组对安装金属绝缘异常，不能用软件补偿。尚未收到该复测结果。
- 用户随后反馈取下铜柱后异常消失，怀疑铜柱伸入绕组。接回 B 后已实机复测：同占空比下两路 ADC 约 1950，B 相电流约 -0.13mA/+1.52mA，采样故障 NONE。日志 tmp/current_b_post_removed_loaded.log，证明之前负载相关饱和随装配接触解除而消失。
- 饱和/零矢量异常现在直接拉低该轴 nSLEEP，避免标定流程继续激励；18 项主机测试通过。INIT_DIAGNOSTIC_ONLY 暂改为 1，恢复完整标定但仍禁止自动回零和普通唤醒，已编译烧录。
- 完整标定期间 USB 连接被用户碰掉，尚未获得标定结果；不能将该掉线判定为固件崩溃或供电故障。最终正常模式及闭环验证仍待完成。


### 2026-10-28：按当前 Upper2.0 排查 A 轴（未修复完成）

- 对比当前 Upper2.0：A 极对数 11、R=8.8Ω、KV=45、Lq/Ld=3.95mH、6V 标定电压、速度/位置/电流 PID 默认值一致。两边均使用各自工程内 Simple_FOC 2.4.0；全部对应 .h/.cpp 按行比较，仅 Upper3 的 FOCMotor.cpp 多出诊断回调，标定算法一致。两边编译平台均为 ESP32 Arduino 3.3.10。
- Encoder.ino 除 Upper3 移除 C 对象外相同：SSI MODE2、1MHz、16bit、(word>>1)&0x3fff，连续多圈未改。手动转动 A 后硬件单圈读数由约 3.23rad 变为 2.80rad。
- 当前 12V 供电实测 VON 11.47V；重新标定 A 失败、B 成功。曾读到的 4.16V 启动日志只能解释那次低压启动，不能解释 12V 下持续存在的 A 故障。
- 已烧录 INIT_DIAGNOSTIC_ONLY=1 诊断固件，标定结束两轴休眠，普通串口/CAN 唤醒被禁止；未复制另一块板的电角度零点。
- 日志 tmp/a_repair_scan_diagnostic.log：A 扫描起点 angle=0.294908，正向终点=-2.190525，反向终点=-2.190525；nSLEEP=1、nFAULT=1；正向终点采样 iu=1.21756A、iv=-1.06990A，反向终点 iu=1.19419A、iv=-1.05458A。ADC 未满量程，故障锁存 NONE。不能据此确认电机真实电流或确定哪一相损坏，需检查电机相间电阻及相线到安装件绝缘。
- B 同次扫描 moved=0.879354rad，PP check OK，电流对齐 Success 1，FOC ready A=0/B=1。两轴最终均休眠。
- 18 项既有测试通过。诊断构建使用工程外 ../.build-upper3-a，避免 Arduino 将工程内历史构建目录递归复制；源文件和库仍取自本工程。当前仅完成故障定位，A 完整控制尚未验证。


### 2026-10-29：直接使用配置

STAT? 仅保留 CAN 运行状态，详细 CAN 参数与计数仍可通过通信查询获得。A 默认边界 [-7.2,4.3]rad，SLEEPA 后可用 ALIMIT<lower,upper> 修改 RAM 边界，重启恢复默认。B 位置坐标无软限位，串口及 CAN 均适用；CAN 线协议数值编码范围保持原规格。启动完成后两轴休眠，WAKE/WAKEA/WAKEB 手动唤醒，不自动回零。A 标定电压保持已实测的 3V，多圈处理保留。18 项测试通过。

### 2026-10-30：蓝牙初始化 IPC 栈诊断

实测 ESP32 Arduino 3.3.10 / ESP-IDF 5.5.4 在蓝牙分配中断时发生过一次 ipc0 栈保护异常。初始化前后堆完整性均正常；成功启动时 IPC 栈历史最小剩余空间从 260 字节降至 84 字节，SDK 默认栈仅 1024 字节。

工程增加 `libraries/UpperIpcStack`，通过 `build.ps1` 显式传入 `--wrap=xTaskCreatePinnedToCore` 包装任务创建函数（当前 Arduino CLI 对纯源码库没有采用 library.properties 的 ldflags）。仅对名称、核心号和最高优先级均匹配 SDK ipc0/ipc1 的任务，设置至少 2048 字节栈；其他任务全部原样转发，更大的 SDK 栈也不会缩小。不修改系统安装的 SDK，不替换 IPC 调度实现。请使用 `./build.ps1` 编译；手动编译需包含本工程 `--libraries ./libraries` 及 `--build-property compiler.c.elf.extra_flags=-Wl,--wrap=xTaskCreatePinnedToCore`。缺少链接参数将产生 `__real_xTaskCreatePinnedToCore` 未定义错误，避免静默失效。日志会输出实际 IPC 栈分配字节数和蓝牙初始化后的剩余空间。修改草图中的 sdkconfig 宏不能改变 SDK 预编译任务的栈大小。

新增主机测试覆盖普通任务不变、错误名称/核心/优先级不匹配、已有大栈保留及分配失败原样返回。硬件验证结果以本次启动日志为准。

验证进展：显式链接参数构建成功（821240 字节）。ELF 中包装函数地址 0x42017928；首次烧录启动日志 `tmp/boot_ble_stack_fixed_20261030.log` 实际报告 ipc0_stack=2048，初始化前剩余 1284 字节、蓝牙初始化后剩余 1108 字节，前后堆完整性均正常。A/B 极对数检查及初始化成功，55 秒后 STAT? 确认两轴均休眠。21 项主机测试通过。

随后软件 REBOOT 复核进行到 B 标定时，COM7 和 COM24 同时从系统消失，日志没有捕获到栈溢出或重启原因。第二次完整启动及修复版 CAN 阻尼/PID 回归尚未完成，不能把 USB 双端掉线推断为固件崩溃，也不能宣称整体故障已全部解决。最后一次两轴休眠确认发生在这次重启之前；双端掉线后无法确认当前驱动状态，已请用户切断电机供电并检查连接。

用户随后确认刚才确实主动断开连接，现已恢复；因此该次双串口掉线不计为固件崩溃。继续以恢复供电后的启动和完整软件重启日志验证。

### 2026-10-30：B MIT 振荡，尚未解决

用户报告 B 疯狂颤动，已立即再次 FD 并通过 CAN 状态 0 与 STAT? A_sleep/B_sleep=YES 双重确认。小幅运动回归中，B 的 MIT 末段 20 帧位置在 -0.5591～-0.4805rad 之间，反馈速度在 -1.8388～+1.8535rad/s 之间，属于未收敛。先前以正向位移判定测试通过的条件不充分，不能以接口应答或位移存在宣称稳定控制通过。后续测试必须检查位置误差、末段速度和振荡/超速即时 FD。

离线检查：MIT 原先直接使用普通速度 PID 的 20ms LPF；B kd=0.02 对应约 0.46A/(rad/s)，大于速度 PID 的 P=0.1。振荡段速度与位置差分有明显相位滞后，但尚不能仅凭这些日志排除电流环或机械因素。候选代码增加独立 MitVelocityFilter（2ms），从带方向的编码器缓存速度读取，不改变普通位置/速度 PID 的 20ms 滤波，也不更改 CAN 的物理单位、编码或增益。失能清空滤波历史。候选修复未烧录、未作带电运动验证；离线测试不代表实机稳定。

B MIT 调参实测：高阻尼 kd≈0.019536 在 0.1A 下仍快速反复换向。降低至 kd=2/4095×5≈0.002442 后，缓慢目标未再出现该反复摆动；kp=4/4095×500≈0.4884 时，正向 0.01rad 缓慢目标的平衡点误差约 0.00351rad、峰值反馈速度 0.09524rad/s；反向 0.01rad、保持总计2秒时误差约0.00580rad，末段速度约0.00733rad/s。两项均按测试前设定的0.006rad误差、末段0.1rad/s阈值通过，并在结束后FD、恢复模式和电流上限。仅证明该限流、小幅目标条件，不能据此宣称0.5A或所有MIT增益稳定。现有0.02阻尼示例和B默认主动阻尼仍需据此复核，整体问题尚未关闭。
