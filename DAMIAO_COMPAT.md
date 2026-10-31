# Joint1～5 共用达妙 CAN 驱动

Upper Joint4/5 的二进制入口直接兼容本机 `cool_robot_arm/devices/DM_CAN.py` 的常用接口。上位机将五轴均注册为 DM4310，使用相同的方法，仅节点地址不同；不需要为 Upper 另发 PA/PB 文本。这里兼容的是报文接口，电机的力矩常数、额定电流、温度检测和内部保护能力仍有区别。

| 轴 | SlaveID / 控制ID | MasterID / 反馈ID |
| --- | --- | --- |
| Joint1 | 0x01 | 0x11 |
| Joint2 | 0x02 | 0x12 |
| Joint3 | 0x03 | 0x13 |
| Joint4 / A | 0x04 | 0x14 |
| Joint5 / B | 0x05 | 0x15 |

Classic CAN，1 Mbps，标准数据帧，以下二进制报文 DLC=8。USB-CAN 桥的文本 TX 或二进制 USB 外壳由桥驱动负责，不属于电机 CAN payload。

## 共用接口

| DM_CAN.py 方法 | CAN ID | 数据 |
| --- | --- | --- |
| switchControlMode(m, mode) | 0x7FF | slave LE16,55,0A,mode LE32 |
| enable(m) | SlaveID | FF FF FF FF FF FF FF FC |
| disable(m) | SlaveID | FF FF FF FF FF FF FF FD |
| set_zero_position(m) | SlaveID | FF FF FF FF FF FF FF FE |
| controlMIT(m,kp,kd,p,v,tau) | SlaveID | 标准 MIT 16/12/12/12/12 位 |
| control_Pos_Vel(m,p,vlim) | 0x100+SlaveID | float32 p + float32 vlim，小端 |
| control_Vel(m,v) | 0x200+SlaveID | float32 v，小端；后4字节忽略 |
| control_pos_force(m,p,v100,i10000) | 0x300+SlaveID | float32 p + uint16 v100 + uint16 i10000，小端 |
| refresh_motor_status(m) | 0x7FF | slave LE16,CC,00,00,00,00,00 |
| save_motor_param(m) | 0x7FF | 驱动先向本轴发FD，再发 slave LE16,AA,00,00,00,00,00 |

RID10 模式：1=MIT，2=POS_VEL，3=VEL，4=Torque_Pos。Upper 模式实际改变时仅失能目标轴并清旧目标，随后必须 FC；重复写当前模式不会恢复旧目标。数据帧模式必须与 RID10 一致，否则不执行。5～7 的谐波 CSP 模式未实现。

上位机复用示例（使用现有已连接的 `MotorControl` 对象 `mc`，导入现有驱动的 `Motor`、`DM_Motor_Type`、`Control_Type`）：

```python
motors = [Motor(DM_Motor_Type.DM4310, i, 0x10 + i) for i in range(1, 6)]
for motor in motors:
    mc.addMotor(motor)
    mc.disable(motor)
    if not mc.switchControlMode(motor, Control_Type.MIT):
        raise RuntimeError(f"mode selection failed: {motor.SlaveID}")
    mc.enable(motor)

# 一个函数可用于任意一轴；p/v/tau 是电机坐标，不在这里套用关节 sign/offset。
def command_joint(index, p, v, kp, kd, tau):
    mc.controlMIT(motors[index - 1], kp, kd, p, v, tau)

def stop_all():
    for motor in motors:
        mc.disable(motor)
```

## Upper 的实际边界

- MIT 编码量程仍为 DM4310 的 ±12.5rad、±30rad/s、±10Nm、kp 0～500、kd 0～5。Upper 默认速度限制 ±6.28rad/s，可由RID06调整；多圈位置继续受原 A/B 软件限位约束，不按单圈取模。MIT 力矩经各轴估算 Kt 换算为 Iq，再限制到 Ifoc；将节点声明为 DM4310 不会改变电机物理能力。
- POS_VEL 的速度参数取绝对值。Torque_Pos 的速度字段除100，电流上限为 `Ifoc × min(i10000,10000)/10000`，不是 Nm；该上限采用当前配置 Ifoc 作为本板的最大电流基准。修改 Ifoc 会更新电机限流，需重新发送力位命令设置该模式的比例限制。
- FE 要求目标轴先 FD，随后同步保存零位。AA 要求目标轴失能，同步保存两轴零位、模式、速度上限和位置限位；同时保存位置/速度PID和阻尼系数，不保存 Ifoc。Flash 写入期间共享 FOC 循环短暂停顿，另一轴不自动失能。AA 无专用成功应答，可通过重启后读回验证。
- FE 不保存历史圈数；上电仍由保存的单圈相位建立本次运行基准。普通运动过程中保留连续正负圈数。
- RID 均按十六进制表示：可读06/07/08/0A/15/16/17/60/63/65，可写06/0A/63/65。06为速度上限（float32 rad/s，正有限数），63为对称位置限位幅值（float32 rad，正数或+inf），65为运行电流上限（float32 A，0～1）；60为U/V电流（各int16小端，0.1mA/LSB，0x8000无效）。ID及MIT编码量程固定，未支持的RID不应答。写应答返回实际接受值。
- 反馈沿用达妙 p/v/tau 布局。Upper Byte0 高半字节表示0失能、1普通使能、2主动阻尼；Byte6/7固定0表示无温度测量。没有完整达妙故障码或 RID9 通讯超时功能。bus-off 会失能本板 CAN 授权轴，恢复后必须重新 FC；仅停止发包不会自动停止电机。
- 本板串口运动命令接管对应轴并撤销 CAN 授权、恢复默认限速限流；重新 CAN 控制需 FC。FC 启动时为零力矩，不恢复旧目标。

2026-10-30：当前固件已编译烧录。Upper A/B 已验证 FC/FD、四种控制模式、寄存器读写、FE 设零、F9 回到FE零位、AA持久化、REINIT及REBOOT。测试后恢复原NVS与运行参数，两轴失能。现接入一台达妙（节点1），已验证其模式1～4及速度上限读写；节点2/3未接入，不作为故障。

Upper 文本通道的应答包括UTF-8时间戳，须拼接所有CAN分片再解码。REINIT先发开始应答，再同步标定；REBOOT先排空发送队列（最多100ms）再重启。总线异常时仍不能保证应答送达。


## Upper 主动阻尼与两层 PID（仅节点4/5）

F8：`TX,00<id1>,FFFFFFFFFFFFFFF8`。校准成功且允许唤醒时，进入状态2：τ=−Kd×实际速度，经各轴Kt换算为Iq，并受Ifoc及软件限位约束。默认Kd=0.01 N·m·s/rad，不锁位置，无积分。异常校准、保护或超限时不进入状态2；这不是断电制动。
FD进入状态0并关闭驱动；FC退出阻尼进入状态1，清旧目标。阻尼期间忽略普通运动报文及F9，需先FC；串口运动命令可接管。更换控制模式、改变PID或阻尼系数会失能目标轴，需重新FC/F8。bus-off同样停止阻尼。

沿用7FF参数格式：读取`0<id1>0033<rid2>00000000`，写入`0<id1>0055<rid2><value_le8>`；反馈ID为01<id1>，数据头和操作码不变，后4字节返回实际值。新寄存器均为float32小端。

| RID（HEX） | 参数 | 单位 |
| --- | --- | --- |
| 66 | 阻尼Kd，0～5，默认0.01 | N·m·s/rad |
| 70 / 71 / 72 | 位置环P / I / D | s⁻¹ / s⁻² / 无量纲 |
| 73 / 74 / 75 | 速度环P / I / D | A·s/rad / A/rad / A·s²/rad |

PID要求非负有限数。A/B分别存储；新寄存器写入先更新RAM，AA保存到NVS，重启和REINIT加载原有PID命名空间。串口PID命令仍立即保存。AA无专用成功应答；失败可能另发文本错误。MIT与阻尼不叠加普通位置/速度PID，电流环保持板端执行。

### B MIT 已验证参数与使用范围

2026-10-30：以 kp=4/4095×500≈0.4884005 N·m/rad、kd=2/4095×5≈0.0024420 N·m·s/rad 测试。正向0.01rad缓慢目标在0.1/0.2/0.5A电流上限下均达到0.006rad误差和末段0.1rad/s标准；0.1A反向保持2秒也通过。0.5A下从缓慢目标切换到F8，使用RID66=0.0025后通过减速和保持检查。测试不表示任意高增益或大阶跃均稳定。原先kd≈0.02的B测试有实际振荡，应避免继续采用该示例作为B的通用参数。

B的RID66已写入0.0025并AA保存，A/B位置和速度PID逐项读回确认没有改变。源码B默认阻尼同步改为0.0025；现有板卡通过NVS使用该值，无需为此重新烧录。当前代码包含独立MIT速度滤波及按需RAM采样；失能和使能仍分别使用FD/FC，F8为Upper主动阻尼扩展。推荐上位机从当前位置建立连续目标，按实际电机选择MIT增益。

### 2026-10-30 最终验证记录

当前已验证：A 使用 MIT kp≈1.9536、kd≈0.01954，正反向缓慢0.01rad目标均静止收敛，误差约0.00325/0.00438rad；B 使用kp≈0.4884、kd≈0.002442，在0.1/0.2/0.5A上限下的小幅缓慢目标通过，0.5A反向保持5秒通过，最大反馈速度0.1392rad/s、末段速度接近零。B F8系数0.0025的运动到阻尼切换通过；该值AA保存、软件重启后读回一致，两轴位置/速度PID与保存前逐字节一致。

SSI静态诊断A/B各30帧CRC全通过、磁场状态0，完整帧角度与ENC?一致；不同扇区电角度零点变化仍不能单独证明编码器偏心或线性度故障。当前没有依据以此更改电角度补偿或写入固定零点。高MIT增益不保证对所有电机稳定，应按实际电机惯量和控制周期选择；原B kd≈0.02示例已换为已验证低阻尼示例，报文格式和单位保持一致。

22项主机测试通过。最终只读/CAN核对日志：tmp/final_can_audit.log、tmp/final_upper_status.log。节点4/5返回失能，系数分别0.01/0.0025；唯一连接的达妙节点1回复状态。最终两轴休眠、故障锁存NONE、CAN运行。报文表已更新并渲染核对。上述结论限于已连接硬件及记录中的测试条件，不表示任意MIT增益、任意负载或全行程精度保证。
