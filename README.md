# 机械臂助手 0.6 · 安卓五轴控制

应用保留原 BLE 腕部 CMD 和旧版只读监听。新五轴通道使用 Upper3.0 CAN 报文表里的 TX/RX 格式，需配套本目录旁的 Upper4 转发固件。旧板不支持 BLE 转发，请只使用腕部面板。设备名仍为 Upper3.0-FOC。

## 多通道网关

机械臂助手 0.6 继续使用原 BLE 接口。串口、Wi-Fi TCP 和 Lower 是同一固件的其他控制入口，无需更改安卓报文。应先结束当前主控会话，再换用其他通道。接线、授权和分组见 [Upper4 网关说明](https://github.com/Signalist/LongJing_Upper/blob/Upper4/README.md)。

## 三个界面

1. 腕部 CMD。连接后发送 HELLO 5090、STATA?、STATB?。单步需确认，经 FAULT? 和目标轴状态复核后发送 DA 或 DB。只有 J4、J5 支持此入口。断连不撤销已经下发的腕部目标。
2. 五轴实机。读取五轴后，只有满足启动条件才可以申请保持。五轴专用固件须指定实板授权输入，默认构建不可通过此入口使能。点击绿色目标可设绝对角度或增减 0.5°，确认后才执行。即使只改一轴，也是在五轴均使能的保持模式下执行，不提供旧版独立单轴台架脉冲。支持拖动、停止并保持、两秒渐退及失能反馈确认。
3. 离线预览。可从模拟零姿态或 1 秒内的五轴被动监听快照计算。在理想跟踪假设下显示轨迹和前馈，不发送命令。独立的旧版 USB-CAN 监听通道只做被动解码。

## 控制链

- FiveControl.java 实现 10.24 版模型静态重力矩、五次轨迹、增益、前馈限幅与斜率限制。FiveAxisFeedback.java 统一关节坐标和电机坐标。使用前须核实实际机械臂是否与该模型、标定、末端质量相符。
- CanFrames.java 按报文表编码 TX、校验 RX。CanSession.java 管理模式、位置、反馈时效和退出。BoardLink.java 在独立的 GATT 工作线程计算和发送，使用一次一组的请求应答，不补发旧目标。UI 最多约每 200 ms 更新一次运行数据，模式变化立即更新。
- 启动检查含 12 轮反馈采样。目标周期 10 ms，每轮要等写入及整组反馈，实际速率受手机、BLE 和 CAN 影响。检查阶段单次往返超过 25 ms 时拒绝使能。运行发包间隔超过 25 ms 或反馈过期将停止继续下发。板端有独立 30 ms 检查。启动本地腕板时的唤醒校验有单独等待窗口。
- 量程为 ±12.5 rad、±30 rad/s，前三轴力矩 ±10 N·m，腕部按读回的 ±10 或 ±0.5 N·m 编码。保留腕部 0.50 A 电流上限。显示前馈指令，不代表实测力矩。
- 使用前阅读 ../Upper4/README.md。全臂必须有机械支撑和独立急停。上电校准可能运动，后台、失联、授权松开或异常可能失去支撑。不要把软件超时当作硬件急停。未验证实机时序或带载能力。

## 构建与复核

在 Android Studio 打开 android，SDK 35、Build Tools 35.0.0、AGP 8.9.2。可运行 gradle :app:testDebugUnitTest :app:assembleDebug。此次使用 JDK 21 与 SDK 35 命令行工具直接生成调试 APK，未验证 Gradle 同步。签名为本地调试签名，旧 APK 签名不同可能无法覆盖安装。

将同仓库 Upper4 分支检出到与 android 并列的 Upper4 目录，在 android 目录执行以下命令可运行 Java 单元测试、真实 C++ 转发类与模拟驱动的跨语言测试、Upper Python 回归。需 JDK、g++、Python、JUnit 4.13.2、Hamcrest Core 1.3。原有 Python 对照测试还需相邻的 cool_robot_arm 项目。仅运行常规 Gradle 测试时，未传 gateway 属性会跳过跨语言用例。

```powershell
../Upper4/verify.ps1 -JUnitJar $JUnitJar -HamcrestJar $HamcrestJar
```
