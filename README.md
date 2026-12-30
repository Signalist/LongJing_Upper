# Upper4.0 多通道 CAN 网关

同一个固件接受 USB 串口、BLE、Wi-Fi TCP 和 Lower CAN 输入。机械臂助手 0.6 使用同一 BLE 通道。保留 Upper3 的 CMD、原生达妙 CAN 及 0x590/0x591 文本分包。五轴轨迹、静态重力补偿、保持、拖动和渐退由安卓或当前外部主控计算。Upper 负责路由、检查、腕部 MIT 解包及 FOC。

## 配套源码

在同一父目录下分别检出两个分支，便可运行跨工程测试。

```powershell
git clone -b Upper4 --single-branch https://github.com/Signalist/LongJing_Upper.git Upper4
git clone -b App-An --single-branch https://github.com/Signalist/LongJing_Upper.git android
```

默认热点模式无需本地配置。选择路由器或手机热点时，将 WiFiLocal.h.example 复制为 WiFiLocal.h，填写对应网络参数。WiFiLocal.h 不进入版本库。

## 连接

| 入口 | 请求 | 回复 |
|---|---|---|
| Upper USB | USB CDC，115200，按行发送 | 同一串口 |
| BLE | Upper3.0-FOC，原服务与 RX 特征 | TX 通知 |
| Wi-Fi | 默认 Upper3.0-FOC 热点，TCP 5090，单客户端 | 同一 TCP 连接 |
| 安卓 APP | 机械臂助手 0.6 的「五轴实机」 | BLE，沿用原 APK |
| Lower 原生 CAN | 1 Mbps 标准帧，001–005，参数 ID 7FF | 总线上的 011–015 |
| Lower 文本 CAN | 0x590 发送一个完整分包消息 | 0x591 按原规则分包 |

Wi-Fi 默认模式为 3，ESP32 自建热点。密码在每次启动时随机生成，仅在 USB CDC 建立连接时输出。查看本地 USB 串口的 WiFi AP 行获取密码，用原命令 COM? 查询 IP 和端口。不要使用旧工程的固定热点密码。Config.h 的 WIFI_MODE 也可设为 0 关闭、1 连接路由器、2 连接手机热点。模式 1、2 要事先核对相应网络配置，关联不会阻塞 CAN 启动。

## 原指令与分组

HELLO 5090、STATA?、STATB?、FAULT?、DA/DB 等 CMD 语义不变。A/B 对应腕部，五轴命令使用报文表的 TX/RX。没有 ARM1、ARM2 或 F 系列扩展命令。

单独查询 J1 的输入及示例输出：

```text
TX,7FF,0100CC0000000000
RX,011,017FFF7FF7FF0000
```

五轴快照请求如下，整组发送后等待五行 RX，再发下一组。

```text
TX,7FF,0100CC0000000000
TX,7FF,0200CC0000000000
TX,7FF,0300CC0000000000
TX,7FF,0400CC0000000000
TX,7FF,0500CC0000000000
```

- 每行 23 个 ASCII 字符，三位十六进制 CAN ID，八字节数据。输出按节点排序。常规 CMD 保留原时间戳规则，网关 RX 不附加时间戳，拒绝时回复 ERR。
- USB 与 TCP 兼容 LF、CRLF 或 CR。最后一行也要结束符。组内各行请一次写入，独立查询在约 6 ms 空闲后提交。动作只接受五轴同类型整组，残组、重复节点、超时和混合操作均拒绝。整组须在 25 ms 内收齐。
- BLE 每组一次写入，组内 LF，无尾换行。完整五行 119 字节，要求 MTU 至少 122。原腕部状态文本更长，APP 需要完整回包。Lower 文本 CAN 将同样的内容编码为一条分包消息，每帧最多六个文本字节。没有重发旧目标的机制。
- 走转发器时，J1–J3 通过 TWAI，J4/J5 直接交给本地 handleMitFrame。Lower 直接发送原生帧时，J1–J3 自己响应，Upper 只处理本地轴，不重复向总线发送前三轴命令。
- 转发白名单包含 7FF/CC 刷新、7FF/33 读 RID 10、9、21、22、23、整组 FC、整组 MIT、整组 FD。RID 9 仅前三轴。不会通过转发器写寄存器、清零或任意透传。原生 CAN 保留 Upper3 接口。

## 控制权和保护范围

每个控制周期仅一组在途请求。五轴启动按 RID 10、9、21、22、23 检查模式、掉线参数和量程，刷新确认静止、失能，随后才允许使能。预检结果和运行控制权绑定到来源与当前连接。其他来源会收到 BUSY。未启动的预检约 3 秒过期。TCP、USB 和 BLE 在检测到换线、断连或换会话后不复用旧状态。Lower 文本通道共用 CAN ID，无法区分两块同时发同 ID 的控制器。

转发运行时检测到争用、授权松开、反馈缺失、过期或总线错误，将尝试休眠腕部并向前三轴发送 FD。30 ms 软件检查不能代替电机超时或独立急停。网关观察到原生 Lower 在控制时会阻止新的转发请求。切换前应先正常失能。物理 CAN 总线上其他节点仍可直接触达 J1–J3，Upper 无法拦截。原生控制由 Lower 负责周期、限位、超时和退出。不要并行使用多个运动主控。

## 构建

- 在 Upper4 下运行 `./build.ps1`。默认 EnablePin 为 −1，转发器可查询但拒绝五轴使能。默认保留旧腕部上电自动唤醒、原 CMD 和原生 CAN，整板仍可能运动。产物位于上级目录 `.build-upper4-gateway--1/build`。
- `./build.ps1 -EnablePin $VerifiedGpio` 用于已经核实实板授权输入的构建。脚本拒绝 Config.h 中已命名的占用脚，仍需核对闪存、PSRAM、启动配置、USB 等。按下接地的常开输入须先松开至少 100 ms。授权构建开启故障检测，校准后腕部休眠。上电校准本身仍可能运动。
- 两个构建均沿用 ESP32-S3、Arduino-ESP32 3.3.10、自带库、原分区、IPC 栈链接参数和 0.50 A 腕部默认限流。没有提高电流，也不自动上传。未核实实机标定、负载支撑和掉线行为之前，勿带载测试。

## 复测

在 Upper4 目录运行 `./verify.ps1 -JUnitJar $JUnitJar -HamcrestJar $HamcrestJar`。跨语言测试使用真实安卓控制类、C++ 路由及模拟驱动。Python 测试另行编译固件收发函数，检查来源隔离、分片、回包、断连和原生 CAN 不重复发送。依赖本地 upper_can.py 或相邻 cool_robot_arm 目录的旧版对照测试，在缺少相应文件时会明确跳过。

`gateway_read.py` 仅发送一组五轴 CC 查询，不发使能或运动命令。确认当前无其他主控后，可使用 `python gateway_read.py --tcp <控制板IP>`，或安装 pyserial 后使用 `python gateway_read.py --serial <串口名>`。仅在机械支撑、独立急停及受控网络条件下接入实物。
