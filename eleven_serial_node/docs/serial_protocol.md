# Eleven 串口通信协议

本文档描述 `include/eleven_serial_node/serial_mcu.hpp` 收发的二进制帧格式。库只负责组帧、校验、拆帧和收发，**帧 ID 的业务含义由应用层（节点）和 下位机共同约定**。

## 1. 物理层

| 项目 | 值 |
|---|---|
| 波特率 | 115200（可由构造函数 `baud` 参数覆盖） |
| 数据位 | 8 |
| 校验位 | 无（Parity::NONE） |
| 停止位 | 1 |
| 流控 | 无 |

字节序：多字节字段一律**小端**。`float` 为 IEEE-754 单精度，直接 `memcpy` 到线路上，因此要求双方都是小端平台且 `sizeof(float) == 4`。

## 2. 帧格式

```
偏移      字段        长度      说明
------------------------------------------------------------------------
0         HEAD0       1         0xFF
1         HEAD1       1         0xFE
2         ID          1         帧 ID（0x00~0xFF），由应用层定义
3         LEN         1         DATA 的字节数，0 ~ 64
4         DATA        LEN       有效载荷
4 + LEN   CRC_L       1         CRC16-Modbus 低字节
5 + LEN   CRC_H       1         CRC16-Modbus 高字节
6 + LEN   END0        1         0xFD
7 + LEN   END1        1         0xFB
------------------------------------------------------------------------
帧总长度 = LEN + 8，最大 72 字节
```

常量定义（`serial_mcu.hpp`）：

| 常量 | 值 |
|---|---|
| `FRAME_HEAD_0` | `0xFF` |
| `FRAME_HEAD_1` | `0xFE` |
| `FRAME_END_0` | `0xFD` |
| `FRAME_END_1` | `0xFB` |
| `MAX_PAYLOAD_LEN` | `64`（字节） |
| `MAX_DATA_LENGTH` | `16`（float 个数） |
| `FRAME_OVERHEAD` | `8`（字节） |

## 3. 校验

- 算法：**CRC16-Modbus**（多项式 0x8005 反射形式 0xA001，初值 `0xFFFF`，无最终异或）
- 覆盖范围：**ID + LEN + DATA**，即从偏移 2 开始、长度为 `LEN + 2` 字节
- 发送顺序：**低字节在前，高字节在后**

等价伪代码：

```text
crc = 0xFFFF
for byte in frame[2 : 4 + LEN]:     # ID, LEN, DATA
    crc = (crc >> 8) ^ table[(crc ^ byte) & 0xFF]
frame[4 + LEN] = crc & 0xFF
frame[5 + LEN] = crc >> 8
```

MCU 侧实现必须与此完全一致，否则会表现为“帧能收到但全部被丢弃”。

## 4. 载荷编码

`DATA` 是裸字节，库不做任何序列化：

- 发送 float 数组：`serial_send(id, float_array, count)`，写入 `count * 4` 字节
- 发送任意字节：`serial_send(id, void_ptr, byte_len)`，最大 64 字节
- 接收端按 4 字节一个单位读取：
  - `frame.as_float(i)`：第 `i` 个 float（偏移 `i * 4`）
  - `frame.as_u32(i)`：第 `i` 个 `uint32_t`（偏移 `i * 4`）
  - 越界时例如读取 `len` 之外的索引会返回 0，调用方应先检查 `frame.len`

## 5. 帧 ID

库不解释 ID，只原样收发。

### 雷达节点 `serial_lidar_link`

直接订阅 FASTLIO2 的 `/fastlio2/lio_odom`（`nav_msgs/msg/Odometry`），
每收到一条有效位姿就发送一帧，**ID=`0x01`、LEN=`12`**，完整帧总长 20 字节。
载荷为三个小端 IEEE-754 float32，接收端按以下顺序读取：

| DATA 偏移 | float 索引 | 字段 | 含义 |
|---|---|---|---|
| 0 | 0 | x | `pose.pose.position.x`，米 |
| 4 | 1 | y | `pose.pose.position.y`，米 |
| 8 | 2 | yaw | 姿态四元数转换得到的偏航角，度，约 −180～180 |

接收端先检查 ID 和 LEN，再用 `as_float(0)`、`as_float(1)`、`as_float(2)` 读取。
例如 x=1.25 m、y=-0.5 m、yaw=90° 时，载荷为 `[1.25f, -0.5f, 90.0f]`。
不包含 z、有效标志、时间戳或序号，也不再使用旧协议的 int16 毫米格式。

节点先检查并归一化四元数，再使用 `tf2::Matrix3x3::getRPY()` 提取 yaw，将弧度转为度。
保留前端发布的坐标系、坐标正负号及已施加的输出变换；不做低通滤波、安装偏移补偿、
坐标轴交换、初始归零或额外位姿校正。
x/y、四元数或 yaw 非有限、四元数模长为零或非有限、输出超出 float32 范围时，
跳过该条消息并限频告警，不发送占位零值。

订阅使用深度 10、RELIABLE、VOLATILE。每条有效消息只入队一次，不定时重发；
上游停止发布后不再发送。底层仍使用现有有界队列与自动重连，入队成功不等于已写到线路上，
拥塞可能丢弃最旧帧，断线期间的数据不补发。本节点不处理下位机业务指令。

```bash
ros2 run eleven_serial_node serial_lidar_link \
  --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
```

节点名为 `/serial_lidar_link`。只读启动参数 `port` 默认 `/dev/ttyUSB0`，不能为空；
`baud` 默认 `115200`，须为正整数且不超过平台 int 上限。
要求小端平台及 4 字节 IEEE-754 float，不满足时拒绝启动。
启动日志打印解析后的订阅话题、串口和载荷单位，逐帧入队日志仅在 DEBUG 级别输出。
按 Ctrl+C 退出并释放串口线程。若需更换订阅话题，使用标准 ROS remap：

```bash
ros2 run eleven_serial_node serial_lidar_link \
  --ros-args -p port:=/dev/ttyUSB0 -r /fastlio2/lio_odom:=/other/odom
```

雷达与视觉节点应使用独立串口，或在同一串口上分开运行；本版不支持两个节点同时共用同一个串口。
现有 `serial_link_test` 也使用 ID `0x01`，但其测试载荷为 **20 字节**，
不是本节点的 12 字节实时位姿；下位机必须按 **ID=`0x01` 且 LEN=`12`** 识别本消息。

### 视觉节点 `serial_visual_link`

视觉消息使用 `0x1*` ID 范围中的以下三个 ID，与后续雷达消息区分：

| 话题（`std_msgs/msg/String`） | ID | JSON 数值字段 | 单位 |
|---|---|---|---|
| `/camera/colorarea` | `0x10` | `area_ratio` | 面积比例，0～1 |
| `/camera/angledeg` | `0x11` | `angle_deg` | 度，保留正负号 |
| `/camera/certeryvel` | `0x12` | `center_y_ratio` | 中点纵向比例，0～1 |

三个 ID 共用同一种载荷：**三个小端 IEEE-754 float32，总计 12 字节**。
`LEN=12`，完整帧总长为 20 字节；不附加时间戳、序号或 JSON 字符串。

| DATA 偏移 | float 索引 | 字段 | 约定 |
|---|---|---|---|
| 0 | 0 | color | BLUE=`0.0f`，RED=`1.0f` |
| 4 | 1 | valid | 有效=`1.0f`，无有效结果=`0.0f` |
| 8 | 2 | value | 对应话题的数值；无有效结果时填 `0.0f` |

颜色与有效标志也必须按 **float** 读取，不能按整数解释原始字节。
接收端先检查 ID 和 `LEN==12`，然后读取 `as_float(0)`、`as_float(1)`、
`as_float(2)`；`valid==0.0f` 时忽略 value。

示例：

- `{"color":"BLUE","area_ratio":0.35}` → ID `0x10`，`[0.0f, 1.0f, 0.35f]`。
- `{"color":"RED","angle_deg":-12.5}` → ID `0x11`，`[1.0f, 1.0f, -12.5f]`。
- `{"color":"RED","angle_deg":null}` → ID `0x11`，`[1.0f, 0.0f, 0.0f]`。
- `{"color":"BLUE","center_y_ratio":0.0}` → ID `0x12`，`[0.0f, 1.0f, 0.0f]`，仍是有效结果。

数值以 float32 精度发送，不转换为百分数、不裁剪范围。
节点拒绝非对象 JSON、未知颜色、缺失字段、非数字且非 null 的数值，以及非有限或超出 float32 范围的数值；跳过该条消息并限频告警。

每收到一条有效格式的 ROS 消息就入队一帧，包括数值为 null 的无效结果通知。
三个话题独立处理，不等待红蓝配对或跨话题同步，也不重发历史值。
发布器约 30 帧/秒、每帧每个话题发布红蓝各一次时，总计约 180 个串口帧/秒。
底层队列满时仍按现有策略丢弃最旧帧；入队成功不保证已经写入串口。

```bash
ros2 run eleven_serial_node serial_visual_link \
  --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
```

节点名为 `/serial_visual_link`。`port`（字符串，默认 `/dev/ttyUSB0`）和
`baud`（整数，默认 `115200`）均为只读启动参数；端口不能为空，波特率必须为正且不超过平台 `int` 上限。
节点需要小端平台；不满足时在打开串口前报错退出。
订阅使用深度 10、RELIABLE、VOLATILE。串口不可用时由现有库后台重连，断线期间的帧不补发。
本节点不处理下位机返回的业务指令。正常日志只报告配置及异常，逐帧入队日志位于 DEBUG 级别。

### 双颜色合并节点 `serial_visual_link_02`

新节点保留原三个 JSON 话题，将红蓝两色共六项最新结果合并发送。
**ID 为 `0x13`，LEN 为 56，载荷为 14 个小端 IEEE-754 float32，完整帧长 64 字节。**
ID 仍是协议原有的单字节字段，不放进 float 数组；帧头、CRC 和帧尾不变。

| float 索引 | DATA 字节偏移 | 字段 | 编码或单位 |
|---|---|---|---|
| 0 | 0 | 蓝色编码 | `0.0f` |
| 1 | 4 | 蓝色面积有效 | 有效 `1.0f`，无效 `0.0f` |
| 2 | 8 | 蓝色角度有效 | 同上 |
| 3 | 12 | 蓝色 Y 有效 | 同上 |
| 4 | 16 | 蓝色面积占比 | 0～1，不转换为百分数 |
| 5 | 20 | 蓝色线倾角 | deg，保留正负号 |
| 6 | 24 | 蓝色线 Y 比例 | 0～1 |
| 7 | 28 | 红色编码 | `1.0f` |
| 8 | 32 | 红色面积有效 | 有效 `1.0f`，无效 `0.0f` |
| 9 | 36 | 红色角度有效 | 同上 |
| 10 | 40 | 红色 Y 有效 | 同上 |
| 11 | 44 | 红色面积占比 | 0～1 |
| 12 | 48 | 红色线倾角 | deg，保留正负号 |
| 13 | 52 | 红色线 Y 比例 | 0～1 |

下位机须检查 `ID==0x13 && LEN==56`，再按上表读取 float。
颜色、有效标志也按 float 读取。只有对应有效标志为 `1.0f` 才使用该数值。
有效零值的标志仍为 1；无效项发送的数值统一为零。

#### 缓存、超时与发送

- 三个话题仍为 `/camera/colorarea`（`area_ratio`）、`/camera/angledeg`（`angle_deg`）、`/camera/certeryvel`（`center_y_ratio`），订阅 QoS 为深度 10、RELIABLE、VOLATILE。
- 每种颜色的每项数据独立缓存数值、有效状态、是否收到和单调时钟接收时间。回调只更新对应缓存，不立即发送。
- 合法数字更新数值并置有效；JSON `null` 置无效、数值为零，并刷新该项接收时间。
- 非法 JSON、未知颜色、缺失或错误类型字段、非有限或超出 float32 范围的数值被跳过并限频告警，不覆盖缓存，也不刷新时间。
- 定时器从首次触发起持续发送完整帧；启动时未收到的项目无效。发送时每项分别检查超时，超过阈值的项目置无效且发送零值，其他项目照常发送。
- 发送频率高于更新频率时重复发送尚未过期的缓存；低于更新频率时仅发送最新值，不积压应用层历史数据。超时由发送时判断，缓存保留至下一次合法消息覆盖。
- 六项没有共享图像帧号或时间戳，因此本帧是最新值快照，不保证来自同一张图像。无新增同步字段。
- 串口仍复用底层有界发送队列和重连机制，入队不代表已经写入串口，队列满可能丢弃最旧帧。节点不处理下位机业务指令。

#### 只读启动参数

| 参数 | 类型 | 默认值 | 校验 |
|---|---|---|---|
| `port` | 字符串 | `/dev/ttyUSB0` | 非空 |
| `baud` | 整数 | `115200` | 正数且不超过平台 int 上限 |
| `send_hz` | 浮点数 | `30.0` | 有限正数，纳秒周期不得为零或溢出 |
| `data_timeout_sec` | 浮点数 | `0.5` | 有限正数 |

发送使用墙钟定时器；新鲜度使用单调时钟，不受 ROS 仿真时间或系统时间跳变影响。
频率为定时触发目标，实际串口吞吐还受调度和波特率限制。所有参数只在启动时配置。

```bash
ros2 run eleven_serial_node serial_visual_link_02 \
  --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200 \
  -p send_hz:=30.0 -p data_timeout_sec:=0.5
```

节点名为 `/serial_visual_link_02`。不要与旧视觉节点或其他程序同时占用同一串口。

## 6. 接收端的容错行为

接收线程把串口字节累积到内部缓冲区，然后循环拆帧：

| 情况 | 处理 |
|---|---|
| 帧头不匹配 | 丢弃 1 字节，重新找 `0xFF 0xFE` |
| `LEN > 64` | 丢弃 2 字节（帧头），重新同步 |
| 数据未收全 | 保留缓冲，等待下次 `receive()` |
| 帧尾不是 `0xFD 0xFB` | 丢弃 1 字节，重新同步 |
| CRC 不匹配 | 计数 `rx_crc_errors`，丢弃 2 字节，重新同步 |
| 缓冲超过 4096 字节 | 丢弃最旧的多余字节 |

`LEN` 字段损坏时会退化为逐字节重新同步，因此一帧损坏不会吞掉后续的好帧，但会付出重新扫描的代价。

统计接口：`rx_crc_errors()`、`rx_resync_bytes()`、`rx_dropped()`、`tx_dropped()`、`tx_sent()`。

## 7. 线程模型

构造时打开串口（**只尝试一次**），随后启动两个线程：

| 线程 | 职责 |
|---|---|
| RX 线程 | 阻塞 `receive()` → 拆帧 → 放入接收队列（容量 16，满则丢最旧） |
| TX 线程 | 从发送队列取帧（容量 4，满则丢最旧）→ `send()` |

- `serial_send()` 是非阻塞的：只入队，返回 `true` 不代表已经写到串口
- `serial_read()` 是非阻塞的：队列为空返回 `false`，需要调用方轮询（例如放在节点的定时器/主循环里）
- 串口未打开时，入队的帧会被 TX 线程直接丢弃并计入 `tx_dropped`
- 打开失败不会阻塞构造，RX 线程每 200ms 尝试重连一次
- 端口生命周期由 RX 线程独占：发送出错时 TX 线程只置断开标志并叫醒 RX，由 RX 关闭并重连
- **析构**：`serial_driver` 的 `receive()`/`send()` 没有超时，且 Linux 下 `close()` 唤不醒阻塞中的 `poll()`，所以析构用 `SIGUSR1` 打断阻塞的系统调用（重复唤醒以覆盖信号早于阻塞的窗口），join 两个线程后才关闭并释放端口
- 因此本类会在构造时安装**进程级 `SIGUSR1` 处理函数**（空实现，不设 `SA_RESTART`）；若你的程序自己要用 `SIGUSR1`，需要避开或改成本类内部的信号

日志直接输出到 `std::cout` / `std::cerr`，只在状态变化时打印（打开成功 / 首次打开失败 / 收发异常）。

### 链路测试程序

```bash
ros2 run eleven_serial_node serial_link_test /dev/ttyACM0 100
```

- 参数：`<port> [hz]`，hz 默认 100
- 帧 ID `0x01`，载荷 20 字节：`x=1.0f, y=2.0f, yaw=30.0f`（固定值）+ `uint32 时间戳(ms)` + `uint32 seq`（每帧 +1）；与雷达节点的 12 字节载荷按 LEN 区分
- 每发一帧打印一行 `[tx]`：`id / len / x / y / yaw / stamp / seq`（表示已入发送队列，不代表已写到线路上）
- 每收到一帧解析并打印一行 `[rx]`：同样打印 ID、长度和解析出的字段；本测试帧字段对不上时追加 `[MISMATCH]`，其他 ID/长度的帧按十六进制打印 `data`
- 每秒打印一次 `[stat]`：`tx_sent / tx_dropped / rx / rx_bad / crc_err / resync / rx_drop / open`
- Ctrl-C 退出
- 时间戳取 `system_clock` 毫秒，uint32 约 49.7 天回绕；只关心相对时间的话可改成程序启动计时
- 注意：每帧都打印时 100Hz 约 200 行/秒、200Hz 约 400 行/秒；若终端成为瓶颈导致发送掉拍，可降低 hz 或重定向到文件观察

## 8. 构建与依赖

- 头文件模式：所有实现都在 `serial_mcu.hpp`，不需要编译 `.so`
- 依赖：`serial_driver`（ROS2 transport_drivers）、`Threads`
- `serial_lidar_link` 另需 `rclcpp`、`rcl_interfaces`、`nav_msgs` 和 `tf2`，直接消费里程计，不依赖旧 `r2_serial` 包或视觉发布器。
- `serial_visual_link` 另需 `rclcpp`、`rcl_interfaces`、`std_msgs` 和 nlohmann JSON；后者在 package.xml 中使用 rosdep 键 `nlohmann-json-dev`，CMake 使用 `find_package(nlohmann_json REQUIRED)` 和目标 `nlohmann_json::nlohmann_json`。
- ROS2 工作区内：`<depend>serial_driver</depend>` + `find_package(serial_driver REQUIRED)`，并把 `${serial_driver_INCLUDE_DIRS}` 和 `${serial_driver_LIBRARIES}` 加到目标上
- 复制到其他 ROS2 包：把 `serial_mcu.hpp` 复制到该包 include 目录，同样加上 serial_driver 的 include 和库即可
- 注意：`serial_driver` 自身依赖 `rclcpp` / `rclcpp_lifecycle` / `std_msgs`，因此**非 ROS2 环境无法只靠复制头文件使用**；如需完全脱离 ROS，应把底层换成 asio/termios

## 9. 与 serial_node 旧协议的区别

`serial_node`（ROS1）是九期的通讯代码，使用的是另一套帧格式，两者**不能直接互通**：

| 项目 | serial_node 旧协议 | 本协议 |
|---|---|---|
| 帧头 | `0xFC 0xFB` | `0xFF 0xFE` |
| 帧尾 | `0xFD 0xFE` | `0xFD 0xFB` |
| 校验 | CRC16（CCITT 风格表），**只覆盖 DATA** | CRC16-Modbus，覆盖 **ID + LEN + DATA** |
| 最大载荷 | 36 个 float（144 字节） | 64 字节（16 个 float） |

对接下位机前务必确认固件使用的是哪一套。
