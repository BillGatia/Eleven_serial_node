### 视觉节点 `serial_visual_link`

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

```bash
ros2 run eleven_serial_node serial_visual_link \
  --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
```

---------------

## 视觉结果串口转发

```bash
ros2 run eleven_serial_node serial_visual_link \
  --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
```

| 启动参数 | 类型 | 默认值 | 含义 |
|---|---|---|---|
| port | 字符串 | `/dev/ttyUSB0` | 串口设备路径，不可为空 |
| baud | 整数 | `115200` | 正整数波特率，不超过平台 int 上限 |


| 来源话题 | 串口 ID | value 含义 |
|---|---|---|
| `/camera/colorarea` | `0x10` | 面积比例 |
| `/camera/angledeg` | `0x11` | 角度（度） |
| `/camera/certeryvel` | `0x12` | 中点纵向比例 |

每条消息发送一个 12 字节载荷，依次是三个小端 `float32`：
**`[color, valid, value]`**。颜色 BLUE=`0.0f`、RED=`1.0f`；
有效标志为 `1.0f` 时读取 value，为 `0.0f` 时忽略 value。
JSON `null` 发送 `[color, 0.0f, 0.0f]`，有效的数值零发送 `[color, 1.0f, 0.0f]`。
所有字段（包括颜色和有效标志）均按 float 解析。
比例保持 0～1，角度保持原有正负号；数值转换为 float32，不额外缩放。

完整帧格式、CRC 以及下位机字段说明见
[串口协议文档](src/Eleven_serial_node/eleven_serial_node/docs/serial_protocol.md)。
