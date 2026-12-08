# eddy_driver

原始稳定版 EDDY（AD9910 / AD7606）的 ROS 2 驱动。整车默认使用固定串口，也可显式选择 UDP。

## 串口与报文协议

串口使用 USART1，4 000 000 bit/s、8N1、无流控。选择 UDP 时，主机绑定 192.168.31.100:8080，命令发送到 192.168.31.222:8080。接收按设备 IP 校验，允许源端口变化，每个数据报独立解码。整车启动参数为 `eddy_transport:=udp`，单节点参数为 `transport:=udp`。

AD7606 采样帧固定为 324 字节：

```text
55 AA | 320 字节有效载荷 | 7E FE
```

有效载荷内容：

```text
20 个采样点 × 8 通道 × `int16` 小端序，单位为 mV
```

控制命令与响应固定为 7 字节：

```text
AA | CMD | uint32 小端序数据 | 55
```

命令列表：

- `0x01`：设置幅度；成功响应为 `0x81`
- `0x02`：设置频率（Hz）；成功响应为 `0x82`
- `0x11`：查询幅度；响应仍为 `0x11`
- `0x12`：查询频率；响应仍为 `0x12`
- `0x13`：DDS 自检，成功为 `0x93 / 1`。自检会重写当前设置并更新输出，仅由操作员显式请求。
- `0xE0`：错误响应；数据四字节依次为原命令、失败阶段、HAL 状态和附加信息

主机接受幅值 1–800，频率 0–216000000 Hz。超上限频率按上限发送。上电标称 400、150000 Hz，实际值以设备成功读回为准。驱动交替查询幅值与频率，每条命令等候匹配应答最多 1 秒；设置或自检超时后不自动重发。

错误阶段 1–4 分别为参数非法、写入失败、读取失败、读回不一致。状态 0–3 分别为成功、错误、忙、超时。阶段 4 的附加信息为首个不一致字节的零基索引。其他读写失败的附加信息为低 8 位错误标志。

8 通道同步采样，每通道标称 10 kS/s，每帧 20 组，标称 500 帧/秒。CH1/3/5/7 和 CH2/4/6/8 分别为幅值差与相位差检测电压，原始单位均为 mV，量程约 ±5000 mV。设备主动发送采样。网页及原始 ROS 话题使用解码后的 mV，网页预览会抽帧。

## 架构

```text
STM32 USB 串口
      |
      v
 EddyDriver 接收线程
      |
      v
 有界 FIFO
      |
      v
 EddyNode 发布线程
      |
      +----> /eddy/data   (EddyFrame，SensorDataQoS，每个完整 ADC 帧对应一条 ROS 消息)
      +----> /eddy/channel_mean (EddyChannelMean，仅时间戳与 8 通道均值)
      +----> /eddy/status (EddyStatus，低速率)
      <----  /eddy/cmd    (EddyCommand)
```

`/eddy/data` 有意不设置固定的 `publish_rate`。每收到一个完整的 ADC 帧，就立即从 FIFO 中取出并尽快发布。

## 编译

将本文件夹放入 ROS 2 工作空间的 `src/` 目录：

```bash
cd ~/my_robot_ws
colcon build --packages-select eddy_driver --symlink-install
source install/setup.bash
```

## 固定设备路径 `/dev/eddy`

本包默认使用 `/dev/eddy`，而不是会因插拔顺序改变的 `/dev/ttyACM0`。随包提供的
udev 规则按 RDK 扩展坞 1 号口和适配器型号 `1a86:55d3` 匹配。更换同型号适配器后，仍使用该端口。首次安装时执行：

```bash
sudo install -m 644 $(ros2 pkg prefix eddy_driver)/share/eddy_driver/udev/99-eddy.rules \
  /etc/udev/rules.d/99-eddy.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
ls -l /dev/eddy
```

若最后一条命令未显示 `/dev/eddy`，请拔插 Eddy 设备后再检查。规则会把设备授予
`dialout` 组；首次配置用户组时运行 `sudo usermod -aG dialout $USER`，随后重新登录。

## 运行

```bash
ros2 launch eddy_driver eddy_driver.launch.py
```

或者：

```bash
ros2 run eddy_driver eddy_driver_node --ros-args --params-file \
  $(ros2 pkg prefix eddy_driver)/share/eddy_driver/config/eddy.yaml
```

## 话题

### `/eddy/data`

类型：

```text
eddy_driver/msg/EddyFrame
```

`data[160]` 的展平顺序：

```text
sample0_ch0 ... sample0_ch7,
sample1_ch0 ... sample1_ch7,
...
sample19_ch0 ... sample19_ch7
```

`channel_mean[8]` 存放各通道在 20 个采样点上的均值。

消息的 `header.stamp` 是主机在解析完一帧完整 UART ADC 数据后立即记录的系统时间，并非 STM32 ADC 的硬件时间戳。

### `/eddy/channel_mean`

类型：

```text
eddy_driver/msg/EddyChannelMean
```

与 `/eddy/data` 使用同一主机接收时间戳，含每通道 20 个检测电压的均值。整车选择涡流传感器时，原始帧通过 `/eddy/data` 进入录包。

### `/eddy/status`

类型：

```text
eddy_driver/msg/EddyStatus
```

包含当前幅值/频率、最近一次状态响应、已接收帧数、FIFO 丢帧数以及队列深度。
收到 `0xE0` 时，`last_status_is_error` 与 `error_command`、`error_stage`、
`error_hal_status`、`error_detail` 会给出手册定义的四个错误字节。

### `/eddy/cmd`

类型：

```text
eddy_driver/msg/EddyCommand
```

示例：

将幅值设置为 100：

```bash
ros2 topic pub --once /eddy/cmd eddy_driver/msg/EddyCommand \
  "{command: 1, value: 100}"
```

将频率设置为 450000 Hz：

```bash
ros2 topic pub --once /eddy/cmd eddy_driver/msg/EddyCommand \
  "{command: 2, value: 450000}"
```

查询幅值：

```bash
ros2 topic pub --once /eddy/cmd eddy_driver/msg/EddyCommand \
  "{command: 17, value: 0}"
```

查询频率：

```bash
ros2 topic pub --once /eddy/cmd eddy_driver/msg/EddyCommand \
  "{command: 18, value: 0}"
```

DDS 自检由操作员显式向 `/eddy/cmd` 发送 `{command: 19, value: 0}`。启动与定时轮询只发送查询。

## 常用检查命令

```bash
ros2 topic hz /eddy/data
ros2 topic echo /eddy/status
ros2 topic echo /eddy/data --once
```

同步录制机器人数据与涡流数据：

```bash
ros2 bag record /eddy/data /eddy/status /joint_states /tf /tf_static
```

## 重要同步说明

在当前协议下，STM32 的 ADC 帧不含硬件时间戳，也不含帧序号，因此驱动只能在主机侧自行分配序号和接收时间戳。对于高速扫描和精确的空间对齐，后续 STM32 协议版本应在每帧中加入 STM32 序列号和 ADC 采集时间戳。
