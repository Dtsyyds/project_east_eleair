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

主机接受幅值 1–800，频率 0–216000000 Hz。超范围参数以及带非零参数的查询和自检会在发送前被拒绝。上电标称 400、150000 Hz，实际值以设备成功读回为准。默认启动后依次查询一次幅值、频率，等候应答的同时发布采样；默认应答超时 2 秒；设置或自检超时后不自动重发。

错误阶段 1–4 分别为参数非法、写入失败、读取失败、读回不一致。状态 0–3 分别为成功、错误、忙、超时。阶段 4 的附加信息为首个不一致字节的零基索引。其他读写失败的附加信息为低 8 位错误标志。

8 通道同步采样，每通道标称 10 kS/s，每帧 20 组，标称 500 帧/秒。CH1/3/5/7 和 CH2/4/6/8 分别为幅值差与相位差检测电压，原始单位均为 mV，量程约 ±5000 mV。设备主动发送采样。网页及原始 ROS 话题使用解码后的 mV，网页预览会抽帧。

## 对照采集与原始 CSV

整车默认使用 `/dev/eddy`。启动时串口缺失或运行中断线，节点每两秒重试固定端口；重新连接后从新会话开始计数并按配置查询。将 `eddy_receive_only:=true` 传给硬件 launch 可使驱动只收不发。独立节点使用 ROS 参数 `receive_only`。默认 `settings_query_rate:=0.0` 表示仅做启动查询，正数保留周期查询。应答时限由 `command_timeout_ms` 设置。上位机分别显示接收字节、串口失步丢弃字节和完整采样帧，控制回包也计入接收字节。

独立核对时先释放串口，再运行 `ros2 run eddy_driver eddy_client.py serial --port /dev/eddy --receive-only --seconds 10 --csv eddy_raw.csv`。整车运行时从 ROS 数据或录包核对，保持串口只有一个读者。

从已收尾的录包导出全部原始采样：

```bash
ros2 run eddy_driver export_eddy_csv /path/to/mcap_bag eddy_raw.csv
```

每个完整帧导出 20 行。时间按包中已录制的采样组数从零以 100 μs 递增，列为 CH1/3/5/7、CH2/4/6/8。单位为有符号整数 mV，文件为 UTF-8 BOM，输出路径须为新文件。历史包只含均值时无法还原原始波形。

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
udev 规则通过适配器型号 `1a86:55d3` 和序列号 `5D2F028321` 识别涡流设备。更换 USB 插口时无需改规则，换用另一只适配器时需更新序列号。

RDK 的 USB 根口 1 连接扩展坞。底盘（`/dev/duct_USB`）和测厚（`/dev/emat`）使用没有唯一序列号的 CH340，按 `deploy/udev/99-duct-serial.rules` 分别接在扩展坞的 1 号口和 2 号口。当前实车的 3 号口接鱼眼相机，4 号口接涡流。

首次安装涡流规则时执行：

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

### `/eddy/link_status`

每次命令结束以及心跳时发布 `eddy_driver/msg/EddyLinkStatus`。该消息包含同一时刻的 `EddyStatus`、最近的请求与结果、幅值和频率各自最近一次设置请求。只有收到对应成功应答后，该参数才有最近成功读回值。板端 E0（含 HAL 超时）、主机应答超时、写入失败、接口断开分别报告。网页将命令结果与采样帧计数分别显示。协议没有事务序号，前次超时后的同命令迟到回复与新回复在线上无法区分。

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
