# 第二周软件系统交付报告：D405 专项补充

原报告周期：2026-11-09—2026-11-15。补测日期：2026-11-17、2026-11-18；本版更新于2026-11-18，时间均为北京时间。

文档状态：独立补充稿，待合并原报告。当前 Linux 工程无法访问用户提供的 Windows 文件 `C:\Users\帅帅\Desktop\Mag_Robot\第二周软件系统交付报告_20261109-1115.docx`，且未发现已连接的 Word 会话。因此尚未阅读或修改原文；本稿只记录本次实际执行结果，不将 11 月 17—18 日补测写成原报告周期内的完成项。



**11月18日多设备网页长测追加：完成1800.125秒网页观察，但采集在1584.399秒后自动停采并标记不完整，连续稳定性未通过。详情见第8节。**

## 最新复测结论（2026-11-18）

**阅读说明：第1—6节保留11月17日15:31—15:35首轮失败记录，其中“本次”“当前”“待闭环”均指该历史窗口；第7节记录本日单独D405复测，第8节追加多设备网页30分钟复测；按各自条件分别判断。历史失败证据未改写为通过。**

**本轮总体结论：30分钟无中断稳定性仍未通过；短时出帧、标定接口、停止重启、网页及录制链路已有新增通过证据。总体尚不满足稳定性交付条件。**

| 验收项 | 11月18日最新结果 |
| --- | --- |
| 60秒初测 | 通过 |
| 30分钟长测 | 未通过；实际观察515.372秒，原因为source_stalled |
| 停流后60秒重启验证 | 通过 |
| 停止与释放 | 通过；按子进程关闭日志、句柄及USB/SDK逐轮复核 |
| 深度图、CameraInfo、外参 | 双路实机MCAP回读通过；接口一致性检查通过 |
| 正式D405网页入口四路短测 | 通过；实际观察60.004秒，不能替代四路30分钟验收 |
| 浏览器预览、采集、断开重连、停止 | 通过；详细结果见第7节 |
| 软件回归 | 60项通过；仅代表软件判定、守护、任务及关闭逻辑 |
| 整机运动、现场测量精度和故障根因 | 尚未完成验收；本次未发送运动命令，未做标尺精度试验 |

本次双路长测使用不带自动恢复守护的直接驱动，连续运行判断不允许以重启后的帧拼接时长。正式网页四路测试使用现有默认守护，并单独保存其恢复事件。部分检查通过不代表此前USB异常已永久消除。

## 1. 验证范围与结论（11月17日首轮历史记录）

本次仅验证 D405 长测故障复现、Color/Depth 启停与释放，以及设备接口、参数、部署命令、状态和数据格式。运行本工程安装的 realsense2_camera 驱动；未启动底盘运动、其他传感器、巡迹模型或正式数据录制。双红外关闭，属于 Color/Depth 双路专项条件，不能外推为原网页默认四路方案的整体验收。

| 项目 | 本次结果 | 交付判断 |
| --- | --- | --- |
| 长测及停止/重启 USB 异常 | 观察到 UVC 错误、停流、一次关闭阻塞、停止后 SDK 不可枚举，以及随后 USB 断开重枚举 | 复现了相关异常；未完成“连续长测后才触发”的完整条件，根因未闭环 |
| 30 分钟 Color/Depth 长测 | 1800 秒目标测试仅观测 3.443 秒便触发停流；Color 16 帧、Depth 0 帧 | 未通过，不得写成完成 30 分钟稳定运行 |
| 停止与释放 | 首次关闭被 ROS launch 升级到 SIGKILL；后续三次关闭完成 | 部分通过，异常路径仍存在阻塞 |
| 再次启动 | 后续可重新识别设备、打开配置；带逐帧监测的重启仍停流 | 启动控制链可执行，双路持续出帧未通过 |
| 接口及部署说明 | 完成源码核对、参数导出、话题端点与 USB/SDK 核验 | 已形成说明；Depth 实际帧和标定消息未验收 |

本次没有执行 USB reset、驱动解绑、固件刷新或主机重启。最终所有本次相机进程均已退出，视频设备无打开句柄，USB 和 SDK 均可枚举；这只表示最终空闲可枚举，不代表稳定性恢复。

## 2. 实机环境与测试方法

| 项目 | 实测或配置 |
| --- | --- |
| 主机 | S100P / aarch64，Linux 6.1.158-rt58-DR-4.0.5-2605072025-g7bb74b-gd7fa6f |
| ROS | Humble；专项域 ROS_DOMAIN_ID=187，ROS_LOCALHOST_ONLY=1，rmw_fastrtps_cpp |
| 驱动 | RealSense ROS 4.57.7；构建与运行 SDK 日志均为 librealsense 2.58.4 |
| 安装位置 | ros2_ws/install/realsense2_camera；ldd 解析 SDK 至 /usr/local/lib/librealsense2.so.2.58 |
| 相机 | Intel RealSense D405，VID:PID=8086:0b5b |
| SDK 序列号 / 固件 | 352122271190 / 5.17.0.10 |
| USB 描述符序列号 | 254723075213；与驱动选择所需 SDK 序列号不同 |
| USB 路径 | 4-1，PCI 0000:07:00.0；5000 Mbps，驱动报告 USB 3.2 |
| 视频设备 | /dev/video0 至 /dev/video5；可能随重枚举改变，不能依赖固定编号选相机 |
| 配置 | Color RGB8、Depth Z16，均 640×480@15 FPS；关闭 Infra1/Infra2 |
| 参数读回 | global_time_enabled=false，error_polling_enabled=false；启动日志实际传感器读回均为 0 |

采用项目现有 `tools/system/diagnose_d405_stability.py` 被动订阅图像，保存逐帧接收时间、源时间戳、尺寸、编码、字节数与健康摘要。任一已出帧流连续超过 2 秒无新帧立即判停流；15 秒仍缺必需流判失败。通过还要求完成目标时长、有效观测覆盖不低于 90%、接收帧率不低于配置值 80%、源时间偏差小于 5 秒，且无时间戳重复、回退或布局异常。

新增 `tools/system/validate_d405_delivery.py` 编排启动、订阅、参数/接口读取、停止及 USB/SDK/句柄快照。监测失败后仍需结束有界接口采样再关闭相机，因此“观测时长”不等于相机进程总存活时长。未保存原始图像 MCAP；逐帧 CSV 是时序与布局证据，不是原始像素数据。

## 3. 执行记录与故障边界

| 轮次 | 启动时间 / 目标 | 实际观测 | 停止与后态 |
| --- | --- | --- | --- |
| trial_01/cycle_01 | 15:31:51；60 秒 | 15.090 秒；Color 0、Depth 0；required_stream_missing | 15:32:22 发 SIGINT；卡在 Close Sensor；launch 升级 SIGTERM、SIGKILL，子进程 -9；15:32:36 退出后无句柄，USB 在、SDK 不可枚举 |
| restart_attempt | 15:33:00；有界重启探测 | 能打开双路配置，仍报 Frames Timeout；本探测未运行逐帧监测，不提供帧数结论 | 15:33:25 发停止信号；15:33:26 完成 close/destructor，退出后 USB/SDK 可枚举 |
| trial_02/cycle_01 | 15:33:43；1800 秒 | 3.443 秒；Color 16、Depth 0；source_stalled | 15:34:13 发 SIGINT，约 2.071 秒后 launch 退出；close/destructor 完成，USB/SDK 可枚举，无句柄 |
| trial_02/cycle_02 | 15:34:15；60 秒重启验证 | 3.010 秒；Color 12、Depth 0；source_stalled | 15:34:46 发 SIGINT，约 0.918 秒后 launch 退出；close/destructor 完成，USB/SDK 可枚举，无句柄 |

Color 两个短暂有效区间的接收速率分别约 15.002 Hz、15.012 Hz，仅覆盖约 1.000 秒、0.733 秒；不能将这些数值用作全程平均帧率或稳定性证明。接收到的 Color 均为 640×480、rgb8、921600 字节；这 28 帧未发现重复/回退时间戳或布局异常。Depth 始终没有在监测窗口内收到帧，不能宣称深度数据有效。

关键故障顺序如下：

1. 首轮 15:31:54 打开 Color/Depth 配置；USB 4-1 已出现 UVC GET_CUR -32，之后驱动报 5 秒无帧。
2. 15:32:00 同一相机端口出现 UVC 控制超时 -110，视频完成回调出现 -71；后续重复控制超时。
3. 15:32:22 开始停止，日志停留在 Close Sensor，没有 Close Sensor - Done、close complete 或 destructor complete。ROS launch 最终杀死子进程；此时 launch 自身仍返回 0。
4. 15:32:36 停止后 SDK 报 Protocol error / No device detected，USB 枚举仍在。不能把此时称为 USB 物理设备已消失。
5. 15:33:00.033 内核记录 USB 4-1 disconnect，15:33:00.314 重新枚举为设备地址 4。测试脚本没有发 USB reset。尚未得到现场是否人工拔插/重新供电的确认，因此不能认定这次重枚举必然是软件停止引发的自发断连。
6. 重枚举后设备可再次打开，但后续带监测的两次启动仍很快停流。正常释放资源也不能保证下次双路数据恢复。

本次证据支持“相机数据链路异常和关闭阻塞均真实存在”；尚不能区分相机固件、USB 控制器、连接/供电或其他主机因素。此前文档中的 USB 2-2、旧运行目录与本次环境不同，不能直接拼接为同一组实验。

验收工具曾只依据 launch 返回码判正常停止，首轮原始 `results.json` 中 `graceful=true` 因此不准确。原始文件保留；以 `shutdown_review.json` 和实际子进程日志的复核为准：首轮 graceful=false。工具已增加子进程升级信号、close complete、destructor complete 校验。相关专项测试 4 项通过、5 项未选中，仅证明判定与日志/USB解析逻辑，不代表相机硬件通过。

## 4. Color/Depth 启停与释放流程核对

源码流程：RealSenseNodeFactory 获取 `/tmp/realsense2_camera_352122271190.lock` 进程互斥锁，按 SDK 序列号选择设备，再建立 BaseRealSenseNode。D405 的 Color 通过 Depth Module 暴露，Color 配置应使用 `depth_module.color_profile`。打开传感器后创建话题并打印 RealSense Node Is Up；该日志本身不证明图像连续到达。

正常停止时，RealSenseNodeFactory::closeDevice 停止查询线程，释放 BaseRealSenseNode；其析构停止相关线程并调用各 RosSensor::stop，执行 SDK stop 和 close，再清理回调与设备句柄，最后释放进程锁。源码位置为 `realsense_node_factory.cpp`、`base_realsense_node.cpp`、`ros_sensor.cpp`。

首次故障退出只能确认操作系统最终回收了进程句柄，不能声称 SDK close 顺利返回。后续三次日志均包含 Close Sensor - Done、close complete、destructor complete 及进程正常结束，停止后快照无相机进程与视频句柄，支持对应轮次正常释放。

再次启动必须独立检查 USB 枚举、SDK 枚举、单一 owner、Color/Depth 新鲜帧和时间戳；上一轮退出或 Node Is Up 都不能替代数据验证。`lock` 文件仍存在不等于锁仍被占用，应检查持有者或能否获取锁，不能以删除锁文件作为恢复手段。

## 5. 设备接口、参数、部署命令和数据格式

### 5.1 接口和数据

| 接口 | 类型 / 格式 | 使用说明与本次证据 |
| --- | --- | --- |
| /d405/camera/color/image_raw | sensor_msgs/msg/Image；rgb8 | 本次实际收到 640×480、921600 字节。含 header.stamp、frame_id、width、height、encoding、is_bigendian、step、data |
| /d405/camera/depth/image_rect_raw | sensor_msgs/msg/Image；16UC1 | 源码约定为 uint16 深度图，驱动 fix_depth_scale 归一化至毫米，米值=原值×0.001；640×480 紧密布局应为 614400 字节。本次仅核验发布端点，未收到帧 |
| /d405/camera/color/camera_info | sensor_msgs/msg/CameraInfo | 含图像尺寸、畸变模型及 D/K/R/P；本次有界读取超时，实际数值未验收 |
| /d405/camera/depth/camera_info | sensor_msgs/msg/CameraInfo | 同上，必须匹配 Depth 图像坐标系和尺寸；本次读取超时 |
| /d405/camera/extrinsics/depth_to_color | realsense2_camera_msgs/msg/Extrinsics | rotation[9]、translation[3]；本次读取超时，未验收设备实际外参 |

两路图像实测均只有一个发布者 `/d405/camera`，端点为 RELIABLE / TRANSIENT_LOCAL；观测器使用 BEST_EFFORT / VOLATILE。上述为本次实际导出，不将 SYSTEM_DEFAULT 参数推定为固定 QoS。图像使用各自光学坐标系；当前 align_depth.enable=false，不可把原始 Depth 当成已对齐 RGB 的逐像素数据。源时间由驱动将设备 HARDWARE_CLOCK 映射至 ROS 时间，不代表外部传感器硬同步。

### 5.2 参数与配置文件

| 参数 / 文件 | 本次使用值或说明 |
| --- | --- |
| serial_no | `_352122271190`；前导下划线用于避免数字序列号被解析成数值，驱动会去除 |
| camera_namespace / camera_name | d405 / camera |
| enable_color / enable_depth | true / true |
| enable_infra1 / enable_infra2 | false / false；本次限定双路 |
| depth_module.color_profile / depth_module.depth_profile | 640x480x15 / 640x480x15 |
| initial_reset / diagnostics_period | false / 0.0 |
| align_depth.enable / pointcloud.enable | false / false |
| ros2_ws/src/bringup/inspection_bringup/config/d405_startup.yaml | global_time_enabled=false、error_polling_enabled=false；参数导出与启动实际读回一致，但仍发生 UVC 错误，不能认定为修复 |
| config/communication/d405_a.yaml | 网页默认 D405 方案，ROS 域 77，HTTP 8080，WebSocket 9001，配置支持两台已知序列号；硬件入口还开启双红外 |

启动器对上述两个动态传感器参数打印“非静态支持参数”警告，本次运行时参数和实际传感器日志仍读回 0；同时仍观察到 time_diff_keeper 控制访问错误。因此不能用配置文件中的 false 推断所有后台控制访问均已停止。

### 5.3 专项部署和复测命令

本机已有已安装工作区，执行以下命令进入工程环境；新机器仍需先完成项目依赖与构建，不把以下命令视为新机安装器。

```bash
cd /media/mcap_data/project_east_eleair_refactor
source deploy/env.sh
export ROS_DOMAIN_ID=187
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE
lsusb
rs-enumerate-devices -s
```

在确认没有其他相机 owner 后，用同一套已安装驱动启动双路：

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=d405 camera_name:=camera \
  serial_no:=_352122271190 device_type:=D405 \
  enable_color:=true enable_depth:=true \
  enable_infra1:=false enable_infra2:=false \
  depth_module.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 \
  initial_reset:=false diagnostics_period:=0.0 \
  config_file:="$PWD/ros2_ws/src/bringup/inspection_bringup/config/d405_startup.yaml"
```

另一个终端设置相同环境后检查接口；在启动终端 Ctrl+C 停止，再核对关闭日志、进程、句柄和 SDK。不得只凭 ros2 launch 的退出码判通过。

```bash
ros2 param dump /d405/camera
ros2 topic info /d405/camera/color/image_raw --verbose
ros2 topic info /d405/camera/depth/image_rect_raw --verbose
```

自动复测使用以下命令。它自行启动/停止相机，不能与上面的手动驱动并行运行；输出路径必须尚不存在。

```bash
source deploy/env.sh
python3 tools/system/validate_d405_delivery.py \
  --output ".runtime/s100p/validation/d405_delivery_$(date +%Y%m%d_%H%M%S)" \
  --durations 60 1800 60
```

原网页部署入口为 `bash system_websocket/run_d405.sh`，默认读取 `config/communication/d405_a.yaml`；其域、四路要求与本次隔离双路专项不同，本次未运行网页或录制业务验收。

### 5.4 测试状态与证据格式

| 字段 / 状态 | 含义 |
| --- | --- |
| PREFLIGHT_BLOCKED | USB/SDK 不可用或视频设备被占用，未进入该轮启动 |
| required_stream_missing | 观测器启动 15 秒后仍缺少必需图像流 |
| source_stalled | 已收到的某路图像超过 2 秒没有新帧 |
| duration_completed / passed | 完成目标时长；仍须结合覆盖率、帧率、时间戳、数据布局等条件计算 passed |
| released | 本次 launch 已结束，快照未发现相机进程或视频句柄；不等于 SDK close 正常完成 |
| graceful | 无升级终止或子进程异常，且 close/destructor 均有完成日志 |
| usb_present / sdk_found | 分别表示 USB 存在和 SDK 可枚举，必须分别记录 |

测试根目录的 `plan.json` 保存运行参数，`events.json` 保存墙钟纳秒与单调时钟事件，`launch.log` 保存驱动日志，`interfaces.json` 保存参数、端点及有界标定读取结果，`preflight.json`、`running_snapshot.json`、`post_stop.json` 保存 USB/SDK/进程/内核证据。`observation/frames.csv.gz` 是逐帧时间与布局记录，`health.jsonl` 是健康采样，`summary.json` 给出帧数、时间间隔、失败原因及 passed；`results.json` 汇总各轮结果。

## 6. 交付证据与剩余工作

证据根目录：`.runtime/s100p/validation/20261117_d405_delivery/`。

| 证据 | 内容 |
| --- | --- |
| preflight.json / environment.json | 初始 USB/SDK、主机、依赖解析和 Git 版本 |
| trial_01/cycle_01/ | 首次无帧、关闭阻塞及停止后 SDK 失败 |
| restart_attempt/ | 有界再次启动与正常关闭日志 |
| trial_02/cycle_01/ | 1800 秒目标长测提前停流 |
| trial_02/cycle_02/ | 正常释放后再次启动仍停流 |
| shutdown_review.json | 首轮停止判定更正，保留原始证据 |
| final_snapshot.json | 最终设备可枚举、无相机进程与视频句柄 |

待闭环：取得原始 Word 后按其章节合并；确认 15:33:00 的断连是否受人工操作影响；在固定连接条件下恢复双路出帧，再完成连续 30 分钟及停止/重启验证。当前不具备稳定性交付通过条件，也未定位具体故障部件。


## 7. 2026年11月18日复测与交付补充

### 7.1 本轮条件与范围

本轮开始时D405已枚举且无相机占用进程；先执行隔离双路生命周期验证，正常停止后再使用正式`bash system_websocket/run_d405.sh`入口验证网页四路采集。硬件为同一S100P/aarch64、同一D405 SDK序列号352122271190。具体USB路径、内核启动标识、Git版本及未提交状态均保存在`environment.json`和逐轮快照中；与昨天相比的接线、端口及供电变化原因尚未确认。

当前`deploy/env.sh`加载工程V4L2 SDK：`.runtime/s100p/native/install/lib/librealsense2.so.2.58.4`，SHA256为`588bfb246a8ab31045a7b6a5b84a6277ab0f5759305f42d15aeebb15bee4249e`，已用只读检查和实际驱动进程库映射双重核实。与第2节首轮使用系统库的条件不同。工程SDK修正和部署过程见`20261117_d405_fix_progress.md`。

双路配置：640×480@15 FPS，Color RGB8、Depth Z16，双红外关闭，initial_reset=false，global_time_enabled=false，error_polling_enabled=false，ROS域187。本轮长测没有启用自动恢复守护，停止后重新启动是独立轮次。正式网页配置为`config/communication/d405_a.yaml`，ROS域77，双红外启用，四路640×480@15 FPS；不运行视觉识别或底盘运动。

### 7.2 双路长测与停止重启

| 轮次 | 观察开始 | 目标/实际秒数 | Color/Depth帧数 | 有效接收Hz（Color/Depth） | 图像观察结果 | 正常关闭及释放 |
| --- | --- | --- | --- | --- | --- | --- |
| cycle_01 | 09:51:01 | 60 / 60.054 | 888 / 886 | 14.848 / 14.765 | 通过；duration_completed | 通过 |
| cycle_02 | 09:52:05 | 1800 / 515.372 | 7576 / 7660 | 14.762 / 14.929 | 未通过；source_stalled | 通过 |
| cycle_03 | 10:00:44 | 60 / 60.027 | 884 / 893 | 14.814 / 14.898 | 通过；duration_completed | 通过 |

长测Color/Depth最大接收间隔为0.467/0.267秒，最大源时间绝对偏差为0.065/0.066秒；时间戳重复为0/0，倒退为0/0，布局异常为0/0。上述Hz是首末有效接收帧区间的频率，实际观测时长和覆盖率由`summary.json`单独核算。通过阈值沿用第2节，不代表每一帧都无丢失。

长测期间额外进行一次约20秒的真实Operations录制，属于本轮实际负载的一部分。逐帧CSV覆盖完整观察窗口；原始像素MCAP仅覆盖该短录制，不将其说成30分钟完整原始图像归档。

本轮长测于09:52:05开始观察，10:00:38附近最后收到双路图像，10:00:40按超过2秒无新帧判停流；实际观察515.372秒，未达到1800秒目标。内核在10:00:37.765—37.767记录USB 4-2:1.1连续4条`uvcvideo -71`；完整增量见`long_trial_failure_review.json`。未在本轮直接驱动测试中发出USB reset、SDK hardware_reset或主动故障注入。上述“最大接收间隔”只统计相邻已收帧，末尾持续无帧的2.008/2.009秒另由age_s和source_stalled表示，不能用较小的相邻帧间隔掩盖最终停流。

### 7.3 深度、内参、外参与真实MCAP

实际调用生产`Operations.preflight/start/stop`，未替换存储预检，未使用合成图像。数据目录：`/media/mcap_data/runs/WS-20261118_095314-264bf5d9`。

| 内容 | 回读结果 |
| --- | --- |
| 彩色 | 287帧，640×480、rgb8、921600字节 |
| 深度 | 286帧，640×480、16UC1、614400字节 |
| Color/Depth CameraInfo | 286/286条；尺寸、坐标系与对应图像一致，焦距为正 |
| depth_to_color | 1条；rotation[9]、translation[3]均读取 |
| 文件状态 | complete=True，writer_closed=True，mcap_valid=True，data_continuity=continuous |

回读全部双路图像，无重复/倒退时间戳或尺寸/编码/字节数异常。抽样深度帧非零像素248116/307200；这里只证明有实际深度像素，不用场景未知的深度值证明测量精度。没有做标尺、标定板或RGB深度逐像素对齐精度试验。

实际内参：Color fx=392.216064、fy=391.201599、cx=318.107422、cy=243.287415；Depth fx=fy=392.668152、cx=322.904816、cy=240.183762。外参旋转按SDK列主序解释，正交误差最大5.06e-08，行列式1.000000054。完整D/K/R/P、旋转和平移保存在`recording_audit.json`，结构与一致性检查通过不能替代物理标定精度验收。

外参初次读取仍超时，但本轮发现CLI订阅默认BEST_EFFORT，未收到已发布的一次性标定历史消息。明确指定RELIABLE + TRANSIENT_LOCAL后在约1.24秒读到外参，生产MCAP也回读到该消息。因此本轮该超时应归为测试订阅设置问题，不作为设备未发布外参的证据。`validate_d405_delivery.py`已修正；原始超时记录保留。复核命令：

```bash
ros2 topic echo /d405/camera/extrinsics/depth_to_color --once \
  --qos-durability transient_local --qos-reliability reliable
```

### 7.4 正式网页入口与四路短测

四路观察实际60.004秒，结束原因`duration_completed`，判定通过。

| 流 | 帧数 | 有效接收Hz | 最大接收间隔秒 | 重复/倒退/布局异常 |
| --- | --- | --- | --- | --- |
| color | 890 | 14.982 | 0.389 | 0 / 0 / 0 |
| depth | 890 | 14.982 | 0.398 | 0 / 0 / 0 |
| infra1 | 891 | 14.982 | 0.398 | 0 / 0 / 0 |
| infra2 | 890 | 14.982 | 0.396 | 0 / 0 / 0 |

实际Firefox页面验证：结果通过。测试覆盖HTTP页面、WebSocket连接、D405预览、采集按钮、浏览器断开重连后同一任务继续、停止及文件封存、停止录制后预览继续。该结果只适用于D405专项页面与本轮观测；不涵盖视觉模型识别精度、其他传感器联动或底盘运动。

网页任务：`WS-20261118_100233-8c7e61e4`；文件目录：`/media/mcap_data/runs/WS-20261118_100233-8c7e61e4`。浏览器异常信息：`无`。任务状态：`complete`。网页数据回读计数如下：

| D405话题 | 实际记录数 |
| --- | --- |
| /d405/camera/infra2/camera_info | 283 |
| /d405/camera/infra2/image_rect_raw | 284 |
| /d405/camera/infra1/camera_info | 283 |
| /d405/camera/extrinsics/depth_to_infra1 | 1 |
| /d405/camera/extrinsics/depth_to_color | 1 |
| /d405/camera/infra1/image_rect_raw | 284 |
| /d405/camera/extrinsics/depth_to_infra2 | 1 |
| /d405/camera/depth/image_rect_raw | 284 |
| /d405/camera/depth/camera_info | 284 |
| /d405/camera/color/image_raw | 284 |
| /d405/camera/color/camera_info | 284 |

页面截图与状态快照分别保存在`web_four_streams.png`和`web_four_streams_result.json`。完整生产入口关闭日志、守护事件和最终设备快照另行归档；本轮网页关闭判定为通过。四路只进行了短测，不宣称四路已完成30分钟连续稳定验收。

对网页生成的MCAP再次全量反序列化回读，四路图像各284帧，均无重复/倒退时间戳或格式布局异常，实际读取条数与metadata计数一致，结果为通过；证据为`four_mcap_audit.json`。本轮网页守护generation=1、recovery_attempts=0，观测期间未发生自动恢复；不能将该正常路径测试宣称为今天重新完成故障恢复注入。网页主进程分离启动，未采集其数值退出码，关闭结论来自子进程正常结束、close/destructor完成、守护stopped状态及无残留句柄的联合证据。

### 7.5 已有自动恢复证据与本轮软件回归

复核11月17日17:49的实际故障注入证据：对本方D405驱动主动SIGSTOP后约23.3秒确认双路恢复；原采集任务和MCAP进程保持不变，回读Color211/Depth221帧。最大源帧缺口20.991/20.257秒，缺口已记录，无重复或倒退时间戳。该测试属于人为卡死后的自动恢复，不能冒充自发故障，也不能充当无中断长测。原结果复制到本轮`historical_recovery/`，详细报告为`20261117_d405_auto_recovery.md`；11月18日未重新进行该卡死注入。

本轮运行`test_d405_delivery_validation.py`、`test_d405_guardian.py`、`test_operations.py`、`test_robot_session.py`共60项软件回归，通过；日志为`software_regression.log`。本轮唯一代码修正为验收工具外参订阅QoS，未改变相机固件、生产默认参数或恢复策略。工作区原有其他未提交变更保留，版本状态另存。

### 7.6 剩余工作与结论边界

1. 双路本轮结果为未通过，11月17日已复现的UVC错误、停流和关闭阻塞记录仍然有效。故障根因及具体部件仍未确定，不能承诺跨线缆、端口、主机和长期运行均稳定。
2. 四路长时间运行、多设备并发整机联调、现场巡迹/运动、物理测量精度仍未验收；四路短测和网页测试按本节单独记录。
3. Windows原报告仍不在本机，且未发现连接的文档会话；本次完善项目内D405专项补充稿，仍待合并到Windows原始周报。
4. 最终USB存在=True，SDK可枚举=True；本次进程及视频句柄检查详见`final_snapshot.json`。最终空闲状态不能替代上面的逐轮稳定性判断。

### 7.7 证据交付与复现

本轮完整证据根目录：`.runtime/s100p/validation/20261118_d405_delivery/`。`lifecycle/`保存三轮日志、参数、端点、帧时序、健康摘要、停止前后USB/SDK和句柄快照；`recording_audit.json`保存双路原始MCAP回读；`four_stream_observation/`和`web_four_streams_result.json`保存正式入口观测及网页结果；`sdk_check.json`与`driver_sdk_maps.json`证明实际运行库；`original_report.md/docx`保留修改前报告。压缩包附文件SHA256清单，原始大体积MCAP保留在各任务数据目录。

复测应先确认没有其他设备占用者，在两个独立窗口依次进行，不能同时启动直接驱动和正式网页入口：

```bash
source deploy/env.sh
python3 tools/system/validate_d405_delivery.py \
  --output ".runtime/s100p/validation/d405_delivery_$(date +%Y%m%d_%H%M%S)" \
  --durations 60 1800 60
# 上述进程结束并确认资源释放后，另行启动正式D405网页入口：
bash system_websocket/run_d405.sh
```


## 8. 多设备网页30分钟稳定性追加验证（11月18日）

**结论：未通过。** 在生产多设备网页同时预览工业相机、鱼眼、D405，并录制其原始数据及涡流，完成1800.125秒观察。原采集任务在1584.399秒后因D405中断自动停止，状态incomplete，complete=false；文件writer_closed=true、mcap_valid=true，表示正常封存而非数据完整。

正式计时前D405已自动恢复一次；正式窗口内另发生4次重启尝试，最后一次恢复后继续出帧至观察结束。录制进程在前两次缺口期间保持不变，后续守护心跳出现约9.3秒间隔，超过续采要求的5秒，与保护停采时间相符；具体根因尚待定位。

全量回读1,841,950条消息，计数与metadata一致；以下为已封存文件内实际源时间缺口，不能由平均帧率或最终出帧状态替代：

| 数据流 | 记录数 | 最大源时间间隔秒 |
| --- | --- | --- |
| 工业相机 | 13051 | 6.757 |
| 鱼眼 | 23613 | 7.259 |
| D405 Color | 22477 | 17.786 |
| D405 Depth | 22513 | 17.053 |
| 涡流 | 785277 | 7.856 |

此外，停采时D405四路末尾仍约24.9秒无记录，不能只用相邻帧间隔描述该缺口。

网页采样连接未断开，三路均无解码/尺寸错误，但工业相机和D405出现0 FPS采样，D405最长采样画面年龄约25.1秒。多路数据都存在秒级缺口，不能宣称多设备稳定。观察器与本机Firefox增加了负载，应补做远端浏览器及减少附加监测的对照。

测试服务已关闭、设备占用已释放；鱼眼与静态TF在SIGINT收尾时退出码-2，另记关闭异常。本轮未修改生产代码或设备参数，未发送运动命令。

任务：`WS-20261118_100940-aa000c49`；原始MCAP原位于 `/media/mcap_data/runs/WS-20261118_100940-aa000c49/bag/`，已在全量回读后按用户2026-11-18的清理要求删除。保留录制元数据及回读证据，不再支持原始图像回放。

详细报告：[多设备网页预览与连续采集稳定性测试](20261118_multi_device_web_stability.md)。便携证据包：`20261118_multi_device_web_evidence.zip`，保留日志、截图、逐帧时序、回读结果及录制元数据；不含已清理的原始MCAP。重复展开目录与临时缓存已清理，清单见 `20261118_multi_device_cleanup.json`。
