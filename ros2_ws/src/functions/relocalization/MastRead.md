# RDK 普通建图使用说明

## 启动命令

当前使用 Livox MID360S 点云与内置 IMU，以及 USB 鱼眼相机。普通建图从当前位置开始，配置为 `locate_in_prior_map: false`。以下命令使用 FAST_LIVO2_Ultra 工作空间。

在 RDK 打开三个终端，**每个终端**先执行：

```bash
source install/local_setup.bash
```

**终端 1 · 雷达与 IMU**

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

**终端 2 · USB 相机、矫正和中心裁剪**。这个 launch 默认也会启动相机驱动。

```bash
ros2 launch fisheye_image_rectifier rectify.launch.py
```

**终端 3 · FAST-LIVO2 普通建图**。启动时保持设备静止，等待 IMU 初始化。日志中的 `Mapping mode: mapping` 表示进入普通建图模式。

```bash
ros2 launch fast_livo mapping_relocation.launch.py enable_rviz:=false
```

在 PC 本地查看彩色地图时，PC 与 RDK 使用同一 ROS 域，并开启跨主机发现。在 PC 启动 `rviz2`，将 Fixed Frame 设为 `camera_init`，添加话题 `/cloud_registered` 的 PointCloud2 显示，颜色选 `RGB8`。使用项目的 RViz 配置时，启用 `surround`，关闭固定红色的 `currPoints`。`surround` 的 Decay Time 为 10000 秒，用于累积显示本次连接收到的点云。

结束建图时，先在终端 3 按一次 `Ctrl+C`，等待地图写完并退出，再停止终端 1、2。当前普通建图的点云保存在 [FAST-LIVO2/PCD/priori/](FAST-LIVO2/PCD/priori/)。

## 修改须知

**FAST-LIVO2 使用裁剪后的图像，并从自己的 YAML 加载内参。** 修改相机标定或裁剪比例后，矫正节点会更新输出的 `CameraInfo`，还需要把这组输出内参同步到 FAST-LIVO2。

| 修改内容 | 配置文件 | 需要联动的字段 |
|---|---|---|
| 相机设备、采集分辨率、帧率 | [fisheye.yaml](../../drivers/fisheye_camera_driver/config/fisheye.yaml) | 当前为 640×480、MJPG、15 Hz。更改采集分辨率时，使用与新采集模式匹配的标定。 |
| 原始相机标定 | [camera_info.yaml](../../drivers/fisheye_camera_driver/config/camera_info.yaml) | 驱动从 `camera_info_url` 加载此文件，并发布 `/camera/fisheye/camera_info`。更新尺寸、K、D、R、P；本项目从 MATLAB 导入时，主点横纵坐标各减 1 转为零基像素坐标。 |
| 矫正模式与裁剪比例 | [rectifier.yaml](fisheye_image_rectifier/config/rectifier.yaml) | `mode: 0` 从话题读取标定；`mode: 1` 读取本文件的 `manual`。保留手动模式备用时，同步其中的原始尺寸、K、D。宽高保留比例分别为 `crop_width_ratio`、`crop_height_ratio`，范围为 (0, 1]。自动模式生成的 `camera_info_manual.yaml` 是标定快照。 |
| FAST-LIVO2 视觉内参 | [camera_parameter.yaml](FAST-LIVO2/config/camera_parameter.yaml) | 按 `/camera/fisheye/camera_info_rect` 填写输出尺寸和 K。当前已去畸变，使用 `Pinhole`、`scale: 1.0`、`d0…d3: 0.0`。 |
| 输入话题、外参、同步与模式 | [mapping_relocation.yaml](FAST-LIVO2/config/mapping_relocation.yaml) | 当前 `common.img_en: 1`，图像话题为 `/camera/fisheye/image_rect`，雷达与 IMU 话题分别为 `/livox/lidar`、`/livox/imu`。切换图像话题时同步检查视觉内参。 |

### 只修改裁剪比例时

1. 在 `rectifier.yaml` 修改宽、高保留比例。如果使用当前已链接到源码的矫正配置，重启终端 2 即可读取新值。
2. 在已加载工作空间的终端读取一条**裁剪后的**相机信息：

   ```bash
   ros2 topic echo /camera/fisheye/camera_info_rect sensor_msgs/msg/CameraInfo --once --qos-reliability best_effort
   ```

3. 将消息的 `width`、`height` 和 `k[0], k[4], k[2], k[5]` 分别填入 `camera_parameter.yaml` 的尺寸和 `fx, fy, cx, cy`。只做中心裁剪时焦距保持原值，主点减去左侧和顶部裁去的像素数。
4. 更新安装目录并重启终端 3。当前 `fast_livo` 的安装目录使用配置文件副本；修改该包后可在工作空间根目录执行：

   ```bash
   colcon build --packages-select fast_livo
   source install/local_setup.bash
   ```

**当前数值可用于核对。** 宽保留 0.75、高保留 0.85，使 640×480 输出为 **480×408**；左右各裁 80 像素，上下各裁 36 像素。

| 图像话题 | fx | fy | cx | cy |
|---|---:|---:|---:|---:|
| 原图 `/camera/fisheye/image_raw` | 276.073414 | 276.279345 | 323.927550 | 235.756840 |
| 矫正裁剪图 `/camera/fisheye/image_rect` | 276.073414 | 276.279345 | 243.927550 | 199.756840 |

### 调整安装位置或时间同步时

雷达到相机的外参使用 `extrin_calib.Rcl` 和 `Pcl`，方向为 `p_camera = Rcl × p_lidar + Pcl`，平移单位为米。只改像素裁剪时沿用原外参；相机与雷达相对位置或朝向发生变化时，重新标定并更新这两个字段。`extrinsic_R` 和 `extrinsic_T` 描述雷达到 IMU 的变换。

当前 `time_offset.img_time_offset` 为 `0.1` 秒，程序把它加到图像时间戳上。这个值尚未针对当前 USB 相机独立验证；运动时若发生点云贴色错位，应结合时间同步和外参投影检查。
