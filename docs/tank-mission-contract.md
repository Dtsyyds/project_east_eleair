# TANK-MISSION-B v1 离线区域契约

正式实现为 `system_websocket/src/mission.py`，Python 3.10+ 标准库，无 ROS、SDK、网络或执行器依赖。
结构入口为 `system_websocket/config/tank_mission_contract.schema.json`；`validate_contract`、
`check_path`、`progress` 的语义检查也是必需的，单独通过 JSON Schema 不代表路径可执行。
当前仅支持 `weld_scan`。`thickness_point`、`surface_coverage` 预留名称，传入后保留并阻断，不宣称支持。

## 来源、版本与坐标

|对象|版本/关键字段|约束|
|---|---|---|
|地图|`tank_region_map_v1`；`map_version,tank_id,origin,source_ref`|真实 `real_recording` 与 `synthetic_fixture` 不混用|
|资产|沿用 `inspection_cylinder_v1` 字段|`asset_id,frame_id,session_id,parameter_source,configuration_version,unit`；`radius_m,height_range_m,origin_m,axis,circumferential_reference,positive_direction,angle_zero_rad,surface_tolerance_m`|
|规划配置|`tank_mission_config_v1`；`configuration_version,map_version,enabled`|地图版本精确相等；默认 `enabled=false`|
|进度|`tank_mission_progress_v1`；`mission_id,map_sha256,config_sha256,origin,events`|绑定完整有效地图/配置内容；不能直接挪到另一地图或配置|
|计划|`tank_mission_plan_v1`|`plan_id=tm-<SHA256前24位>` 绑定地图、配置、区域、任务集、策略、起点和进度；同时保存完整 map/config/progress SHA|
|预览文件|`tank_mission_preview_v1`|包含 map/config/progress/plan；服务端使用当前正式核心重新规划，要求输出一致|

`coordinate_system=surface_s_z`；s 是圆周弧长，z 是沿配置轴的高度，单位米；yaw 为参数域中
从 +s 向 +z 的弧度角。这是曲面参数化，不能成为全局刚体 TF，不能直接发送给真实 XY 控制器。
S4 `camera_init` 点云和内部 IMU 轨迹没有用于生成本地图或授予通行权。
`relationships` 必须分别列出 `map_to_tank/imu_to_body/body_to_probe` 的 verified/unverified 和来源。
本次三者均 unverified；A 的 PWM applied_duty 不是接触、到位或耦合质量反馈。

首版地图区域为轴对齐矩形，任务直线定义在同一展开 chart。`cut.geometric_adjacency=[0,"circumference"]`
只声明圆周两端几何邻接；`portals` 可登记人工通行许可与分区信息，`automatic_crossing=false`。
本版**拒绝所有跨切口路径**（包括 portal 声明许可的路径），要求人工转场后在另一 chart 重新规划。
不对路径坐标取模，不使用最短圆周距离悄悄打通禁行区。每个节点、焊缝都具有显式 region_id；
跨分区边一律阻断。此保守子集不是完整全罐拓扑规划。

## 图与运动

`regions` 含 `region_id,bounds_sz_m=[s0,z0,s1,z1],entry_node,exit_nodes,zones`。
区域内只允许 evidence 明确 accepted 的 traversable 矩形包络；未覆盖位置默认为未知。
forbidden/unknown 区域优先于 traversable；命中点数、定位轨迹和图像观测都不改变此权限。

`nodes` 是 node_id 到 `{region_id,pose_sz_yaw:[s,z,yaw]}` 的映射。
`connections` 是有向、显式许可的通道，含 `edge_id,from,to,path,permitted,corridor_ids,source_ref`；
不从焊缝端点距离自动生成边。任务含 `task_id,weld_id,plate_id,region_id,type,kind,from,to,path,length_m,scan_interval_m,allowed_directions,source_ref`。
`kind` 为 longitudinal/circumferential；首版检测路径是一条参数域直线。允许方向为 forward/reverse，
reverse 还必须有已确认动作证据及相反朝向的 `reverse_from/reverse_to` 对准节点。
缺少这些信息不会自动转向或掉头。v1 无原地转向、倒车或自动缆线动作原语。

路径原语：

- line：`start:[s,z],end:[s,z]`，由切线计算朝向。
- arc：`center:[s,z],radius_m,start_angle_rad,sweep_rad`，弧度；单弧不超过 π，半径不小于配置最小转弯半径。

每个原语的起终点及切线必须与节点、相邻原语连续，位置/角度数值容差固定为 `1e-7`。
几何直角连接会返回 `alignment_or_sharp_corner`，不会被当成可执行转弯。
车体和探头分别使用尺寸与偏置矩形；核心取二者共同的保守包围圆。
每个采样区间以“包围圆半径 + 半段弧长”的圆覆盖整个连续扫掠，检查边界、许可包络和禁行/未知区；
这不只是离散点碰撞检测，薄于步长的障碍也不能漏过。窄通道可能保守拒绝；没有车体动力学、吸附或缆线力学验收。
跨其他焊缝的包络触碰会标记未验收跨缝动作；对准点附近只豁免本次进/出缝局部包络。

`fixed` 按给定顺序尝试；`feasible` 在指定任务集内作确定性的有界顺序搜索。
每次连接用显式通道图 Dijkstra，按成本和 edge_id 稳定破同分；最多 8 个请求任务、200 个节点/连接、配置指定搜索状态数。
优先保留最多必检任务且能退出的方案，再比较配置加权成本；输出 search_exhausted、search_states，**无全局最优声明**。
固定顺序不可行不代表改变顺序也不可行。缺出口时不返回完整计划；部分计划仍列出所有请求任务和未完成区间。

示例半径 4 m、高 12 m，区域 12×10 m，均为 synthetic，未使用 S1 的 5 m/6 m 旧几何。
示例两条纵缝各长 3 m、一段环缝长 3 m。转场参考速度 0.1 m/s、扫查 0.02 m/s、每次探头动作 5 s；
成本权重 distance=1、time=0.01、turn=0.2、probe=0.5，依据是确定性工程比较，未经实测。
每段和总计划保留距离、时间、转向量、探头动作数及检测/转场分项，不能用这些估算宣称设备效率。

`complete` 仅表示所请求的待检段被计划覆盖且存在退出路径；`inspection_complete` 仅由质量账本计算。
`executable=false`、`execution_authorized=false` 在本版始终成立。所有连接输出 `manual_transfer`，
包括已声明合成几何可行的圆弧；没有导航或速度发布器。段内包含原语、显示采样路径、方向、来源、
模式、完成条件、碰撞验证方法、manual_reasons。转场仍需真实控制权交接、人工操作及目标姿态确认。

## 进度、暂停与恢复

区间沿焊缝规范起点累计弧长，采用 `[lo,hi)`，末端 hi 为完整段终点；反向扫描也使用同一规范区间。
`valid_scan` 事件要求唯一 event_id、task_id、interval_m、reason，以及所有质量条件为 true：
`target_confirmed,pose_valid,probe_contact_confirmed,acquisition_valid,review_approved`，另附 `predicate_ref`。
每个 `record_refs` 包含 origin/run_id/session_id/source_ref/sha256/source_start_ns/source_end_ns。
source 时间为原始整数纳秒，不与当前墙钟相减；浏览器不把它用于重算进度。

这些条件是外部证据提供者的明确断言，**本版只验证引用结构与绑定，不替代原文件 SHA 回读、
真实接触质量检测或审核签名认证**。因此没有开放能完成真实巡检的生产进度 API。
演示记录明确是 synthetic 文件，其 SHA 可以本地复核。走过、播放、命中点和 PWM 都不会自动产生 valid_scan。

`rescan_required` 带区间与原因；后来的复扫要求从有效区间扣除，后来的有效检测仅补回对应片段。
保留事件顺序和全部原引用；event_id 相同且载荷相同幂等，不同载荷拒绝。
`pause/resume` 事件只变更任务状态，不改任何已确认区间。恢复输入已有 ledger 且必须显式给 `--start-node`；
这是调用方确认的对准点，不是估计器测得位姿。无可行恢复路径仍返回阻断。

CLI 的 progress 命令每次写一个**新的**快照文件，禁止覆盖：

```bash
python3 scripts/server/tank_mission.py progress --enable \
  --event /绝对路径/event.json --output /新目录/progress-001.json --mission-id REGION-SESSION
python3 scripts/server/tank_mission.py progress --enable \
  --ledger /绝对路径/progress-001.json --event /绝对路径/pause.json --output /新目录/progress-002.json
python3 scripts/server/tank_mission.py plan --enable --ledger /绝对路径/progress-002.json \
  --start-node entry --run .runtime/offline/tank_mission_runs/新的恢复运行
```

完整扫描段可用于进出对准，但 `required_intervals_m` 才是本次待采集区间；不会重置已确认覆盖。
文件持久化采用单写者的新文件，不提供跨进程事务数据库；生产执行 owner/锁/掉电恢复由 C 阶段接入既有 Operations 时解决。

## 现有 Operations 与 RDK 边界

服务器 `system_websocket/src/operations.py` 在 `config.mission.enabled=true` 时增加
`mission.preview`、`mission.status`；原 request_id/client_id 去重、header/payload 包络和响应通道不变。
配置必须显式指定 map_path/config_path，客户端不能传任意文件路径；响应受现有 1 MiB 传输上限内的 800000 字节预算限制。
关闭时不导入新规划模块、不广告新能力，原采集 task、replay 和 measurement 独立。
预览操作 completed 表示请求处理完毕，必须继续检查 `mission.status/complete/executable`；不表示检测完成。
没有新增 mission.start/execute、cmd_vel、探头命令或生产进度写入口。

A 只交付接口观察和文件 SHA，没有提供迁移后 Operations/SLAM Viewer 全部源码。
RDK additions.patch 只新增同字节核心到 `packages/inspection_runtime/src/inspection_runtime/mission.py`、
配置到 `config/mission/`、离线入口到 `tools/mission/plan.py`、测试到 `tests/operations/`。
不生成猜测的 RDK Operations 或 SLAM Viewer 修改补丁；服务器现有 Operations 和 Viewer 的集成已实现，
RDK 当前包的注册、目标焊缝确认、接触质量、暂停执行、严格失线策略和控制权交接仍由 C 按当前源码实现并验证。
源/安装一致性与 ARM 性能也须在 RDK 复核，不能从服务器测试推导。

## RDK C 接入与操作（2026-11-13，离线/影子限定）

本节是本机实际适配；前文保留 B 原契约语义。正式 B 核心原字节安装在
`packages/inspection_runtime/src/inspection_runtime/tank_mission.py`，SHA256 为
`7d6590bb98b0d99b2c30cb46d2b704c4cf60ad74cc444bf9b9bfec2f082655cd`。
改名是因为本机误执行 B 时已有另一份未提交 `mission.py` 草稿；该草稿、旧
`tools/mission_plan.py`、`synthetic_region_v1.json` 与本机 SLAM 预览修改均保留，
**不作为 C 的输入契约或执行核心**。本节入口是 `tools/mission/plan.py` 和 `execute.py`。
B 的 7 个新增目标仅此核心文件名、CLI/测试的导入及核心 SHA 记录位置作适配，未强行应用冲突补丁。

输入归档：`.runtime/offline/tank_mission_delivery/tank-mission-b-rdk-20261113-132119.tar.gz`，
SHA256 `9eba40a4b7bde36ecefa77ec689eff900cd5fe18c28be3a4e92c5eaa3df4c5e8`。
已校验内外 SHA；解包时拒绝绝对路径、`..`、重复路径、链接、特殊文件并限制大小，解包目标为独立运行目录。
适用性检查原样保留：HEAD 相同；SLAM server.py 有上一轮静态注册修改；mission.py 已存在。
其它 A 源/安装/模型基线检查没有报差异。没有替换生产安装空间。

唯一结果汇总：`.runtime/offline/TANK-MISSION-C-20261113_144701/summary.json`。
同目录保存 `baseline.json`、`target-check.json`、`adaptation.json`、完整测试日志、
原始失败性能对照及修正后 `replay-parity-final/replay-result.json`。不要将旧失败文件覆盖成通过。

### 复用与执行边界

- `mission_execution.py` 复用 B 的 plan/progress/append_event，独占 flock 保证同一 run 单写者；
  状态与区间账本通过同目录原子替换及 fsync 保存。事件保留 mission/region/weld/segment、尝试 ID、
  原采集时间、原文件引用及 SHA；质量接纳前回读文件哈希。相同事件幂等，不同载荷同 ID 拒绝。
- `Operations` 仅增加可选 `mission_executor` 注入点，默认没有执行器、没有任务能力广告。
  复用 `header.robot_id/msg_type + payload.action/request_id/client_id/parameters` 及原响应通道。
  请求处理 completed 不等于巡检完成。旧采集 task、EMAT、replay、vision 和模型工作台独立。
- 生产 `OperationsNode` **不构造新执行器**，没有新 ROS 订阅、服务调用或速度/探头发布器。
  CLI 只开放 `mission.*`，不能借实验通道调用 collection/vision/chassis/emat。
- `mission_tracking.py` 接收既有纯 `TrackingCore` 做影子计算。正常帧复用原 PID，任务否决调用原 stop；
  不修改模型、阈值、接收时钟模式或 0.25 s loss grace，不派发其输出。它不是生产控制权适配器。
- 人工转场逐通道确认到达姿态、朝向、探头净空和缆线；检测前再次核验预期焊缝、选择 ID、姿态和当前测量。
  mock 的这些字段是显式夹具。真实姿态/标定、目标关联、探头到位/接触及质量提供者未接入；shadow 会阻断，
  不以任意中线、PWM 或节点在线代替。B 的 executable/execution_authorized=false 保持不变。
- 暂停、取消、接管、失线/预测、定位/采集超时、质量故障使当前 generation 失效，记录 stop_inhibit 意图。
  重启不重放意图，恢复必须提供对准节点，再核验新观测。确认过的区间和复扫洞保留。
  恢复扫描重叠 = position_error_m + probe_coverage_m/2；示例 0.09 m 为合成预算，非精度验收。
- 每帧被动视觉观测仅保留有界最新值和最多 128 个去重键；不逐帧 fsync。停止/进度变化仍持久化。
  `mission.tracking` 只记录图像局部状态，不授予目标确认或罐体位置有效性。

### 准入、隔离与依赖

C 附加 `tank_mission_admission_v1` 是本机离线准入文件，**不是给 B 虚构的新字段**。
`prepare` 绑定完整 B preview 摘要、mission_id、明确 mock/shadow 模式、有效期、原 relationships、
当前模型/配置/候选源码 SHA 与依赖状态。load/start/resume 重读核对 B 计划重算结果与本机文件；
过期、错误版本/坐标、计划 ID/内容改变、不可达或未支持类型都拒绝。它不是审核签名或实机执行许可证。

运行器在导入业务模块后安装进程内 seccomp：拒绝 socket/connect/bind/listen/收发、exec、ioctl、io_uring；
Python audit 额外拒绝串口/ROS控制适配导入及设备文件打开。没有硬件发布器、没有生产 launch，
也不开放网络服务。仅使用本机文件邮箱传递原 Operations 包络；ROS_DOMAIN_ID=197、
ROS_LOCALHOST_ONLY=1、`/tank_mission_c_offline` 只是额外标签，不作为唯一隔离保证。
此防护针对已审阅代码的误接硬件，不宣称能容纳恶意本地 native 插件。
隔离装载失败即退出；不要绕过 guard 以求运行。

依赖复用本机 Python 3.10、既有 PyYAML/emat-core 及已有 `libseccomp.so.2`，无新增安装或升级。
视觉回放使用现有 `.runtime/s100p/d405_prototype_venv`，网页/业务测试使用已有 `ui_test_venv`。

### 构建及可运行命令

以下是独立源构建，写新目录，不改 `ros2_ws/install`。工作区源码可能继续变化，重新构建时请选新 BUILD 路径。

```bash
cd /media/mcap_data/project_east_eleair_refactor
BUILD="$PWD/.runtime/offline/mission-c-build-$(date +%Y%m%d_%H%M%S)"
(cd packages/inspection_runtime && python3 setup.py build --build-base "$BUILD")
export MISSION_RUNTIME_PYTHON="$BUILD/lib"
```

本轮已经实际构建并验证的路径为
`.runtime/offline/TANK-MISSION-C-20261113_144701/python-build/lib`；
`overlay-e2e/isolation-*.json` 记录实际导入的模块路径。

创建新计划、新运行；`--enable` 只允许离线逻辑，不授权设备：

```bash
cd /media/mcap_data/project_east_eleair_refactor
PY=.runtime/s100p/ui_test_venv/bin/python
RUN="$PWD/.runtime/offline/mission-c-$(date +%Y%m%d_%H%M%S)"
$PY tools/mission/plan.py plan --enable --region R-SYN-1 --run "${RUN}-plan"
$PY tools/mission/execute.py prepare --enable --mode mock \
  --preview "${RUN}-plan/preview.json" --run "$RUN" --ttl-seconds 3600
$PY tools/mission/execute.py serve --enable --run "$RUN"
```

serve 前台运行。另一个终端将 RUN 设置为终端一的**同一绝对路径**，运行完整合成向量：

```bash
python3 tools/mission/mock_vector.py --run "$RUN"
```

向量明确创建 synthetic 原始记录，调用正式 Operations/执行器，验证三焊缝与退出后主动停止本任务。
实际结果在本轮 `overlay-e2e/mock-vector-result.json`，共 28 个包络步骤。
要逐步操作则不要同时运行向量，使用：

```bash
python3 tools/mission/execute.py load --run "$RUN"
python3 tools/mission/execute.py start --run "$RUN"
python3 tools/mission/execute.py status --run "$RUN"
python3 tools/mission/execute.py pause --run "$RUN"
# 仅在人工确认当前在 w1-in 时使用，不能把示例节点当作实测位置。
printf '%s\n' '{"confirmed_start_node":"w1-in"}' > "$RUN/resume-params.json"
python3 tools/mission/execute.py resume --run "$RUN" --params "$RUN/resume-params.json"
python3 tools/mission/execute.py cancel --run "$RUN"
python3 tools/mission/execute.py stop --run "$RUN"
```

observe/confirm_transfer/confirm_target/quality/finish_segment 亦经同一 CLI 的 `--params` JSON 文件输入；
回调必须含当前 status 中的 generation，字段示例见 `tools/mission/mock_vector.py`，不可拿这些 mock 字段接实机。
可指定 `--request-id` 重试同一请求；超时不表示未执行，不要换 ID 猜测重做。
原始区间事件完整保存在 `execution.json#/ledger`，状态包只显示区间和记录数量，以保留旧 1 MiB 消息预算。

影子模式使用新 run 将 `prepare --mode mock` 改为 `--mode shadow`；默认配置亦是 shadow/disabled。
当前真实标定、探头与质量接口缺失，会明确阻断；不能使用合成向量驱动 shadow。
已有图像只读回放与性能对照入口：

```bash
.runtime/s100p/d405_prototype_venv/bin/python tools/mission/replay_check.py \
  --preview .runtime/offline/TANK-MISSION-C-20261113_144701/b-plan/preview.json \
  --index .runtime/s100p/analysis/d405_retrain_20261109_221437/known_previous_dataset/index.json \
  --run ".runtime/offline/mission-c-replay-$(date +%Y%m%d_%H%M%S)"
```

此命令逐个 NPZ 回读 SHA，复用当前 CandidatePipeline，不启动 D405，不发布历史时间数据。
多个原会话仅作资源对照；无同一时空定位融合。每次输出必须新目录。

### 上位机、验证和回退

现有两个控制台“采集任务 → 区域任务·离线/影子状态”新增可折叠只读状态区，
接收原包络的 payload.mission；默认不显示启用能力。可手动加载隔离运行的 `status.json`，
始终标为离线快照，不把 B plan 当成检测结果；过期状态标记过期。
没有添加运动按钮或绕开现有页面的新网站。两控制台实际 Firefox/模拟 WebSocket 验证通过。

本轮实际验证与限制（完整命令/日志/哈希见唯一 summary.json）：

- B 原测试 30 项、原测试向量 3 组通过；最终任务/隔离/浏览器/旧草稿测试合计 99 项通过；
  另 2 项实际 TrackingCore 影子测试通过。完整合成流程与实际 SIGKILL 后重启、区间/重叠恢复通过。
- 旧业务/录像引用/回放/模型工作台/网关测试 119 通过，4 失败：交付配置仍引用不存在的
  `ros2_ws/src/functions/localization/FAST-LIVO2/CMakeLists.txt`；实际目录是 relocalization。
  该配置、测试和核心均与 C 初始哈希一致，没有顺手修改。
- 旧循线/仲裁相关 191 通过、1 原条件跳过、2 失败：缺 `d405-seam-tracking` 分发元数据，以及
  缺 `.runtime/s100p/analysis/d405_unet_round1_20261102/visual_config.json`。元数据单独复测仍失败。
  初次 prototype venv pytest 的插件版本冲突也保留；没有升级依赖或删测试。
- 既有 ROS bridge 7 项通过：仅 `/fixture/*` 话题、随机本地端口、独立域 197，没有硬件传输。
- 30 张已保存图像四轮对照，每帧检测内容一致；仅排除 timing_ms、归一化候选集合随机 UUID 前缀，
  不排除候选坐标/置信度/选择内容。关闭/启用中位 123.52/125.63 ms，启用前按关闭数据确定容差 11.30 ms。
  被动适配额外约 1.5 ms；四轮每 30 帧 CPU 9.04–9.19 s、吞吐 7.44–7.61 fps、RSS 518–522 MiB，
  包括同时加载的四个模型，只是本次 CPU 资源对照，不代表生产实时频率。
  初版逐帧 fsync 的约 30 ms 额外开销失败已修复，原失败报告保留。

回退：先用该 run 的 `stop`；前台也可 Ctrl+C（会持久化暂停/停止意图），
再 `unset MISSION_RUNTIME_PYTHON` 或退出实验终端。无需 Git 还原或清理运行数据。
本轮三个任务服务运行目录的 process.json 均已 stopped，没有修改生产服务自启动。
原 `system_websocket/run_robot.sh`、生产配置、模型、稳定循线与底盘代码哈希保持不变；
本轮没有重新启动原整机来证明硬件可用，也不要为回退启动实机链路。

后续实车必须另行授权并先取得：真实尺寸/展开映射、IMU→车体与车体→探头外参和定位误差预算；
原控制所有者中的停止/启用交接与严格失线策略实测；预期焊缝身份的实测关联；探头到位/接触/质量正反馈；
转场/转向/跨缝/缆线约束及安全出口验证。此前 C 的 mock/影子成功不构成真实换缝或整罐自主验收。

## D1 真实字段适配与连续回放（2026-11-13）

唯一 D1 汇总：`.runtime/offline/TANK-MISSION-D1-20261113_152132/summary.json`；
继续引用上节 C 汇总和原始日志，不覆盖它们。生产入口仍不创建 MissionExecutor，正式 B 核心字节不变。
新增 `mission_evidence.py` 只解释已核对的消息字典，挂在现有执行器的 `mission.interface` 操作下；
它不是生产订阅节点。网络/串口/硬件桥仍被原 guard 阻断，所有意图 `dispatched=false`。

### 接口语义与缺口

|条件|现有消息/字段|D1 可用范围及阻断|
|---|---|---|
|控制权/接管|`/duct_robot/driver/control_authority`，ControlAuthorityState：version、chassis_owner、stm32_tick_ms、chassis_return_count、remote_rearm_required|只读字典适配；源 tick 必须前进，重复不刷新；非 ROS owner/重新交还/需重置会使当前确认失效。没有实时订阅，不取得控制权|
|停止|`/duct_robot/telemetry/chassis`，ChassisTelemetry：command_stop、command_enable、chassis_feedback_valid、feedback_valid_mask|停止请求与反馈有效性分别记录；command_stop 或零速意图不证明物理已停|
|定位|`/aft_mapped_in_map` Odometry 的 header.frame_id、pose.pose.position；`/fast_livo2/tracking_valid` Bool|保存源坐标与时间；有限 XYZ 和 tracking=true 仍不是罐体 s,z 或车体位姿。不构造单位 TF|
|局部循线|`/weld_tracking/status`，WeldTrackingStatus：observation_valid、frame_seq、image_age_s、receive_age_s、reason|状态可解释；实际回放调用同一 CandidatePipeline、tracking_error 和原 TrackingCore。没有沿焊缝计量进度或自动焊缝身份|
|目标焊缝|现有视觉 candidate_set_id/selection_id 仅标识图像候选；新 `mission.bind_target` 绑定计划中的 task_id/weld_id|显式人工来源、operator_id、reason、session_id、selection_id、证据引用；不宣称自动关联，也不授予姿态或质量就绪|
|探头|`/duct_robot/telemetry/probe`，ProbeTelemetry：owner、connected、feedback_valid、applied_duty|PWM 反馈可读；净空、到位、接触、耦合质量未知|
|录制|既有 `Operations.payload.task` 的 status/run_id/session_id|录制状态只证明会话状态；采集质量提供者未接入|

`mission.interface` 参数：generation、channel（authority/chassis/pose/lio_tracking/tracking/probe/recording）、
topic、message_type、message（原字段字典）、source_kind（historical_replay/test_injection）、session_id、
source_stamp_ns、evidence_ref。`evidence_ref={source_ref,sha256}` 必须引用本 run `records/` 内文件，
回读 SHA，拒绝越界和超过 2 MB 的文件；大型 MCAP 使用另附源文件 SHA 的小型摘录/清单。
这是可审计的本地断言，不是签名认证，也不证明摘录自动由真实传输产生。
文件邮箱不能自称 real_time/live；实际实时桥接保持“未接入”。
状态包显示 source_kind、源时间、本次单调接收时间、尝试/generation、引用和新鲜度，历史回放不升级为实机就绪。

`mission.bind_target` 还需 task_id、weld_id、selection_id、source_kind=manual、operator_id、reason、session_id、
evidence_ref。绑定过期、暂停、取消、接管和重启后只能作为旧审计证据，不能跨尝试生效；恢复仍须重新核验。
手动绑定不调用 confirm_target、不启用循线，不改变标定或质量状态。

`mission.review_interval` 仅允许 pending_scan/rescan_required，需 task_id、event_id、interval_m、reason、
session_id、source_kind、evidence_ref、generation。不能借此写入 valid_scan。
待确认事件在**原 ledger 的 pending_reviews** 中持久化；复扫复用 B 的 rescan_required 事件。
原有效区间规则不变；状态将待确认区间扣除有效/复扫覆盖后分别显示，保留原始碎片和原因。
暂停/恢复/重启不清账本。没有可信沿缝计量时，连续 RGB 回放不会生成任何区间。
两原控制台的同一只读区域增加待确认和来源显示，旧状态不含新字段仍兼容。

### 连续回放及复现

输入为 `/media/mcap_data/runs/WS-20261107_192618-06fc2b80/bag` 开始的连续 89.948 秒，
1349 个原始 RGB 帧，原图时间间隔 P50/P95 66.678 ms，最大 133.355 ms。
只用同会话彩色图与对应内参，保留源时间及录制接收时间；没有深度、底盘或探头的空间融合证据。
缓存逐帧像素 SHA、实际源 MCAP SHA 和源 metadata SHA 见 `continuous-input/index.json`。
与 C 的独立 30 图资源测试不同，本次每轮源帧仅注入一次；队列容量 1，覆盖未处理帧逐一记录。
最新帧覆盖语义与现有 d405_seam_ros/node.py 一致；计时/线程夹具不是生产 ROS 调度器。
原核心只做禁用状态的影子计算，不以本次试验宣称已启用的实车 PID 效果。

运行前先用 40 帧 baseline pilot 固定比较方法与容差（丢弃前 5 帧的性能样本），
再独立进程运行 A、B。检测比较只排除 timing_ms 和随机 candidate_set_id UUID 前缀；
坐标、置信度、选择结果等完整保留。共同帧必须 100% 相同；吞吐不同导致的未共同帧单列。
处理/接收延迟/调度延迟均用本轮 monotonic，绝不以历史源时间减当前墙钟。
CPU 按处理帧归一化比较；RSS、最大延迟、队列轨迹、输入/处理/覆盖/输出数和排空时间均保存。
判据文件和结果以 summary 引用的 `comparison-policy.json`、`comparison.json` 为准；不事后放宽容差。

```bash
cd /media/mcap_data/project_east_eleair_refactor
source deploy/env.sh s100p
D1_BASE="$PWD/.runtime/offline/TANK-MISSION-D1-20261113_152132"
D1_NEW="$PWD/.runtime/offline/mission-d1-$(date +%Y%m%d_%H%M%S)"
mkdir "$D1_NEW"
PY="$PWD/.runtime/s100p/d405_prototype_venv/bin/python"
# 复用已核验的连续缓存；也可在新目录运行 extract，源文件只读。
"$PY" tools/mission/continuous_replay.py run --phase pilot --run "$D1_NEW/pilot" \
  --index "$D1_BASE/continuous-input/index.json"
"$PY" tools/mission/continuous_replay.py run --phase A --run "$D1_NEW/A" \
  --index "$D1_BASE/continuous-input/index.json"
"$PY" tools/mission/continuous_replay.py run --phase B --run "$D1_NEW/B" \
  --index "$D1_BASE/continuous-input/index.json" --preview "$D1_BASE/plan/preview.json"
python3 tools/mission/continuous_replay.py compare --a "$D1_NEW/A" --b "$D1_NEW/B" \
  --policy "$D1_NEW/pilot/comparison-policy.json" --output "$D1_NEW/comparison.json"
```

新建实验源码构建（不触碰生产 install）：

```bash
D1_BUILD="$D1_NEW/python-build"
(cd packages/inspection_runtime && python3 setup.py build --build-base "$D1_BUILD")
export MISSION_RUNTIME_PYTHON="$D1_BUILD/lib"
RUN="$D1_NEW/manual-shadow"
python3 tools/mission/execute.py prepare --enable --mode shadow \
  --preview "$D1_BASE/plan/preview.json" --run "$RUN"
python3 tools/mission/execute.py serve --enable --run "$RUN"
# 另一实验终端 source 同一个 deploy/env.sh，设置同一个 RUN 后：
python3 tools/mission/execute.py load --run "$RUN"
python3 tools/mission/execute.py start --run "$RUN"
python3 tools/mission/execute.py status --run "$RUN"
python3 tools/mission/execute.py pause --run "$RUN"
# resume-params.json 必须写入已确认的 confirmed_start_node，不能用虚构位姿。
python3 tools/mission/execute.py resume --run "$RUN" --params "$RUN/resume-params.json"
python3 tools/mission/execute.py cancel --run "$RUN"
python3 tools/mission/execute.py stop --run "$RUN"
unset MISSION_RUNTIME_PYTHON
```

interface/bind_target/review_interval 同样用 `--params 文件`；其内容以正式测试
`tests/operations/test_mission_evidence.py` 为字段示例，测试标识不能冒用为真实证据。
回退只关闭功能、stop 指定 run、退出实验终端；原配置 enabled=false，不自动恢复实机进程。
连续回放前台 Ctrl+C 即停止该回放；取消不终止其它 ROS 或设备进程。
六项旧失败逐项分类、恢复原资料的 SHA、复跑日志及剩余限制见本节唯一 D1 summary。


D1 最终结果：73 项任务/界面回归通过，补充证据边界测试 9 项通过（含与前者重叠的 7 项）；
97 项既有 Operations/通信/记录相关回归通过。C 六项旧失败复跑已解除五项：四项通过修正
实际路径并恢复与迁移清单 SHA 一致的原 README，一项通过隔离生成真实包元数据解决。
原历史配置缺失的排序测试仍失败；扩大范围后另一项历史参数对比也受同一文件缺失阻断。
扩大回归首跑 234 通过、6 失败、1 跳过，其中 4 项是 ROS 测试运行条件不符；
独立源码构建并限制到域 187、本机 DDS、重映射全部 `/weld_tracking/*` 控制输入、
禁止 Python 设备访问/硬件网络/桥接导入后，原 ROS 集成文件 7 项全部通过。
隔离包装器及源码构建保存在本 run 的 `ros-fixture/`、`ros-adapter-build/`，生产安装空间未改变。
没有修改测试断言、阈值或跳过条件；所有首跑失败日志保留。

最终 89.948 秒连续回放（`replay-final-A/B`）两侧各输入 1349 帧，处理/输出 726、714 帧，
覆盖未处理 623、635 帧，队列最终为空。362 个共同处理帧的完整摘要和循线误差完全一致；
处理 P50 为 122.57/124.77 ms，P95 为 130.70/133.54 ms，均满足事先固定的容差。
源码哈希随本次实测结果保存，不能把没有共同处理的帧算入一致性分母。
首轮 `comparison.json` 的严格摘要判据失败仍保留：383 个共同帧仅第 1085 帧不同，
实际重构差异只有 `single_boundary.width_samples`（580/568），检测几何和循线误差相同。
按 A 的实际处理序列重放 B，727 帧全部一致；按 B 的实际前缀重构，572 帧也精确复现。
这说明最新帧覆盖造成的不同历史样本数会影响诊断内容；没有通过删掉该字段或放宽判据使首轮通过。
诊断序列重放与其它测试并行过，不作为性能数据。实际记录仍不足以使任何真实质量区间成立。

新适配的独立进程验证及旧断点恢复可用新目录重跑：

```bash
python3 tools/mission/evidence_check.py --preview "$D1_BASE/plan/preview.json" --run "$D1_NEW/evidence-check"
python3 tools/mission/process_check.py --preview "$D1_BASE/plan/preview.json" --run "$D1_NEW/restart-check"
# 元数据是从当前包声明生成的真实 egg-info，仅供测试环境查版本。
mkdir "$D1_NEW/package-metadata"
(cd packages/d405_seam_tracking && ../../.runtime/s100p/ui_test_venv/bin/python setup.py egg_info --egg-base "$D1_NEW/package-metadata")
PYTHONPATH="$D1_NEW/package-metadata:$PYTHONPATH" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  .runtime/s100p/ui_test_venv/bin/python -m pytest -q tests/data/test_role_handoff.py \
  packages/d405_seam_tracking/tests/test_core.py tests/operations/test_d405_candidate_ranking_ab.py
```

最后一条在缺失原历史配置时仍应报告相应失败，不能改用当前配置冒充原历史输入。

## D2 单焊缝米制位置（2026-11-13，离线限定）

唯一结果 `.runtime/offline/TANK-MISSION-D2-20261113_170705/summary.json` 引用 D1，不覆盖旧证据。
本轮采用 **synthetic 的同坐标系车体位置** 验证正式实现，未取得可验收的真实米制进度。
检查 `/media/mcap_data/runs` 中 31 份 bag 元数据，未发现记录的 Odometry/ChassisTelemetry；
这不声称其它目录不存在原始 LIO 记录。现有 D405 连续输入无焊缝几何与独立距离真值，未做空间拼接。
FAST-LIVO2 `set_posestamp/publish_odometry` 使用 `_state.pos_end/rot_end`，是 IMU 状态参考点；
`aft_mapped` 名称或 map 输出不会使它自动成为车体/探头。底盘 `position_rad` 是轮轴累计角度，
还需要时间同步、有效反馈、轮径/滑移和焊缝关联；本版不采用编码器累计距离作为沿缝位置。

正式计算位于已有 `mission_evidence.py::metric_position`；通过原 Operations 的
`mission.metric_progress` 接入 `mission_execution.py`，CLI 增量开放同名命令。
没有新增控制接口、ROS 节点或第二套账本。B 正式核心、稳定循线及生产入口保持不变。
默认关闭仍由原 execution_offline.json 和 Operations 注入方式控制。

几何文件 `single_weld_metric_v1` 存在本 run `records/`，引用 `{source_ref,sha256}`，
字段示例由 `tools/mission/metric_check.py` 正式隔离向量生成：
`weld_id,geometry_version,frame_id,source_ref,session_id,input_reference,output_reference,unit=m,origin,
start_m,end_m,reference_relation,limits,limit_basis,ambiguous_intervals_m`。
起点对应任务规范零点，终点定义正方向，长度必须与已绑定任务相符。本版仅支持该坐标系内的直线，
不接受圆弧、展开全局 TF 或隐式坐标变换。测量几何需在输入位姿坐标系中表达并另存测量证据；
不同版本或不同物理参考点的走过区间不混合，状态 `traversed_by_geometry` 保留各自摘要。

`reference_relation={verified,evidence_ref,offset_in_input_m}` 明确位姿原点到输出物理参考点的杆臂。
同一参考点允许有证据的零杆臂；IMU→车体/探头必须提供实际杆臂与输入 orientation_xyzw，
使用当前姿态旋转杆臂。缺失或未验证关系返回未知，不填单位外参。几何和参考关系的 verified 是
外部提供者的可审计断言，回读文件 SHA 不证明测量正确；输出 `accuracy_accepted=false` 始终保留。

先 `mission.bind_target` 人工绑定 task/weld，并附本版 `geometry_ref`。米制请求包含：
`generation,reason,session_id,evidence_ref,geometry_ref,source_kind,source_stamp_ns,replay_cursor_ns,
weld_id,frame_id,input_reference,pose_valid,validity_evidence,association_unambiguous,position_xyz_m`，
跨物理参考点还需要 orientation_xyzw。仅开放 test_injection/historical_replay；synthetic 几何不能
贴上历史实测标签。`validity_evidence` 应描述定位误差/有效性判据，tracking-valid 单独不构成依据。
该入口目前是规范化记录的离线导入，不是自动从 MCAP 提取/同步的实机适配器。

位置为点在焊缝方向的投影，不累计路程；倒退可减小。横向偏移、段外、跳变、源时间倒序、
源时间/到达时间缺口、交叉歧义、错误目标或版本未重新绑定都会阻断连续区间。
每次重新人工绑定也重新建立连续性。暂停/接管/取消/重启使当前值失效，恢复需再次绑定。
只有相邻有效观测才产生走过区间；无效观测后首个有效点只建立锚点，不跨过漏段。
这是采样间受门限约束的线段推断，不能证明采样之间没有绕行；需要实测采样率和运动误差预算验收。

原账本增加 `metric_observations`，保留每次位置、方向、有效原因、原时间、尝试/代次、几何和原记录引用。
有效/待确认/复扫仍使用原账本语义，米制操作从不创建 valid_scan 或批准质量。
两个原任务状态面板显示位置、方向、参考点、来源、版本、无效原因和走过区间，旧状态缺字段兼容。
本版逐请求持久化，有 10000 条操作/观测上限；不是生产高频里程计日志或无界流式接口。

合成向量运行前固定：横向 0.1m、最大时间缺口 0.4s、最大速度 1m/s、跳变量预算 0.01m、
新鲜度 0.5s，依据为 10Hz/0.1m 步进测试条件，不是实测误差或真实行车许可。
运行产物保存该几何/门限 SHA。米制请求往返计时含文件邮箱和 fsync，不能当作算法耗时或稳定循线性能影响。
本轮未重跑原图像性能 A/B；D1 数字仅作为历史引用。

可直接重跑完整隔离 Operations 向量（显式 synthetic，无设备）：

```bash
cd /media/mcap_data/project_east_eleair_refactor
source deploy/env.sh s100p
D2_RUN="$PWD/.runtime/offline/mission-d2-$(date +%Y%m%d_%H%M%S)"
mkdir "$D2_RUN"
(cd packages/inspection_runtime && python3 setup.py build --build-base "$D2_RUN/build")
export MISSION_RUNTIME_PYTHON="$D2_RUN/build/lib"
python3 tools/mission/metric_check.py \
  --preview .runtime/offline/TANK-MISSION-D1-20261113_152132/plan/preview.json \
  --run "$D2_RUN/vector"
# 向量自动取消并停止其子进程；需要中断时 Ctrl+C，finally 只停止它自己创建的进程。
# 可选：新建手动影子服务（下一条 serve 前台运行）。
RUN="$D2_RUN/manual"
python3 tools/mission/execute.py prepare --enable --mode shadow \
  --preview .runtime/offline/TANK-MISSION-D1-20261113_152132/plan/preview.json --run "$RUN"
python3 tools/mission/execute.py serve --enable --run "$RUN"
# 另一终端设置同一个 RUN 后，load/start，再用 --params 提交人工绑定和米制证据。
# 正常停止（仅对仍在运行的该服务调用）：
python3 tools/mission/execute.py cancel --run "$RUN"
python3 tools/mission/execute.py stop --run "$RUN"
unset MISSION_RUNTIME_PYTHON
```

手动服务使用 D1 的 prepare/serve/load/start/pause/resume/cancel/stop，prepare 时显式 shadow；
每次恢复后重新人工绑定几何。回退为停止指定 run、退出实验 overlay，保持默认关闭，不做 Git 清理。
补采准备（只复制要求清单，不启动采集）：

```bash
PREP="$PWD/.runtime/offline/metric-capture-prep-$(date +%Y%m%d_%H%M%S)"
mkdir "$PREP"
cp .runtime/offline/TANK-MISSION-D2-20261113_170705/capture-requirements.json "$PREP/requirements.json"
```

该清单要求同会话位姿/质量和原时间、物理参考点外参、同坐标测量的焊缝零点/方向/端点、
人工身份记录、交叉歧义及独立往返距离检查点；如要探头进度，还需探头外参/状态。
在这些证据取得前不能宣称米制精度验收。历史 visual_config.json 缺失继续登记，未拿当前配置代替。

## D3-A 同会话录制准备（2026-11-13）

结果：**采集准备通过，真实米制验收仍存在阻断**。唯一汇总：
`.runtime/offline/TANK-MISSION-D3-A-20261113_173347/summary.json`。
D2 的 31 份 runs 元数据检查仅限该目录，不能推断其它 S4/S5 目录没有位姿。
本轮没有将其它会话的 LIO、编码器或图像拼成实测数据，没有启动任何硬件或生产控制链路。

复用 `Operations.start/stop`、`WS-*` 会话、`runs/<session>/bag`、原 MCAP writer、run.json 和原子 JSON 保存。
`config/collection/metric_capture.yaml` 是显式选择的新录制方案，全部硬件启动项 false；
原 system/d405 配置、生产安装和功能默认值不变。Operations 只增加可选快照钩子与 recorder 的
QoS/writer/cache 配置覆盖；不含新字段时保持原命令。新配置缓存 1MiB、MCAP chunk 1MiB，
降低短记录强杀时整段滞留缓存的风险；不保证异常终止零丢帧，也不是生产吞吐验收。
正式准备/事件/检查实现在 `inspection_runtime.data.metric_capture`，薄入口为 `tools/data/metric_capture.py`。

### 当前接口与时间含义

|记录项|实际 topic / 类型|源码核对与时间、参考点|
|---|---|---|
|位姿|`/aft_mapped_in_map` / nav_msgs/msg/Odometry|FAST-LIVO2 LIVMapper.cpp：reliable volatile depth10；header 为 last_lio_update_time，map 表达 IMU 状态原点，保留姿态和 covariance|
|LIO 有效性|`/fast_livo2/tracking_valid` / std_msgs/msg/Bool|同源码：reliable transient_local depth1；无 header，只有 recorder 接收时间，不能补造源时间|
|底盘反馈/停止请求|`/duct_robot/telemetry/chassis` / duct_robot_msgs/msg/ChassisTelemetry|duct_stm32_driver_node.cpp：SensorDataQoS；header 为 synchronized_stamp，保留 clock_sync_valid、RTT、漂移及各 STM32 tick；position_rad 为轮轴 rad、velocity_radps 为 rad/s。command_stop 不是物理停止证明|
|控制权|`/duct_robot/driver/control_authority` / duct_robot_msgs/msg/ControlAuthorityState|同驱动：SensorDataQoS；原 header、tick、owner/交还计数，保存反馈，不发送控制权请求|
|循线状态|`/weld_tracking/status` / duct_robot_msgs/msg/WeldTrackingStatus|duct_robot_tracking/node.py：reliable volatile depth10；header 是状态生成时间，image_stamp 是所用图像源时间；command_* 为请求值，不是运动测量|
|图像及内参|`/d405/camera/color/image_raw`、`.../camera_info` / sensor_msgs/msg/Image、CameraInfo|现有 realsense-ros profile_manager/ros_sensor 配置 QoS；本方案以 best_effort 接收，保留源 header/光学 frame 与实际发布端 QoS 快照|
|变换|`/tf`、`/tf_static` / tf2_msgs/msg/TFMessage|动态原 stamp 与静态关系均保存；静态 transient_local。TF 存在不等于标定通过|
|任务/会话|原 `run.json`，`capture/manifest.json`|同一 WS session；开始/结束及 recorder 状态；D2 执行快照可列入 snapshot_files，不伪造任务 ROS topic|
|人工事件|`capture/events/*.json`|操作者、session、来源、wall/monotonic 时间、事件 ID、备注/证据引用；不是同步传感器测量，点击 stationary 不证明物理静止|

消息类型与录制 QoS 明细在 `metric_interfaces.json`、`metric_qos.yaml`。
实际运行会查询并保存 `observed_publishers` 的节点、类型和 offered QoS；本轮保存的是 fixture 发布端。
预检只判断必需话题近期是否收到，不判定位姿精度或质量。
录制程序只创建已列类型的订阅；不会启动 launch、相机、串口、底盘/探头桥，也不发布控制消息。

### 基准文件与最小包

`metric_benchmark.template.json` 保留未知为 null/unverified，不预填单位外参、尺寸或真值。
明确 physical_reference（IMU/车体定义点/探头），几何零点/正方向/端点/frame/version/weld_id，
pose_to_reference 与 pose_to_weld，测量日期、来源、适用配置和不确定度。
独立真值必须包含方法、检查点和对应事件 ID；`calibration_event_ids` 与 `evaluation_event_ids`
分开，禁止用被测 LIO 轨迹自身拟合出的距离作独立验收真值。开始前可分配测量检查点标识，
采集后在**新的审核文件**中关联实际事件 ID，不覆盖已固化快照；原始 check 会如实报告尚未关联。
`verified` 和 SHA 是外部证据断言与完整性检查，不是自动标定验收；check 始终不签发 metric_acceptance。

正式数据包至少保留：

- `run.json`、`recorder.log`、`bag/*.mcap`、正常结束时的 `bag/metadata.yaml`；
- `capture/manifest.json`、`config.json`、`benchmark.json`；
- `capture/snapshots/*`：本次 QoS、writer、接口定义、基准及 snapshot_files 中列出的真实几何/外参/配置/任务快照；
- `capture/events/*.json`：开始/结束、人工绑定、静止、前进、参考点到达、返回事件；
- 新路径生成的回读报告，独立测量原件、物理同步证据、审核事件关联文件及各自 SHA。

快照在 recorder 创建前复制并绑定 SHA；事件与会话关联，采集末尾保存结束事件。
任何必需输入不存在均报告 missing，不生成代替消息。缺探头外参时可准备 IMU/车体参考点评估，
不能把它升级为探头扫查进度。当前仍缺真实标定、同步依据、独立距离和测量误差证据。

### 操作者命令与最小流程（本轮未执行真实采集）

准备不会启动 ROS 节点或设备：

```bash
cd /media/mcap_data/project_east_eleair_refactor
source deploy/env.sh s100p
source /media/mcap_data/robot_chassis_ros2ctrl/install/local_setup.bash
PREP="$PWD/.runtime/offline/metric-capture-prep-$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 tools/data/metric_capture.py prepare --origin real_recording --output "$PREP"
```

编辑 `$PREP/benchmark.json` 写入实测资料。编辑 `$PREP/capture.yaml` 的 snapshot_files，
列出实际采用的标定、几何、D2任务状态和有效配置原文件路径；未知项保留未知。
准备固定的参考段与物理参考点，测量原点、正方向、检查点及坐标关系。
距离、速度、静止时间由场地和已验证能力决定，本方案不写死。

由操作者另行按现有流程准备设备；确认当前 ROS_DOMAIN_ID 与既有发布者一致。
以下命令**只启动录制订阅**，不会替操作者启动设备或运动：

```bash
/usr/bin/python3 tools/data/metric_capture.py record \
  --config "$PREP/capture.yaml" --ready-file "$PREP/ready.json"
```

前台保持运行。另一终端加载相同环境并设置相同 PREP：

```bash
RUN=$(/usr/bin/python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["run"])' "$PREP/ready.json")
# binding.json 由操作者填写 weld_id、geometry_version、evidence_ref，不使用 synthetic 示例冒充实测。
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind target_binding \
  --operator 操作者编号 --note 人工确认指定焊缝 --details "$PREP/binding.json"
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind stationary --operator 操作者编号 --note 起点静止记录
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind forward --operator 操作者编号 --note 开始人工前进段
# 到实测标记处由操作者停稳后记录；details 可记录 reference_id 和原始测量文件引用。
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind reference_arrival --operator 操作者编号 --note 到达实测标记
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind return --operator 操作者编号 --note 开始人工返回段
/usr/bin/python3 tools/data/metric_capture.py event --run "$RUN" --kind stationary --operator 操作者编号 --note 返回参考点后静止记录
```

所有移动由操作者使用已有方式执行；上述事件命令只写文件。完成后在录制前台 **Ctrl+C**，
等待 writer 关闭；不要先停必需消息发布者，否则原停止检查会报告数据中断。

```bash
/usr/bin/python3 tools/data/metric_capture.py check --run "$RUN" --output "$PREP/readback.json"
```

检查会实际逐条 CDR 解码，统计数量、接收/源时间范围、最大间隔、相邻重复/倒序，保存
frame、TF frame 对及字段样例，并检查 snapshot SHA、session 和开始/结束事件。
Bool 无源时间、不同 STM32 字段的不同采样 tick、时钟同步未验证都必须保留限制。
一个 recorder 产生的同会话记录只证明容器关联，不证明各传感器物理同步；相近时间戳不构成同步验收。

### 本轮隔离结果与回退

ROS_DOMAIN_ID=189、ROS_LOCALHOST_ONLY=1，所有测试话题均改为 `/fixture/d3a/*`；
fixture 只创建这些发布器，正式录制程序只订阅并执行 ros2 bag record，未创建硬件驱动/桥。
未使用 robot_session/hardware launch，没有串口参数或硬件网络目的地址。
测试目录不是挂载点，首跑被原存储门禁拒绝；仅 fixture wrapper 模拟 mounted，生产门禁未改。
正常结束、Ctrl+C、强杀 writer、时间异常注入均通过正式 Operations/rosbag2 完成检查。
强杀后小缓存的一轮记录可解码 607 条已落盘前缀，另一轮仍不能直接回读；两者均无正常尾部、结果 incomplete，不承诺强杀可恢复。
原默认缓存的强杀零可解码结果保留。另对副本执行 reindex 成功，原始异常记录没有修改。

完整运行数据和旧回归结果见唯一汇总。历史 visual_config.json 缺失继续单列，未重建或替换。
回退：前台 Ctrl+C 停止这一个录制实例，退出实验 shell，后续继续选择原 system/d405 配置；
不删除记录、不改生产 install、不做 Git reset/clean/stash。仅取得真实数据包后进入 D3-B 误差评估。

## 多区域板端增量（2026-11-17，本地合成影子验证）

本次在 `main` 的已有未提交修改上增量实施，原 B 核心、Operations、生产 OperationsNode、
生产启动脚本和 `execution_offline.json` 的默认关闭状态均保持本轮开始时字节。
唯一审计目录：`.runtime/offline/TANK-MULTIREGION-20261117_204747/`。
`baseline.json` 和 `baseline/` 保存开始时的 HEAD、用户修改清单和相关源文件；未 reset、clean 或 stash。

### 交付范围及协议边界

截至本轮核对，仅发现 11 月 13 日单区正式交付包，尚未取得服务器新的整罐开放／封闭两份计划。
本轮**没有验证正式整罐计划 ID，也没有实现或声称兼容未知的服务器导出封装**。
待交付到达，须按实际导出契约接入正式整罐 ID、区域顺序、子计划 ID 和地图版本，并重跑本文向量。
不把本地编排 ID 当作服务器计划 ID。

新增的 `prepare --synthetic-region-preview` 仅把多个已有 `tank_mission_preview_v1` 文件
排入本机合成测试序列，要求同一份 map/config/progress、独立 region_id、正确区域入口和逐区重算一致。
它是本地试验配置，不是新服务器交换协议；拒绝非 synthetic 地图。状态明确包含
`whole_plan_id=null`、`formal_export_verified=false`、`local-synthetic-*` 编排 ID。
追加文件顺序被本地准入摘要绑定，不能在同一 run 下改变后重新导入；改变计划须新建 run。

仍只实例化一个 `MissionExecutor`，复用原 `_advance`、单区 segment_index、Operations 分发和请求去重。
`mission_regions.py` 只是该执行器事务内的编排辅助，没有第二个执行器、第二个区间账本或网络控制通道。
新增 `mission.shadow_step` 必须同时满足本地合成编排、shadow 模式、当前计划／attempt／generation、
当前段及端点、回读 SHA 的 test_injection 证据与新鲜度；普通 shadow 仍在缺标定／探头／质量时阻断。
这是一条显式合成状态推进路径，不是实机就绪适配器。原 `mission.quality` 的 shadow 禁止条件未放宽。

### 跨区事务与恢复

- 合成段推进只增加 `ledger.pending_reviews`，从不产生 `valid_scan`。
  到达 A 的导出计划出口后，保存进度，进入 `waiting_region_transfer`。
- 原 `mission.confirm_transfer` 在该状态校验编排 ID、A 子计划 ID、运行 attempt_id、generation、
  B 区 region_id／子计划 ID／入口，以及操作者、人工确认、探头净空、缆线确认和证据引用。
  单区原有同名操作的参数和行为不变。
- 转场接受、切换唯一活动区域、B 的启动事件、请求签名一起写入原 `execution.json`，
  使用原 flock、同目录原子替换、文件及目录 fsync。相同请求返回 duplicate；同 ID 不同内容拒绝。
- `ledger.execution_events` 记录区域启动、区域退出、转场接受和影子段完成；这些不是质量区间事件，
  不交给 B 的 `valid_scan` 累计逻辑。原 `ledger.events`、复扫和有效区间含义不变。
- 确认前重启保留 `waiting_region_transfer` 和 A 进度；attempt/generation 更新，旧确认失效。
  确认后重启为 paused；接受事件和 B 启动事件保留，显式 resume 后再次进入 waiting_ready，
  无新鲜本次证据不能推进，且不补发 region_started。
- B 导出子计划不完整／无出口时保留 `region_blocked`，不启动 B 扫描；人工转场不能删除阻断原因。
- 整个影子路径结束为 `shadow_completed`，`inspection_complete=false`；不能把走完路线等同检测完成。

两版现有“采集任务 → 区域任务”只读面板可载入 `status.json`，显示区域顺序、子计划／地图版本、
分区计划覆盖、阻断焊缝／通道、来源区／目标区／应确认入口、attempt/generation 和事件计数。
不在生产页面增加跨区控制按钮，确认继续通过原隔离 Operations 文件邮箱提交。

### 实际验证结果

`synthetic-final/{open,closed}/` 的输入均为本地生成的 synthetic B previews，不是正式服务器文件。

| 场景 | 计划覆盖 | A 启动 | B 启动 | 接受跨区转场 | 本轮真实有效检测新增 |
| --- | --- | --- | --- | --- | --- |
| 通道开放 | 3.0/3.0 m | 1 | 1 | 1 | 0 m |
| B 唯一入口通道封闭 | 1.8/3.0 m | 1 | 0 | 1 | 0 m |

封闭场景 B-weld 的 `[0,1.2]` 保留 `no_feasible_connection_scan_and_safe_exit_in_search`；
通道 B-approach 保留 `connection_not_permitted`。转场接受和重复导入都不改变计划长度或有效区间。
每种场景均实际两次 SIGKILL 自己创建的隔离子进程，并分别在确认前、确认后重新启动；
每种场景有三个不同 PID 和三份 seccomp/source_modules 证明。确认后复用原请求 ID不重复累计。
错误入口、错误计划／编排／子计划、旧 attempt/generation、请求 ID 内容冲突、过期／不可用就绪证据均拒绝。

独立构建位于本审计目录 `build/lib`；最终进程的 isolation 记录确认从该目录加载执行器和编排辅助。
`isolation-audit.json` 核对保护文件未变、所有本轮任务进程已停。网络、exec、ioctl 的内核拒绝与设备访问
审计测试也实际运行。未调用生产底盘、探头或视觉联动出口，未重启生产会话，未修改生产 install。
`regression-single-final/` 重跑原单区 load/start/pause/resume/cancel/stop 和真实进程强杀恢复。
页面测试读取上述实际快照，比较两版 Firefox DOM 的开放／封闭覆盖、入口和重启账本状态。
各阶段首轮及最终日志均保留在本审计目录，没有覆盖失败记录。

### 重跑命令及人工操作

完整向量会生成新的 A/B 单区契约样例，通过原 Operations 顺序执行，实际强杀／重启自己创建的任务进程，
最后停止全部自有子进程。只需已有 Python 环境，不安装或升级依赖：

```bash
cd /media/mcap_data/project_east_eleair_refactor
source deploy/env.sh s100p
MULTI_RUN="$PWD/.runtime/offline/multi-shadow-$(date +%Y%m%d_%H%M%S)"
python3 tools/mission/multiregion_check.py --local-fixtures --run "$MULTI_RUN"
# 汇总：$MULTI_RUN/summary.json
# 实际请求及参数：$MULTI_RUN/{open,closed}/commands.json
# 重启前后面板快照：$MULTI_RUN/{open,closed}/*-status.json
```

手动导入已有合成 A/B previews 并运行（不得把正式整罐封装直接传给此合成选项）：

```bash
INPUT="$PWD/.runtime/offline/TANK-MULTIREGION-20261117_204747/synthetic-final/open/inputs"
RUN="$PWD/.runtime/offline/multi-manual-$(date +%Y%m%d_%H%M%S)"
python3 tools/mission/execute.py prepare --enable --mode shadow --run "$RUN" \
  --preview "$INPUT/R-SYN-A.json" --synthetic-region-preview "$INPUT/R-SYN-B.json"
python3 tools/mission/execute.py serve --enable --run "$RUN"
# 另一个终端设置完全相同的 RUN：
python3 tools/mission/execute.py load --run "$RUN"
python3 tools/mission/execute.py start --run "$RUN"
python3 tools/mission/execute.py status --run "$RUN"
```

本地合成段通过 `shadow_step --params` 推进，参数及新鲜证据生成示例在
`tools/mission/multiregion_check.py::step`。旧 commands.json 内就绪证据会过期，不能原样重放冒充新观测。
到达 waiting_region_transfer 后，从当前 `status` 响应生成并人工核对确认文件：

```bash
python3 tools/mission/execute.py status --run "$RUN" > "$RUN/current-response.json"
export RUN
python3 - <<'PY'
import hashlib,json,os
from pathlib import Path
run=Path(os.environ['RUN'])
s=json.loads((run/'current-response.json').read_text())['payload']['mission']
assert s['status']=='waiting_region_transfer'
t=s['region_sequence']['pending_transfer']
p=dict(sequence_id=s['region_sequence']['sequence_id'],plan_id=s['plan_id'],
       attempt_id=s['attempt_id'],generation=s['generation'],node=t['target_entry'],
       target_region=t['to_region'],target_plan_id=t['target_plan_id'],
       operator_id='synthetic-manual-operator',human_confirmed=True,cable_clear=True,probe_clear=True)
record=run/'records'/'manual-transfer.json'
record.write_text(json.dumps(dict(origin='synthetic_fixture',confirmation=p)))
p['evidence_ref']=dict(source_ref=record.name,sha256=hashlib.sha256(record.read_bytes()).hexdigest())
(run/'confirm-transfer.json').write_text(json.dumps(p))
print(t)
PY
# 核对打印的来源区域、目标区域及入口后提交：
python3 tools/mission/execute.py confirm_transfer --run "$RUN" \
  --params "$RUN/confirm-transfer.json" --request-id transfer-A-B-current-attempt
```

未知结果时保留同一 request-id 和原参数重试；若已接受，响应 duplicate 且不再次启动 B。
确认前重启后，旧 attempt/generation 已失效，需要重新读取状态、重新核对并使用新的请求 ID。
确认后重启不要重做转场；读取状态，按当前 B 入口执行恢复并重新提供本次就绪证据：

```bash
# 仅在停止了该 RUN 的旧 serve 后，在原 RUN 重新运行：
python3 tools/mission/execute.py serve --enable --run "$RUN"
# 另一终端：确认前重启应仍 waiting_region_transfer；确认后应 paused。
python3 tools/mission/execute.py status --run "$RUN"
printf '%s\n' '{"confirmed_start_node":"B-entry"}' > "$RUN/resume.json"
python3 tools/mission/execute.py resume --run "$RUN" --params "$RUN/resume.json"
# 后续 shadow_step 需要新的本次就绪证据，不能复用重启前证据。
python3 tools/mission/execute.py pause --run "$RUN"
python3 tools/mission/execute.py cancel --run "$RUN"
python3 tools/mission/execute.py stop --run "$RUN"
```

阻断场景不能靠 resume／confirm_transfer 解除通道限制。上述 B-entry 仅适用于这份合成样例，
不能假作正式计划或实测入口。Ctrl+C 只结束当前前台隔离 serve；自动强杀验证只操作向量自己的 Popen。
所有逐步操作均记录在原 execution.json，不覆盖已有数据。回退只需 stop 指定 RUN、退出实验 overlay，
保留默认关闭；正式导出兼容、真实转场就绪和真实有效检测仍未验证。

## 正式整罐导出的跨端影子验收（2026-11-17）

本节替代上一节“尚未取得正式导出”的当前状态，历史本地夹具证据保留。
唯一汇总：`.runtime/offline/TANK-WHOLE-SHADOW-20261117_211652/summary.json`。
实际读取交付原件 `.runtime/offline/tank-whole-inputs-20261117/{open,closed}/plan.json`；
整罐计划及所引用的地图、配置、独立子计划与 preview 均回读原文件，未重新生成交付输入。

| 场景 | 整罐计划 ID | 原文件 SHA256 | 计划覆盖 | A/B 启动 | 转场接受 | 有效检测新增 |
| --- | --- | --- | --- | --- | --- | --- |
| open | twm-99d6d0c9f5d009c3c7389944 | 2d2a977a763459320bfd32a51cc3016f4c670fcf6f673418dfcda7eee1691285 | 3.0/3.0 m | 1/1 | 1 | 0 m |
| closed | twm-7ad38dd838c4d36f8de062b6 | b854dd8ca976c19b01870575ebe2746289bf3b9fea041405b9a5f73ca1bd3e35 | 1.8/3.0 m | 1/0 | 1 | 0 m |

两份正式导出仍为 `synthetic_fixture`，不能据此宣称真实几何、转场或检测质量验收。
顺序均为 A→B，地图分别为 `synthetic-whole-1.0-open/closed`，
人工转场端点 A-exit `[5.8,4,0]` → B-entry `[10,1,1.5707963267948966]`。
整罐 ID 依据交付清单及原字节 SHA 核验；所有内嵌子计划由原 B 单区核心重算逐字段比较。
本机不含服务器整罐规划器，不声称重新推导了整罐 ID 的生成算法。

新增 `mission_whole.py` 只适配交付封装；`prepare --whole-plan` 与原 preview 选项互斥，
仅允许 shadow。原件路径、文件 SHA 和整罐 ID 写入 `whole_export.json`，整体摘要绑定 admission，
载入原 `execution.json` 并随状态提供 `region_sequence.input_provenance`。
load/start/resume/转场及影子推进重新回读交付原件，内容变化拒绝在同一 run 继续。
`multiregion_check.py` 现在要求显式 `--open-plan/--closed-plan`；
仅显式 `--local-fixtures` 才生成旧本地样例，避免把夹具结果冒充正式交付验收。
执行仍复用 MissionExecutor、Operations、原区间账本及 seccomp 隔离，未创建第二套执行器或质量账本。

每个场景独立 run，均实际执行两次 SIGKILL，保存完整重启状态和 execution/ledger 快照：
`formal/{open,closed}/{before-confirm,restart-before-confirm,after-confirm,restart-after-confirm}-status.json`
及同名 `*-checkpoint.json`。确认前重启仍等待转场，旧 attempt/generation 无效；
确认后接受事件和账本逐字段保留，开放恢复为 paused，经 resume 和新鲜就绪证据后推进；
封闭维持 region_blocked，重新 load 核验仍阻断。重复请求和错误入口不增加区域启动事件。

封闭阻断的原始字段：`closed/map.json` 中 `connections[edge_id=B-only-access].permitted=false`；
`closed/plan.json#region_plans[1].tasks[0].blocking_reasons` 为
`no_feasible_connection_scan_and_safe_exit_in_search`，`remaining_intervals_m=[[0,1.2]]`；
对应 `edge_validation` 原因为 `connection_not_permitted`。
账本 `execution.json#/ledger/plan_blockers/B-L` 保留阻断区间及原因。
人工到达 B 入口、重复导入和重启均不清除它。两版现有只读面板的真实 Firefox 测试通过，
20 份实际 DOM 文本保存在 `browser/`，包含转场接受后及重启后的 1.2 m 阻断。

129 项原核心/单区执行/Operations/证据/米制/隔离及新增导入检查通过；两版面板测试通过。
原单区 shadow 的 load/start/SIGKILL/restart/resume/pause/cancel/stop 独立进程回归见 `single-shadow/`。
另保留原 `process_check.py` 自带的隔离 mock 质量账本回归 `single-restart/`，其中合成有效区间
只用于验证旧接口保留与 0.09 m 重叠恢复，不计入两份整罐 shadow 的有效检测结果。
首轮面板测试受外层沙箱禁止 socket 阻断，日志 `browser.log` 保留；权限环境更新后，
使用仅本机测试 WebSocket 和无头 Firefox 的 `browser-final.log` 两项通过。

正式双场景复跑（新 run；自动停止本轮自有进程）：

```bash
cd /media/mcap_data/project_east_eleair_refactor
unset MISSION_RUNTIME_PYTHON
python3 tools/mission/multiregion_check.py \
  --open-plan .runtime/offline/tank-whole-inputs-20261117/open/plan.json \
  --closed-plan .runtime/offline/tank-whole-inputs-20261117/closed/plan.json \
  --run ".runtime/offline/tank-whole-shadow-$(date +%Y%m%d_%H%M%S)"
```

更多回归命令保存在本轮 `rerun.sh`。原生产 Operations/OperationsNode、B 核心和默认关闭配置
与开始时哈希一致；工作区已有修改保留，生产安装与硬件控制链未启动或改动。
