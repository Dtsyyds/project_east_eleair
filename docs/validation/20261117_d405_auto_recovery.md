# D405 断流自动恢复

目标：允许短时图像缺失，在不新增设备占用者、不重启其他传感器的情况下，自动恢复 Color/Depth，保留正在进行的采集任务。

## 实现

- `hardware_pipeline.launch.py` 的 `d405_auto_recovery` 默认 true；只在 D405 启动组应用守护进程，其他节点不会被包装。
- 正常首次启动保持原参数。任意一路连续3秒无有效且时间递增的 Image，或启动30秒仍未得到双路有效图像，进入恢复。
- 只结束守护进程自己的驱动子进程：SIGINT等待5秒、SIGTERM等待2秒、SIGKILL等待2秒。旧进程未退出时拒绝新开实例。
- 恢复启动追加 `initial_reset:=true`，由驱动对已选中的D405执行SDK hardware_reset；不复位USB控制器/Hub，不影响其他串口。
- 失败重试间隔2、4、8、16、30秒，之后维持30秒；连续正常60秒后清除退避计数。两路各收到至少15个有效帧才标记running。
- 独立守护锁覆盖配置允许的每个序列号；保留C++驱动原有设备锁。若另一个驱动已占用，不杀死它、不执行复位。
- 子驱动设置Linux父进程死亡信号；即使守护进程被异常杀死，也不会留下持有USB的活子进程。
- `/d405/recovery/status` 提供 `d405_recovery_v1` JSON，包含state、reason、generation、recovery_attempts、serials、双路帧计数和最近帧年龄。文件状态和事件写到 `.runtime/<platform>/d405_recovery/status.json` 与 `events.jsonl`。

## 任务连续性

Operations订阅守护心跳。正在录制时，只有D405话题缺失且守护状态新鲜、正在运行/重试，才保留同一个任务及MCAP记录进程；双路恢复确认后继续原任务。`stream_interruptions`记录缺口开始、结束、持续时间、是否恢复，`data_continuity=gaps`明确标识本次存在缺口，不补造数据。

`stream_interruptions.duration_seconds`从任务检测到数据过期起算，到恢复确认结束；不包含报警前的过期判定等待。精确帧间缺口须回读MCAP的Image时间戳计算。`complete=true`表示记录正常封存并通过文件检查，不代表数据无缺口。

守护进程失联、被停止、另一个进程占用设备、其他必需设备失联或磁盘故障仍触发原有停止规则。`continue_task_during_d405_recovery: false`可恢复D405断流即停采策略。关闭整机时父会话给予相机后台130秒收尾预算，避免原12秒预算把正在释放设备的后台提前杀死。

本次不自动启用底盘运动；视觉数据失效期间的控制门控仍须遵守原任务控制状态。

## 已完成验证

- 57项时钟/流状态、真实ROS Image序列化、所有权、关闭升级、任务缺口续采和会话关闭测试通过。
- 隔离ROS域188模拟：Color持续发布、Depth单独停流；守护检测并重启到generation=2，双路各15帧确认后进入running；正常停止不留活驱动。
- 同一隔离验证中强制结束守护进程，子驱动随父进程死亡而终止，未遗留活设备进程。
- inspection_bringup和inspection_operations已构建安装；启动参数可见默认开启的d405_auto_recovery。
- bringup视觉配置契约检查另有5项通过。

## 真实设备卡死恢复与原任务续采

2026-11-17 17:47，依据用户此前允许整机会话正常停止并重新启动的授权，确认底盘静止、视觉跟踪未启用后，正常停止旧会话并等待录制收尾，再用原命令 `bash system/run_robot.sh --real` 启动已安装的新版本。新会话PID 82882，日志 `.runtime/s100p/robot_sessions/20261117_174712/`；本次未发送运动命令。

17:49:31对守护进程自己的真实D405子进程83411发送SIGSTOP，主动模拟驱动卡死。这是故障注入，不能计为自发USB故障。守护在约3秒后检测到双路停流，升级关闭并回收旧进程，启动新子进程84164并执行指定相机的SDK复位。约22.3秒达到守护的双路15帧确认条件，约23.3秒达到独立观察器双路至少30帧的测试通过条件。

验证任务 `WS-20261117_174925-2254d1a7` 使用实际Operations实现，必需话题限定为D405 Color/Depth。故障前后任务编号和MCAP记录进程84086均未变化，恢复后继续记录10秒并正常封存。它验证了D405采集任务续采，没有执行底盘运动任务。

| 检查项 | 结果 |
| --- | --- |
| MCAP记录帧数 | Color 211，Depth 221；恢复状态75条 |
| 回读图像时间戳 | 两路均无重复、无倒退 |
| 最大实际源帧间隔 | Color 20.991秒，Depth 20.257秒 |
| 任务中断记录 | 17:49:34–17:49:53，19.292秒，recovered=true |
| 文件封存 | writer_closed=true，mcap_valid=true，data_continuity=gaps |
| 恢复后的正常观察 | 至17:58:15连续约501秒，Color7526/Depth7537帧；generation仍为2，无新增恢复尝试 |

证据目录：`.runtime/s100p/validation/20261117_d405_recovery/`，其中 `real_recovery_result.json` 为真实测试结果，`mcap_recovery_audit.json` 为逐帧回读结果，`post_recovery_observation.json` 为恢复后观察快照。原始数据在 `/media/mcap_data/runs/WS-20261117_174925-2254d1a7/`。系统继续运行，验证用记录进程已停止。

本次通过的是卡死后自动恢复及原采集任务续采，尚未证明此前自发USB传输故障已消除，也不是30分钟无中断稳定性验收。自动重试不能保证物理断电、永久硬件损坏或持续USB控制器故障下必然恢复；只有实际观测到双路重新出帧才报告恢复成功。
