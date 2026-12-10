# 调度与亲和性调优记录

本文记录在 e2e 回放链路上做调度调优的方法、数据和结论。结论只对当时那台机器有效，方法可以复用。

## 配置从哪来

`mainboard -p <group>` 启动时，`SchedulerClassic`/`SchedulerChoreography` 会先找 `$CYBER_PATH/conf/<group>.conf`：

- 找到：只用这个文件的 `scheduler_conf`，`cyber.pb.conf` 里的 `scheduler_conf` 被忽略（传输、run_mode 等仍来自 `cyber.pb.conf`）。
- 找不到：用 `cyber.pb.conf` 里的 `scheduler_conf`，即 `default_proc_num: 16` 个不绑核的 processor 线程。

参考配置：[example_e2e_sched.conf](../conf/example_e2e_sched.conf)、[example_jpeg_bgr_sched.conf](../conf/example_jpeg_bgr_sched.conf)。复制成 `cyber/conf/e2e.conf` / `cyber/conf/jpeg_bgr.conf` 即生效，删除即恢复默认。

`1to1` 亲和性只在 cpuset 数量不少于 `processor_num` 时才全部绑上，多出来的线程不绑；`range` 是整个 cpuset 共享。`ProcessLevelResourceControl` 只对主线程生效，之后创建的线程继承它。

## 实验方法

- 数据：DKIT 记录 53（约 31 s，6 路相机 10 Hz），1x 回放。
- 进程：`jpeg_bgr`（解码）+ `e2e`（VAD），都在 `CYBER_DOMAIN_ID=181` 上。
- 指标：`CYBER_METRICS_MODE=basic` 的快照（见 [运行时指标](cyber_runtime_metrics_cn.md)），加上 e2e 自己的 `perf.log`（`total_ms`、`cam_skew_ms`）。
- 每档都跑两次，比较 p50/p99；p99 只有约 280 个样本，所以几毫秒的差别不算数。

| 方案 | e2e 相机回调 p50/p99 | e2e 图像传输 p99 | 解码回调 p50/p99 | 结论 |
|---|---|---|---|---|
| 默认（16 线程、不绑核） | 33.1/45.8、33.9/40.3 | 7.8、2.7 | 20.1/42.0、20.1/46.7 | 基准 |
| 6 线程、不绑核 | 33.1/38.4、34.6/51.1 | 3.2、8.5 | 19.7/43.9、23.9/43.9 | 与基准同量级 |
| 绑核（e2e 4 核、解码 5 核，`shm_disp` 独占 1 核） | 38.5/56.9 | 12.2 | 23.9/72.2 | 明显变差 |
| 绑核（e2e 0-2、解码 3-6，各带 HT 兄弟） | 34.6/48.9 | 13.9 | 21.5/42.0 | 变差 |

同一台机器上还有别的负载（Carla、模型导出脚本等，load average 7-11）。绑核后线程不能迁到空闲核，反而更容易和外部负载抢同一颗核，`shm_disp` 和 `async_log` 绑到同一个核也加重了串行。线程数从 16 降到 6 没有坏处也没有可测的收益。

**e2e 的 32.6 ms 一帧里，25 ms 是等 GPU 推理（`detail_gpu_wait`），CPU 预处理只有约 4 ms（resize 3.7 ms）**。所以调度不是 e2e 帧时间的瓶颈，默认配置就够，除非机器是独占的、核是确定空闲的。

## 顺带发现的相机同步问题

调优过程中 `cam_skew_ms` 在五组实验里完全一致（p50 89.1-89.2 ms，p99 ~142 ms），说明它和调度无关。

- 记录本身是同步的：同一时刻 6 路相机的 `measurement_time` 与后视相差 p50 ≤13 ms、p99 ≤60 ms。
- 但记录里各相机的写入时间（也就是主机收到时间）比拍摄时间晚约 69 ms，且各相机之间不一致：同一时刻的 6 帧到达间隔 p50 64 ms、p99 119 ms，56% 的帧超过 60 ms。六路 JPEG 解码（独立进程、~20 ms/帧）又把这个散开保持在 50~100 ms。
- e2e 以 `/apollo/sensor/camera/rear/image` 回调为触发，其余 5 路取"触发时刻的最新帧"。触发时其余相机大多还落后 40~70 ms，于是最差相机 p50 偏离 89 ms（约一帧）、p99 144 ms。

`modules/e2e` 里为此加了开关（默认关，见 `e2e_config.pb.txt` 的"六路相机等齐再处理"段）：

- `camera_history_depth`（默认 3）：每路 reader 保留 3 帧，e2e 从中挑与触发帧最接近的一帧。深度 1 就是旧的"只用最新帧"。
- `enable_camera_sync_wait`：挑完仍超出 `camera_sync_tolerance_ms` 就轮询等待，最多 `camera_sync_wait_timeout_ms`；等待不是单调的（相机越过触发时刻后会取到下一帧），所以每轮都保留最好的一次结果，偏差一开始变大就提前结束。

DKIT 记录 53 实测（e2e `cam_skew_ms` 与 `total_ms`，各 273 帧左右）：

| 配置 | 最差相机偏差 p50/p90/p99 (ms) | 单帧耗时 p50/p90 (ms) | 六路实际 \|dt\| 均值 |
|---|---|---|---|
| 关闭（默认，深度 3 或 1 无差别） | 89 / 113 / 144 | 35 / 38 | 48~58 ms |
| 打开，tolerance 15 / timeout 60 | 46 / 58 / 80 | 95 / 97 | — |
| 打开，tolerance 60 / timeout 120 | 46 / 56 / 72 | 63 / 116 | 22~29 ms |

要点：

- 等待能把最差相机从"约一帧"压到"约半帧"，但压不到 ±15 ms：六路解码完成时间本身差 ~50 ms，要再齐就得等超过一个帧周期（100 ms），e2e 会掉帧。tolerance 15 的配置只是在空等。
- 历史深度只在打开等待时有用（不等待时最新帧总是最接近触发帧的那一帧）；深度 3 会让每路多驻留约两帧 BGR（1920x1080x3 ≈ 6 MB），六路合计 ~110 MB 内存。
- timeout 必须小于一个帧周期。旧实现（不保留最好一轮）在 timeout 120 时会掉到 2~3 Hz 且偏差反而涨到 124 ms，正是"相机已经越过触发时刻"的表现。

