# Cyber 运行时指标

Cyber 自带一套按 channel 统计的运行时指标（`cyber/metrics`），默认关闭，关闭时热路径上只有一次空指针判断。

## 开启

启动进程前设置环境变量，`cyber::Init` 时生效：

```bash
export CYBER_METRICS_MODE=basic          # off（默认）| basic | detailed
export CYBER_METRICS_EXPORT_DIR=/apollo/dumps/metrics   # 可选
mainboard -d modules/e2e/dag/e2e.dag -p e2e
```

- 每个进程每秒重写一次 `<目录>/<dag 名或程序名>.<pid>.json`，退出时再写一次。
- 默认目录是 `${APOLLO_ENV_WORKROOT:-/apollo}/dumps/metrics`。目录必须属于当前用户且权限为 0700，Init 会自动创建并收紧权限；不满足时只打 WARN，不影响进程运行。
- 指标只登记在开启之后创建的 Reader/Writer 上，运行中途无法打开。

## 查看

```bash
cyber_metrics                         # 读默认目录下所有进程的快照
cyber_metrics /path/to/dir -c camera  # 只看名字里含 camera 的行
cyber_metrics --json                  # 原始 JSON
```

每行的延迟列（毫秒，当前直方图窗口的 p50/p99/max，窗口长度在 JSON 的 `window_seconds`，目前是 60 s）含义。发布/接收频率的分母是这段时间里实际有样本的秒数（`rate_elapsed_seconds`），最长不超过 `rate_window_seconds`（60 s），不是把不足一分钟的计数也除以 60：

| kind | 延迟含义 | rate/count 列 |
|---|---|---|
| writer | `Write()`/`Publish()` 调用耗时（含序列化、写 shm） | 发布频率 Hz |
| receiver | 发送端 `send_time` 到本进程分发的时间（传输延迟） | 接收频率 Hz |
| consumer | 回调或 `Proc()` 执行耗时 | 回调次数 |
| task | 协程从就绪到被调度的时间 | 调度次数 |

`drops` 是 reader 队列满时丢掉的消息数（`OVERWRITE` 策略丢最旧的，`DROP` 策略丢新来的）。跨主机时 receiver 延迟包含两端时钟差。

## 与 arena 共享内存的关系

`cyber.pb.conf` 里的 `arena_shm_conf` 只对不含 string/bytes 字段的消息类型生效。protobuf 3.14 在 arena 上分配的长字符串仍落在发送进程的堆上，接收进程会读到无效指针并崩溃；含这类字段的类型（例如 `drivers::Image`、`CompressedImage`）会打一条 WARN 并自动走普通序列化 shm。

这类大消息要省掉发送端的拷贝，用 `Writer::Loan` / `Writer::Publish(LoanedMessage&&)`：借一块普通 shm block，自己把序列化后的字节写进去再发布。`camera_jpeg_to_bgr` 就是这样把 JPEG 直接解码进 block 的（`image_wire.h` 先写小字段和 `data` 的 tag/长度，像素紧跟其后）。接收端仍然会解析成 protobuf，这一次拷贝还在。
