# Unitree L2 UDP time probe

独立测量雷达原始 UDP 时间戳与主机时钟的关系。工具不修改 ROS/ROS2
时间戳策略，不切换串口模式，不重启雷达，也不依赖 `usbmon`。

## 测量边界

```text
雷达报文设备时间
  -> UDP
  -> Linux kernel RX 软件时间戳
  -> recvmsg()
  -> 协议解析完成
```

`apparent_gap = kernel RX realtime - lidar event time`。它仍包含雷达内部
组包和一程传输时间，不等于可完全分离的纯时钟偏差。频率拟合使用
`CLOCK_MONOTONIC_RAW`，UTC 偏差使用 `CLOCK_REALTIME`。

当前 `enP8p1s0` 没有 PHC，因此 TX/RX 均为 Linux 软件时间戳。

## 构建与测试

```bash
cmake -S unitree_lidar_sdk/tools/lidar_time_probe \
      -B build/lidar_time_probe
cmake --build build/lidar_time_probe -j
ctest --test-dir build/lidar_time_probe --output-on-failure
```

## 被动 UDP 测量

```bash
build/lidar_time_probe/unilidar_time_probe capture \
  --transport udp \
  --lidar-ip 192.168.1.62 --lidar-port 6101 \
  --local-ip 192.168.1.2 --local-port 6201 \
  --duration 60 --output /tmp/lidar-udp-baseline

python3 unitree_lidar_sdk/tools/lidar_time_probe/analyze.py \
  /tmp/lidar-udp-baseline
```

被动模式不会向雷达发送控制报文。

## 同一 socket 内主动测量

以下命令会修改雷达硬件时间，因此必须显式提供安全开关：

```bash
build/lidar_time_probe/unilidar_time_probe capture \
  --transport udp --duration 25 \
  --sync-at 2,14 --allow-device-time-change \
  --output /tmp/lidar-udp-sync
```

`--sync-at` 使用相对捕获开始时间（秒），可指定多个递增值。工具在持续接收
数据的同一 UDP socket 上发送 type 106，并从 error queue 获取 kernel TX
软件时间戳。

厂商 latency 命令可在同一捕获中发送：

```bash
build/lidar_time_probe/unilidar_time_probe capture \
  --transport udp --duration 8 \
  --latency-at 2,3,4,5,6 \
  --output /tmp/lidar-udp-latency
```

请求使用 type 2000、command 6。响应字段在完成线协议验证前仅称为
`vendor_reported_delay`，不自动解释为一程延迟。

## 完整 UDP 实验

查看将执行的边界和时长：

```bash
python3 unitree_lidar_sdk/tools/lidar_time_probe/run_experiment.py \
  --probe "$PWD/build/lidar_time_probe/unilidar_time_probe" \
  --output "$PWD/build/evidence/lidar-time"
```

实际执行：

```bash
python3 unitree_lidar_sdk/tools/lidar_time_probe/run_experiment.py \
  --probe "$PWD/build/lidar_time_probe/unilidar_time_probe" \
  --output "$PWD/build/evidence/lidar-time" \
  --execute
```

默认流程包括 60 秒被动基线、5 次同步、20 次 latency 请求，以及最终同步
后的 30 分钟漂移记录。它不会修改工作模式、IP、端口或电机状态。

没有 tcpdump 权限时可显式使用 `--skip-pcap`；逐帧 CSV 和
`udp_datagrams.bin` 仍会生成。

## 线协议与输出

帧头为 `55 aa 05 0a`，所有整数为小端。实机帧长为：

- IMU：80 字节；
- 3D 点云：1044 字节；
- 时间同步控制帧：32 字节。

SDK 头文件中的 156/1036 字节是与实际 C++ 结构不一致的旧注释。序号为
10 bit，`1023 -> 0` 是正常回卷。

每个捕获目录包含：

- `packets.csv`：设备时间、kernel RX、应用和解析时间；
- `control_events.csv`：同步/latency 的发送、kernel TX 和首个同步后帧；
- `clock_map.csv`：realtime、monotonic raw、boottime 映射；
- `udp_datagrams.bin`：`uint64 kernel_rx_ns + uint32 length + payload`；
- `summary.json`、`report.md`：时钟倍率、偏差、丢包和延迟统计。

判定标准：

- `|device_per_host - 1| < 100 ppm`：`NORMAL_CLOCK`；
- `|device_per_host - 0.5| < 1000 ppm`：`HALF_RATE_CLOCK`；
- 其他非单位速率：`NON_UNIT_RATE_CLOCK`。
