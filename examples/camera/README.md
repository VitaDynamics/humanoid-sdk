# 原始 NV12 图像订阅示例

`raw_nv12_subscriber.py` 订阅 `humanoid_camera_v2` 发布的 `foxglove.RawImage`（`encoding="nv12"`）
topic（默认 `/image_front_raw/nv12_960_768`），通过 `memoryview` 零拷贝访问 FlatBuffers 载荷，
实时打印帧率、帧间隔与时间戳差值，并支持按需将原始帧保存为紧密打包的 `.nv12` 文件。

依赖 SDK 配套的 `aorta-sdk`、`aorta-msgs` 和 `flatbuffers`，无需 NumPy 或 OpenCV。
此组例程从 SDK `1.0.2 RC2` bundle 起提供（`1.0.2 RC1` / `1.0.1 RC3` bundle 不包含本组例程）。

## 运行方式

### S100 本机运行（推荐，自动走 Aorta SHM）

```bash
source /app/script/env.sh
source venv/bin/activate
python examples/camera/raw_nv12_subscriber.py --duration 10
```

保存前 30 帧原始 NV12 供离线查看（如 `ffplay -f rawvideo -pixel_format nv12 -video_size 960x768 front.nv12`）：

```bash
python examples/camera/raw_nv12_subscriber.py --max-frames 30 --output front.nv12
```

### 外部 PC 运行（走局域网 Zenoh）

```bash
export ZENOH_SESSION_CONFIG_URI="$HOME/.config/vita/pc_session_peer.json5"
export AORTA_GROUP=default
python examples/camera/raw_nv12_subscriber.py --duration 10
```

> 注意：`960×768` NV12 @ 30 fps 原始带宽约 `31.6 MB/s`（`~253 Mbps`），外部 PC 建议使用千兆有线网络；Wi-Fi 场景易丢帧。

## 图像与时基说明

- **像素布局**：标准 NV12，前 `width × height` 字节为 Y 平面，后 `width × (height / 2)` 字节为交错 UV 平面；`960×768` 单帧为 `1,105,920` 字节。
- **朝向**：直接来自 S100 PYM 输出，**未做旋转**（A 样 `front` H.265 的 180° 旋转由 VPU 编码器完成，原始 NV12 保持传感器原始朝向）。
- **时基区别**：Aorta SHM `/image_front_raw/nv12_960_768` 消息中的 `timestamp` 为经 VIN 硬件 Frame Start 转换到 Vita 统一时基的壁钟/对齐时间戳；若下游需要未经转换的原始硬件 `CLOCK_MONOTONIC` 纳秒时间戳，请使用下方的 `hb_mem` 零拷贝旁路（`vin_fs_monotonic_ns`）。
- **QoS**：使用与发布端一致的 `SensorData`（尽力交付）；无订阅者时发布端会自动跳过拷贝与发布。

---

# `hb_mem` 零拷贝 NV12 IPC 订阅示例（S100 本机）

`hbmem_nv12_subscriber.py` 直连 `humanoid_camera_v2` 的 Unix Domain `SOCK_SEQPACKET`
旁路（默认 `/tmp/vita_humanoid_camera_front_nv12_960_768.sock`），零拷贝接收
`hb_mem_graphic_buf_t` 共享句柄（`share_id[]`、几何与步长、`phys_addr[]`）以及
**原始 VIN 硬件 FS `CLOCK_MONOTONIC` 纳秒时间戳**（`vin_fs_monotonic_ns`），
并在每帧消费后回传 `HbMemReleaseAck` 归还硬件 PYM lease。

> 调用 `libhbmem.so.1` 的 `hb_mem_import_graph_buf()` 时，需同时把 IPC 帧消息中的
> `share_id[]`、`phys_addr[]`、`size[]`、`offset[]` 与几何/步长字段填入输入结构体
> （`hb_mem_import_graph_buf` 在 S100 上会校验输入 `phys_addr[]`，仅填 `share_id[]`
> 会返回 `-16777214`）。示例中的 `HbMemClient` 已自动完成该填充。

## 运行方式

仅接收共享句柄元数据与时间戳校验（无需额外依赖，纯 Python 标准库）：

```bash
python3 examples/camera/hbmem_nv12_subscriber.py --duration 10
```

在 S100 本机通过 `libhbmem.so.1` 执行 `hb_mem_import_graph_buf()` 零拷贝映射，并保存首帧 NV12：

```bash
source /app/script/env.sh
python3 examples/camera/hbmem_nv12_subscriber.py --import-hbmem --max-frames 30 --dump first_hbmem.nv12
```
