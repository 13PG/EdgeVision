# 项目讲解

EdgeVision 把 UVC 人员识别和 MPU6050 倾斜识别做成两个独立的风险来源。开发板断开网络时，本地仍可识别、触发声光并写入事件。远程接入使用 SSH 转发，HTTP 和 RTSP 都监听开发板回环地址。

```mermaid
flowchart LR
    Cam[USB 摄像头] --> V4[V4L2 采集与最新帧]
    V4 --> NN[OpenCV 预处理与 RKNN 推理]
    Imu[MPU6050 驱动与 IIO] --> Tilt[相对开机姿态的角度与滞回]
    NN --> Roi[警戒区与驻留判断]
    Roi --> Alarm[人员与倾斜告警状态机]
    Tilt --> Alarm
    Config[AT24C02 配置] --> Alarm
    Alarm --> GPIO[LED 和蜂鸣器]
    Alarm --> Disk[eMMC JSONL 事件和 JPEG 截图]
    NN --> Preview[标注画面]
    Preview --> MJPEG[HTTP MJPEG]
    Preview --> MPP[NV12 直送 MPP H.264]
    MPP --> RTSP[RTSP over TCP]
    Disk --> API[HTTP 状态和历史事件]
    API --> Mac[Mac SSH 转发与查看]
    MJPEG --> Mac
    RTSP --> Mac
    Mac -->|带令牌的确认| Alarm
```

## 采集与决策

摄像头采集工作线程保留最新一帧；推理跟不上时跳过旧帧。RKNN 从图像输出人员检测框，监控用检测框底边中心判定是否进警戒区。人员持续在区内约 0.5 秒触发，持续离开约 1 秒解除。

IMU 静置约 1 秒建立开机参考向量，允许倾斜安装。基准保存于 `/run/edgevision/imu-reference` 并校验 boot ID；同一次开机服务重启会读取该基准，整机重新上电后重新采集。相对倾角连续超过 15° 约 0.5 秒触发，低于 8° 约 1 秒解除。重力方向用于俯仰与横滚判断。

两个来源各有自己的事件 ID 和状态。确认后风险仍在，LED 保持亮；目前没有未确认的来源时蜂鸣器关闭。每个来源解除后分别记录，所有风险解除后两路都关闭。

## 存储与网络

- AT24C02 的 `0x00` 保留旧蜂鸣器配置，`0x40` 和 `0x60` 是配置双槽。记录包含格式版本、代数、ROI、置信度和 CRC32。有效槽优先读取，配置损坏会降级并记故障。
- eMMC 写线程消费有界队列，将事件追加到 JSONL，单独存放 JPEG 截图。轮转时保留两份历史，启动时修复残缺尾记录。
- 浏览器读取带标注的 MJPEG。RTSP 将推理后的图像直接转成 NV12 送给 MPP，减少一次额外 JPEG 编解码；板端默认 RTSP over TCP。
- HTTP 提供 `GET /status`、`GET /events`、`GET /events/{id}/snapshot` 和 `POST /ack`。确认接口需要令牌。systemd 分开监管本地监控和 RTSP 进程。

## 自研与依赖

自研部分包括 IIO 教学驱动、警戒区和告警状态、配置与事件持久化、HTTP 接口、MPP 适配及部署脚本。V4L2、IIO 框架、systemd、RKNN、RGA、MPP 与 GStreamer 来自标准框架或厂商 SDK。AT24C02 内核模块留作教学，整机服务使用 I²C 用户态组合传输。项目使用板载 eMMC 存储事件。
