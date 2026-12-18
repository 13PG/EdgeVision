# RK3568 部署和启动

## 目标板与接线

参考环境是 KICKPI K1 系列 RK3568、ARM64、Ubuntu 20.04 BSP、Linux 5.10.160、systemd 245 和 RKNN Runtime 1.4.0。将服务部署到已具备摄像头、NPU 和 MPP 支持的板载固件。工具链 Docker 镜像用于生成用户态二进制。

| 模块 | 实板连接 |
| --- | --- |
| USB 摄像头 | USB 口，选择 `/dev/v4l/by-id/` 下的 `video-index0` 采集链接 |
| LED 模块 | IN → GPIO1_A4（针 7），VCC → 3.3 V，GND 共地 |
| 有源蜂鸣器 | I/O → GPIO1_B0（针 11），VCC → 3.3 V，GND 共地 |
| AT24C02 与 MPU6050 | I²C3 共线，SDA 针 3，SCL 针 5，3.3 V 供电，共地。地址分别为 `0x50` 和 `0x68` |

请用 [KICKPI K1 厂商手册](https://doc.kickpi.com/products/beginner_guide/kickpi_k1/)核对排针方向。实测固件把 GPIO 暴露为 `/sys/class/leds/gpio1a4/brightness` 和 `/sys/class/leds/gpio1b0/brightness`。两路都用高电平触发。

## 组装部署包

1. 按 [README](../README.md) 得到 ARM64 的 `out/edgevisiond-v7`。
2. 准备相同 SDK 的 RK356X YOLOv5s 640×640 INT8 RKNN 模型。参考 SDK 中模型路径为 `examples/rknn_yolov5_demo/model/RK356X/yolov5s-640-640.rknn`。
3. 将源码、程序和模型传到板端。在 Ubuntu BSP 上准备 `python3-gi`、GStreamer 工具和用于 MJPEG/H.264 的 plugins-good、plugins-bad；MPP 头文件和运行库使用板卡厂商提供的版本。组包脚本会编译 MPP 编码器，并把 GStreamer RTSP Server 的两个 Debian 包解包到输出目录。

可选 MPU6050 模块应使用运行内核匹配的已配置内核构建树，参考命令如下：

```bash
make -C "$KERNEL_BUILD" M="$PWD/drivers/mpu6050" modules
modinfo -F vermagic drivers/mpu6050/edge_mpu6050.ko
```

板端组包、核对设备并安装。可在组包命令末尾追加与运行内核匹配的 `edge_mpu6050.ko`：

```bash
sh scripts/prepare-board-bundle.sh ./edgevisiond-v7 ./yolov5s-640-640.rknn "$HOME/edgevision-bundle"
cd "$HOME/edgevision-bundle"
ls -l /dev/v4l/by-id/
camera=/dev/v4l/by-id/usb-DHZJ-240627-K_Web_Camera-video-index0
sh ./install.sh --check --bundle "$camera"
sudo sh ./install.sh --bundle "$camera"
sudo systemctl enable --now edgevision.service edgevision-rtsp.service
```

将 `camera` 改为本板实际采集链接。安装器使用 `/opt/edgevision`、`/etc/edgevision` 和 `/var/lib/edgevision/events`。更新前先停止两项服务，安装器保留已有设备配置、令牌与事件存储。第一次从手动运行版本迁移时，可通过 `EDGEVISION_MIGRATE_FROM` 指定旧的事件目录。

## 运维与验证

```bash
systemctl status edgevision.service edgevision-rtsp.service --no-pager
journalctl -u edgevision.service -u edgevision-rtsp.service -f
curl -fsS http://127.0.0.1:8080/status
```

正常状态包括 `inference_live: true` 和 `storage_state: "ready"`。已装 MPU6050 的板端在基准采样结束后显示 `imu_state: "ready"`、`imu_reference_saved: true`。开机校准时让传感器保持实际安装姿态。

服务首装时将远程确认令牌保存到 `/etc/edgevision/ack-token`。使用 `Authorization: Bearer <令牌>` 向 `/ack` 发送 POST。网络服务默认监听 `127.0.0.1`，Mac 通过 SSH 转发读取，远程确认令牌由部署者自行保管。

实机测试与版本差异见 [V7 验收](v7-validation.md)。使用 `validation/soak.py` 记录运行时长、温度、内存、推理帧数和服务重启次数。使用 `validation/imu_reference_check.py` 在板端用临时 IIO 文件检查开机基准、同次开机重启和倾斜恢复。
