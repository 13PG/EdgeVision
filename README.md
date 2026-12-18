# EdgeVision V7

基于 **RK3568** 的视觉警戒终端。开发板用 RKNN 检测人员、用 MPU6050 检测相对开机姿态的倾斜，本地驱动 LED 和蜂鸣器，将事件与截图写入 eMMC。Mac 可通过 SSH 转发查看实时画面、事件和截图，并用令牌确认告警。

| 功能 | 实现 |
| --- | --- |
| 视觉警戒 | USB 摄像头采集、YOLOv5s INT8 推理、区域判定和进入/离开滞回 |
| 姿态告警 | MPU6050 IIO 驱动，开机以安装姿态为零点，同次开机内服务重启保持基准 |
| 远程查看 | 浏览器 MJPEG、VLC H.264 RTSP、HTTP 状态和事件 API |
| 配置和事件 | AT24C02 双槽 CRC 配置，eMMC JSONL 轮转、截图和尾行恢复 |
| 部署 | systemd 管理监控和 RTSP，使用专用账户，开机自启和异常重启 |

- 外设截图
![设备截图](docs/设备截图.jpg)

- 运行截图
![运行截图](docs/运行截图.png)


[项目讲解与数据流](docs/architecture.md) · [部署与启动](docs/deployment.md) · [实板验收](docs/acceptance.md) · [演示提纲](docs/demo-runbook.md)

## 在 Docker 或 OrbStack 中编译

已配套的目标环境是 **Linux ARM64、Ubuntu 20.04、RK356X RKNN Runtime 1.4.0**。先准备 [Rockchip rknpu2](https://github.com/airockchip/rknpu2) SDK，参考检出版本为 `ef74cafa8013ffafe6d932f38ce2ea26d37a0283`，并确认包含 RK356X API 和 ARM64 OpenCV 目录。

```bash
docker build --platform linux/arm64 -t edgevision-build:v7.0.0 .

# 设置为本机 rknpu2 SDK 所在目录
export RKNPU2_ROOT=/path/to/rknpu2
mkdir -p out
docker run --rm --platform linux/arm64 \
  -v "$PWD:/work:ro" -v "$RKNPU2_ROOT:/sdk/rknpu2:ro" -v "$PWD/out:/out" \
  edgevision-build:v7.0.0 sh -ec '
    cmake -S /work -B /out/build -DCMAKE_BUILD_TYPE=Release \
      -DRKNPU2_ROOT=/sdk/rknpu2 -DEDGEVISION_BINARY_NAME=edgevisiond-v7
    cmake --build /out/build --parallel 2
    install -m 755 /out/build/edgevisiond-v7 /out/edgevisiond-v7
    readelf -h /out/edgevisiond-v7 | grep Machine
  '
```

已发布的镜像可在 [GitHub Releases](https://github.com/13PG/EdgeVision/releases) 下载。校验同名 SHA-256 文件后，用 `docker load -i edgevision-build-v7.0.0-linux-arm64.tar.gz` 导入，可跳过本地镜像构建。

生成的 `out/edgevisiond-v7` 部署到带 Rockchip BSP 的开发板。容器用于编译；现场监控和 MPP 硬件编码由开发板原生 systemd 服务运行。模型和厂商运行库从对应 SDK/BSP 获取。

## 启动和查看

按[部署说明](docs/deployment.md)组装安装包，在开发板上安装并启动两项服务：

```bash
sudo systemctl enable --now edgevision.service edgevision-rtsp.service
curl -fsS http://127.0.0.1:8080/status
```

在 Mac 或 Linux 上，以实际 SSH 地址替换下面的示例地址：

```bash
ssh -N -L 127.0.0.1:18080:127.0.0.1:8080 \
  -L 127.0.0.1:8554:127.0.0.1:8554 board-user@192.0.2.10
```

浏览器打开 `http://127.0.0.1:18080/`。VLC 打开 `rtsp://127.0.0.1:8554/live`，选择 RTSP over TCP。Mac 上也可以使用以下命令：

```bash
/Applications/VLC.app/Contents/MacOS/VLC --rtsp-tcp \
  --network-caching=250 --live-caching=250 rtsp://127.0.0.1:8554/live
```

## 目录

- `src/`：采集、推理、告警、存储和 HTTP API。
- `drivers/`：MPU6050 IIO 模块及 AT24C02 教学模块。
- `rtsp/`：RK3568 MPP 编码器和 RTSP 服务。
- `deploy/`、`scripts/`：组包、安装与 systemd 运行。
- `validation/`：姿态基准、现场联合告警和长跑采样脚本。

驱动源码沿用文件中的 SPDX 声明。项目其余源码的许可见 [NOTICES](NOTICES.md)。
