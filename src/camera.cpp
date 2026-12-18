#include "camera.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace {

constexpr auto capture_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
constexpr auto capture_timeout = std::chrono::seconds(5);

int camera_ioctl(int fd, unsigned long request, void* argument)
{
    int result;
    do {
        result = ioctl(fd, request, argument);
    } while (result < 0 && errno == EINTR);
    return result;
}

bool report_error(const std::string& operation, int error)
{
    std::cerr << operation << " (" << std::strerror(error) << ")\n";
    return false;
}

struct MappedBuffer {
    void* address;
    std::size_t size;
};

// 任何一个初始化或采集步骤失败时，都释放已取得的摄像头资源。
struct Capture {
    explicit Capture(int descriptor) : fd(descriptor) {}
    Capture(const Capture&) = delete;
    Capture& operator=(const Capture&) = delete;

    ~Capture()
    {
        if (streaming) {
            auto type = capture_type;
            camera_ioctl(fd, VIDIOC_STREAMOFF, &type);
        }
        for (const auto& buffer : buffers)
            munmap(buffer.address, buffer.size);
        close(fd);
    }

    int fd;
    bool streaming = false;
    std::vector<MappedBuffer> buffers;
};

bool start_capture(Capture& capture, v4l2_format& format)
{
    v4l2_capability info{};
    if (camera_ioctl(capture.fd, VIDIOC_QUERYCAP, &info) < 0)
        return report_error("查询 V4L2 设备能力失败", errno);
    const auto capabilities = info.capabilities & V4L2_CAP_DEVICE_CAPS
        ? info.device_caps : info.capabilities;
    if (!(capabilities & V4L2_CAP_VIDEO_CAPTURE) || !(capabilities & V4L2_CAP_STREAMING))
        return report_error("此节点需要支持单平面视频采集和流式传输", ENOTSUP);

    format.type = capture_type;
    format.fmt.pix.width = 640;
    format.fmt.pix.height = 480;
    format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    format.fmt.pix.field = V4L2_FIELD_ANY;
    if (camera_ioctl(capture.fd, VIDIOC_S_FMT, &format) < 0)
        return report_error("设置 MJPG 采集格式失败", errno);
    if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG)
        return report_error("摄像头未协商到 MJPG 格式", ENOTSUP);

    v4l2_requestbuffers request{};
    request.count = 4;
    request.type = capture_type;
    request.memory = V4L2_MEMORY_MMAP;
    if (camera_ioctl(capture.fd, VIDIOC_REQBUFS, &request) < 0)
        return report_error("申请 V4L2 采集缓冲区失败", errno);
    if (request.count == 0)
        return report_error("摄像头没有分配采集缓冲区", ENOMEM);

    capture.buffers.reserve(request.count);
    for (unsigned int index = 0; index < request.count; ++index) {
        v4l2_buffer buffer{};
        buffer.type = capture_type;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (camera_ioctl(capture.fd, VIDIOC_QUERYBUF, &buffer) < 0)
            return report_error("查询采集缓冲区失败", errno);

        void* address = mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE,
                             MAP_SHARED, capture.fd, buffer.m.offset);
        if (address == MAP_FAILED)
            return report_error("映射采集缓冲区失败", errno);
        capture.buffers.push_back({address, buffer.length});

        if (camera_ioctl(capture.fd, VIDIOC_QBUF, &buffer) < 0)
            return report_error("将采集缓冲区交给驱动失败", errno);
    }

    auto type = capture_type;
    if (camera_ioctl(capture.fd, VIDIOC_STREAMON, &type) < 0)
        return report_error("启动视频流失败", errno);
    capture.streaming = true;
    return true;
}

bool get_frame(const Capture& capture, v4l2_buffer& frame,
               const std::function<bool()>& should_stop)
{
    const auto deadline = std::chrono::steady_clock::now() + capture_timeout;
    for (;;) {
        if (should_stop && should_stop())
            return false;
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            return report_error("等待摄像头帧超时", ETIMEDOUT);

        auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
        if (should_stop)
            remaining = std::min(remaining, std::chrono::milliseconds(100));
        pollfd device{capture.fd, POLLIN, 0};
        const int ready = poll(&device, 1, static_cast<int>(remaining.count()));
        if (ready < 0 && errno == EINTR)
            continue;
        if (ready < 0)
            return report_error("等待摄像头帧失败", errno);
        if (ready == 0)
            continue;
        if (device.revents & (POLLERR | POLLHUP | POLLNVAL))
            return report_error("摄像头视频流异常", EIO);

        frame = {};
        frame.type = capture_type;
        frame.memory = V4L2_MEMORY_MMAP;
        if (camera_ioctl(capture.fd, VIDIOC_DQBUF, &frame) < 0) {
            if (errno == EAGAIN)
                continue;
            return report_error("取出视频帧失败", errno);
        }
        if (frame.index >= capture.buffers.size())
            return report_error("驱动返回了无效的采集缓冲区编号", EIO);

        const auto& buffer = capture.buffers[frame.index];
        const auto* bytes = static_cast<const unsigned char*>(buffer.address);
        if (!(frame.flags & V4L2_BUF_FLAG_ERROR) && frame.bytesused >= 2 &&
            frame.bytesused <= buffer.size && bytes[0] == 0xff && bytes[1] == 0xd8)
            return true;

        // 有错误或缺少 JPEG 起始标记的帧不写入文件，把缓冲区交还驱动。
        if (camera_ioctl(capture.fd, VIDIOC_QBUF, &frame) < 0)
            return report_error("重新排入采集缓冲区失败", errno);
    }
}

bool write_snapshot(const std::string& path, const unsigned char* data, std::size_t size)
{
    std::string temporary = path + ".XXXXXX";
    const int fd = mkstemp(temporary.data());
    if (fd < 0)
        return report_error("无法创建截图临时文件 " + path, errno);

    int error = 0;
    std::size_t offset = 0;
    while (offset < size) {
        const ssize_t written = write(fd, data + offset, size - offset);
        if (written < 0 && errno == EINTR)
            continue;
        if (written <= 0) {
            error = written < 0 ? errno : EIO;
            break;
        }
        offset += static_cast<std::size_t>(written);
    }
    if (!error && fsync(fd) < 0)
        error = errno;
    if (close(fd) < 0 && !error)
        error = errno;
    if (!error && std::rename(temporary.c_str(), path.c_str()) < 0)
        error = errno;
    if (error) {
        unlink(temporary.c_str());
        return report_error("保存截图失败 " + path, error);
    }
    return true;
}

} // namespace

bool capture_mjpeg(const std::string& device,
                   const std::function<bool(const JpegFrame&)>& on_frame,
                   const std::function<bool()>& should_stop)
{
    const int fd = open(device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return report_error("无法打开摄像头 " + device, errno);

    Capture capture(fd);
    v4l2_format format{};
    if (!start_capture(capture, format))
        return false;

    for (;;) {
        v4l2_buffer frame{};
        if (!get_frame(capture, frame, should_stop))
            return should_stop && should_stop();

        const auto* data = static_cast<const unsigned char*>(capture.buffers[frame.index].address);
        if (!on_frame({data, frame.bytesused, format.fmt.pix.width, format.fmt.pix.height, frame.sequence}))
            return true;

        if (camera_ioctl(capture.fd, VIDIOC_QBUF, &frame) < 0)
            return report_error("归还采集缓冲区失败", errno);
    }
}

bool save_camera_snapshot(const std::string& device, const std::string& output_path)
{
    bool saved = false;
    const bool captured = capture_mjpeg(device, [&](const JpegFrame& frame) {
        saved = write_snapshot(output_path, frame.data, frame.size);
        if (saved)
            std::cout << "已保存 " << frame.width << 'x' << frame.height
                      << " JPEG 到 " << output_path << '\n';
        return false;
    });
    return captured && saved;
}
