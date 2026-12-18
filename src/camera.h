#ifndef EDGEVISION_CAMERA_H
#define EDGEVISION_CAMERA_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

struct JpegFrame {
    const unsigned char* data;
    std::size_t size;
    unsigned int width;
    unsigned int height;
    std::uint32_t sequence;
};

// 帧数据在回调期间有效。回调返回 false 时结束采集。
bool capture_mjpeg(const std::string& device,
                   const std::function<bool(const JpegFrame&)>& on_frame,
                   const std::function<bool()>& should_stop = {});

bool save_camera_snapshot(const std::string& device, const std::string& output_path);

#endif
