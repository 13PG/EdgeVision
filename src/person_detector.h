#ifndef EDGEVISION_PERSON_DETECTOR_H
#define EDGEVISION_PERSON_DETECTOR_H

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <rknn_api.h>

struct PersonDetection {
    cv::Rect box;
    float confidence;
};

struct DetectionTiming {
    double preprocess_ms;
    double rknn_ms;
};

// 适配 rknpu2 v1.4.0 附带的 RK356X YOLOv5s INT8 模型。
class PersonDetector {
public:
    explicit PersonDetector(bool use_rga = false) : use_rga_(use_rga) {}
    ~PersonDetector();
    PersonDetector(const PersonDetector&) = delete;
    PersonDetector& operator=(const PersonDetector&) = delete;

    bool open(const std::string& model_path);
    bool detect(const cv::Mat& image, std::vector<PersonDetection>& people,
                float threshold, float& strongest, DetectionTiming* timing = nullptr);
    std::uint64_t rga_frames() const { return rga_frames_; }

private:
    rknn_context context_ = 0;
    std::vector<char> model_;
    std::array<rknn_tensor_attr, 3> outputs_{};
    cv::Mat rga_rgb_;
    cv::Rect rga_content_;
    bool use_rga_;
    std::uint64_t rga_frames_ = 0;
};

#endif
