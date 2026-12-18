#include "person_detector.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>

#include <opencv2/imgproc.hpp>

#ifdef EDGEVISION_WITH_RGA
#include <dlfcn.h>
#include <im2d.h>
#include <rga.h>
#endif

namespace {

constexpr int model_size = 640;
constexpr int class_count = 80;
constexpr int values_per_anchor = 5 + class_count;
constexpr int channels = 3 * values_per_anchor;
constexpr float nms_threshold = 0.45f;
constexpr int strides[] = {8, 16, 32};
constexpr int anchors[][3][2] = {
    {{10, 13}, {16, 30}, {33, 23}},
    {{30, 61}, {62, 45}, {59, 119}},
    {{116, 90}, {156, 198}, {373, 326}},
};

bool rknn_ok(int result, const char* operation)
{
    if (result == RKNN_SUCC)
        return true;
    std::cerr << operation << " 失败，RKNN 错误码 " << result << '\n';
    return false;
}

int output_grid(const rknn_tensor_attr& attr)
{
    if (attr.n_dims != 4 || attr.dims[0] != 1)
        return 0;
    if (attr.fmt == RKNN_TENSOR_NCHW && attr.dims[1] == channels && attr.dims[2] == attr.dims[3])
        return static_cast<int>(attr.dims[2]);
    if (attr.fmt == RKNN_TENSOR_NHWC && attr.dims[3] == channels && attr.dims[1] == attr.dims[2])
        return static_cast<int>(attr.dims[1]);
    return 0;
}

float sigmoid(float value)
{
    return 1.0f / (1.0f + std::exp(-value));
}

struct Letterbox {
    cv::Size original;
    cv::Rect content;

    cv::Rect restore(float left, float top, float right, float bottom) const
    {
        const float scale_x = static_cast<float>(original.width) / content.width;
        const float scale_y = static_cast<float>(original.height) / content.height;
        const int x1 = std::lround(std::clamp((left - content.x) * scale_x, 0.0f,
                                             static_cast<float>(original.width)));
        const int y1 = std::lround(std::clamp((top - content.y) * scale_y, 0.0f,
                                             static_cast<float>(original.height)));
        const int x2 = std::lround(std::clamp((right - content.x) * scale_x, 0.0f,
                                             static_cast<float>(original.width)));
        const int y2 = std::lround(std::clamp((bottom - content.y) * scale_y, 0.0f,
                                             static_cast<float>(original.height)));
        return {x1, y1, x2 - x1, y2 - y1};
    }
};

bool prepare_with_rga(const cv::Mat& image, cv::Mat& rgb, cv::Rect& previous_content,
                      const cv::Rect& content)
{
#ifdef EDGEVISION_WITH_RGA
    // Keep the CPU path available even on images without the board's RGA runtime.
    struct Runtime {
        void* library = dlopen("librga.so.2", RTLD_NOW | RTLD_LOCAL);
        decltype(&wrapbuffer_virtualaddr_t) wrap = library
            ? reinterpret_cast<decltype(wrap)>(dlsym(library, "wrapbuffer_virtualaddr_t")) : nullptr;
        decltype(&improcess) process = library
            ? reinterpret_cast<decltype(process)>(dlsym(library, "improcess")) : nullptr;
        ~Runtime() { if (library) dlclose(library); }
    };
    static const Runtime runtime;
    if (!runtime.wrap || !runtime.process || !image.isContinuous() || image.type() != CV_8UC3)
        return false;

    // RGA overwrites the content rectangle. Initialise padding when its geometry changes.
    if (content != previous_content) {
        rgb.create(model_size, model_size, CV_8UC3);
        rgb.setTo(cv::Scalar(114, 114, 114));
        previous_content = content;
    }
    const auto source = runtime.wrap(image.data, image.cols, image.rows, image.cols, image.rows, RK_FORMAT_BGR_888);
    const auto destination = runtime.wrap(rgb.data, rgb.cols, rgb.rows, rgb.cols, rgb.rows, RK_FORMAT_RGB_888);
    const im_rect target{content.x, content.y, content.width, content.height};
    return runtime.process(source, destination, {}, {}, target, {}, IM_SYNC) == IM_STATUS_SUCCESS;
#else
    (void)image;
    (void)rgb;
    (void)previous_content;
    (void)content;
    return false;
#endif
}

void decode_head(const std::int8_t* data, const rknn_tensor_attr& attr, int head,
                 const Letterbox& letterbox, float threshold, float& strongest,
                 std::vector<PersonDetection>& candidates)
{
    const int stride = strides[head];
    const int grid = model_size / stride;
    const int cells = grid * grid;
    // 报告低至 0.1 的候选分数，方便区分“没有检测到”和“低于报警阈值”。
    const float floor = std::min(0.1f, threshold);
    const float raw_floor = std::log(floor / (1.0f - floor)) / attr.scale + attr.zp;
    // 官方模型输出的是仿射量化的 YOLOv5 logits，COCO 第 0 类是 person。
    for (int anchor = 0; anchor < 3; ++anchor) {
        for (int cell = 0; cell < cells; ++cell) {
            const auto raw = [&](int field) {
                const int channel = anchor * values_per_anchor + field;
                return attr.fmt == RKNN_TENSOR_NCHW ? data[channel * cells + cell]
                                                    : data[cell * channels + channel];
            };
            const auto probability = [&](int field) {
                return sigmoid((static_cast<float>(raw(field)) - attr.zp) * attr.scale);
            };

            if (raw(4) < raw_floor || raw(5) < raw_floor)
                continue;
            const float score = probability(4) * probability(5);
            if (score < floor || (score < threshold && score <= strongest))
                continue;
            const auto person_score = raw(5);
            int other_class = 1;
            while (other_class < class_count && raw(5 + other_class) <= person_score)
                ++other_class;
            if (other_class != class_count)
                continue;

            const float center_x = (2 * probability(0) - 0.5f + cell % grid) * stride;
            const float center_y = (2 * probability(1) - 0.5f + cell / grid) * stride;
            const float width = 4 * std::pow(probability(2), 2.0f) * anchors[head][anchor][0];
            const float height = 4 * std::pow(probability(3), 2.0f) * anchors[head][anchor][1];
            const auto box = letterbox.restore(center_x - width / 2, center_y - height / 2,
                                               center_x + width / 2, center_y + height / 2);
            if (box.empty())
                continue;
            strongest = std::max(strongest, score);
            if (score >= threshold)
                candidates.push_back({box, score});
        }
    }
}

float overlap(const cv::Rect& a, const cv::Rect& b)
{
    const float intersection = (a & b).area();
    return intersection / (a.area() + b.area() - intersection);
}

// 释放运行库借给应用的输出，之后才允许发起下一次推理。
struct OutputBuffers {
    rknn_context context;
    std::array<rknn_output, 3> buffers{};
    bool acquired = false;

    ~OutputBuffers()
    {
        if (acquired)
            rknn_outputs_release(context, buffers.size(), buffers.data());
    }
};

} // namespace

PersonDetector::~PersonDetector()
{
    if (context_)
        rknn_destroy(context_);
}

bool PersonDetector::open(const std::string& model_path)
{
    std::ifstream input(model_path, std::ios::binary | std::ios::ate);
    const auto length = input.tellg();
    if (length <= 0 || length > std::numeric_limits<std::uint32_t>::max()) {
        std::cerr << "无法读取 RKNN 模型 " << model_path << '\n';
        return false;
    }
    model_.resize(static_cast<std::size_t>(length));
    if (!input.seekg(0).read(model_.data(), static_cast<std::streamsize>(length))) {
        std::cerr << "无法完整读取 RKNN 模型 " << model_path << '\n';
        return false;
    }
    if (!rknn_ok(rknn_init(&context_, model_.data(), model_.size(), 0, nullptr), "初始化模型"))
        return false;

    rknn_input_output_num count{};
    if (!rknn_ok(rknn_query(context_, RKNN_QUERY_IN_OUT_NUM, &count, sizeof(count)), "查询张量数量"))
        return false;
    rknn_tensor_attr input_attr{};
    if (count.n_input != 1 || count.n_output != outputs_.size() ||
        !rknn_ok(rknn_query(context_, RKNN_QUERY_INPUT_ATTR, &input_attr, sizeof(input_attr)), "查询输入形状")) {
        std::cerr << "需要一个输入和三个输出的 RK356X YOLOv5s 模型\n";
        return false;
    }
    const auto* dims = input_attr.dims;
    const bool nchw = input_attr.fmt == RKNN_TENSOR_NCHW && dims[1] == 3 &&
                      dims[2] == model_size && dims[3] == model_size;
    const bool nhwc = input_attr.fmt == RKNN_TENSOR_NHWC && dims[1] == model_size &&
                      dims[2] == model_size && dims[3] == 3;
    if (input_attr.n_dims != 4 || dims[0] != 1 || (!nchw && !nhwc)) {
        std::cerr << "需要 640x640 RGB 输入的 RK356X YOLOv5s 模型\n";
        return false;
    }

    for (unsigned int index = 0; index < outputs_.size(); ++index) {
        rknn_tensor_attr attr{};
        attr.index = index;
        if (!rknn_ok(rknn_query(context_, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr)), "查询输出形状"))
            return false;
        const int grid = output_grid(attr);
        const int head = grid == 80 ? 0 : grid == 40 ? 1 : grid == 20 ? 2 : -1;
        if (head < 0 || attr.type != RKNN_TENSOR_INT8 ||
            attr.qnt_type != RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC || !std::isfinite(attr.scale) ||
            attr.scale <= 0 || attr.n_elems != static_cast<unsigned int>(channels * grid * grid) ||
            outputs_[head].n_dims != 0) {
            std::cerr << "需要官方 RK356X YOLOv5s 模型的三路 INT8 输出\n";
            return false;
        }
        outputs_[head] = attr;
    }

    rknn_sdk_version version{};
    if (rknn_query(context_, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) == RKNN_SUCC)
        std::cout << "RKNN " << version.api_version << " / RKNPU " << version.drv_version << std::endl;
    return true;
}

bool PersonDetector::detect(const cv::Mat& image, std::vector<PersonDetection>& people,
                            float threshold, float& strongest, DetectionTiming* timing)
{
    using Clock = std::chrono::steady_clock;
    const auto started = timing ? Clock::now() : Clock::time_point{};
    people.clear();
    strongest = 0;
    const float scale = std::min(static_cast<float>(model_size) / image.cols,
                                 static_cast<float>(model_size) / image.rows);
    const int width = std::clamp(static_cast<int>(std::lround(image.cols * scale)), 1, model_size);
    const int height = std::clamp(static_cast<int>(std::lround(image.rows * scale)), 1, model_size);
    const Letterbox letterbox{image.size(), {(model_size - width) / 2, (model_size - height) / 2, width, height}};
    cv::Mat rgb;
    if (use_rga_ && prepare_with_rga(image, rga_rgb_, rga_content_, letterbox.content)) {
        if (++rga_frames_ == 1)
            std::cout << "RGA 已处理首帧" << std::endl;
        rgb = rga_rgb_;
    } else {
        if (use_rga_) {
            std::cerr << "RGA 预处理不可用，本次运行切换到 CPU\n";
            use_rga_ = false;
        }
        cv::Mat resized;
        cv::resize(image, resized, letterbox.content.size());
        rgb = cv::Mat(model_size, model_size, CV_8UC3, cv::Scalar(114, 114, 114));
        cv::cvtColor(resized, rgb(letterbox.content), cv::COLOR_BGR2RGB);
    }
    const auto submitted = timing ? Clock::now() : Clock::time_point{};

    rknn_input input{};
    input.buf = rgb.data;
    input.size = model_size * model_size * 3;
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;
    if (!rknn_ok(rknn_inputs_set(context_, 1, &input), "提交图像") ||
        !rknn_ok(rknn_run(context_, nullptr), "执行推理"))
        return false;

    OutputBuffers outputs{context_};
    for (unsigned int index = 0; index < outputs.buffers.size(); ++index)
        outputs.buffers[index].index = index;
    if (!rknn_ok(rknn_outputs_get(context_, outputs.buffers.size(), outputs.buffers.data(), nullptr), "读取推理结果"))
        return false;
    outputs.acquired = true;
    if (timing) {
        using Milliseconds = std::chrono::duration<double, std::milli>;
        timing->preprocess_ms = Milliseconds(submitted - started).count();
        timing->rknn_ms = Milliseconds(Clock::now() - submitted).count();
    }

    std::vector<PersonDetection> candidates;
    for (unsigned int head = 0; head < outputs_.size(); ++head) {
        const auto& attr = outputs_[head];
        const auto& output = outputs.buffers[attr.index];
        if (!output.buf || output.size < attr.n_elems) {
            std::cerr << "RKNN 输出缓冲区尺寸不符\n";
            return false;
        }
        decode_head(static_cast<const std::int8_t*>(output.buf), attr, head, letterbox,
                    threshold, strongest, candidates);
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.confidence > b.confidence;
    });
    for (const auto& candidate : candidates) {
        if (people.size() == 64)
            break;
        if (std::none_of(people.begin(), people.end(), [&](const auto& kept) {
                return overlap(kept.box, candidate.box) > nms_threshold;
            }))
            people.push_back(candidate);
    }
    return true;
}
