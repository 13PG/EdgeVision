#include "vision.h"

#include "camera.h"
#include "event_store.h"
#include "imu.h"
#include "person_detector.h"
#include "presence_rule.h"
#include "preview.h"
#include "remote.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <thread>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <poll.h>
#include <sys/resource.h>
#include <unistd.h>

namespace {

using Clock = PresenceRule::Clock;
using namespace std::chrono_literals;

struct CapturedFrame {
    Clock::time_point timestamp;
    std::vector<unsigned char> bytes;
};

struct CameraLoss {
    std::uint64_t replaced = 0;
    std::uint64_t sequence_gaps = 0;
};

class Benchmark {
public:
    explicit Benchmark(unsigned int target) : target_(target)
    {
        samples_.reserve(target);
    }

    bool sample(Clock::time_point captured, Clock::time_point decode_start, Clock::time_point decoded,
                const DetectionTiming& timing, const CameraLoss& loss, std::uint64_t rga)
    {
        const auto now = Clock::now();
        if (warmup_ > 0) {
            if (--warmup_ == 0) {
                started_ = now;
                loss_start_ = loss;
                rga_start_ = rga;
                getrusage(RUSAGE_SELF, &usage_start_);
            }
            return false;
        }
        samples_.push_back(ms(now - captured));
        decode_ms_ += ms(decoded - decode_start);
        preprocess_ms_ += timing.preprocess_ms;
        rknn_ms_ += timing.rknn_ms;
        elapsed_ms_ = ms(now - started_);
        loss_.replaced = loss.replaced - loss_start_.replaced;
        loss_.sequence_gaps = loss.sequence_gaps - loss_start_.sequence_gaps;
        rga_frames_ = rga - rga_start_;
        return complete();
    }

    bool complete() const { return samples_.size() == target_; }

    void report(const cv::Size& size, std::size_t peak_queue_depth)
    {
        rusage usage{};
        getrusage(RUSAGE_SELF, &usage);
        const auto seconds = [](const rusage& stats) {
            return stats.ru_utime.tv_sec + stats.ru_utime.tv_usec / 1e6 +
                   stats.ru_stime.tv_sec + stats.ru_stime.tv_usec / 1e6;
        };
        std::sort(samples_.begin(), samples_.end());
        const auto count = samples_.size();
        const auto quantile = [&](double fraction) {
            return samples_[static_cast<std::size_t>(std::ceil(fraction * count)) - 1];
        };
        std::ostringstream line;
        line << std::fixed << std::setprecision(3)
             << "BENCHMARK width=" << size.width << " height=" << size.height
             << " frames=" << count << " fps=" << count * 1000 / elapsed_ms_
             << " p50_ms=" << quantile(0.50) << " p95_ms=" << quantile(0.95)
             << " decode_mean_ms=" << decode_ms_ / count << " preprocess_mean_ms=" << preprocess_ms_ / count
             << " rknn_mean_ms=" << rknn_ms_ / count
             << " cpu_percent=" << (seconds(usage) - seconds(usage_start_)) * 100000 / elapsed_ms_
             << " peak_rss_kib=" << usage.ru_maxrss << " replaced_frames=" << loss_.replaced
             << " sequence_gaps=" << loss_.sequence_gaps
             << " event_queue_peak=" << peak_queue_depth << " rga_frames=" << rga_frames_;
        std::cout << line.str() << std::endl;
    }

private:
    static double ms(Clock::duration time) { return std::chrono::duration<double, std::milli>(time).count(); }

    unsigned int target_;
    unsigned int warmup_ = 30;
    std::vector<double> samples_;
    Clock::time_point started_;
    rusage usage_start_{};
    double decode_ms_ = 0;
    double preprocess_ms_ = 0;
    double rknn_ms_ = 0;
    double elapsed_ms_ = 0;
    CameraLoss loss_start_;
    std::uint64_t rga_start_ = 0;
    CameraLoss loss_;
    std::uint64_t rga_frames_ = 0;
};

// 摄像头线程及时归还 V4L2 缓冲区。推理慢时只保留最新一帧。
class CameraWorker {
public:
    explicit CameraWorker(const std::string& device) : thread_([this, device] { capture(device); }) {}

    ~CameraWorker()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        changed_.notify_all();
        thread_.join();
        std::cout << "CAMERA_STATS captured=" << captured_ << " replaced_before_inference=" << loss_.replaced
                  << " sequence_gaps=" << loss_.sequence_gaps
                  << " capture_retries=" << generation_ << std::endl;
    }

    std::optional<CapturedFrame> next(unsigned int& generation, CameraLoss& loss)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait_for(lock, 40ms, [&] { return latest_ || generation_ != generation; });
        generation = generation_;
        loss = loss_;
        auto frame = std::move(latest_);
        latest_.reset();
        return frame;
    }

private:
    void capture(const std::string& device)
    {
        while (!stopping_) {
            std::optional<std::uint32_t> previous_sequence;
            capture_mjpeg(device, [&](const JpegFrame& frame) {
                CapturedFrame copy{Clock::now(), {frame.data, frame.data + frame.size}};
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++captured_;
                    if (latest_)
                        ++loss_.replaced;
                    if (previous_sequence) {
                        const std::uint32_t distance = frame.sequence - *previous_sequence;
                        if (distance > 1 && distance < (std::uint32_t{1} << 31))
                            loss_.sequence_gaps += distance - 1;
                    }
                    previous_sequence = frame.sequence;
                    latest_ = std::move(copy);
                }
                changed_.notify_all();
                return !stopping_;
            }, [&] { return stopping_.load(); });

            if (stopping_)
                break;
            std::unique_lock<std::mutex> lock(mutex_);
            latest_.reset();
            ++generation_;
            changed_.notify_all();
            changed_.wait_for(lock, 1s, [&] { return stopping_.load(); });
        }
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    std::optional<CapturedFrame> latest_;
    std::uint64_t captured_ = 0;
    CameraLoss loss_;
    unsigned int generation_ = 0;
    std::atomic_bool stopping_{false};
    std::thread thread_;
};

class DetectionPreview {
    struct Packet {
        std::vector<unsigned char> bytes;
        PreviewTime captured_at;
    };

    struct Stream {
        std::shared_ptr<const Packet> latest;
        std::atomic_uint viewers{0};
    };

public:
    ~DetectionPreview()
    {
        if (!thread_.joinable())
            return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        changed_.notify_all();
        thread_.join();
    }

    bool start(std::uint16_t port, HttpHandler handler)
    {
        const int listener = open_preview_listener(port);
        if (listener < 0)
            return false;
        try {
            thread_ = std::thread([this, listener, handler = std::move(handler)] {
                serve_preview(listener, [&](const PreviewSink& send) { return stream(jpeg_, send); },
                              [&] { return stopped_.load(); }, handler,
                              [&](const PreviewSink& send) { return stream(nv12_, send); });
            });
        } catch (...) {
            close(listener);
            throw;
        }
        return true;
    }

    bool has_jpeg_viewer() const { return jpeg_.viewers > 0; }
    bool has_nv12_viewer() const { return nv12_.viewers > 0; }

    void publish(std::vector<unsigned char> bytes, PreviewTime captured_at, bool raw)
    {
        auto next = std::make_shared<const Packet>(Packet{std::move(bytes), captured_at});
        {
            std::lock_guard<std::mutex> lock(mutex_);
            (raw ? nv12_ : jpeg_).latest = std::move(next);
        }
        changed_.notify_all();
    }

private:
    bool stream(Stream& feed, const PreviewSink& send)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        ++feed.viewers;
        std::shared_ptr<const Packet> sent;
        while (changed_.wait_for(lock, 5s, [&] { return stopped_ || (feed.latest && feed.latest != sent); })) {
            if (stopped_)
                break;
            sent = feed.latest;
            lock.unlock();
            const bool delivered = send({reinterpret_cast<const char*>(sent->bytes.data()), sent->bytes.size()},
                                        sent->captured_at);
            lock.lock();
            if (!delivered)
                break;
        }
        if (--feed.viewers == 0)
            feed.latest.reset();
        return sent != nullptr;
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    Stream jpeg_;
    Stream nv12_;
    std::atomic_bool stopped_{false};
    std::thread thread_;
};

bool is_inside(const PersonDetection& person, const Region& roi, const cv::Size& image)
{
    // 用检测框底边中心点作为人的落脚位置。
    const float x = (person.box.x + person.box.width / 2.0f) / image.width;
    const float y = static_cast<float>(person.box.y + person.box.height) / image.height;
    return x >= roi.left && x <= roi.right && y >= roi.top && y <= roi.bottom;
}

void draw_detections(cv::Mat& image, const std::vector<PersonDetection>& people, const Region* roi)
{
    if (roi) {
        const cv::Point left_top(std::lround(roi->left * (image.cols - 1)),
                                 std::lround(roi->top * (image.rows - 1)));
        const cv::Point right_bottom(std::lround(roi->right * (image.cols - 1)),
                                     std::lround(roi->bottom * (image.rows - 1)));
        cv::rectangle(image, left_top, right_bottom, cv::Scalar(255, 200, 0), 2);
    }
    for (const auto& person : people) {
        const bool inside = roi && is_inside(person, *roi, image.size());
        const cv::Scalar color = inside ? cv::Scalar(30, 30, 240) : cv::Scalar(30, 200, 30);
        cv::rectangle(image, person.box, color, 2);
        const auto caption = "person " + std::to_string(std::lround(person.confidence * 100)) + "%";
        cv::putText(image, caption, {person.box.x, std::max(person.box.y - 4, 13)},
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
    }
}

std::string score_text(float strongest)
{
    if (strongest == 0)
        return "<0.10";
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << strongest;
    return text.str();
}

void publish_preview(DetectionPreview& preview, cv::Mat& image, std::size_t people,
                     bool inside, float strongest, float confidence, PreviewTime captured_at,
                     bool send_nv12, bool send_jpeg)
{
    const auto status = "People " + std::to_string(people) + "   ROI " + (inside ? "IN" : "OUT") +
        "   Best " + score_text(strongest) + "   Min " + score_text(confidence);
    cv::rectangle(image, cv::Rect(0, 0, image.cols, std::min(29, image.rows)),
                  cv::Scalar(24, 24, 24), cv::FILLED);
    cv::putText(image, status, {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
    try {
        if (send_nv12) {
            constexpr int width = 640, height = 480;
            cv::Mat scaled = image;
            if (image.cols != width || image.rows != height)
                cv::resize(image, scaled, {width, height});
            cv::Mat i420;
            cv::cvtColor(scaled, i420, cv::COLOR_BGR2YUV_I420);
            constexpr std::size_t luma = width * height;
            std::vector<unsigned char> nv12(luma + luma / 2);
            std::memcpy(nv12.data(), i420.data, luma);
            const cv::Mat planes[] = {
                cv::Mat(height / 2, width / 2, CV_8UC1, i420.data + luma),
                cv::Mat(height / 2, width / 2, CV_8UC1, i420.data + luma + luma / 4)
            };
            cv::Mat uv(height / 2, width / 2, CV_8UC2, nv12.data() + luma);
            cv::merge(planes, 2, uv);
            preview.publish(std::move(nv12), captured_at, true);
        }
        if (send_jpeg) {
            std::vector<unsigned char> jpeg;
            if (cv::imencode(".jpg", image, jpeg, {cv::IMWRITE_JPEG_QUALITY, 80}))
                preview.publish(std::move(jpeg), captured_at, false);
        }
    } catch (const cv::Exception& error) {
        std::cerr << "无法编码预览帧 (" << error.what() << ")\n";
    }
}

bool save_image(const std::filesystem::path& output, const cv::Mat& image)
{
    try {
        if (cv::imwrite(output.string(), image))
            return true;
    } catch (const cv::Exception& error) {
        std::cerr << error.what() << '\n';
    }
    std::cerr << "保存检测图片失败 " << output << '\n';
    return false;
}

std::string event_id(unsigned int sequence)
{
    const auto now = std::chrono::system_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    return std::to_string(ms) + '-' + std::to_string(getpid()) + '-' + std::to_string(sequence);
}

const char* alarm_state_name(AlarmState state)
{
    switch (state) {
    case AlarmState::Standby: return "standby";
    case AlarmState::Unacknowledged: return "unacknowledged";
    case AlarmState::Acknowledged: return "acknowledged";
    }
    return "unknown";
}

const char* storage_state_name(EventStore::State state)
{
    switch (state) {
    case EventStore::State::Starting: return "starting";
    case EventStore::State::Ready: return "ready";
    case EventStore::State::Fault: return "fault";
    }
    return "unknown";
}

void log_event(EventStore& store, std::string_view id, std::string_view type,
               RiskSource source, Clock::time_point timestamp, const Region* roi, const PersonDetection* person,
               std::string snapshot = {}, std::optional<double> angle = std::nullopt,
               EventStore::Snapshot encode = {})
{
    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm utc{};
    gmtime_r(&now, &utc);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(timestamp.time_since_epoch()).count();

    std::ostringstream row;
    row << std::fixed << std::setprecision(4)
        << "{\"event_id\":\"" << id << "\",\"type\":\"" << type << "\",\"utc\":\""
        << std::put_time(&utc, "%FT%TZ") << "\",\"monotonic_ms\":" << ms
        << ",\"source\":\"" << (source == RiskSource::Motion ? "motion" : "person") << '"';
    if (roi)
        row << ",\"roi\":[" << roi->left << ',' << roi->top << ',' << roi->right << ',' << roi->bottom << ']';
    if (angle)
        row << ",\"angle_deg\":" << *angle;
    if (person)
        row << ",\"class\":\"person\",\"confidence\":" << person->confidence
            << ",\"box_xyxy\":[" << person->box.x << ',' << person->box.y << ','
            << person->box.x + person->box.width << ',' << person->box.y + person->box.height << ']';
    row << "}\n";
    store.enqueue(row.str(), std::move(snapshot), std::move(encode));
}

struct TerminalInput {
    bool open = true;
    bool quit = false;
    std::string pending;

    bool check(const AlarmHandler& on_event)
    {
        if (!open)
            return true;
        pollfd descriptor{STDIN_FILENO, POLLIN, 0};
        if (poll(&descriptor, 1, 0) <= 0)
            return true;
        if (!(descriptor.revents & (POLLIN | POLLHUP))) {
            open = false;
            return true;
        }
        char bytes[128];
        const auto count = read(STDIN_FILENO, bytes, sizeof(bytes));
        if (count <= 0) {
            if (count == 0 || (errno != EINTR && errno != EAGAIN))
                open = false;
            return true;
        }
        pending.append(bytes, static_cast<std::size_t>(count));
        for (auto end = pending.find('\n'); end != std::string::npos; end = pending.find('\n')) {
            auto line = pending.substr(0, end);
            pending.erase(0, end + 1);
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (line == "q") {
                quit = true;
                return true;
            }
            if (line.empty() && !on_event(Event::Acknowledge, RiskSource::Person))
                return false;
        }
        if (pending.size() > 4096)
            pending.clear();
        return true;
    }
};

std::optional<float> parse_normalized(std::string_view text)
{
    const std::string field(text);
    char* end = nullptr;
    const float value = std::strtof(field.c_str(), &end);
    if (field.empty() || end != field.c_str() + field.size() ||
        !std::isfinite(value) || value < 0 || value > 1)
        return std::nullopt;
    return value;
}

} // namespace

bool parse_region(std::string_view text, Region& region)
{
    float* coordinates[] = {&region.left, &region.top, &region.right, &region.bottom};
    for (unsigned int index = 0; index < 4; ++index) {
        const auto comma = text.find(',');
        if ((index == 3) != (comma == std::string_view::npos))
            return false;
        const auto value = parse_normalized(text.substr(0, comma));
        if (!value)
            return false;
        *coordinates[index] = *value;
        if (comma != std::string_view::npos)
            text.remove_prefix(comma + 1);
    }
    return region.left < region.right && region.top < region.bottom;
}

bool parse_confidence(std::string_view text, float& confidence)
{
    const auto value = parse_normalized(text);
    if (!value || *value <= 0 || *value >= 1)
        return false;
    confidence = *value;
    return true;
}

bool detect_people_in_file(const std::string& model, const std::string& input,
                           const std::string& output, float confidence, bool use_rga)
{
    try {
        auto image = cv::imread(input, cv::IMREAD_COLOR);
        if (image.empty()) {
            std::cerr << "无法读取输入图片 " << input << '\n';
            return false;
        }
        PersonDetector detector(use_rga);
        std::vector<PersonDetection> people;
        float strongest = 0;
        if (!detector.open(model) || !detector.detect(image, people, confidence, strongest))
            return false;
        for (const auto& person : people)
            std::cout << "person @ (" << person.box.x << ' ' << person.box.y << ' '
                      << person.box.x + person.box.width << ' ' << person.box.y + person.box.height
                      << ") " << person.confidence << '\n';
        std::cout << "检测到 " << people.size() << " 人 · 最高人物候选 " << score_text(strongest)
                  << " · 阈值 " << score_text(confidence) << '\n';
        draw_detections(image, people, nullptr);
        return save_image(output, image);
    } catch (const std::exception& error) {
        std::cerr << "单图检测失败 (" << error.what() << ")\n";
        return false;
    }
}

bool monitor_people(const std::string& device, const std::string& model,
                    const std::string& event_directory, const VisionOptions& options,
                    const AlarmHandler& on_event,
                    const std::function<bool()>& should_stop)
{
    try {
        PersonDetector detector(options.use_rga);
        if (!detector.open(model))
            return false;
        EventStore store(event_directory);
        if (options.config_fallback)
            store.enqueue("{\"type\":\"fault\",\"source\":\"eeprom\",\"action\":\"defaults\"}\n");

        const auto& region = options.region;
        std::cout << "警戒区 " << region.left << ',' << region.top << ','
                  << region.right << ',' << region.bottom << " · 置信度阈值 "
                  << score_text(options.confidence) << std::endl;

        const auto token = options.ack_token_file.empty() ? std::string{} : read_ack_token(options.ack_token_file);
        CameraWorker camera(device);
        TerminalInput input;
        PresenceRule presence;
        std::vector<PersonDetection> people;
        std::string active_id;
        std::atomic_uint sequence{0};
        std::mutex event_mutex;
        std::string motion_id;
        const auto confirm = [&](Event event, RiskSource source) {
            if (!on_event(event, source))
                return false;
            const auto now = Clock::now();
            if (!active_id.empty())
                log_event(store, active_id, "acknowledged", RiskSource::Person, now, &region, nullptr);
            if (!motion_id.empty())
                log_event(store, motion_id, "acknowledged", RiskSource::Motion, now, nullptr, nullptr);
            return true;
        };
        std::atomic_uint64_t completed_frames{0};
        std::atomic<Clock::duration::rep> last_frame_tick{0};
        // 独立采样，即使摄像头没有帧也能更新 IMU 风险。
        ImuWorker imu(options.imu, [&](MotionChange change, Clock::time_point timestamp) {
            if (should_stop())
                return true;
            const std::lock_guard<std::mutex> lock(event_mutex);
            const auto event = change.active ? Event::RiskDetected : Event::RiskCleared;
            if (!on_event(event, RiskSource::Motion))
                return false;
            if (change.active)
                motion_id = event_id(++sequence);
            std::cout << "IMU " << (change.active ? "倾斜告警 · " : "倾斜解除 · ")
                      << std::lround(change.angle_degrees) << "°" << std::endl;
            log_event(store, motion_id, change.active ? "entered" : "cleared",
                      RiskSource::Motion, timestamp, nullptr, nullptr, {}, change.angle_degrees);
            if (!change.active)
                motion_id.clear();
            return true;
        }, options.imu_reference);
        DetectionPreview preview;
        if (options.preview_port) {
            auto status = [&] {
                const auto last_frame = last_frame_tick.load();
                const auto fresh = last_frame && Clock::now() - Clock::time_point(Clock::duration(last_frame)) < 3s;
                const auto alarm = options.alarm_state ? options.alarm_state() : AlarmState::Standby;
                const char* imu_state = "disabled";
                if (!options.imu.empty())
                    imu_state = !imu.available() ? "unavailable" : imu.calibrated() ? "ready" : "calibrating";
                std::ostringstream body;
                body << "{\"alarm\":\"" << alarm_state_name(alarm) << "\",\"inference_live\":"
                     << (fresh ? "true" : "false") << ",\"inferred_frames\":" << completed_frames.load()
                     << ",\"config_fallback\":" << (options.config_fallback ? "true" : "false")
                     << ",\"storage_state\":\"" << storage_state_name(store.state()) << '"'
                     << ",\"imu_state\":\"" << imu_state << '"'
                     << ",\"imu_reference_saved\":" << (imu.reference_saved() ? "true" : "false")
                     << ",\"remote_ack_enabled\":" << (token.empty() ? "false" : "true") << "}\n";
                return body.str();
            };
            auto acknowledge = [&] {
                const std::lock_guard<std::mutex> lock(event_mutex);
                if (should_stop())
                    return false;
                if (options.alarm_state && options.alarm_state() != AlarmState::Unacknowledged)
                    return true;
                return confirm(Event::Acknowledge, RiskSource::Person);
            };
            if (!preview.start(options.preview_port,
                               remote_routes(event_directory, token, std::move(status), std::move(acknowledge))))
                std::cerr << "远程服务启动失败，本地监控继续运行\n";
        }
        unsigned int generation = 0;
        CameraLoss loss;
        std::uint64_t inferred = 0;
        unsigned int frames = 0;
        std::optional<Benchmark> benchmark;
        if (options.benchmark_frames)
            benchmark.emplace(options.benchmark_frames);
        const auto started = Clock::now();
        auto last_status = started;
        auto last_jpeg = Clock::time_point::min();
        auto last_nv12 = Clock::time_point::min();
        bool camera_fault = false;
        bool inference_fault = false;
        while (!should_stop() && !input.quit && !imu.failed()) {
            {
                const std::lock_guard<std::mutex> lock(event_mutex);
                if (!input.check(confirm))
                    return false;
            }
            if (input.quit || should_stop())
                break;

            const auto previous_generation = generation;
            auto frame = camera.next(generation, loss);
            if (generation != previous_generation) {
                presence.interrupt();
                if (!camera_fault)
                    std::cerr << "视频中断，等待摄像头恢复\n";
                camera_fault = true;
            }
            if (!frame)
                continue;
            if (should_stop())
                break;
            if (camera_fault) {
                std::cout << "摄像头已恢复" << std::endl;
                camera_fault = false;
            }
            if (frame->bytes.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
                continue;
            const auto decode_start = benchmark ? Clock::now() : Clock::time_point{};
            cv::Mat jpeg(1, static_cast<int>(frame->bytes.size()), CV_8UC1, frame->bytes.data());
            auto image = cv::imdecode(jpeg, cv::IMREAD_COLOR);
            const auto decoded = benchmark ? Clock::now() : Clock::time_point{};
            DetectionTiming timing{};
            float strongest = 0;
            if (image.empty() || !detector.detect(image, people, options.confidence, strongest,
                                                  benchmark ? &timing : nullptr)) {
                presence.interrupt();
                if (!inference_fault)
                    std::cerr << "当前帧无法完成检测，等待下一帧\n";
                inference_fault = true;
                continue;
            }
            inference_fault = false;
            if (should_stop())
                break;

            const auto inside = std::find_if(people.begin(), people.end(), [&](const auto& person) {
                return is_inside(person, region, image.size());
            });
            const auto change = presence.observe(inside != people.end(), frame->timestamp);
            const auto now = Clock::now();
            const bool send_jpeg = preview.has_jpeg_viewer() &&
                (last_jpeg == Clock::time_point::min() || now - last_jpeg >= 150ms);
            const bool send_nv12 = preview.has_nv12_viewer() &&
                (last_nv12 == Clock::time_point::min() || now - last_nv12 >= 100ms);
            const bool preview_frame = send_jpeg || send_nv12;
            if (preview_frame || change == PresenceRule::Change::Entered)
                draw_detections(image, people, &region);
            if (change == PresenceRule::Change::Entered) {
                const std::lock_guard<std::mutex> lock(event_mutex);
                if (!on_event(Event::RiskDetected, RiskSource::Person))
                    return false;
                active_id = event_id(++sequence);
                cv::Mat snapshot_image = preview_frame ? image.clone() : image;
                log_event(store, active_id, "entered", RiskSource::Person,
                          frame->timestamp, &region, &*inside, active_id + ".jpg", std::nullopt,
                          [image = std::move(snapshot_image)](std::vector<unsigned char>& jpeg) {
                              return cv::imencode(".jpg", image, jpeg);
                          });
            } else if (change == PresenceRule::Change::Cleared) {
                const std::lock_guard<std::mutex> lock(event_mutex);
                if (!on_event(Event::RiskCleared, RiskSource::Person))
                    return false;
                log_event(store, active_id, "cleared", RiskSource::Person,
                          frame->timestamp, &region, nullptr, {});
                active_id.clear();
            }

            if (preview_frame) {
                publish_preview(preview, image, people.size(), inside != people.end(),
                                strongest, options.confidence, frame->timestamp, send_nv12, send_jpeg);
                if (send_nv12)
                    last_nv12 = now;
                if (send_jpeg)
                    last_jpeg = now;
            }

            ++frames;
            ++inferred;
            completed_frames.store(inferred);
            last_frame_tick.store(Clock::now().time_since_epoch().count());
            if (benchmark && benchmark->sample(frame->timestamp, decode_start, decoded, timing,
                                               loss, detector.rga_frames())) {
                benchmark->report(image.size(), store.peak_queue_depth());
                break;
            }
            if (now - last_status >= 1s) {
                const double seconds = std::chrono::duration<double>(now - last_status).count();
                std::cout << "推理 " << std::lround(frames / seconds) << " FPS · 人数 " << people.size()
                          << " · 区域" << (inside == people.end() ? "无人" : "有人")
                          << " · 最高人物候选 " << score_text(strongest)
                          << " · 累计跳过旧帧 " << loss.replaced << std::endl;
                last_status = now;
                frames = 0;
            }
        }
        std::cout << "INFERENCE_STATS elapsed_ms="
                  << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started).count()
                  << " inferred=" << inferred << std::endl;
        return !imu.failed() && (!benchmark || benchmark->complete());
    } catch (const std::exception& error) {
        std::cerr << "实时检测失败 (" << error.what() << ")\n";
        return false;
    }
}
