#include "imu.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <utility>

#include <unistd.h>

namespace {

std::string current_boot_id()
{
    std::ifstream input("/proc/sys/kernel/random/boot_id");
    std::string boot_id;
    return std::getline(input, boot_id) && boot_id.size() == 36 ? boot_id : std::string{};
}

bool load_reference(const std::string& path, const std::string& boot_id, MotionRule& rule)
{
    if (path.empty() || boot_id.empty())
        return false;
    std::ifstream input(path);
    input.imbue(std::locale::classic());
    std::string format;
    std::string saved_boot;
    Acceleration sample{};
    if (!(input >> format >> saved_boot >> sample[0] >> sample[1] >> sample[2]) ||
        format != "EVIMU1" || saved_boot != boot_id)
        return false;
    return (input >> std::ws).eof() && rule.restore_reference(sample);
}

bool save_reference(const std::string& path, const std::string& boot_id, const Acceleration& sample)
{
    if (boot_id.empty())
        return false;
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << "EVIMU1 " << boot_id << '\n' << std::setprecision(17)
           << sample[0] << ' ' << sample[1] << ' ' << sample[2] << '\n';
    const auto data = output.str();

    auto temporary = path + ".XXXXXX";
    const int fd = mkstemp(temporary.data());
    if (fd < 0)
        return false;
    std::size_t offset = 0;
    while (offset < data.size()) {
        const auto count = write(fd, data.data() + offset, data.size() - offset);
        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0)
            break;
        offset += static_cast<std::size_t>(count);
    }
    const bool closed = close(fd) == 0;
    if (offset == data.size() && closed && std::rename(temporary.c_str(), path.c_str()) == 0)
        return true;
    unlink(temporary.c_str());
    return false;
}

std::filesystem::path find_sensor(const std::string& source)
{
    if (source != "auto")
        return source;

    std::error_code error;
    std::filesystem::directory_iterator entry("/sys/bus/iio/devices", error);
    const std::filesystem::directory_iterator end;
    for (; !error && entry != end; entry.increment(error)) {
        std::ifstream name(entry->path() / "name");
        std::string value;
        if (std::getline(name, value) && value == "edge-mpu6050")
            return entry->path();
    }
    return {};
}

class ImuSource {
public:
    bool open(const std::string& source)
    {
        path_ = find_sensor(source);
        if (path_.empty())
            return false;
        std::ifstream scale(path_ / "in_accel_scale");
        return (scale >> scale_) && std::isfinite(scale_) && scale_ > 0;
    }

    std::optional<Acceleration> read() const
    {
        const char* files[] = {"in_accel_x_raw", "in_accel_y_raw", "in_accel_z_raw"};
        Acceleration sample{};
        for (std::size_t i = 0; i < sample.size(); ++i) {
            std::ifstream channel(path_ / files[i]);
            int raw = 0;
            if (!(channel >> raw))
                return std::nullopt;
            sample[i] = raw * scale_;
            if (!std::isfinite(sample[i]))
                return std::nullopt;
        }
        return sample;
    }

private:
    std::filesystem::path path_;
    double scale_ = 0;
};

} // namespace

ImuWorker::ImuWorker(const std::string& source, Handler on_change, const std::string& reference_file)
{
    if (!source.empty()) {
        thread_ = std::thread([this, source, on_change = std::move(on_change), reference_file] {
            try {
                monitor(source, on_change, reference_file);
            } catch (const std::exception& error) {
                std::cerr << "IMU 采样任务退出 (" << error.what() << ")\n";
                failed_ = true;
            }
        });
    }
}

ImuWorker::~ImuWorker()
{
    stopping_ = true;
    if (thread_.joinable())
        thread_.join();
}

void ImuWorker::monitor(const std::string& source, const Handler& on_change, const std::string& reference_file)
{
    using Clock = MotionRule::Clock;
    using namespace std::chrono_literals;
    ImuSource sensor;
    MotionRule rule;
    const auto boot_id = reference_file.empty() ? std::string{} : current_boot_id();
    const bool restored = load_reference(reference_file, boot_id, rule);
    calibrated_ = restored;
    reference_saved_ = restored;
    bool opened = false;
    bool fault = false;
    const auto started = Clock::now();
    auto next_read = started;
    std::optional<Clock::time_point> last_sample;
    std::uint64_t valid_samples = 0;
    std::uint64_t failed_attempts = 0;
    std::uint64_t gaps_over_250ms = 0;
    auto max_gap = Clock::duration::zero();
    if (restored)
        std::cout << "IMU 已恢复本次开机的姿态基准" << std::endl;
    else
        std::cout << "IMU 正在等待静止姿态，用于建立本次开机的告警基准" << std::endl;
    while (!stopping_) {
        if (Clock::now() >= next_read) {
            if (!opened)
                opened = sensor.open(source);
            const auto sample = opened ? sensor.read() : std::nullopt;
            const auto now = Clock::now();
            if (!sample) {
                available_ = false;
                ++failed_attempts;
                if (!fault)
                    std::cerr << "IMU 暂不可用，等待 IIO 设备 " << source << '\n';
                fault = true;
                opened = false;
                rule.interrupt();
                next_read = now + 1s;
            } else {
                available_ = true;
                ++valid_samples;
                if (last_sample) {
                    const auto gap = now - *last_sample;
                    max_gap = std::max(max_gap, gap);
                    if (gap > 250ms)
                        ++gaps_over_250ms;
                }
                last_sample = now;
                if (fault)
                    std::cout << "IMU 数据已恢复" << std::endl;
                fault = false;
                const bool calibrated = rule.calibrated();
                const auto change = rule.observe(*sample, now);
                if (!calibrated && rule.calibrated()) {
                    if (!reference_file.empty()) {
                        reference_saved_ = save_reference(reference_file, boot_id, *rule.reference());
                        if (!reference_saved_)
                            std::cerr << "IMU 无法保存本次开机姿态，当前进程仍使用已校准基准\n";
                    }
                    calibrated_ = true;
                    std::cout << "IMU 静止姿态已校准，开始监测倾斜" << std::endl;
                }
                if (change && !stopping_ && !on_change(*change, now)) {
                    failed_ = true;
                    break;
                }
                next_read = now + 50ms;
            }
        }
        std::this_thread::sleep_for(50ms);
    }
    std::cout << "IMU_STATS elapsed_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started).count()
              << " valid_samples=" << valid_samples << " failed_attempts=" << failed_attempts
              << " gaps_over_250ms=" << gaps_over_250ms << " max_gap_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_gap).count() << std::endl;
}
