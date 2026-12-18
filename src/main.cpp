#include "alarm_events.h"
#include "camera.h"
#include "config_store.h"
#include "preview.h"
#ifdef EDGEVISION_WITH_RKNN
#include "vision.h"
#endif

#include <atomic>
#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstring>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>

#include <fcntl.h>
#include <unistd.h>

struct Options {
    std::string led_dir = "/sys/class/leds";
    std::optional<std::string> config_path;
    std::string eeprom_device;
    std::optional<bool> buzzer_update;
#ifdef EDGEVISION_WITH_RKNN
    VisionOptions vision;
    std::optional<Region> region;
    std::optional<float> confidence;
#endif
};

// Signal handlers can use plain lock-free atomic operations.
static_assert(std::atomic_bool::is_always_lock_free);
static std::atomic_bool stop_requested{false};

static bool parse_port(std::string_view text, std::uint16_t& port)
{
    unsigned int number = 0;
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, number);
    if (parsed.ec != std::errc{} || parsed.ptr != end || number == 0 || number > 65535)
        return false;
    port = static_cast<std::uint16_t>(number);
    return true;
}

#ifdef EDGEVISION_WITH_RKNN
static bool parse_preprocess(std::string_view value, bool& use_rga)
{
    use_rga = value == "rga";
    return use_rga || value == "cpu";
}
#endif

static bool parse_options(int argc, char* argv[], Options& options, int first_option)
{
    if (argc < first_option || (argc - first_option) % 2 != 0)
        return false;

    for (int index = first_option; index < argc; index += 2) {
        const std::string_view name = argv[index];
        const std::string_view value = argv[index + 1];
        if (value.empty())
            return false;
        if (name == "--led-dir")
            options.led_dir = value;
        else if (name == "--config")
            options.config_path = value;
        else if (name == "--eeprom")
            options.eeprom_device = value;
        else if (name == "--buzzer" && (value == "on" || value == "off"))
            options.buzzer_update = value == "on";
#ifdef EDGEVISION_WITH_RKNN
        else if (name == "--roi" && parse_region(value, options.region.emplace()))
            continue;
        else if (name == "--confidence" && parse_confidence(value, options.confidence.emplace()))
            continue;
        else if (name == "--preview-port" && first_option > 1 &&
                 parse_port(value, options.vision.preview_port))
            continue;
        else if (name == "--imu" && first_option > 1)
            options.vision.imu = value;
        else if (name == "--imu-reference" && first_option > 1)
            options.vision.imu_reference = value;
        else if (name == "--ack-token-file" && first_option > 1)
            options.vision.ack_token_file = value;
        else if (name == "--preprocess" && first_option > 1 &&
                 parse_preprocess(value, options.vision.use_rga))
            continue;
        else if (name == "--benchmark-frames" && first_option > 1) {
            const auto end = value.data() + value.size();
            auto& frames = options.vision.benchmark_frames;
            const auto result = std::from_chars(value.data(), end, frames);
            if (result.ec != std::errc{} || result.ptr != end || frames == 0 || frames > 10000)
                return false;
        }
#endif
        else
            return false;
    }
#ifdef EDGEVISION_WITH_RKNN
    if (!options.vision.ack_token_file.empty() && !options.vision.preview_port)
        return false;
    if (!options.vision.imu_reference.empty() && options.vision.imu.empty())
        return false;
#endif
    return !options.config_path || options.eeprom_device.empty();
}

static void request_stop(int)
{
    const int saved_errno = errno;
    // 让等待终端输入的循环退出，由主流程关闭声光输出。
    if (!stop_requested.exchange(true, std::memory_order_relaxed)) {
        close(STDIN_FILENO);
    }
    errno = saved_errno;
}

static bool write_level(const std::string& path, bool high)
{
    const int fd = open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        std::cerr << "无法打开 " << path << " (" << std::strerror(errno) << ")\n";
        return false;
    }

    ssize_t written;
    do {
        written = write(fd, high ? "1\n" : "0\n", 2);
    } while (written < 0 && errno == EINTR);
    const int error = written < 0 ? errno : EIO;
    close(fd);

    if (written != 2) {
        std::cerr << "无法设置 " << path << " (" << std::strerror(error) << ")\n";
        return false;
    }
    return true;
}

static bool set_outputs(const std::string& led, const std::string& buzzer,
                        AlarmState state, const Config& config)
{
    // 已确认仍属于活跃风险，只有蜂鸣器静音。
    const bool ring = state == AlarmState::Unacknowledged && config.buzzer_enabled;
    const bool buzzer_ok = write_level(buzzer, ring);
    const bool led_ok = write_level(led, state != AlarmState::Standby);
    return buzzer_ok && led_ok;
}

static void show_state(AlarmState state, const Config& config)
{
    switch (state) {
    case AlarmState::Standby:
        std::cout << "待机 · 灯灭 · 蜂鸣器停" << std::endl;
        break;
    case AlarmState::Unacknowledged:
        std::cout << "报警 · 灯亮 · "
                  << (config.buzzer_enabled ? "蜂鸣器响" : "蜂鸣器关闭（配置）")
                  << std::endl;
        break;
    case AlarmState::Acknowledged:
        std::cout << "已确认 · 灯保持亮 · 蜂鸣器静音" << std::endl;
        break;
    }
}

int main(int argc, char* argv[])
{
#ifdef EDGEVISION_WITH_RKNN
    if (argc > 1 && std::string_view(argv[1]) == "detect") {
        float confidence = 0.5f;
        bool use_rga = false;
        if (argc >= 5 && (argc - 5) % 2 == 0) {
            int index = 5;
            for (; index < argc; index += 2) {
                const std::string_view name = argv[index];
                if (name == "--confidence" && parse_confidence(argv[index + 1], confidence))
                    continue;
                if (name == "--preprocess" && parse_preprocess(argv[index + 1], use_rga))
                    continue;
                break;
            }
            if (index == argc)
                return detect_people_in_file(argv[2], argv[3], argv[4], confidence, use_rga) ? 0 : 1;
        }
        std::cerr << "用法 " << argv[0] << " detect RKNN模型 输入图片 输出图片"
                  << " [--confidence 阈值] [--preprocess cpu|rga]\n";
        return 2;
    }
    const bool monitor = argc > 1 && std::string_view(argv[1]) == "monitor";
#else
    constexpr bool monitor = false;
#endif

    if (argc > 1 && std::string_view(argv[1]) == "preview") {
        std::uint16_t port = 0;
        if (argc == 4 && argv[2][0] != '\0' && parse_port(argv[3], port))
            return serve_camera_preview(argv[2], port) ? 0 : 1;
        std::cerr << "用法 " << argv[0] << " preview 视频设备 端口(1-65535)\n";
        return 2;
    }

    if (argc > 1 && std::string_view(argv[1]) == "snapshot") {
        if (argc != 4 || argv[2][0] == '\0' || argv[3][0] == '\0') {
            std::cerr << "用法 " << argv[0] << " snapshot 视频设备 JPEG文件\n";
            return 2;
        }
        return save_camera_snapshot(argv[2], argv[3]) ? 0 : 1;
    }

    Options options;
    bool tuning = false;
    const bool parsed = parse_options(argc, argv, options, monitor ? 5 : 1);
#ifdef EDGEVISION_WITH_RKNN
    tuning = options.region.has_value() || options.confidence.has_value();
#endif
    if (!parsed || (!monitor && tuning && options.eeprom_device.empty()) ||
        (monitor && (options.buzzer_update || !argv[2][0] || !argv[3][0] || !argv[4][0]))) {
        std::cerr << "用法 " << argv[0]
                  << " [--config 文件 | --eeprom I2C设备] [--buzzer on|off] [--led-dir 目录]\n"
                  << "     " << argv[0] << " snapshot 视频设备 JPEG文件\n"
                  << "     " << argv[0] << " preview 视频设备 端口\n";
#ifdef EDGEVISION_WITH_RKNN
        std::cerr << "     " << argv[0] << " detect RKNN模型 输入图片 输出图片\n"
                  << "     " << argv[0] << " monitor 视频设备 RKNN模型 事件目录"
                  << " [--roi 左,上,右,下] [--confidence 阈值] [--preview-port 端口]"
                  << " [--config 文件 | --eeprom I2C设备] [--imu auto|IIO目录] [--imu-reference 文件]"
                  << " [--preprocess cpu|rga] [--benchmark-frames 1-10000]"
                  << " [--ack-token-file 文件]\n";
#endif
        return 2;
    }

    const bool use_eeprom = !options.eeprom_device.empty();
    const std::string config_source = use_eeprom
        ? options.eeprom_device : options.config_path.value_or("edgevision.conf");

    Config config;
    if (!monitor && (options.buzzer_update || tuning)) {
        const auto update = [&](Config& value) {
            if (options.buzzer_update)
                value.buzzer_enabled = *options.buzzer_update;
#ifdef EDGEVISION_WITH_RKNN
            if (options.region) {
                value.left = options.region->left;
                value.top = options.region->top;
                value.right = options.region->right;
                value.bottom = options.region->bottom;
            }
            if (options.confidence)
                value.confidence = *options.confidence;
#endif
        };
        bool saved;
        if (use_eeprom) {
            saved = update_eeprom_config(config_source, config, update);
        } else {
            update(config);
            saved = save_config(config_source, config);
        }
        if (!saved)
            return 1;
        std::cout << "已保存 buzzer_enabled=" << config.buzzer_enabled
                  << " roi=" << config.left << ',' << config.top << ',' << config.right << ','
                  << config.bottom << " confidence=" << config.confidence << " 到 " << config_source << '\n';
        return 0;
    }

    struct sigaction action {};
    action.sa_handler = request_stop;
    sigfillset(&action.sa_mask);
    for (int signal : {SIGINT, SIGTERM, SIGHUP}) {
        if (sigaction(signal, &action, nullptr) < 0) {
            std::cerr << "无法注册退出信号处理 (" << std::strerror(errno) << ")\n";
            return 1;
        }
    }

    const auto led = options.led_dir + "/gpio1a4/brightness";
    const auto buzzer = options.led_dir + "/gpio1b0/brightness";
    auto state = AlarmState::Standby;
    if (!set_outputs(led, buzzer, state, config))
        return 1;
    const bool loaded = use_eeprom ? load_eeprom_config(config_source, config)
                                   : load_config(config_source, config);
    if (!loaded) {
        if (!monitor || !use_eeprom)
            return 1;
        config = Config{};
        std::cerr << "配置故障：EEPROM 不可用或内容无效，使用默认配置继续监控\n";
    }

    std::cout << "启动配置 buzzer_enabled=" << (config.buzzer_enabled ? 1 : 0)
              << "，来源 " << (loaded ? config_source : "默认配置") << '\n';
    std::cout << (monitor ? "监控中，直接回车确认，q + 回车退出\n"
                          : "r + 回车触发风险，直接回车确认，c + 回车解除，q + 回车退出\n");
    show_state(state, config);

    AlarmEvents alarms;
    std::mutex alarm_mutex;
    bool alarm_ok = true;
    const auto on_event = [&](Event event, RiskSource source) {
        // 摄像头、IMU 和回车确认共享一次声光状态更新。
        const std::lock_guard<std::mutex> lock(alarm_mutex);
        if (!alarm_ok)
            return false;
        const auto next = alarms.apply(event, source);
        if (next != state && !set_outputs(led, buzzer, next, config)) {
            alarm_ok = false;
            return false;
        }
        state = next;
        show_state(state, config);
        return true;
    };

#ifdef EDGEVISION_WITH_RKNN
    if (monitor) {
        options.vision.region = options.region.value_or(
            Region{config.left, config.top, config.right, config.bottom});
        options.vision.confidence = options.confidence.value_or(config.confidence);
        options.vision.config_fallback = !loaded;
        options.vision.alarm_state = [&] {
            const std::lock_guard<std::mutex> lock(alarm_mutex);
            return state;
        };
        const bool monitored = monitor_people(argv[2], argv[3], argv[4], options.vision, on_event,
                                               [] { return stop_requested.load(std::memory_order_relaxed); });
        const bool stopped = set_outputs(led, buzzer, AlarmState::Standby, config);
        return monitored && stopped ? 0 : 1;
    }
#endif

    int result = 0;
    std::string command;
    while (!stop_requested && std::getline(std::cin, command) && !stop_requested) {
        Event event;
        if (command == "r")
            event = Event::RiskDetected;
        else if (command.empty())
            event = Event::Acknowledge;
        else if (command == "c")
            event = Event::RiskCleared;
        else if (command == "q")
            break;
        else {
            std::cout << "请输入 r、c、q，或直接按回车" << std::endl;
            continue;
        }

        if (!on_event(event, RiskSource::Person)) {
            result = 1;
            break;
        }
    }

    if (!set_outputs(led, buzzer, AlarmState::Standby, config))
        result = 1;
    return result;
}
