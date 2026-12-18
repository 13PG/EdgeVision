#include "config_store.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string_view>

#include <unistd.h>

bool load_config(const std::string& path, Config& config)
{
    std::FILE* input = std::fopen(path.c_str(), "r");
    if (!input) {
        const int error = errno;
        if (error == ENOENT) {
            config = Config{};
            return true;
        }
        std::cerr << "无法打开配置 " << path << " (" << std::strerror(error) << ")\n";
        return false;
    }

    char bytes[32];
    const auto length = std::fread(bytes, 1, sizeof(bytes), input);
    const bool failed = std::ferror(input);
    std::fclose(input);
    if (failed) {
        std::cerr << "读取配置失败 " << path << '\n';
        return false;
    }

    std::string_view text(bytes, length);
    if (!text.empty() && text.back() == '\n')
        text.remove_suffix(1);
    if (text == "buzzer_enabled=1")
        config.buzzer_enabled = true;
    else if (text == "buzzer_enabled=0")
        config.buzzer_enabled = false;
    else {
        std::cerr << "配置格式错误 " << path
                  << "（应为 buzzer_enabled=0 或 buzzer_enabled=1）\n";
        return false;
    }
    return true;
}

bool save_config(const std::string& path, const Config& config)
{
    std::string temporary = path + ".XXXXXX";
    const int fd = mkstemp(temporary.data());
    if (fd < 0) {
        const int error = errno;
        std::cerr << "无法创建配置临时文件 " << path
                  << " (" << std::strerror(error) << ")\n";
        return false;
    }

    const std::string_view text = config.buzzer_enabled
        ? "buzzer_enabled=1\n" : "buzzer_enabled=0\n";
    ssize_t written;
    do {
        written = write(fd, text.data(), text.size());
    } while (written < 0 && errno == EINTR);

    int error = 0;
    if (written < 0)
        error = errno;
    else if (static_cast<std::size_t>(written) != text.size())
        error = EIO;
    else if (fsync(fd) < 0)
        error = errno;
    if (close(fd) < 0 && !error)
        error = errno;

    // 完整写入同目录的临时文件后，再替换正式配置。
    if (!error && std::rename(temporary.c_str(), path.c_str()) < 0)
        error = errno;
    if (error) {
        unlink(temporary.c_str());
        std::cerr << "保存配置失败 " << path << " (" << std::strerror(error) << ")\n";
        return false;
    }
    return true;
}
