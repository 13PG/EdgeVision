#include "config_store.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <thread>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace {

constexpr std::uint16_t device_address = 0x50;
constexpr std::array<std::uint8_t, 2> slots{0x40, 0x60};
constexpr std::size_t page_size = 8;
using Record = std::array<std::uint8_t, 32>;
constexpr std::array<std::uint8_t, 4> magic{'E', 'V', 'C', '4'};
constexpr unsigned fixed_scale = 10000;

int open_eeprom(const std::string& device)
{
    const int fd = open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        std::cerr << "无法打开 I2C 设备 " << device << " (" << std::strerror(errno) << ")\n";
        return -1;
    }

    // 先用 I2C_SLAVE 检查 0x50 是否已有内核驱动，避免绕过它进行访问。
    if (flock(fd, LOCK_EX) < 0 ||
        ioctl(fd, I2C_SLAVE, static_cast<unsigned long>(device_address)) < 0) {
        const int error = errno;
        close(fd);
        std::cerr << "无法访问 " << device << " 上的 0x50 (" << std::strerror(error) << ")\n";
        return -1;
    }
    return fd;
}

bool transfer(int fd, i2c_msg* messages, int count)
{
    i2c_rdwr_ioctl_data transaction{messages, static_cast<__u32>(count)};
    int result;
    do {
        result = ioctl(fd, I2C_RDWR, &transaction);
    } while (result < 0 && errno == EINTR);

    if (result == count)
        return true;
    if (result >= 0)
        errno = EIO;
    return false;
}


bool read_bytes(int fd, std::uint8_t offset, std::uint8_t* bytes, std::uint16_t length)
{
    i2c_msg messages[] = {
        {device_address, 0, 1, &offset},
        {device_address, I2C_M_RD, length, bytes},
    };
    return transfer(fd, messages, 2);
}

bool write_page(int fd, std::uint8_t offset, const std::uint8_t* bytes)
{
    std::array<std::uint8_t, page_size + 1> packet{};
    packet[0] = offset;
    std::copy_n(bytes, page_size, packet.begin() + 1);
    i2c_msg message{device_address, 0, packet.size(), packet.data()};
    if (!transfer(fd, &message, 1))
        return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return true;
}

std::uint32_t read_integer(const Record& record, std::size_t position, unsigned count)
{
    std::uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i)
        value |= std::uint32_t(record[position + i]) << (8 * i);
    return value;
}

void write_integer(Record& record, std::size_t position, unsigned count, std::uint32_t value)
{
    for (unsigned i = 0; i < count; ++i)
        record[position + i] = static_cast<std::uint8_t>(value >> (8 * i));
}

std::uint32_t crc32(const Record& record)
{
    std::uint32_t crc = 0xffffffff;
    for (std::size_t i = 0; i < 28; ++i) {
        crc ^= record[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (crc & 1u ? 0xedb88320u : 0u);
    }
    return ~crc;
}

bool ours(const Record& record)
{
    return std::equal(magic.begin(), magic.end(), record.begin()) &&
           record[4] == 1 && record[5] == record.size();
}

bool erased(const Record& record)
{
    return std::all_of(record.begin(), record.end(), [](auto byte) { return byte == 0xff; });
}

bool decode(const Record& record, Config& config)
{
    if (!ours(record) || record[6] > 1 || read_integer(record, 28, 4) != crc32(record))
        return false;
    float* fields[]{&config.left, &config.top, &config.right, &config.bottom, &config.confidence};
    for (unsigned i = 0; i < 5; ++i) {
        const auto fixed = read_integer(record, 12 + 2 * i, 2);
        if (fixed > fixed_scale)
            return false;
        *fields[i] = float(fixed) / fixed_scale;
    }
    config.buzzer_enabled = record[6] == 1;
    return config.left < config.right && config.top < config.bottom &&
           config.confidence > 0 && config.confidence < 1;
}

int latest(const std::array<Record, 2>& records)
{
    Config unused;
    const bool first = decode(records[0], unused);
    const bool second = decode(records[1], unused);
    if (!first)
        return second ? 1 : -1;
    if (!second)
        return 0;
    const auto distance = read_integer(records[1], 8, 4) - read_integer(records[0], 8, 4);
    return distance != 0 && distance < 0x80000000u ? 1 : 0;
}

bool read_slots(int fd, std::array<Record, 2>& records)
{
    for (unsigned i = 0; i < slots.size(); ++i)
        if (!read_bytes(fd, slots[i], records[i].data(), records[i].size()))
            return false;
    return true;
}

bool save_record(int fd, const Config& config)
{
    std::array<Record, 2> records{};
    if (!read_slots(fd, records))
        return false;
    const int current = latest(records);
    const unsigned target = current == 0 ? 1 : 0;
    if (!erased(records[target]) && !ours(records[target])) {
        std::cerr << "EEPROM 写入区域含有未知数据\n";
        return false;
    }
    Record next{};
    std::copy(magic.begin(), magic.end(), next.begin());
    next[4] = 1;
    next[5] = next.size();
    next[6] = config.buzzer_enabled;
    const float fields[]{config.left, config.top, config.right, config.bottom, config.confidence};
    for (unsigned i = 0; i < 5; ++i) {
        if (!std::isfinite(fields[i]) || fields[i] < 0 || fields[i] > 1)
            return false;
        write_integer(next, 12 + i * 2, 2, std::lround(fields[i] * fixed_scale));
    }
    if (current >= 0) {
        write_integer(next, 8, 4, read_integer(records[current], 8, 4));
        write_integer(next, 28, 4, crc32(next));
        if (records[current] == next)
            return true;
    }
    write_integer(next, 8, 4, read_integer(next, 8, 4) + 1);
    write_integer(next, 28, 4, crc32(next));
    Config checked;
    if (!decode(next, checked)) {
        std::cerr << "ROI 或置信度超出 EEPROM 配置精度\n";
        return false;
    }
    // 逐页写入备用槽，最后一页包含 CRC。当前有效槽留作恢复。
    for (unsigned i = 0; i < next.size(); i += page_size)
        if (!write_page(fd, slots[target] + i, next.data() + i))
            return false;
    Record verified{};
    return read_bytes(fd, slots[target], verified.data(), verified.size()) && verified == next;
}

bool read_config(int fd, Config& config)
{
    std::array<Record, 2> records{};
    bool ok = false;
    if (read_slots(fd, records)) {
        const int current = latest(records);
        if (current >= 0) {
            ok = decode(records[current], config);
            if (ours(records[1 - current])) {
                Config other;
                if (!decode(records[1 - current], other))
                    std::cerr << "EEPROM 有一槽校验失败，已使用有效槽\n";
            }
        } else if (erased(records[0]) && erased(records[1])) {
            std::uint8_t legacy = 0xff;
            ok = read_bytes(fd, 0, &legacy, 1) && (legacy <= 1 || legacy == 0xff);
            if (ok) {
                config = Config{};
                config.buzzer_enabled = legacy != 0;
            }
        }
    }
    if (!ok)
        std::cerr << "EEPROM 配置读取或校验失败\n";
    return ok;
}

} // namespace

bool load_eeprom_config(const std::string& device, Config& config)
{
    const int fd = open_eeprom(device);
    if (fd < 0)
        return false;
    const bool ok = read_config(fd, config);
    close(fd);
    return ok;
}

bool update_eeprom_config(const std::string& device, Config& config,
                          const std::function<void(Config&)>& update)
{
    const int fd = open_eeprom(device);
    if (fd < 0)
        return false;
    if (!read_config(fd, config)) {
        close(fd);
        return false;
    }
    update(config);
    const bool saved = save_record(fd, config);
    close(fd);
    if (!saved)
        std::cerr << "EEPROM 配置写入或回读校验失败\n";
    return saved;
}
