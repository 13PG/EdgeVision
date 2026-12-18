#include "event_store.h"

#include <algorithm>
#include <cerrno>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <unordered_set>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace fs = std::filesystem;
namespace {
struct Fd {
    int value;
    ~Fd() { if (value >= 0) close(value); }
};

[[noreturn]] void fail(const char* operation)
{
    throw std::system_error(errno, std::generic_category(), operation);
}

bool write_all(int fd, const void* bytes, std::size_t size)
{
    const auto* data = static_cast<const char*>(bytes);
    while (size) {
        const auto count = write(fd, data, size);
        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0)
            return false;
        data += count;
        size -= count;
    }
    return true;
}

void recover_tail(const fs::path& log)
{
    Fd fd{open(log.c_str(), O_RDWR | O_CLOEXEC)};
    if (fd.value < 0) {
        if (errno == ENOENT)
            return;
        fail("打开日志检查尾部");
    }
    off_t end = lseek(fd.value, 0, SEEK_END);
    if (end < 0)
        fail("定位日志尾部");
    off_t position = end;
    char buffer[4096];
    while (position > 0) {
        const auto length = static_cast<std::size_t>(std::min<off_t>(position, sizeof(buffer)));
        position -= length;
        if (pread(fd.value, buffer, length, position) != static_cast<ssize_t>(length))
            fail("读取日志尾部");
        const auto* last = std::find(std::make_reverse_iterator(buffer + length),
                                    std::make_reverse_iterator(buffer), '\n').base();
        if (last != buffer) {
            position += last - buffer;
            break;
        }
    }
    if (position != end) {
        if (ftruncate(fd.value, position) < 0 || fsync(fd.value) < 0)
            fail("修复日志尾部");
        std::cerr << "EventStore：已恢复断开的 JSONL 尾记录\n";
    }
}

void sync_dir(const fs::path& dir)
{
    Fd fd{open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC)};
    if (fd.value < 0 || fsync(fd.value) < 0)
        fail("同步事件目录");
}

void save_snapshot(const fs::path& path, const std::vector<unsigned char>& jpeg)
{
    auto temporary = path.string() + ".XXXXXX";
    Fd fd{mkstemp(temporary.data())};
    if (fd.value < 0)
        fail("创建截图临时文件");
    try {
        if (!write_all(fd.value, jpeg.data(), jpeg.size()) || fsync(fd.value) < 0)
            fail("同步截图");
        fs::rename(temporary, path);
        sync_dir(path.parent_path());
    } catch (...) {
        unlink(temporary.c_str());
        throw;
    }
}

std::uintmax_t snapshot_usage(const fs::path& directory)
{
    std::uintmax_t total = 0;
    for (const auto& entry : fs::directory_iterator(directory))
        if (entry.is_regular_file())
            total += entry.file_size();
    return total;
}

void reconcile_snapshots(const fs::path& directory)
{
    const auto snapshots = directory / "snapshots";
    if (!fs::exists(snapshots))
        return;
    std::unordered_set<std::string> referenced;
    constexpr std::string_view key = "\"snapshot\":\"snapshots/";
    for (const auto* name : {"events.jsonl", "events.jsonl.1", "events.jsonl.2"}) {
        const auto log = directory / name;
        if (!fs::exists(log))
            continue;
        std::ifstream input(log);
        if (!input)
            throw std::runtime_error("无法读取历史事件索引");
        std::string row;
        while (std::getline(input, row)) {
            const auto pos = row.find(key);
            if (pos == std::string::npos)
                continue;
            const auto start = pos + key.size();
            const auto end = row.find('"', start);
            if (end != std::string::npos)
                referenced.insert(row.substr(start, end - start));
        }
        if (input.bad())
            throw std::runtime_error("无法读完历史事件索引");
    }
    std::size_t missing = 0;
    for (const auto& name : referenced)
        if (!fs::exists(snapshots / name))
            ++missing;
    if (missing)
        std::cerr << "EventStore：历史记录缺少 " << missing << " 张截图\n";

    for (const auto& entry : fs::directory_iterator(snapshots)) {
        if (!entry.is_regular_file())
            continue;
        const auto name = entry.path().filename().string();
        const auto suffix = name.find(".jpg");
        if (suffix != std::string::npos && suffix > 0 &&
            name.substr(0, suffix).find_first_not_of("0123456789-") == std::string::npos &&
            !referenced.count(name))
            fs::remove(entry.path());
    }
}
} // namespace

EventStore::EventStore(fs::path directory, std::size_t log_limit, std::size_t snapshot_limit)
    : directory_(std::move(directory)), log_limit_(log_limit), snapshot_limit_(snapshot_limit),
      worker_([this] { run(); })
{
}

EventStore::~EventStore()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
    if (dropped_)
        std::cerr << "EventStore：队列已满，丢弃 " << dropped_ << " 条事件\n";
}

void EventStore::enqueue(std::string row, std::string snapshot, Snapshot encode)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_.size() >= 128) {
            ++dropped_;
            return;
        }
        if (pending_.size() >= 8) {
            snapshot.clear();
            encode = {};
        }
        pending_.push_back({std::move(row), std::move(snapshot), std::move(encode)});
        peak_queue_depth_ = std::max(peak_queue_depth_, pending_.size());
    }
    ready_.notify_one();
}

std::size_t EventStore::peak_queue_depth()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    return peak_queue_depth_;
}

void EventStore::run()
{
    const auto log = directory_ / "events.jsonl";
    const auto snapshots = directory_ / "snapshots";
    bool initialized = false;
    bool fault = false;
    Fd lock_file{-1};
    const auto initialize = [&] {
        fs::create_directories(directory_);
        if (lock_file.value < 0) {
            Fd candidate{open((directory_ / ".events.lock").c_str(),
                              O_CREAT | O_RDWR | O_CLOEXEC, 0600)};
            if (candidate.value < 0 || flock(candidate.value, LOCK_EX | LOCK_NB) < 0)
                fail("锁定事件目录");
            std::swap(lock_file.value, candidate.value);
        }
        recover_tail(log);
        reconcile_snapshots(directory_);
        initialized = true;
    };
    try {
        initialize();
        state_ = State::Ready;
    } catch (const std::exception& error) {
        std::cerr << "EventStore：存储故障 " << error.what() << '\n';
        fault = true;
        state_ = State::Fault;
    }
    for (;;) {
        Entry entry;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [&] { return stopping_ || !pending_.empty(); });
            if (pending_.empty())
                return;
            entry = std::move(pending_.front());
            pending_.pop_front();
        }
        try {
            if (!initialized)
                initialize();
            if (fs::exists(log) && fs::file_size(log) >= log_limit_) {
                const auto retired = directory_ / "events.jsonl.2";
                if (fs::exists(retired))
                    fs::remove(retired);
                const auto previous = directory_ / "events.jsonl.1";
                if (fs::exists(previous))
                    fs::rename(previous, retired);
                fs::rename(log, previous);
                sync_dir(directory_);
                reconcile_snapshots(directory_);
            }
            if (entry.encode) {
                try {
                    std::vector<unsigned char> jpeg;
                    fs::create_directories(snapshots);
                    if (entry.encode(jpeg) && snapshot_usage(snapshots) + jpeg.size() <= snapshot_limit_) {
                        save_snapshot(snapshots / entry.snapshot, jpeg);
                        entry.row.insert(entry.row.size() - 2, ",\"snapshot\":\"snapshots/" + entry.snapshot + "\"");
                    } else {
                        std::cerr << "EventStore：截图编码失败或已到容量上限\n";
                    }
                } catch (const std::exception& error) {
                    std::cerr << "EventStore：截图保存失败 " << error.what() << '\n';
                }
            }
            Fd fd{open(log.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644)};
            if (fd.value < 0 || !write_all(fd.value, entry.row.data(), entry.row.size()) ||
                fsync(fd.value) < 0)
                fail("写入事件日志");
            sync_dir(directory_);
            fault = false;
            state_ = State::Ready;
        } catch (const std::exception& error) {
            initialized = false;
            state_ = State::Fault;
            if (!fault)
                std::cerr << "EventStore：存储故障 " << error.what() << '\n';
            fault = true;
        }
    }
}
