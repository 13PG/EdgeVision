#ifndef EDGEVISION_EVENT_STORE_H
#define EDGEVISION_EVENT_STORE_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class EventStore {
public:
    using Snapshot = std::function<bool(std::vector<unsigned char>&)>;
    enum class State { Starting, Ready, Fault };
    explicit EventStore(std::filesystem::path directory, std::size_t log_limit = 4 * 1024 * 1024,
                        std::size_t snapshot_limit = 128 * 1024 * 1024);
    ~EventStore();
    void enqueue(std::string row, std::string snapshot = {}, Snapshot encode = {});
    std::size_t peak_queue_depth();
    State state() const { return state_.load(); }

private:
    struct Entry {
        std::string row;
        std::string snapshot;
        Snapshot encode;
    };
    void run();
    std::filesystem::path directory_;
    std::size_t log_limit_;
    std::size_t snapshot_limit_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Entry> pending_;
    bool stopping_ = false;
    std::size_t dropped_ = 0;
    std::size_t peak_queue_depth_ = 0;
    std::atomic<State> state_{State::Starting};
    std::thread worker_;
};

#endif
