#include "remote.h"

#include <cerrno>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace {

struct File {
    int fd;
    ~File() { if (fd >= 0) close(fd); }
};

bool file_info(int fd, struct statx& info)
{
    return fd >= 0 && statx(fd, "", AT_EMPTY_PATH, STATX_TYPE | STATX_INO | STATX_SIZE, &info) == 0 &&
           S_ISREG(info.stx_mode);
}

std::string read_file(int fd, std::size_t limit)
{
    struct statx info{};
    if (!file_info(fd, info) || info.stx_size > limit)
        return {};

    // Read only the bytes present when this file was opened for a request.
    std::string bytes(static_cast<std::size_t>(info.stx_size), '\0');
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        const auto count = read(fd, bytes.data() + offset, bytes.size() - offset);
        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0)
            break;
        offset += static_cast<std::size_t>(count);
    }
    bytes.resize(offset);
    return bytes;
}

bool scan_newest(int directory, const std::function<bool(std::string_view)>& on_row)
{
    // When rotation overlaps a request two names can refer to one inode in sequence.
    // Read that inode only once. The next request sees the new directory layout.
    std::unordered_set<std::uint64_t> visited;
    for (const auto* name : {"events.jsonl", "events.jsonl.1", "events.jsonl.2"}) {
        const File file{openat(directory, name, O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW)};
        struct statx info{};
        if (!file_info(file.fd, info) || !visited.insert(info.stx_ino).second)
            continue;
        const auto bytes = read_file(file.fd, 5 * 1024 * 1024);
        auto end = bytes.rfind('\n');
        while (end != std::string::npos) {
            const auto previous = end ? bytes.rfind('\n', end - 1) : std::string::npos;
            const auto start = previous == std::string::npos ? 0 : previous + 1;
            const std::string_view row(bytes.data() + start, end - start);
            if (row.size() >= 2 && row.size() <= 8192 && row.front() == '{' && row.back() == '}' &&
                on_row(row))
                return true;
            end = previous;
        }
    }
    return false;
}

HttpResponse json(std::string status, std::string body)
{
    return {std::move(status), "application/json", std::move(body)};
}

HttpResponse list_events(int directory)
{
    std::string body = "{\"events\":[";
    unsigned int count = 0;
    scan_newest(directory, [&](std::string_view row) {
        if (count)
            body += ',';
        body += row;
        return ++count == 100;
    });
    return json("200 OK", body + "]}\n");
}

HttpResponse snapshot(int directory, std::string_view id)
{
    const auto missing = [] { return json("404 Not Found", "{\"error\":\"snapshot_not_found\"}\n"); };
    if (id.empty() || id.size() > 80 ||
        id.find_first_not_of("0123456789-") != std::string_view::npos)
        return missing();

    const auto name = std::string(id) + ".jpg";
    const auto event_field = "\"event_id\":\"" + std::string(id) + "\"";
    const auto snapshot_field = "\"snapshot\":\"snapshots/" + name + "\"";
    if (!scan_newest(directory, [&](std::string_view row) {
            return row.find(event_field) != std::string_view::npos &&
                   row.find(snapshot_field) != std::string_view::npos;
        }))
        return missing();

    const File snapshots{openat(directory, "snapshots", O_DIRECTORY | O_RDONLY | O_CLOEXEC | O_NOFOLLOW)};
    if (snapshots.fd < 0)
        return missing();
    const File file{openat(snapshots.fd, name.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW)};
    auto bytes = read_file(file.fd, 8 * 1024 * 1024);
    if (bytes.size() < 4 || bytes.compare(0, 2, "\xff\xd8") != 0 ||
        bytes.compare(bytes.size() - 2, 2, "\xff\xd9") != 0)
        return missing();
    return {"200 OK", "image/jpeg", std::move(bytes)};
}

bool authorized(std::string_view supplied, std::string_view expected)
{
    if (supplied.size() != expected.size())
        return false;
    unsigned char difference = 0;
    for (std::size_t index = 0; index < expected.size(); ++index)
        difference |= static_cast<unsigned char>(supplied[index] ^ expected[index]);
    return difference == 0;
}

} // namespace

std::string read_ack_token(const std::filesystem::path& path)
{
    const File file{open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW)};
    auto token = read_file(file.fd, 129);
    if (!token.empty() && token.back() == '\n')
        token.pop_back();
    if (token.size() < 32 || token.size() > 128 ||
        token.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-_") != std::string::npos)
        throw std::runtime_error("无法读取远程确认令牌，文件应包含 32–128 个字母、数字、- 或 _");
    return token;
}

HttpHandler remote_routes(std::filesystem::path events, std::string token,
                          std::function<std::string()> status, std::function<bool()> acknowledge)
{
    const auto authorization = token.empty() ? token : "Bearer " + token;
    return [events = std::move(events), authorization, status = std::move(status),
            acknowledge = std::move(acknowledge)](const HttpRequest& request) {
        if (request.path == "/ack") {
            if (request.method != "POST")
                return json("405 Method Not Allowed", "{\"error\":\"method_not_allowed\"}\n");
            if (authorization.empty())
                return json("404 Not Found", "{\"error\":\"remote_ack_disabled\"}\n");
            if (!authorized(request.authorization, authorization))
                return json("401 Unauthorized", "{\"error\":\"unauthorized\"}\n");
            if (!acknowledge())
                return json("503 Service Unavailable", "{\"error\":\"alarm_unavailable\"}\n");
            return json("200 OK", "{\"ok\":true}\n");
        }
        if (request.method != "GET")
            return json("405 Method Not Allowed", "{\"error\":\"method_not_allowed\"}\n");
        if (request.path == "/status")
            return json("200 OK", status());
        if (request.path == "/events" ||
            (request.path.find("/events/") == 0 && request.path.size() >= 17 &&
             request.path.compare(request.path.size() - 9, 9, "/snapshot") == 0)) {
            const File directory{open(events.c_str(), O_DIRECTORY | O_RDONLY | O_CLOEXEC | O_NOFOLLOW)};
            if (directory.fd < 0 && errno != ENOENT)
                return json("503 Service Unavailable", "{\"error\":\"event_store_unavailable\"}\n");
            if (request.path == "/events")
                return list_events(directory.fd);
            return snapshot(directory.fd, std::string_view(request.path).substr(8, request.path.size() - 17));
        }
        return json("404 Not Found", "{\"error\":\"not_found\"}\n");
    };
}
