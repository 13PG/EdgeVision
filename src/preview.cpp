#include "preview.h"

#include "camera.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <future>
#include <iostream>
#include <string_view>

#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

using Clock = std::chrono::steady_clock;
constexpr auto client_timeout = std::chrono::seconds(2);
constexpr std::size_t max_request_size = 8192;

constexpr std::string_view preview_page = R"(<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>EdgeVision 实时预览</title>
<link rel="icon" href="data:,">
<style>
body { margin: 0; min-height: 100vh; display: grid; place-items: center; background: #151515; color: #fff; }
img { display: block; width: min(100vw, 960px); max-height: 100vh; object-fit: contain; }
</style>
<img src="/stream.mjpg" alt="摄像头实时画面">
</html>)";

bool wait_socket(int socket, short events, Clock::time_point deadline)
{
    for (;;) {
        const auto now = Clock::now();
        if (now >= deadline)
            return false;
        const auto wait = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
        pollfd descriptor{socket, events, 0};
        const int result = poll(&descriptor, 1, static_cast<int>(wait.count()));
        if (result < 0 && errno == EINTR)
            continue;
        return result > 0 && (descriptor.revents & events);
    }
}

bool send_bytes(int client, std::string_view bytes, Clock::time_point deadline)
{
    while (!bytes.empty() && wait_socket(client, POLLOUT, deadline)) {
        const ssize_t written = send(client, bytes.data(), bytes.size(), MSG_NOSIGNAL);
        if (written < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
            continue;
        if (written <= 0)
            return false;
        bytes.remove_prefix(static_cast<std::size_t>(written));
    }
    return bytes.empty();
}

HttpRequest read_request(int client)
{
    const auto deadline = Clock::now() + client_timeout;
    std::string request;
    char buffer[1024];
    while (request.size() < max_request_size && wait_socket(client, POLLIN, deadline)) {
        const ssize_t length = recv(client, buffer, sizeof(buffer), 0);
        if (length < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
            continue;
        if (length <= 0)
            return {};
        request.append(buffer, static_cast<std::size_t>(length));
        if (request.size() > max_request_size)
            return {};
        if (request.find("\r\n\r\n") == std::string::npos)
            continue;

        const auto end_of_line = request.find("\r\n");
        const std::string_view line(request.data(), end_of_line);
        const auto method_end = line.find(' ');
        if (method_end == std::string_view::npos)
            return {};
        const auto path_end = line.find(' ', method_end + 1);
        if (path_end == std::string_view::npos || path_end == method_end + 1 ||
            line[method_end + 1] != '/')
            return {};
        const auto protocol = line.substr(path_end + 1);
        if (protocol != "HTTP/1.1" && protocol != "HTTP/1.0")
            return {};
        HttpRequest result{std::string(line.substr(0, method_end)),
            std::string(line.substr(method_end + 1, path_end - method_end - 1)), {}};
        bool has_authorization = false;
        for (auto begin = end_of_line + 2; begin < request.size();) {
            const auto end = request.find("\r\n", begin);
            if (end == begin)
                break;
            const std::string_view header(request.data() + begin, end - begin);
            const auto colon = header.find(':');
            if (colon == std::string_view::npos)
                return {};
            std::string name(header.substr(0, colon));
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char ch) {
                return ch >= 'A' && ch <= 'Z' ? ch - 'A' + 'a' : ch;
            });
            if (name == "authorization") {
                if (has_authorization)
                    return {};
                has_authorization = true;
                const auto value = header.find_first_not_of(" \t", colon + 1);
                if (value != std::string_view::npos)
                    result.authorization = header.substr(value, header.find_last_not_of(" \t") - value + 1);
            }
            begin = end + 2;
        }
        return result;
    }
    return {};
}

void send_response(int client, const std::string& status, const std::string& content_type,
                   std::string_view body)
{
    const auto deadline = Clock::now() + client_timeout;
    const std::string header = "HTTP/1.1 " + status + "\r\nConnection: close\r\n"
        "Cache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nContent-Type: " + content_type +
        "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n";
    if (send_bytes(client, header, deadline))
        send_bytes(client, body, deadline);
}

void send_preview_stream(int client, const PreviewSource& source, const char* content_type)
{
    bool sent_header = false;
    const bool captured = source([&](std::string_view frame, PreviewTime captured_at) {
        const auto now = Clock::now();
        const auto deadline = now + client_timeout;
        if (!sent_header) {
            sent_header = send_bytes(client,
                "HTTP/1.1 200 OK\r\nConnection: close\r\nCache-Control: no-store\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=edgevisionframe\r\n\r\n",
                deadline);
            if (!sent_header)
                return false;
        }

        const auto age = std::chrono::duration_cast<std::chrono::microseconds>(now - captured_at).count();
        const std::string part_header = std::string("--edgevisionframe\r\nContent-Type: ") + content_type +
            "\r\nContent-Length: " + std::to_string(frame.size()) +
            "\r\nX-Frame-Age-Us: " + std::to_string(age) + "\r\n\r\n";
        return send_bytes(client, part_header, deadline) && send_bytes(client, frame, deadline) &&
               send_bytes(client, "\r\n", deadline);
    });
    if (!captured && !sent_header)
        send_response(client, "503 Service Unavailable", "text/plain; charset=utf-8",
                      "摄像头暂不可用。检查接线和采集节点后刷新页面。\n");
}

void serve_client(int client, const PreviewSource& source, const PreviewSource& nv12, const HttpHandler& handler,
                  std::atomic_uint& stream_count, unsigned int stream_limit)
{
    const auto request = read_request(client);
    if (request.path.empty()) {
        send_response(client, "400 Bad Request", "text/plain", "Bad request\n");
    } else if (request.method == "GET" && request.path == "/") {
        send_response(client, "200 OK", "text/html; charset=utf-8", preview_page);
    } else if (request.method == "GET" &&
               (request.path == "/stream.mjpg" || (nv12 && request.path == "/stream.nv12"))) {
        const bool raw = request.path == "/stream.nv12";
        if (raw) {
            // Keep the sender's queue near one raw frame when the encoder falls behind.
            const int send_buffer = 256 * 1024;
            setsockopt(client, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
        }
        if (stream_count.fetch_add(1) < stream_limit)
            send_preview_stream(client, raw ? nv12 : source, raw ? "application/octet-stream" : "image/jpeg");
        else
            send_response(client, "503 Service Unavailable", "text/plain", "Preview connections full\n");
        --stream_count;
    } else if (handler) {
        const auto response = handler(request);
        send_response(client, response.status, response.content_type, response.body);
    } else {
        send_response(client, "404 Not Found", "text/plain", "Not found\n");
    }
}

} // namespace

int open_preview_listener(std::uint16_t port)
{
    const int listener = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (listener < 0) {
        std::cerr << "无法创建预览 socket (" << std::strerror(errno) << ")\n";
        return -1;
    }

    const int reuse = 1;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);
    if (setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0 ||
        bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0 ||
        listen(listener, 4) < 0) {
        std::cerr << "无法在 127.0.0.1:" << port << " 启动预览 ("
                  << std::strerror(errno) << ")\n";
        close(listener);
        return -1;
    }

    std::cout << "预览已启动 http://127.0.0.1:" << port << "/" << std::endl;
    return listener;
}

bool serve_preview(int listener, const PreviewSource& source,
                   const std::function<bool()>& should_stop, const HttpHandler& handler,
                   const PreviewSource& nv12)
{
    std::atomic_uint stream_count{0};
    std::array<std::future<void>, 6> clients;
    while (!should_stop || !should_stop()) {
        pollfd descriptor{listener, POLLIN, 0};
        const int ready = poll(&descriptor, 1, should_stop ? 150 : -1);
        if (ready == 0 || (ready < 0 && errno == EINTR))
            continue;
        if (ready < 0 || !(descriptor.revents & POLLIN)) {
            std::cerr << "预览监听异常\n";
            close(listener);
            return false;
        }
        const int client = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
        if (client < 0) {
            if (errno == EINTR || errno == ECONNABORTED || errno == EAGAIN || errno == EWOULDBLOCK)
                continue;
            std::cerr << "接受预览连接失败 (" << std::strerror(errno) << ")\n";
            close(listener);
            return false;
        }

        if (!handler) {
            serve_client(client, source, nv12, handler, stream_count, 1);
            close(client);
            continue;
        }

        const auto slot = std::find_if(clients.begin(), clients.end(), [](const auto& task) {
            return !task.valid() || task.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        });
        if (slot == clients.end()) {
            close(client);
            continue;
        }
        try {
            *slot = std::async(std::launch::async, [client, &source, &nv12, &handler, &stream_count] {
                try {
                    serve_client(client, source, nv12, handler, stream_count, 2);
                } catch (const std::exception& error) {
                    std::cerr << "远程请求处理失败 (" << error.what() << ")\n";
                }
                close(client);
            });
        } catch (const std::system_error& error) {
            close(client);
            std::cerr << "无法启动远程连接 (" << error.what() << ")\n";
        }
    }
    close(listener);
    return true;
}

bool serve_camera_preview(const std::string& device, std::uint16_t port)
{
    const int listener = open_preview_listener(port);
    if (listener < 0)
        return false;
    return serve_preview(listener, [&](const PreviewSink& send) {
        return capture_mjpeg(device, [&](const JpegFrame& frame) {
            return send({reinterpret_cast<const char*>(frame.data), frame.size}, Clock::now());
        });
    });
}
