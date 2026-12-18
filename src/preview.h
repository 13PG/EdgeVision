#ifndef EDGEVISION_PREVIEW_H
#define EDGEVISION_PREVIEW_H

#include <cstdint>
#include <chrono>
#include <functional>
#include <string>
#include <string_view>

using PreviewTime = std::chrono::steady_clock::time_point;
using PreviewSink = std::function<bool(std::string_view, PreviewTime)>;
using PreviewSource = std::function<bool(const PreviewSink&)>;

struct HttpRequest {
    std::string method;
    std::string path;
    std::string authorization;
};

struct HttpResponse {
    std::string status;
    std::string content_type;
    std::string body;
};

using HttpHandler = std::function<HttpResponse(const HttpRequest&)>;

int open_preview_listener(std::uint16_t port);
// serve_preview 接管 listener，在退出时关闭它。
bool serve_preview(int listener, const PreviewSource& source,
                   const std::function<bool()>& should_stop = {}, const HttpHandler& handler = {},
                   const PreviewSource& nv12 = {});

bool serve_camera_preview(const std::string& device, std::uint16_t port);

#endif
