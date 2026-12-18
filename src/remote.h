#ifndef EDGEVISION_REMOTE_H
#define EDGEVISION_REMOTE_H

#include "preview.h"

#include <filesystem>
#include <functional>

std::string read_ack_token(const std::filesystem::path& path);

HttpHandler remote_routes(std::filesystem::path events, std::string token,
                          std::function<std::string()> status, std::function<bool()> acknowledge);

#endif
