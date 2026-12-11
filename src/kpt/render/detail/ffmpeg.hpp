#pragma once

#include <filesystem>
#include <optional>

#ifdef _WIN32
#include <span>
#include <string>
#endif

namespace kpt::render_detail {

std::optional<std::filesystem::path> findFfmpegExecutable();

#ifdef _WIN32
std::wstring ffmpegCommandLine(std::span<const std::filesystem::path> args);
#endif

} // namespace kpt::render_detail
