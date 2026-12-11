#include "kpt/render/detail/ffmpeg.hpp"

#include <string>
#include <system_error>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <cstdlib>
#include <string_view>
#include <unistd.h>
#endif

namespace kpt::render_detail {
namespace {

#if defined(_WIN32)

bool isExecutable(const std::filesystem::path &candidate) {
  std::error_code error;
  return std::filesystem::is_regular_file(candidate, error);
}

void appendPathCandidates(std::vector<std::filesystem::path> &out) {
  const DWORD length = ::GetEnvironmentVariableW(L"PATH", nullptr, 0);
  if (length == 0)
    return;
  std::wstring value(length, L'\0');
  const DWORD copied = ::GetEnvironmentVariableW(L"PATH", value.data(), length);
  if (copied == 0 || copied >= length)
    return;
  value.resize(copied);
  std::size_t begin = 0;
  while (begin < value.size()) {
    const std::size_t end = value.find(L';', begin);
    const std::wstring entry = value.substr(begin, end - begin);
    if (!entry.empty())
      out.emplace_back(entry);
    if (end == std::wstring::npos)
      break;
    begin = end + 1;
  }
}

// Quotes one argument for CreateProcessW's command line, following the
// backslash/quote rules documented for CommandLineToArgvW.
std::wstring quoteArgument(const std::wstring &value) {
  std::wstring quoted = L"\"";
  std::size_t backslashes = 0;
  for (const wchar_t character : value) {
    if (character == L'\\') {
      ++backslashes;
      continue;
    }
    if (character == L'"') {
      quoted.append(backslashes * 2U + 1U, L'\\');
      quoted.push_back(L'"');
      backslashes = 0;
      continue;
    }
    quoted.append(backslashes, L'\\');
    backslashes = 0;
    quoted.push_back(character);
  }
  quoted.append(backslashes * 2U, L'\\');
  quoted.push_back(L'"');
  return quoted;
}

#else

bool isExecutable(const std::filesystem::path &candidate) {
  std::error_code error;
  if (!std::filesystem::is_regular_file(candidate, error))
    return false;
  return ::access(candidate.c_str(), X_OK) == 0;
}

void appendPathCandidates(std::vector<std::filesystem::path> &out) {
  const char *path = std::getenv("PATH");
  if (path == nullptr)
    return;
  std::string_view remaining(path);
  while (true) {
    const std::size_t colon = remaining.find(':');
    const std::string_view entry = remaining.substr(0, colon);
    if (!entry.empty())
      out.emplace_back(std::string(entry));
    if (colon == std::string_view::npos)
      break;
    remaining.remove_prefix(colon + 1);
  }
}

#endif

} // namespace

std::optional<std::filesystem::path> findFfmpegExecutable() {
  std::vector<std::filesystem::path> directories;
  appendPathCandidates(directories);
#if defined(__APPLE__)
  // A packaged .app started from Finder inherits no shell PATH, so the
  // Homebrew prefixes that actually hold ffmpeg are searched explicitly.
  directories.emplace_back("/opt/homebrew/bin");
  directories.emplace_back("/usr/local/bin");
#endif
#if defined(_WIN32)
  constexpr const char *kExecutableName = "ffmpeg.exe";
#else
  constexpr const char *kExecutableName = "ffmpeg";
#endif
  for (const auto &directory : directories) {
    const std::filesystem::path candidate = directory / kExecutableName;
    if (isExecutable(candidate))
      return candidate;
  }
  return std::nullopt;
}

#if defined(_WIN32)
std::wstring ffmpegCommandLine(std::span<const std::filesystem::path> args) {
  std::wstring command_line;
  for (const auto &arg : args) {
    if (!command_line.empty())
      command_line.push_back(L' ');
    command_line += quoteArgument(arg.native());
  }
  return command_line;
}
#endif

} // namespace kpt::render_detail
