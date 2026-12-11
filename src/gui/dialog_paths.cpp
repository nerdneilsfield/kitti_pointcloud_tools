#include "gui/dialog_paths.hpp"
#include "gui/ui_path.hpp"

#include "platform/utf8_path.hpp"

#include <cstdlib>
#include <optional>
#include <system_error>
#include <unordered_set>

namespace kpt::gui {
namespace {

namespace fs = std::filesystem;

std::optional<fs::path> homeDirectory() {
#ifdef _WIN32
  if (const wchar_t *value = _wgetenv(L"USERPROFILE"); value && *value)
    return fs::path(value);
  const wchar_t *drive = _wgetenv(L"HOMEDRIVE");
  const wchar_t *path = _wgetenv(L"HOMEPATH");
  if (drive && *drive && path && *path)
    return fs::path(std::wstring(drive) + path);
#else
  if (const char *value = std::getenv("HOME"); value && *value) {
    auto path = platform::pathFromUtf8(value);
    if (path)
      return path.value();
  }
#endif
  return std::nullopt;
}

bool isBrowsableDirectory(const fs::path &path) {
  std::error_code error;
  if (fs::is_directory(path, error))
    return true;
#ifdef _WIN32
  if (error && path.native().starts_with(L"\\\\")) {
    const fs::directory_iterator entries(path, error);
    return !error;
  }
#endif
  return false;
}

fs::path absoluteNormalized(fs::path path, const fs::path &base = {}) {
  std::error_code error;
  if (path.is_relative()) {
    auto anchor = base;
    if (anchor.empty())
      anchor = fs::current_path(error);
    else if (anchor.is_relative())
      anchor = fs::absolute(anchor, error);
    if (error)
      return path.lexically_normal();
    path = path.empty() ? std::move(anchor) : anchor / path;
  }

#ifdef _WIN32
  // Resolve Win32 roots without opening the share or following symlinks.
  auto absolute = fs::absolute(path, error);
  if (!error)
    path = std::move(absolute);
  path = path.lexically_normal().make_preferred();
  const auto &native = path.native();
  const bool extended_drive_root = native.size() == 7 &&
      native.starts_with(L"\\\\?\\") && native[5] == L':';
  if (path.has_relative_path() && !path.has_filename() && !extended_drive_root)
    path = path.parent_path();
  return path;
#else
  path = path.lexically_normal();
  const auto canonical = fs::weakly_canonical(path, error);
  return error ? path : canonical;
#endif
}

} // namespace

std::vector<DialogQuickAccess> dialogQuickAccessPaths() {
  std::vector<DialogQuickAccess> result;
  std::unordered_set<std::string> seen;
  const auto add = [&](std::string label_key, const fs::path &path) {
    if (path.empty())
      return;
    const auto normalized = absoluteNormalized(path);
    if (!isBrowsableDirectory(normalized))
      return;
    const auto key = platform::pathToUtf8(normalized);
    if (key && seen.insert(key.value()).second)
      result.push_back({std::move(label_key), normalized});
  };

  if (const auto home = homeDirectory()) {
    add("gui.dialog.home", *home);
    add("gui.dialog.desktop", *home / "Desktop");
    add("gui.dialog.downloads", *home / "Downloads");
    add("gui.dialog.documents", *home / "Documents");
  }
  std::error_code error;
  add("gui.dialog.current_directory", fs::current_path(error));
  return result;
}

platform::PlatformResult<fs::path>
dialogInitialDirectory(std::string_view current, bool directory) {
  fs::path candidate;
  if (!current.empty()) {
    auto supplied = platform::pathFromUtf8(unquoteUiPath(current));
    if (!supplied)
      return supplied.error();
    const auto &supplied_path = supplied.value();
    candidate = directory ? supplied_path : supplied_path.parent_path();
  }
  candidate = absoluteNormalized(std::move(candidate));

  while (!candidate.empty()) {
    if (isBrowsableDirectory(candidate))
      return candidate;
    const auto parent = candidate.parent_path();
    if (parent == candidate)
      break;
    candidate = parent;
  }
  return absoluteNormalized({});
}

platform::PlatformResult<fs::path>
normalizeDialogPath(std::string_view value,
                    std::string_view current_directory) {
  auto path = platform::pathFromUtf8(value);
  if (!path)
    return path.error();

  fs::path base;
  if (!current_directory.empty()) {
    auto current = platform::pathFromUtf8(current_directory);
    if (!current)
      return current.error();
    base = std::move(current).value();
  }
  return absoluteNormalized(std::move(path).value(), base);
}

platform::PlatformResult<fs::path>
selectedDialogDirectory(const std::map<std::string, std::string> &selection,
                        std::string_view current_path) {
  const auto &value =
      selection.empty() ? current_path : selection.begin()->second;
  return normalizeDialogPath(value, current_path);
}

} // namespace kpt::gui
