#pragma once

#include <filesystem>
#include <string_view>
#include <system_error>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace kpt::platform::detail {

inline std::filesystem::file_status
inputStatus(const std::filesystem::path &path, std::error_code &error) {
#ifdef _WIN32
  namespace fs = std::filesystem;
  auto entry = path;
  while (entry.has_relative_path() && !entry.has_filename())
    entry = entry.parent_path();

  const auto classify = [](DWORD attributes, DWORD tag) {
    if (attributes & FILE_ATTRIBUTE_REPARSE_POINT) {
      if (tag == 0)
        return fs::file_status(fs::file_type::unknown);
      // Symlinks and junctions redirect name lookup. DFS and other metadata
      // reparse points can still be ordinary files or directories.
      if (IsReparseTagNameSurrogate(tag))
        return fs::file_status(fs::file_type::symlink);
    }
    return fs::file_status(attributes & FILE_ATTRIBUTE_DIRECTORY
                               ? fs::file_type::directory
                               : fs::file_type::regular);
  };

  WIN32_FIND_DATAW data{};
  if (const HANDLE search = FindFirstFileW(entry.c_str(), &data);
      search != INVALID_HANDLE_VALUE) {
    FindClose(search);
    error.clear();
    return classify(data.dwFileAttributes, data.dwReserved0);
  }

  const DWORD attributes = GetFileAttributesW(entry.c_str());
  if (attributes != INVALID_FILE_ATTRIBUTES &&
      !(attributes & FILE_ATTRIBUTE_REPARSE_POINT)) {
    error.clear();
    return classify(attributes, 0);
  }

  // FindFirstFileW cannot query some roots. Open the entry without following
  // a final reparse point and ask the filesystem for its attributes and tag.
  const HANDLE handle = CreateFileW(
      entry.c_str(), FILE_READ_ATTRIBUTES,
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
      OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT,
      nullptr);
  if (handle == INVALID_HANDLE_VALUE) {
    const DWORD open_error = GetLastError();
    const std::wstring_view name = entry.make_preferred().native();
    if (name.starts_with(L"\\\\") && !name.starts_with(L"\\\\.\\")) {
      const bool extended = name.starts_with(L"\\\\?\\");
      if (!extended || (name.size() > 8 &&
                        _wcsnicmp(name.data() + 4, L"UNC\\", 4) == 0)) {
        const std::size_t server = extended ? 8 : 2;
        const auto separator = name.find(L'\\', server);
        if (separator != std::wstring_view::npos && separator > server &&
            separator + 1 < name.size() &&
            name.find(L'\\', separator + 1) == std::wstring_view::npos &&
            name.substr(separator + 1) != L"." &&
            name.substr(separator + 1) != L"..") {
          // A share root is a network endpoint with no local leaf to follow.
          const fs::directory_iterator entries(entry, error);
          if (!error)
            return fs::file_status(fs::file_type::directory);
        }
      }
    }
    error.assign(static_cast<int>(open_error), std::system_category());
    return fs::file_status(fs::file_type::none);
  }
  FILE_ATTRIBUTE_TAG_INFO info{};
  bool queried = GetFileInformationByHandleEx(handle, FileAttributeTagInfo,
                                              &info, sizeof(info)) != FALSE;
  if (!queried) {
    BY_HANDLE_FILE_INFORMATION basic{};
    queried = GetFileInformationByHandle(handle, &basic) != FALSE;
    if (queried) {
      info.FileAttributes = basic.dwFileAttributes;
      info.ReparseTag = 0;
    }
  }
  if (!queried)
    error.assign(static_cast<int>(GetLastError()), std::system_category());
  CloseHandle(handle);
  if (!queried)
    return fs::file_status(fs::file_type::none);
  error.clear();
  return classify(info.FileAttributes, info.ReparseTag);
#else
  return std::filesystem::symlink_status(path, error);
#endif
}

} // namespace kpt::platform::detail
