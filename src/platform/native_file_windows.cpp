#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include "platform/native_file.hpp"

#include <windows.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace kpt::platform {
namespace {

PlatformError replaceError(const char *message) {
  return {PlatformErrorCode::NativeFileIoFailed,
          message,
          {static_cast<int>(GetLastError()), std::system_category()}};
}

bool isRemotePath(const std::filesystem::path &path) {
  std::error_code error;
  auto absolute = std::filesystem::absolute(path, error);
  if (error)
    return false;
  absolute.make_preferred();
  std::wstring_view name = absolute.native();
  if (name.starts_with(L"\\\\?\\")) {
    name.remove_prefix(4);
    if (name.size() >= 4 && _wcsnicmp(name.data(), L"UNC\\", 4) == 0)
      return true;
  } else if (name.starts_with(L"\\\\")) {
    return !name.starts_with(L"\\\\.\\");
  }
  const auto root = std::filesystem::path(name).root_path();
  return !root.empty() && GetDriveTypeW(root.c_str()) == DRIVE_REMOTE;
}

PlatformResult<NativeFileCommit>
movePath(const std::filesystem::path &source,
         const std::filesystem::path &destination, bool overwrite) {
  const DWORD flags = MOVEFILE_WRITE_THROUGH |
                      (overwrite ? MOVEFILE_REPLACE_EXISTING : 0);
  if (MoveFileExW(source.c_str(), destination.c_str(), flags) != FALSE)
    return NativeFileCommit{};
  const DWORD error = GetLastError();
  if (!overwrite && (error == ERROR_FILE_EXISTS || error == ERROR_ALREADY_EXISTS))
    return NativeFileCommit{false, false, {}};
  SetLastError(error);
  return replaceError("cannot atomically move file");
}

PlatformResult<void> verifyOpenPath(HANDLE file, const std::filesystem::path &path) {
  BY_HANDLE_FILE_INFORMATION opened{};
  if (GetFileInformationByHandle(file, &opened) == FALSE)
    return replaceError("cannot identify temporary output handle");
  const HANDLE named = CreateFileW(
      path.c_str(), FILE_READ_ATTRIBUTES,
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
      OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (named == INVALID_HANDLE_VALUE)
    return replaceError("cannot inspect named output");
  BY_HANDLE_FILE_INFORMATION entry{};
  const bool queried = GetFileInformationByHandle(named, &entry) != FALSE;
  const DWORD error = queried ? ERROR_SUCCESS : GetLastError();
  CloseHandle(named);
  if (!queried) {
    SetLastError(error);
    return replaceError("cannot identify named output");
  }
  if ((entry.dwFileAttributes & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY)) ||
      (opened.nFileIndexHigh == 0 && opened.nFileIndexLow == 0) ||
      opened.dwVolumeSerialNumber != entry.dwVolumeSerialNumber ||
      opened.nFileIndexHigh != entry.nFileIndexHigh ||
      opened.nFileIndexLow != entry.nFileIndexLow) {
    SetLastError(ERROR_INVALID_DATA);
    return replaceError("named output does not match temporary output handle");
  }
  return {};
}

void discardOpenFile(HANDLE file) {
  FILE_DISPOSITION_INFO disposition{};
  disposition.DeleteFile = TRUE;
  static_cast<void>(SetFileInformationByHandle(
      file, FileDispositionInfo, &disposition, sizeof(disposition)));
}

PlatformResult<NativeFileCommit>
renameOpenFile(HANDLE file, const std::filesystem::path &destination,
               bool overwrite) {
  std::filesystem::path absolute;
  try {
    absolute = std::filesystem::absolute(destination);
  } catch (const std::filesystem::filesystem_error &error) {
    return PlatformError{PlatformErrorCode::NativeFileIoFailed,
                         "cannot resolve output path", error.code()};
  }
  const std::wstring name = absolute.wstring();
  const auto name_bytes = name.size() * sizeof(wchar_t);
  const auto base = offsetof(FILE_RENAME_INFO, FileName);
  if (name_bytes > (std::numeric_limits<DWORD>::max)() - base)
    return PlatformError{PlatformErrorCode::NativeFileIoFailed,
                         "output path is too long", {}};
  const auto storage_bytes = base + name_bytes;
  std::vector<std::uint64_t> storage(
      (storage_bytes + sizeof(std::uint64_t) - 1U) / sizeof(std::uint64_t));
  auto *rename = reinterpret_cast<FILE_RENAME_INFO *>(storage.data());
  rename->ReplaceIfExists = overwrite ? TRUE : FALSE;
  rename->RootDirectory = nullptr;
  rename->FileNameLength = static_cast<DWORD>(name_bytes);
  if (name_bytes != 0)
    std::memcpy(rename->FileName, name.data(), name_bytes);
  if (SetFileInformationByHandle(file, FileRenameInfo, rename,
                                 static_cast<DWORD>(storage_bytes)) == FALSE) {
    const DWORD error = GetLastError();
    if (!overwrite &&
        (error == ERROR_FILE_EXISTS || error == ERROR_ALREADY_EXISTS))
      return NativeFileCommit{false, true, {}};
    SetLastError(error);
    return replaceError("cannot atomically publish open output");
  }
  return NativeFileCommit{true, true, {}};
}

} // namespace

PlatformResult<NativeFileCommit>
replaceFileAtomically(const std::filesystem::path &source,
                      const std::filesystem::path &destination) {
  if (ReplaceFileW(destination.c_str(), source.c_str(), nullptr, 0, nullptr,
                   nullptr) != FALSE) {
    return NativeFileCommit{};
  }
  const DWORD error = GetLastError();
  if (error == ERROR_FILE_NOT_FOUND || error == ERROR_PATH_NOT_FOUND ||
      error == ERROR_NOT_SUPPORTED || error == ERROR_INVALID_FUNCTION ||
      (error == ERROR_ACCESS_DENIED && isRemotePath(destination))) {
    return movePath(source, destination, true);
  }
  SetLastError(error);
  return replaceError("cannot replace file");
}

PlatformResult<NativeFileCommit>
moveFileAtomicallyIfAbsent(const std::filesystem::path &source,
                           const std::filesystem::path &destination) {
  return movePath(source, destination, false);
}

namespace {

class WindowsOutputFile final : public NativeOutputFile {
public:
  WindowsOutputFile(HANDLE file, std::filesystem::path path, bool remote)
      : file_(file), path_(std::move(path)), remote_(remote) {}
  ~WindowsOutputFile() override {
    if (!commit_)
      discardOpenFile(file_);
    CloseHandle(file_);
  }

  PlatformResult<void> write(std::span<const std::uint8_t> bytes) override {
    if (finished_) {
      SetLastError(ERROR_INVALID_HANDLE);
      return replaceError("temporary output is already finished");
    }
    std::size_t offset = 0;
    while (offset < bytes.size()) {
      const auto chunk = static_cast<DWORD>(std::min<std::size_t>(
          bytes.size() - offset, (std::numeric_limits<DWORD>::max)()));
      DWORD written = 0;
      if (WriteFile(file_, bytes.data() + offset, chunk, &written, nullptr) ==
          FALSE) {
        return replaceError("cannot write temporary output");
      }
      if (written == 0) {
        SetLastError(ERROR_WRITE_FAULT);
        return replaceError("cannot write temporary output");
      }
      offset += written;
    }
    return {};
  }

  PlatformResult<void> finish() override {
    if (file_ == INVALID_HANDLE_VALUE) {
      SetLastError(ERROR_INVALID_HANDLE);
      return replaceError("temporary output is already closed");
    }
    if (finished_)
      return {};
    if (FlushFileBuffers(file_) == FALSE)
      return replaceError("cannot flush temporary output");
    finished_ = true;
    return {};
  }

  PlatformResult<NativeFileCommit>
  publish(const std::filesystem::path &destination, bool overwrite) override {
    auto finished = finish();
    if (!finished)
      return finished.error();
    if (commit_)
      return *commit_;
    auto result = renameOpenFile(file_, destination, overwrite);
    if (!result && remote_ &&
        (result.error().system_error.value() == ERROR_NOT_SUPPORTED ||
         result.error().system_error.value() == ERROR_INVALID_FUNCTION)) {
      // SMB servers without handle rename may implement pathname rename.
      if (auto verified = verifyOpenPath(file_, path_); !verified)
        return verified.error();
      result = movePath(path_, destination, overwrite);
      if (result && result.value().published) {
        commit_ = std::move(result).value();
        if (auto verified = verifyOpenPath(file_, destination); !verified)
          commit_->post_commit_warnings.push_back(std::move(verified).error());
        return *commit_;
      }
    }
    if (result && result.value().published)
      commit_ = result.value();
    return result;
  }

private:
  HANDLE file_;
  std::filesystem::path path_;
  bool remote_;
  bool finished_ = false;
  std::optional<NativeFileCommit> commit_;
};

} // namespace

PlatformResult<std::unique_ptr<NativeOutputFile>>
openNativeOutputExclusively(const std::filesystem::path &path) {
  const bool remote = isRemotePath(path);
  const HANDLE file = CreateFileW(
      path.c_str(), GENERIC_WRITE | DELETE, remote ? FILE_SHARE_DELETE : 0,
      nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_WRITE_THROUGH,
      nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    const DWORD error = GetLastError();
    if (error == ERROR_FILE_EXISTS || error == ERROR_ALREADY_EXISTS)
      return std::unique_ptr<NativeOutputFile>{};
    SetLastError(error);
    return replaceError("cannot reserve temporary output");
  }
  try {
    return std::unique_ptr<NativeOutputFile>(
        std::make_unique<WindowsOutputFile>(file, path, remote));
  } catch (...) {
    discardOpenFile(file);
    static_cast<void>(CloseHandle(file));
    throw;
  }
}

} // namespace kpt::platform
