#include "cli/legacy_player_mp4.hpp"

#include "kpt/render/detail/ffmpeg.hpp"
#include "platform/native_file.hpp"

#include <algorithm>
#include <cstdint>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
#endif

namespace kpt::cli {
namespace {

namespace fs = std::filesystem;

#if defined(_WIN32)

std::system_error windowsError(const char *message) {
  return {static_cast<int>(::GetLastError()), std::system_category(), message};
}

struct Handle {
  HANDLE value = nullptr;
  ~Handle() { close(); }
  void close() {
    if (value && value != INVALID_HANDLE_VALUE)
      ::CloseHandle(value);
    value = nullptr;
  }
};

class FfmpegPipe {
public:
  explicit FfmpegPipe(std::span<const fs::path> args) {
    auto command_line = render_detail::ffmpegCommandLine(args);
    SECURITY_ATTRIBUTES inheritable{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    Handle read;
    if (!::CreatePipe(&read.value, &input_.value, &inheritable, 0) ||
        !::SetHandleInformation(input_.value, HANDLE_FLAG_INHERIT, 0))
      throw windowsError("cannot create ffmpeg stdin pipe");

    Handle diagnostics;
    const HANDLE stderr_handle = ::GetStdHandle(STD_ERROR_HANDLE);
    if (!stderr_handle || stderr_handle == INVALID_HANDLE_VALUE ||
        !::DuplicateHandle(::GetCurrentProcess(), stderr_handle,
                           ::GetCurrentProcess(), &diagnostics.value, 0, TRUE,
                           DUPLICATE_SAME_ACCESS)) {
      diagnostics.value = ::CreateFileW(
          L"NUL", GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
          &inheritable, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
      if (diagnostics.value == INVALID_HANDLE_VALUE)
        throw windowsError("cannot open ffmpeg diagnostics stream");
    }

    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    startup.dwFlags = STARTF_USESTDHANDLES;
    startup.hStdInput = read.value;
    startup.hStdOutput = diagnostics.value;
    startup.hStdError = diagnostics.value;
    PROCESS_INFORMATION process{};
    if (!::CreateProcessW(args.front().c_str(), command_line.data(), nullptr,
                          nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr,
                          &startup, &process))
      throw windowsError("cannot start ffmpeg");
    process_.value = process.hProcess;
    ::CloseHandle(process.hThread);
  }

  FfmpegPipe(const FfmpegPipe &) = delete;
  FfmpegPipe &operator=(const FfmpegPipe &) = delete;
  ~FfmpegPipe() {
    if (process_.value) {
      ::TerminateProcess(process_.value, 1);
      ::WaitForSingleObject(process_.value, INFINITE);
    }
  }

  void writeFrame(std::span<const std::uint8_t> bytes) const {
    while (!bytes.empty()) {
      DWORD written = 0;
      if (!::WriteFile(input_.value, bytes.data(),
                       static_cast<DWORD>(bytes.size()), &written, nullptr))
        throw windowsError("cannot write frame to ffmpeg");
      if (written == 0)
        throw std::runtime_error("ffmpeg stdin accepted no frame data");
      bytes = bytes.subspan(written);
    }
  }

  void finish() {
    input_.close();
    if (::WaitForSingleObject(process_.value, INFINITE) != WAIT_OBJECT_0)
      throw windowsError("cannot wait for ffmpeg");
    DWORD status = 0;
    if (!::GetExitCodeProcess(process_.value, &status))
      throw windowsError("cannot read ffmpeg exit status");
    process_.close();
    if (status != 0)
      throw std::runtime_error("ffmpeg exited with status " +
                               std::to_string(status));
  }

private:
  Handle input_;
  Handle process_;
};

#else

struct Descriptor {
  int value = -1;
  ~Descriptor() { close(); }
  void close() {
    if (value >= 0)
      ::close(value);
    value = -1;
  }
};

struct SpawnActions {
  posix_spawn_file_actions_t value{};
  SpawnActions() { check(posix_spawn_file_actions_init(&value)); }
  ~SpawnActions() { posix_spawn_file_actions_destroy(&value); }

  static void check(int error) {
    if (error != 0)
      throw std::system_error(error, std::generic_category(),
                              "cannot configure ffmpeg stdin pipe");
  }
};

// The CLI streams on one thread. Report a closed pipe as a write error so
// stack unwinding can reap ffmpeg and remove the partial output.
struct IgnoreSigpipe {
  struct sigaction previous{};
  IgnoreSigpipe() {
    struct sigaction ignore{};
    ignore.sa_handler = SIG_IGN;
    sigemptyset(&ignore.sa_mask);
    if (::sigaction(SIGPIPE, &ignore, &previous) < 0)
      throw std::system_error(errno, std::generic_category(),
                              "cannot handle early ffmpeg exit");
  }
  ~IgnoreSigpipe() { ::sigaction(SIGPIPE, &previous, nullptr); }
};

class FfmpegPipe {
public:
  explicit FfmpegPipe(std::span<const fs::path> args) {
    int ends[2];
    if (::pipe(ends) < 0)
      throw std::system_error(errno, std::generic_category(),
                              "cannot create ffmpeg stdin pipe");
    const Descriptor read{ends[0]};
    input_.value = ends[1];
    SpawnActions actions;
    SpawnActions::check(posix_spawn_file_actions_adddup2(
        &actions.value, read.value, STDIN_FILENO));
    if (read.value != STDIN_FILENO)
      SpawnActions::check(
          posix_spawn_file_actions_addclose(&actions.value, read.value));
    SpawnActions::check(
        posix_spawn_file_actions_addclose(&actions.value, input_.value));

    std::vector<std::string> owned;
    owned.reserve(args.size());
    for (const auto &arg : args)
      owned.push_back(arg.native());
    std::vector<char *> argv;
    argv.reserve(owned.size() + 1);
    for (auto &arg : owned)
      argv.push_back(arg.data());
    argv.push_back(nullptr);

    const int error = ::posix_spawn(&pid_, args.front().c_str(), &actions.value,
                                    nullptr, argv.data(), environ);
    if (error != 0)
      throw std::system_error(error, std::generic_category(),
                              "cannot start ffmpeg");
  }

  FfmpegPipe(const FfmpegPipe &) = delete;
  FfmpegPipe &operator=(const FfmpegPipe &) = delete;
  ~FfmpegPipe() {
    if (pid_ > 0) {
      ::kill(pid_, SIGKILL);
      int status = 0;
      while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
      }
    }
  }

  void writeFrame(std::span<const std::uint8_t> bytes) const {
    while (!bytes.empty()) {
      const auto written = ::write(input_.value, bytes.data(), bytes.size());
      if (written < 0 && errno == EINTR)
        continue;
      if (written <= 0)
        throw std::system_error(written < 0 ? errno : EIO,
                                std::generic_category(),
                                "cannot write frame to ffmpeg");
      bytes = bytes.subspan(static_cast<std::size_t>(written));
    }
  }

  void finish() {
    input_.close();
    int status = 0;
    pid_t waited;
    do {
      waited = ::waitpid(pid_, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited < 0) {
      const int error = errno;
      if (error == ECHILD)
        pid_ = -1;
      throw std::system_error(error, std::generic_category(),
                              "cannot wait for ffmpeg");
    }
    pid_ = -1;
    if (WIFEXITED(status) && WEXITSTATUS(status) != 0)
      throw std::runtime_error("ffmpeg exited with status " +
                               std::to_string(WEXITSTATUS(status)));
    if (!WIFEXITED(status))
      throw std::runtime_error("ffmpeg terminated unexpectedly");
  }

private:
  Descriptor input_;
  pid_t pid_ = -1;
};

#endif

fs::path createMp4StagingDirectory(const fs::path &parent) {
#if defined(_WIN32)
  std::random_device entropy;
  for (int attempt = 0; attempt < 64; ++attempt) {
    const auto token = (static_cast<std::uint64_t>(entropy()) << 32U) ^
                       static_cast<std::uint64_t>(entropy());
    auto directory = parent / (".part-" + std::to_string(token));
    if (::CreateDirectoryW(directory.c_str(), nullptr))
      return directory;
    const auto error = ::GetLastError();
    if (error != ERROR_ALREADY_EXISTS && error != ERROR_FILE_EXISTS)
      throw std::system_error(static_cast<int>(error), std::system_category(),
                              "cannot create MP4 staging directory");
  }
  throw std::runtime_error("cannot create a unique MP4 staging directory");
#else
  auto pattern = (parent / ".part-XXXXXX").native();
  if (!::mkdtemp(pattern.data()))
    throw std::system_error(errno, std::generic_category(),
                            "cannot create MP4 staging directory");
  return fs::path(std::move(pattern));
#endif
}

struct TemporaryMp4 {
  explicit TemporaryMp4(const fs::path &parent) : TemporaryMp4() {
    directory_ = createMp4StagingDirectory(parent);
    path = directory_ / "video.mp4";
#if !defined(_WIN32)
    // The final rename preserves the temporary file's permissions.
    const Descriptor file{
        ::open(path.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0600)};
    if (file.value < 0)
      throw std::system_error(errno, std::generic_category(),
                              "cannot reserve temporary MP4");
#endif
  }

  TemporaryMp4(const TemporaryMp4 &) = delete;
  TemporaryMp4 &operator=(const TemporaryMp4 &) = delete;
  ~TemporaryMp4() {
    std::error_code ignored;
    if (!path.empty())
      fs::remove(path, ignored);
    if (!directory_.empty())
      fs::remove(directory_, ignored);
  }

  fs::path path;

private:
  TemporaryMp4() = default;
  fs::path directory_;
};

RenderColorMode renderColorMode(ColorBy color_by) {
  switch (color_by) {
  case ColorBy::RGB:
  case ColorBy::Label:
    return RenderColorMode::RGB;
  case ColorBy::Intensity:
    return RenderColorMode::Intensity;
  case ColorBy::Z:
    return RenderColorMode::Z;
  case ColorBy::None:
    return RenderColorMode::Solid;
  }
  throw std::invalid_argument("unknown MP4 color mode");
}

} // namespace

std::size_t runPlayerMp4(const workflow::SequenceOptions &sequence,
                         const fs::path &output,
                         const PlayerMp4Options &options, int fps,
                         ColorBy color_by) {
  auto inputs = workflow::enumerate(sequence.input_dir, sequence.glob);
  // A video or another encoder's temporary MP4 can be in the input directory.
  std::erase_if(inputs, [](const fs::path &input) {
    auto extension = input.extension().native();
    if (extension.empty())
      extension = input.filename().native();
    for (auto &character : extension) {
      if (character >= 'A' && character <= 'Z')
        character += 'a' - 'A';
    }
    return extension == fs::path(".mp4").native();
  });
  const workflow::SequenceSource source(sequence, std::move(inputs));
  if (source.empty())
    throw std::runtime_error("sequence contains no frames to encode");
  const auto ffmpeg = render_detail::findFfmpegExecutable();
  if (!ffmpeg)
    throw std::runtime_error("ffmpeg executable is required for --mp4");

  auto render = options.render;
  render.color_mode = renderColorMode(color_by);
  const auto destination = fs::absolute(output);
  fs::create_directories(destination.parent_path());
  TemporaryMp4 temporary(destination.parent_path());
  const std::vector<fs::path> args{*ffmpeg,
                                   "-nostdin",
                                   "-hide_banner",
                                   "-loglevel",
                                   "error",
                                   "-y",
                                   "-f",
                                   "rawvideo",
                                   "-pix_fmt",
                                   "rgb24",
                                   "-s",
                                   std::to_string(render.width) + "x" +
                                       std::to_string(render.height),
                                   "-r",
                                   std::to_string(fps),
                                   "-i",
                                   "-",
                                   "-vf",
                                   "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                                   "-c:v",
                                   "libx264",
                                   "-pix_fmt",
                                   "yuv420p",
                                   "-movflags",
                                   "+faststart",
                                   temporary.path};

  FfmpegPipe encoder(args);
#if !defined(_WIN32)
  const IgnoreSigpipe ignore_sigpipe;
#endif
  for (std::size_t index = 0; index < source.size(); ++index) {
    const auto frame = source.load(index);
    const auto camera =
        interpolateCameraAngle(options.views, index, source.size());
    const auto image = renderCameraView(frame.cloud, render, camera);
    encoder.writeFrame(image.pixels());
  }
  encoder.finish();
  if (fs::file_size(temporary.path) == 0)
    throw std::runtime_error("ffmpeg produced no MP4 output");

  const auto published =
      platform::replaceFileAtomically(temporary.path, destination);
  if (!published)
    throw std::system_error(published.error().system_error,
                            published.error().message);
  temporary.path.clear();
  for (const auto &warning : published.value().post_commit_warnings)
    spdlog::warn("{}: {}", warning.message, warning.system_error.message());
  return source.size();
}

} // namespace kpt::cli
