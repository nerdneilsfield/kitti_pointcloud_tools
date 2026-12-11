#include "platform/detail/atomic_replace.hpp"
#include "platform/native_file.hpp"

#include <memory>

namespace kpt::platform::detail {
namespace {

class WindowsAtomicReplace final : public AtomicReplace {
public:
  PlatformResult<void>
  replace(const std::filesystem::path &source,
          const std::filesystem::path &destination) override {
    const auto replaced = replaceFileAtomically(source, destination);
    if (!replaced) {
      return PlatformError{PlatformErrorCode::SettingsIoFailed,
                           "cannot atomically replace settings file",
                           replaced.error().system_error};
    }
    return {};
  }
};

} // namespace

std::unique_ptr<AtomicReplace> createAtomicReplace() {
  return std::make_unique<WindowsAtomicReplace>();
}

} // namespace kpt::platform::detail
