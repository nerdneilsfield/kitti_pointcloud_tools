#pragma once

#include <string_view>

namespace kpt::gui {

// Windows "Copy as path" wraps paths in double quotes. Remove only that
// matching outer pair; spaces, backslashes and quotes inside are path data.
[[nodiscard]] inline std::string_view
unquoteUiPath(std::string_view value) noexcept {
  if (value.size() >= 2 && value.front() == '"' && value.back() == '"') {
    value.remove_prefix(1);
    value.remove_suffix(1);
  }
  return value;
}

} // namespace kpt::gui
