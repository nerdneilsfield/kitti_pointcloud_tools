#pragma once

#include "cli/legacy_gui_options.hpp"
#include "kpt/workflow/workflow.hpp"

#include <cstddef>
#include <filesystem>

namespace kpt::cli {

std::size_t runPlayerMp4(const workflow::SequenceOptions &sequence,
                         const std::filesystem::path &output,
                         const PlayerMp4Options &options, int fps,
                         ColorBy color_by);

} // namespace kpt::cli
