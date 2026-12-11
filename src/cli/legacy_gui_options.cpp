#include "cli/legacy_gui_options.hpp"
#include "kpt/render/png_limits.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <type_traits>
#include <utility>

namespace kpt::cli {
namespace {

constexpr std::array<View, 10> kAllViews = {
    View::Front,         View::Right,        View::Back,
    View::Left,          View::Top,          View::Bottom,
    View::TopRightFront, View::TopLeftFront, View::BotRightFront,
    View::BotLeftFront,
};

struct Token {
  std::string_view name;
  std::optional<std::string_view> inline_value;
};

Token splitOption(std::string_view arg) {
  const auto equal = arg.find('=');
  if (equal == std::string_view::npos)
    return {arg, std::nullopt};
  return {arg.substr(0, equal), arg.substr(equal + 1)};
}

std::string_view trim(std::string_view value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string_view::npos)
    return {};
  return value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
}

template <typename T> std::optional<T> parseNumber(std::string_view value) {
  value = trim(value);
  if (value.starts_with('+'))
    value.remove_prefix(1);
  if (value.empty())
    return std::nullopt;
  T parsed{};
  if constexpr (std::is_floating_point_v<T>) {
    std::istringstream input{std::string(value)};
    input.imbue(std::locale::classic());
    input >> std::noskipws >> parsed;
    if (input.fail() || input.rdbuf()->sgetc() != std::char_traits<char>::eof())
      return std::nullopt;
  } else {
    const auto result =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (result.ec != std::errc{} || result.ptr != value.data() + value.size())
      return std::nullopt;
  }
  return parsed;
}

template <typename Options>
CliParseResult<Options> failure(std::string message) {
  return {std::nullopt, std::move(message)};
}

std::optional<std::string_view>
optionValue(const Token &token, std::span<const std::string_view> args,
            std::size_t &index, std::string &error) {
  if (token.inline_value)
    return token.inline_value;
  if (index + 1 >= args.size()) {
    error = "missing value for " + std::string(token.name);
    return std::nullopt;
  }
  ++index;
  return args[index];
}

std::optional<ColorBy> parseColorBy(std::string_view value, bool allow_label) {
  if (value == "intensity")
    return ColorBy::Intensity;
  if (value == "rgb")
    return ColorBy::RGB;
  if (value == "z")
    return ColorBy::Z;
  if (allow_label && value == "label")
    return ColorBy::Label;
  if (value == "none")
    return ColorBy::None;
  return std::nullopt;
}

std::optional<View> parseView(std::string_view value) {
  if (value == "front")
    return View::Front;
  if (value == "right")
    return View::Right;
  if (value == "back")
    return View::Back;
  if (value == "left")
    return View::Left;
  if (value == "top")
    return View::Top;
  if (value == "bottom")
    return View::Bottom;
  if (value == "toprightfront")
    return View::TopRightFront;
  if (value == "topleftfront")
    return View::TopLeftFront;
  if (value == "botrightfront")
    return View::BotRightFront;
  if (value == "botleftfront")
    return View::BotLeftFront;
  if (value == "topfront")
    return View::TopFront;
  return std::nullopt;
}

std::optional<RenderProjection> parseProjection(std::string_view value) {
  if (value == "orthographic")
    return RenderProjection::Orthographic;
  if (value == "perspective")
    return RenderProjection::Perspective;
  return std::nullopt;
}

std::optional<std::array<float, 3>> parseBackground(std::string_view value) {
  std::array<float, 3> result{};
  for (std::size_t index = 0; index < result.size(); ++index) {
    const auto comma = value.find(',');
    const auto component =
        index + 1 == result.size() ? value : value.substr(0, comma);
    if (index + 1 != result.size() && comma == std::string_view::npos)
      return std::nullopt;
    const auto parsed = parseNumber<float>(component);
    if (!parsed || !std::isfinite(*parsed) || *parsed < 0.0F || *parsed > 1.0F)
      return std::nullopt;
    result[index] = *parsed;
    if (index + 1 != result.size())
      value.remove_prefix(comma + 1);
  }
  if (value.find(',') != std::string_view::npos)
    return std::nullopt;
  return result;
}

CliParseResult<std::vector<View>> parseViews(std::string_view value) {
  if (value == "all")
    return {std::vector<View>(kAllViews.begin(), kAllViews.end()), {}};
  std::vector<View> views;
  while (true) {
    const auto comma = value.find(',');
    const auto item = trim(value.substr(0, comma));
    const auto view = parseView(item);
    if (!view)
      return failure<std::vector<View>>("unknown snapshot view: " +
                                        std::string(item));
    views.push_back(*view);
    if (comma == std::string_view::npos)
      break;
    value.remove_prefix(comma + 1);
  }
  if (views.empty())
    return failure<std::vector<View>>(
        "--snapshot-views requires at least one view");
  return {std::move(views), {}};
}

CliParseResult<std::vector<CameraAngle>>
parseCameraAngles(std::string_view value) {
  std::vector<CameraAngle> views;
  while (true) {
    const auto comma = value.find(',');
    const auto item = trim(value.substr(0, comma));
    const auto colon = item.find(':');
    if (item == "all") {
      for (const auto view : kAllViews)
        views.push_back(cameraAngle(view));
      views.push_back(cameraAngle(View::TopFront));
    } else if (const auto view = parseView(item)) {
      views.push_back(cameraAngle(*view));
    } else if (colon != std::string_view::npos) {
      const auto azimuth = parseNumber<float>(item.substr(0, colon));
      const auto elevation = parseNumber<float>(item.substr(colon + 1));
      if (!azimuth || !std::isfinite(*azimuth) || !elevation ||
          !std::isfinite(*elevation) || *elevation < -90.0F ||
          *elevation > 90.0F) {
        return failure<std::vector<CameraAngle>>(
            "--mp4-views angles must be finite azimuth:elevation degrees with "
            "elevation in [-90,90]");
      }
      views.push_back({*azimuth, *elevation});
    } else {
      return failure<std::vector<CameraAngle>>("unknown MP4 view: " +
                                               std::string(item));
    }
    if (comma == std::string_view::npos)
      break;
    value.remove_prefix(comma + 1);
  }
  return {std::move(views), {}};
}

std::optional<RenderColorMap> parseRenderColorMap(std::string_view value) {
  constexpr std::pair<std::string_view, RenderColorMap> maps[] = {
      {"turbo", RenderColorMap::Turbo},
      {"viridis", RenderColorMap::Viridis},
      {"plasma", RenderColorMap::Plasma},
      {"inferno", RenderColorMap::Inferno},
      {"magma", RenderColorMap::Magma},
      {"grayscale", RenderColorMap::Grayscale},
      {"hot", RenderColorMap::Hot},
      {"jet", RenderColorMap::Jet},
      {"spring", RenderColorMap::Spring},
      {"autumn", RenderColorMap::Autumn}};
  for (const auto &[name, map] : maps) {
    if (value == name)
      return map;
  }
  return std::nullopt;
}

bool hasMp4Extension(std::string_view value) {
  if (value.size() < 4)
    return false;
  const auto suffix = value.substr(value.size() - 4);
  return suffix[0] == '.' && (suffix[1] == 'm' || suffix[1] == 'M') &&
         (suffix[2] == 'p' || suffix[2] == 'P') && suffix[3] == '4';
}

bool isMp4ValueOption(std::string_view name) {
  return name == "--mp4" || name == "--mp4-w" || name == "--mp4-h" ||
         name == "--mp4-fov" || name == "--mp4-projection" ||
         name == "--mp4-trim-percent" || name == "--mp4-views" ||
         name == "--mp4-colormap";
}

std::string parseMp4Option(PlayerMp4Options &mp4, std::string_view name,
                           std::string_view value) {
  if (name == "--mp4") {
    if (!hasMp4Extension(value))
      return "--mp4 requires an output path ending in .mp4";
    mp4.output_utf8 = value;
  } else if (name == "--mp4-w" || name == "--mp4-h") {
    const auto parsed = parseNumber<int>(value);
    if (!parsed || *parsed <= 0)
      return std::string(name) + " must be positive";
    (name == "--mp4-w" ? mp4.render.width : mp4.render.height) = *parsed;
  } else if (name == "--mp4-fov") {
    const auto parsed = parseNumber<float>(value);
    if (!parsed || !std::isfinite(*parsed) || *parsed <= 0.0F ||
        *parsed >= 180.0F)
      return "--mp4-fov must be greater than 0 and less than 180";
    mp4.render.fov = *parsed;
  } else if (name == "--mp4-projection") {
    const auto parsed = parseProjection(value);
    if (!parsed)
      return "--mp4-projection must be orthographic or perspective";
    mp4.render.projection = *parsed;
  } else if (name == "--mp4-trim-percent") {
    const auto parsed = parseNumber<float>(value);
    if (!parsed || !std::isfinite(*parsed) || *parsed < 0.0F ||
        *parsed >= 50.0F)
      return "--mp4-trim-percent must be in [0, 50)";
    mp4.render.trim_percent = *parsed;
  } else if (name == "--mp4-views") {
    auto parsed = parseCameraAngles(value);
    if (!parsed)
      return std::move(parsed.error);
    mp4.views = std::move(*parsed.value);
  } else if (name == "--mp4-colormap") {
    mp4.render.color_map = parseRenderColorMap(value);
    if (!mp4.render.color_map)
      return "unknown MP4 colormap: " + std::string(value);
  }
  return {};
}

bool isOption(std::string_view value, std::string_view short_name,
              std::string_view long_name) {
  return value == short_name || value == long_name;
}

bool isViewerValueOption(std::string_view name) {
  return isOption(name, "-l", "--log-level") ||
         isOption(name, "-c", "--colorby") ||
         isOption(name, "-s", "--point-size") || isOption(name, "-b", "--bg");
}

bool isPlayerValueOption(std::string_view name) {
  return isOption(name, "-l", "--log-level") ||
         isOption(name, "-i", "--input-dir") ||
         isOption(name, "-g", "--glob") || name == "--label-dir" ||
         name == "--poses" || name == "--poses2" ||
         isOption(name, "-c", "--colorby") ||
         isOption(name, "-s", "--point-size") || name == "--snapshot" ||
         name == "--snapshot-w" || name == "--snapshot-h" ||
         name == "--snapshot-fov" || name == "--snapshot-projection" ||
         name == "--snapshot-trim-percent" || name == "--snapshot-views" ||
         isOption(name, "-f", "--fps") || isMp4ValueOption(name);
}

} // namespace

CliParseResult<ViewerCliOptions>
parseViewerArgs(std::span<const std::string_view> args) {
  ViewerCliOptions options;
  for (const auto arg : args) {
    if (arg == "--")
      break;
    if (arg == "-h" || arg == "--help") {
      options.help = true;
      return {std::move(options), {}};
    }
  }
  bool positional_only = false;
  for (std::size_t index = 0; index < args.size(); ++index) {
    const auto arg = args[index];
    if (!positional_only && arg == "--") {
      positional_only = true;
      continue;
    }
    if (positional_only || !arg.starts_with('-') || arg == "-") {
      if (!options.input_file_utf8.empty())
        return failure<ViewerCliOptions>(
            "kpt_viewer accepts exactly one input file");
      options.input_file_utf8 = std::string(arg);
      continue;
    }

    const Token token = splitOption(arg);
    if (isOption(token.name, "-h", "--help")) {
      if (token.inline_value)
        return failure<ViewerCliOptions>("--help does not accept a value");
      options.help = true;
      continue;
    }
    if (!isViewerValueOption(token.name))
      return failure<ViewerCliOptions>("unknown option: " +
                                       std::string(token.name));

    std::string error;
    const auto value = optionValue(token, args, index, error);
    if (!value)
      return failure<ViewerCliOptions>(std::move(error));
    if (isOption(token.name, "-l", "--log-level")) {
      const auto parsed = parseNumber<int>(*value);
      if (!parsed || *parsed < 0 || *parsed > 3)
        return failure<ViewerCliOptions>("--log-level must be 0, 1, 2, or 3");
      options.log_level = *parsed;
    } else if (isOption(token.name, "-c", "--colorby")) {
      const auto parsed = parseColorBy(*value, false);
      if (!parsed)
        return failure<ViewerCliOptions>(
            "--colorby must be intensity, rgb, z, or none");
      options.style.color_by = *parsed;
    } else if (isOption(token.name, "-s", "--point-size")) {
      const auto parsed = parseNumber<float>(*value);
      if (!parsed || !std::isfinite(*parsed) || *parsed < 0.0F || *parsed > 5.0F)
        return failure<ViewerCliOptions>(
            "--point-size must be a number in [0,5]");
      options.style.point_size = *parsed;
    } else if (isOption(token.name, "-b", "--bg")) {
      const auto parsed = parseBackground(*value);
      if (!parsed)
        return failure<ViewerCliOptions>(
            "--bg must contain three values in [0,1]: r,g,b");
      options.style.background = *parsed;
    }
  }

  if (!options.help && options.input_file_utf8.empty())
    return failure<ViewerCliOptions>("kpt_viewer requires one input file");
  return {std::move(options), {}};
}

CliParseResult<PlayerCliOptions>
parsePlayerArgs(std::span<const std::string_view> args) {
  PlayerCliOptions options;
  for (const auto arg : args) {
    if (arg == "-h" || arg == "--help") {
      options.help = true;
      return {std::move(options), {}};
    }
  }
  std::optional<std::string> snapshot_prefix;
  bool snapshot_requested = false;
  PlayerMp4Options mp4;
  bool mp4_option_set = false;
  int snapshot_width = 640;
  int snapshot_height = 480;
  float snapshot_fov = 120.0F;
  bool snapshot_fov_set = false;
  RenderProjection snapshot_projection = RenderProjection::Orthographic;
  float snapshot_trim_percent = 1.0F;
  std::vector<View> snapshot_views(kAllViews.begin(), kAllViews.end());

  for (std::size_t index = 0; index < args.size(); ++index) {
    const auto arg = args[index];
    if (!arg.starts_with('-') || arg == "-")
      return failure<PlayerCliOptions>("kpt_player does not accept positional "
                                       "arguments: " +
                                       std::string(arg));
    const Token token = splitOption(arg);
    if (isOption(token.name, "-h", "--help")) {
      if (token.inline_value)
        return failure<PlayerCliOptions>("--help does not accept a value");
      options.help = true;
      continue;
    }
    if (!isPlayerValueOption(token.name))
      return failure<PlayerCliOptions>("unknown option: " +
                                       std::string(token.name));

    std::string error;
    const auto value = optionValue(token, args, index, error);
    if (!value)
      return failure<PlayerCliOptions>(std::move(error));
    if (isOption(token.name, "-l", "--log-level")) {
      const auto parsed = parseNumber<int>(*value);
      if (!parsed || *parsed < 0 || *parsed > 3)
        return failure<PlayerCliOptions>("--log-level must be 0, 1, 2, or 3");
      options.log_level = *parsed;
    } else if (isOption(token.name, "-i", "--input-dir")) {
      options.input_dir_utf8 = std::string(*value);
    } else if (isOption(token.name, "-g", "--glob")) {
      options.glob = std::string(*value);
    } else if (token.name == "--label-dir") {
      if (!value->empty())
        options.label_dir_utf8 = std::string(*value);
    } else if (token.name == "--poses") {
      if (!value->empty())
        options.poses_utf8 = std::string(*value);
    } else if (token.name == "--poses2") {
      if (!value->empty())
        options.poses2_utf8 = std::string(*value);
    } else if (isOption(token.name, "-c", "--colorby")) {
      const auto parsed = parseColorBy(*value, true);
      if (!parsed)
        return failure<PlayerCliOptions>(
            "--colorby must be intensity, rgb, z, label, or none");
      options.style.color_by = *parsed;
    } else if (isOption(token.name, "-s", "--point-size")) {
      const auto parsed = parseNumber<float>(*value);
      if (!parsed || !std::isfinite(*parsed) || *parsed < 0.0F || *parsed > 5.0F)
        return failure<PlayerCliOptions>(
            "--point-size must be a number in [0,5]");
      options.style.point_size = *parsed;
    } else if (token.name == "--snapshot") {
      snapshot_requested = true;
      if (!value->empty())
        snapshot_prefix = std::string(*value);
    } else if (token.name == "--snapshot-w") {
      const auto parsed = parseNumber<int>(*value);
      if (!parsed || *parsed <= 0)
        return failure<PlayerCliOptions>("--snapshot-w must be positive");
      snapshot_width = *parsed;
    } else if (token.name == "--snapshot-h") {
      const auto parsed = parseNumber<int>(*value);
      if (!parsed || *parsed <= 0)
        return failure<PlayerCliOptions>("--snapshot-h must be positive");
      snapshot_height = *parsed;
    } else if (token.name == "--snapshot-fov") {
      const auto parsed = parseNumber<float>(*value);
      if (!parsed || !std::isfinite(*parsed) || *parsed <= 0.0F ||
          *parsed >= 180.0F)
        return failure<PlayerCliOptions>(
            "--snapshot-fov must be greater than 0 and less than 180");
      snapshot_fov = *parsed;
      snapshot_fov_set = true;
    } else if (token.name == "--snapshot-projection") {
      const auto parsed = parseProjection(*value);
      if (!parsed)
        return failure<PlayerCliOptions>(
            "--snapshot-projection must be orthographic or perspective");
      snapshot_projection = *parsed;
    } else if (token.name == "--snapshot-trim-percent") {
      const auto parsed = parseNumber<float>(*value);
      if (!parsed || !std::isfinite(*parsed) || *parsed < 0.0F ||
          *parsed >= 50.0F) {
        return failure<PlayerCliOptions>(
            "--snapshot-trim-percent must be in [0, 50)");
      }
      snapshot_trim_percent = *parsed;
    } else if (token.name == "--snapshot-views") {
      auto parsed = parseViews(*value);
      if (!parsed)
        return failure<PlayerCliOptions>(std::move(parsed.error));
      snapshot_views = std::move(*parsed.value);
    } else if (isOption(token.name, "-f", "--fps")) {
      const auto parsed = parseNumber<int>(*value);
      if (!parsed || *parsed <= 0)
        return failure<PlayerCliOptions>("--fps must be positive");
      options.fps = *parsed;
    } else if (isMp4ValueOption(token.name)) {
      mp4_option_set = true;
      auto mp4_error = parseMp4Option(mp4, token.name, *value);
      if (!mp4_error.empty())
        return failure<PlayerCliOptions>(std::move(mp4_error));
    }
  }

  if (!options.help && options.input_dir_utf8.empty())
    return failure<PlayerCliOptions>("kpt_player requires --input-dir");
  if (mp4_option_set) {
    if (mp4.output_utf8.empty())
      return failure<PlayerCliOptions>("--mp4-* options require --mp4");
    if (snapshot_requested)
      return failure<PlayerCliOptions>(
          "--mp4 and --snapshot are mutually exclusive");
    if (!pngDimensionsSupported(mp4.render.width, mp4.render.height))
      return failure<PlayerCliOptions>("MP4 dimensions exceed render limits");
    if (mp4.views.empty())
      mp4.views.push_back(cameraAngle(View::TopRightFront));
    options.mp4 = std::move(mp4);
  }
  if (snapshot_fov_set &&
      snapshot_projection != RenderProjection::Perspective) {
    return failure<PlayerCliOptions>(
        "--snapshot-fov requires --snapshot-projection perspective");
  }
  if (snapshot_prefix) {
    if (!kpt::pngDimensionsSupported(snapshot_width, snapshot_height))
      return failure<PlayerCliOptions>(
          "snapshot dimensions exceed PNG encoder limits");
    options.snapshot = PlayerSnapshotOptions{std::move(*snapshot_prefix),
                                             snapshot_width,
                                             snapshot_height,
                                             snapshot_fov,
                                             snapshot_projection,
                                             snapshot_trim_percent,
                                             std::move(snapshot_views),
                                             true};
  }
  return {std::move(options), {}};
}

std::string_view viewerUsage() {
  return "usage: kpt_viewer <file> [options]\n"
         "  -h, --help\n"
         "  -l, --log-level <0|1|2|3>\n"
         "  -c, --colorby <intensity|rgb|z|none>\n"
         "  -s, --point-size <number in [0,5]>\n"
         "  -b, --bg <r,g,b> (each component 0-1)\n";
}

std::string_view playerUsage() {
  return "usage: kpt_player --input-dir <directory> [options]\n"
         "  -h, --help\n"
         "  -l, --log-level <0|1|2|3>\n"
         "  -i, --input-dir <directory>\n"
         "  -g, --glob <pattern>\n"
         "      --label-dir <directory>\n"
         "      --poses <csv>\n"
         "      --poses2 <csv>\n"
         "  -c, --colorby <intensity|rgb|z|label|none>\n"
         "  -s, --point-size <number in [0,5]>\n"
         "  -f, --fps <positive integer> (default 10)\n"
         "      --snapshot <output-prefix>\n"
         "      --snapshot-w <positive integer>\n"
         "      --snapshot-h <positive integer>\n"
         "      --snapshot-projection <orthographic|perspective>\n"
         "      --snapshot-trim-percent <number in [0,50)>\n"
         "      --snapshot-fov <number in (0,180)> (perspective only)\n"
         "      --snapshot-views <all|front,right,...>\n"
         "      --mp4 <output.mp4> (headless, exclusive with --snapshot)\n"
         "          Requires ffmpeg with libx264. Odd dimensions are padded.\n"
         "      --mp4-w <positive integer> (default 1280)\n"
         "      --mp4-h <positive integer> (default 720)\n"
         "      --mp4-projection <orthographic|perspective> (default "
         "perspective)\n"
         "      --mp4-fov <number in (0,180)> (perspective FOV, default 60)\n"
         "      --mp4-trim-percent <number in [0,50)> (default 1)\n"
         "      --mp4-views <all|front,right,...|45:20,-45:25> (default "
         "toprightfront)\n"
         "          Names: front, right, back, left, top, bottom, topfront,\n"
         "                 toprightfront, topleftfront, botrightfront, "
         "botleftfront\n"
         "          Comma-separated views form a camera path across the "
         "sequence.\n"
         "      --mp4-colormap <name> (default viridis)\n"
         "          turbo, viridis, plasma, inferno, magma, grayscale, hot, "
         "jet, spring, autumn\n";
}

} // namespace kpt::cli
