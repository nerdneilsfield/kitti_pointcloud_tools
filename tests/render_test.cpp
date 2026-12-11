#include "kpt/cancellation.hpp"
#include "kpt/render/png_limits.hpp"
#include "kpt/render/render.hpp"
#include "platform/native_file.hpp"
#include <algorithm>
#include <array>
#include <catch2/catch.hpp>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#endif

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

namespace fs = std::filesystem;

namespace {

struct RenderTempDirectory {
  static std::string token() {
    static std::mt19937_64 generator(std::random_device{}());
    return std::to_string(generator());
  }

  fs::path path = fs::temp_directory_path() / ("kpt-render-" + token());
  RenderTempDirectory() { fs::create_directories(path); }
  ~RenderTempDirectory() {
    std::error_code ignored;
    fs::remove_all(path, ignored);
  }
};

std::vector<unsigned char> readFile(const fs::path &path) {
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  REQUIRE(input);
  const auto size = input.tellg();
  REQUIRE(size > 0);
  input.seekg(0);
  std::vector<unsigned char> encoded(static_cast<std::size_t>(size));
  input.read(reinterpret_cast<char *>(encoded.data()),
             static_cast<std::streamsize>(encoded.size()));
  REQUIRE(input);
  return encoded;
}

kpt::ImageRGB8 readImageNative(const fs::path &path) {
  const auto encoded = readFile(path);
  int width = 0;
  int height = 0;
  int channels = 0;
  auto *decoded =
      stbi_load_from_memory(encoded.data(), static_cast<int>(encoded.size()),
                            &width, &height, &channels, 3);
  REQUIRE(decoded != nullptr);
  kpt::ImageRGB8 image(width, height);
  std::memcpy(image.pixels().data(), decoded, image.pixels().size());
  stbi_image_free(decoded);
  return image;
}

kpt::ImageRGB8 solidImage(int width, int height, std::uint8_t red,
                          std::uint8_t green, std::uint8_t blue) {
  kpt::ImageRGB8 image(width, height);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      auto *pixel = image.pixel(x, y);
      pixel[0] = red;
      pixel[1] = green;
      pixel[2] = blue;
    }
  }
  return image;
}

std::size_t visiblePixelCount(const kpt::ImageRGB8 &image) {
  std::size_t count = 0;
  for (std::size_t offset = 0; offset < image.pixels().size(); offset += 3) {
    if (image.pixels()[offset] != 0 || image.pixels()[offset + 1] != 0 ||
        image.pixels()[offset + 2] != 0) {
      ++count;
    }
  }
  return count;
}

struct VisibleBounds {
  int minimum_x = std::numeric_limits<int>::max();
  int minimum_y = std::numeric_limits<int>::max();
  int maximum_x = -1;
  int maximum_y = -1;
};

VisibleBounds visibleBounds(const kpt::ImageRGB8 &image) {
  VisibleBounds result;
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const auto *pixel = image.pixel(x, y);
      if (pixel[0] == 0 && pixel[1] == 0 && pixel[2] == 0)
        continue;
      result.minimum_x = std::min(result.minimum_x, x);
      result.minimum_y = std::min(result.minimum_y, y);
      result.maximum_x = std::max(result.maximum_x, x);
      result.maximum_y = std::max(result.maximum_y, y);
    }
  }
  return result;
}

bool imagesDiffer(const kpt::ImageRGB8 &lhs, const kpt::ImageRGB8 &rhs) {
  return lhs.pixels().size() != rhs.pixels().size() ||
         !std::equal(lhs.pixels().begin(), lhs.pixels().end(),
                     rhs.pixels().begin());
}

} // namespace

TEST_CASE("renderMultiView produces images", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int i = 0; i < 100; ++i) {
    kpt::PointT pt;
    pt.x = (i % 10) * 0.5f;
    pt.y = (i / 10) * 0.5f;
    pt.z = 0;
    pt.r = 255;
    pt.g = 0;
    pt.b = 0;
    pt.intensity = 0.5f;
    cloud->push_back(pt);
  }
  kpt::RenderOpts opts;
  opts.width = 64;
  opts.height = 64;
  auto results = kpt::renderMultiView(cloud, opts);
  REQUIRE(results.size() == opts.views.size());
  REQUIRE(results[0].image.width() == 64);
  REQUIRE(results[0].image.height() == 64);
  REQUIRE(results[0].view_name == "front");
  for (const auto &result : results)
    REQUIRE(visiblePixelCount(result.image) > 0);
}

TEST_CASE("renderMultiView maps intensity-only clouds to visible pixels",
          "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int index = 0; index < 64; ++index) {
    kpt::PointT point;
    point.x = static_cast<float>(index % 8);
    point.y = static_cast<float>(index / 8);
    point.z = static_cast<float>(index % 3);
    point.intensity = static_cast<float>(index) / 63.0F;
    cloud->push_back(point);
  }
  kpt::RenderOpts opts;
  opts.width = 96;
  opts.height = 64;
  opts.views = {kpt::View::Front};
  const auto results = kpt::renderMultiView(cloud, opts);
  REQUIRE(results.size() == 1);
  REQUIRE(visiblePixelCount(results.front().image) > 0);
}

TEST_CASE("renderMultiView default opts yields 10 views", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int i = 0; i < 50; ++i) {
    kpt::PointT pt;
    pt.x = static_cast<float>(i % 10);
    pt.y = static_cast<float>(i / 10);
    pt.z = static_cast<float>(i) * 0.1f;
    pt.r = 0;
    pt.g = 255;
    pt.b = 0;
    pt.intensity = 1.0f;
    cloud->push_back(pt);
  }
  kpt::RenderOpts opts;
  auto results = kpt::renderMultiView(cloud, opts);
  REQUIRE(results.size() == 10);
  for (const auto &r : results) {
    REQUIRE(!r.view_name.empty());
    REQUIRE(r.image.width() == opts.width);
    REQUIRE(r.image.height() == opts.height);
    REQUIRE(r.image.pixels().size() ==
            static_cast<std::size_t>(opts.width * opts.height * 3));
  }
}

TEST_CASE("robust bounds remove axis outliers and report dimensions",
          "[render][bounds]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int index = 0; index < 200; ++index) {
    kpt::PointT point;
    point.x = static_cast<float>(index % 20);
    point.y = static_cast<float>((index / 20) % 10);
    point.z = static_cast<float>(index % 5);
    point.intensity = static_cast<float>(index);
    cloud->push_back(point);
  }
  for (const float coordinate : {-1000.0F, 1000.0F}) {
    kpt::PointT outlier;
    outlier.x = coordinate;
    outlier.y = coordinate;
    outlier.z = coordinate;
    outlier.intensity = coordinate;
    cloud->push_back(outlier);
  }

  kpt::RenderOpts opts;
  opts.width = 80;
  opts.height = 60;
  opts.views = {kpt::View::Top};
  const auto robust = kpt::renderMultiView(cloud, opts);
  REQUIRE(robust.size() == 1);
  CHECK(robust.front().cloud_stats.finite_points == 202);
  CHECK(robust.front().cloud_stats.retained_points == 200);
  CHECK(robust.front().cloud_stats.input_dimensions[0] == Approx(2000.0F));
  CHECK(robust.front().cloud_stats.framed_dimensions[0] == Approx(19.0F));
  CHECK(robust.front().cloud_stats.framed_dimensions[1] == Approx(9.0F));
  CHECK(robust.front().cloud_stats.framed_dimensions[2] == Approx(4.0F));

  opts.trim_percent = 0.0F;
  const auto untrimmed = kpt::renderMultiView(cloud, opts);
  CHECK(untrimmed.front().cloud_stats.retained_points == 202);
  CHECK(untrimmed.front().cloud_stats.framed_dimensions[0] == Approx(2000.0F));
}

TEST_CASE("orthographic framing fills one axis and preserves aspect",
          "[render][projection]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int y = 0; y <= 20; ++y) {
    for (int z = 0; z <= 5; ++z) {
      kpt::PointT point;
      point.x = static_cast<float>((y + z) % 3);
      point.y = static_cast<float>(y);
      point.z = static_cast<float>(z);
      point.r = 255;
      cloud->push_back(point);
    }
  }

  kpt::RenderOpts opts;
  opts.width = 200;
  opts.height = 100;
  opts.trim_percent = 0.0F;
  opts.views = {kpt::View::Front};
  const auto result = kpt::renderMultiView(cloud, opts).front();
  const auto bounds = visibleBounds(result.image);
  REQUIRE(bounds.maximum_x >= bounds.minimum_x);
  const int occupied_width = bounds.maximum_x - bounds.minimum_x + 1;
  const int occupied_height = bounds.maximum_y - bounds.minimum_y + 1;
  CHECK(occupied_width >= 180);
  CHECK(occupied_height >= 45);
  CHECK(static_cast<float>(occupied_width) /
            static_cast<float>(occupied_height) ==
        Approx(4.0F).margin(0.35F));
  CHECK(std::abs((bounds.minimum_x + bounds.maximum_x) - 199) <= 4);
  CHECK(std::abs((bounds.minimum_y + bounds.maximum_y) - 99) <= 4);
}

TEST_CASE("perspective compatibility keeps FOV behavior",
          "[render][projection]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int x = 0; x <= 20; ++x) {
    for (int y = -10; y <= 10; ++y) {
      kpt::PointT point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = static_cast<float>(y % 3);
      point.r = 255;
      cloud->push_back(point);
    }
  }
  kpt::RenderOpts opts;
  opts.width = 200;
  opts.height = 100;
  opts.trim_percent = 0.0F;
  opts.projection = kpt::RenderProjection::Perspective;
  opts.views = {kpt::View::Front};
  opts.fov = 120.0F;
  const auto wide =
      visibleBounds(kpt::renderMultiView(cloud, opts).front().image);
  opts.fov = 45.0F;
  const auto narrow =
      visibleBounds(kpt::renderMultiView(cloud, opts).front().image);
  CHECK(narrow.maximum_x - narrow.minimum_x > wide.maximum_x - wide.minimum_x);
}

TEST_CASE("robust framing ignores non-finite clouds safely",
          "[render][bounds]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT point;
  point.x = std::numeric_limits<float>::quiet_NaN();
  cloud->push_back(point);
  point.x = std::numeric_limits<float>::infinity();
  cloud->push_back(point);

  kpt::RenderOpts opts;
  opts.width = 32;
  opts.height = 24;
  opts.views = {kpt::View::Front};
  const auto result = kpt::renderMultiView(cloud, opts).front();
  CHECK(result.cloud_stats.finite_points == 0);
  CHECK(result.cloud_stats.retained_points == 0);
  CHECK(visiblePixelCount(result.image) == 0);
}

TEST_CASE("robust framing falls back when axis intervals have no common point",
          "[render][bounds]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (const auto position : {std::array<float, 3>{100.0F, 0.0F, 0.0F},
                              std::array<float, 3>{0.0F, 100.0F, 0.0F},
                              std::array<float, 3>{0.0F, 0.0F, 100.0F}}) {
    kpt::PointT point;
    point.x = position[0];
    point.y = position[1];
    point.z = position[2];
    point.r = 255;
    cloud->push_back(point);
  }
  kpt::RenderOpts opts;
  opts.trim_percent = 34.0F;
  opts.views = {kpt::View::TopRightFront};
  const auto result = kpt::renderMultiView(cloud, opts).front();
  CHECK(result.cloud_stats.finite_points == 3);
  CHECK(result.cloud_stats.retained_points == 3);
  CHECK(result.cloud_stats.framed_dimensions[0] == Approx(100.0F));
  CHECK(visiblePixelCount(result.image) > 0);
}

TEST_CASE("renderMultiView empty cloud still returns sized results",
          "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::RenderOpts opts;
  opts.width = 32;
  opts.height = 24;
  auto results = kpt::renderMultiView(cloud, opts);
  REQUIRE(results.size() == opts.views.size());
  // All-black images of correct size
  REQUIRE(results[0].image.width() == 32);
  REQUIRE(results[0].image.height() == 24);
}

TEST_CASE("renderMultiView rejects a null cloud", "[render]") {
  kpt::RenderOpts opts;
  const kpt::PointCloudIRGBConstPtr cloud;
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
}

TEST_CASE("renderMultiView zero-size cloud avoids NaN view matrix",
          "[render]") {
  // Single point => bounding box has zero dimensions. This used to produce
  // distance=0 and a degenerate (NaN) view matrix.
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT pt;
  pt.x = 1.0f;
  pt.y = 2.0f;
  pt.z = 3.0f;
  pt.r = 255;
  pt.g = 0;
  pt.b = 0;
  pt.intensity = 0.5f;
  cloud->push_back(pt);
  kpt::RenderOpts opts;
  opts.width = 32;
  opts.height = 24;
  auto results = kpt::renderMultiView(cloud, opts);
  REQUIRE(results.size() == opts.views.size());
  REQUIRE(results[0].image.width() == 32);
  REQUIRE(results[0].image.height() == 24);
  REQUIRE(visiblePixelCount(results[0].image) > 0);
}

TEST_CASE("renderMultiView rejects bounds outside finite camera range",
          "[render][safety]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT point{};
  point.x = std::numeric_limits<float>::max();
  point.y = std::numeric_limits<float>::max();
  point.z = std::numeric_limits<float>::min();
  point.r = 255;
  cloud->push_back(point);
  point.x = -std::numeric_limits<float>::max();
  point.y = -std::numeric_limits<float>::max();
  cloud->push_back(point);

  kpt::RenderOpts opts;
  opts.width = 16;
  opts.height = 12;
  opts.views = {kpt::View::Front};
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::overflow_error);
}

TEST_CASE("render view names are stable", "[render]") {
  constexpr std::array<kpt::View, 10> views = {
      kpt::View::Front,         kpt::View::Right,
      kpt::View::Back,          kpt::View::Left,
      kpt::View::Top,           kpt::View::Bottom,
      kpt::View::TopRightFront, kpt::View::TopLeftFront,
      kpt::View::BotRightFront, kpt::View::BotLeftFront};
  constexpr std::array<std::string_view, 10> names = {
      "front",         "right",       "back",          "left",
      "top",           "bottom",      "toprightfront", "topleftfront",
      "botrightfront", "botleftfront"};
  for (std::size_t index = 0; index < views.size(); ++index)
    REQUIRE(kpt::viewName(views[index]) == names[index]);
  // The explicit front-above view is not part of the historical default set.
  CHECK(kpt::viewName(kpt::View::TopFront) == "topfront");
}

TEST_CASE("render color mode names are stable", "[render]") {
  CHECK(kpt::renderColorModeName(kpt::RenderColorMode::Auto) == "auto");
  CHECK(kpt::renderColorModeName(kpt::RenderColorMode::RGB) == "rgb");
  CHECK(kpt::renderColorModeName(kpt::RenderColorMode::Intensity) ==
        "intensity");
  CHECK(kpt::renderColorModeName(kpt::RenderColorMode::Z) == "z");
  CHECK(kpt::renderColorModeName(kpt::RenderColorMode::Solid) == "solid");
  CHECK(kpt::renderColorModeName(static_cast<kpt::RenderColorMode>(999)) ==
        "unknown");
}

TEST_CASE("render color modes produce visible distinct images", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  for (int index = 0; index < 64; ++index) {
    kpt::PointT point;
    point.x = static_cast<float>(index % 8);
    point.y = static_cast<float>(index / 8);
    point.z = static_cast<float>(index % 5);
    point.r = static_cast<std::uint8_t>(32 + index * 3);
    point.g = static_cast<std::uint8_t>(255 - index * 3);
    point.b = static_cast<std::uint8_t>(64 + index * 2);
    point.intensity = static_cast<float>(index) / 63.0F;
    cloud->push_back(point);
  }

  auto render = [&](kpt::RenderColorMode mode) {
    kpt::RenderOpts opts;
    opts.width = 96;
    opts.height = 64;
    opts.views = {kpt::View::TopRightFront};
    opts.color_mode = mode;
    return kpt::renderMultiView(cloud, opts).front().image;
  };

  const auto rgb = render(kpt::RenderColorMode::RGB);
  const auto intensity = render(kpt::RenderColorMode::Intensity);
  const auto z = render(kpt::RenderColorMode::Z);
  const auto solid = render(kpt::RenderColorMode::Solid);
  CHECK(visiblePixelCount(rgb) > 0);
  CHECK(visiblePixelCount(intensity) > 0);
  CHECK(visiblePixelCount(z) > 0);
  CHECK(visiblePixelCount(solid) > 0);
  CHECK(imagesDiffer(rgb, intensity));
  CHECK(imagesDiffer(intensity, z));
  CHECK(imagesDiffer(z, solid));
}

TEST_CASE("render rejects unavailable RGB and invalid color mode", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT point;
  point.x = 1.0F;
  point.intensity = 0.5F;
  cloud->push_back(point);

  kpt::RenderOpts opts;
  opts.views = {kpt::View::Front};
  opts.color_mode = kpt::RenderColorMode::RGB;
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);

  opts.color_mode = static_cast<kpt::RenderColorMode>(999);
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
}

TEST_CASE("PNG encoder limits reject oversized dimensions", "[render]") {
  CHECK_FALSE(kpt::pngDimensionsSupported(0, 1));
  CHECK_FALSE(kpt::pngDimensionsSupported(1, -1));
  CHECK(kpt::pngDimensionsSupported(1, 1));
  CHECK(kpt::pngDimensionsSupported(8192, 4096));
  CHECK_FALSE(kpt::pngDimensionsSupported(8193, 4096));
  CHECK_FALSE(
      kpt::pngDimensionsSupported(std::numeric_limits<int>::max() / 3 + 1, 1));
}

TEST_CASE("render validates extents and views before allocation", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::RenderOpts opts;
  opts.width = 100000;
  opts.height = 100000;
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::length_error);

  opts.width = 1;
  opts.height = 1;
  opts.views.clear();
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
  opts.views = {static_cast<kpt::View>(999)};
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
}

TEST_CASE("render validates projection and trim options", "[render][bounds]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::RenderOpts opts;
  opts.views = {kpt::View::Front};

  for (const float invalid :
       {-1.0F, 50.0F, std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::quiet_NaN()}) {
    opts.trim_percent = invalid;
    REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
  }
  opts.trim_percent = 1.0F;
  opts.projection = static_cast<kpt::RenderProjection>(999);
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);

  opts.projection = kpt::RenderProjection::Perspective;
  opts.fov = 180.0F;
  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts), std::invalid_argument);
  opts.projection = kpt::RenderProjection::Orthographic;
  CHECK_NOTHROW(kpt::renderMultiView(cloud, opts));
}

TEST_CASE("render cancellation has one typed exception contract", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::RenderOpts opts;
  std::stop_source cancellation;
  cancellation.request_stop();

  REQUIRE_THROWS_AS(kpt::renderMultiView(cloud, opts, cancellation.get_token()),
                    kpt::OperationCancelled);
}

TEST_CASE("atomic image writing skips and overwrites", "[render]") {
  RenderTempDirectory temp;
  const auto output = temp.path / "image.png";
  const auto first = solidImage(2, 2, 1, 2, 3);
  const auto second = solidImage(2, 2, 4, 5, 6);

  REQUIRE(kpt::writeImageAtomic(output, first, false) ==
          kpt::ImageWriteStatus::Written);
  REQUIRE(kpt::writeImageAtomic(output, second, false) ==
          kpt::ImageWriteStatus::Skipped);
  const auto first_decoded = readImageNative(output);
  REQUIRE(first_decoded.pixel(0, 0)[0] == 1);
  REQUIRE(first_decoded.pixel(0, 0)[1] == 2);
  REQUIRE(first_decoded.pixel(0, 0)[2] == 3);
  REQUIRE(kpt::writeImageAtomic(output, second, true) ==
          kpt::ImageWriteStatus::Written);
  const auto second_decoded = readImageNative(output);
  REQUIRE(second_decoded.pixel(0, 0)[0] == 4);
  REQUIRE(second_decoded.pixel(0, 0)[1] == 5);
  REQUIRE(second_decoded.pixel(0, 0)[2] == 6);

#ifndef _WIN32
  struct stat metadata{};
  REQUIRE(::stat(output.c_str(), &metadata) == 0);
  // Temporary image files are private even when process umask is permissive.
  CHECK((metadata.st_mode & 0777) == 0600);
#endif

  for (const auto &entry : fs::directory_iterator(temp.path)) {
    REQUIRE(entry.path().filename().string().find(".kpt-tmp-") ==
            std::string::npos);
  }
}

TEST_CASE("atomic image writing supports native Unicode paths",
          "[render][unicode]") {
  RenderTempDirectory temp;
  const auto directory = temp.path / fs::path(u8"渲染目录");
  const auto output = directory / fs::path(u8"中文图像.png");
  const auto image = solidImage(2, 2, 7, 8, 9);

  REQUIRE(kpt::writeImageAtomic(output, image, true) ==
          kpt::ImageWriteStatus::Written);
  const auto decoded = readImageNative(output);
  REQUIRE(decoded.pixel(0, 0)[0] == 7);
  REQUIRE(decoded.pixel(0, 0)[1] == 8);
  REQUIRE(decoded.pixel(0, 0)[2] == 9);
}

TEST_CASE("atomic image writing cleans a failed temporary file", "[render]") {
  RenderTempDirectory temp;
  const auto output = temp.path / "image.unsupported";
  const auto image = solidImage(1, 1, 1, 2, 3);

  REQUIRE_THROWS(kpt::writeImageAtomic(output, image, true));
  REQUIRE_FALSE(fs::exists(output));
  REQUIRE(fs::is_empty(temp.path));
}

TEST_CASE("atomic image writing observes cancellation before publication",
          "[render]") {
  RenderTempDirectory temp;
  const auto output = temp.path / "cancelled.png";
  const auto image = solidImage(2, 2, 1, 2, 3);
  std::stop_source cancellation;
  cancellation.request_stop();

  REQUIRE_THROWS_WITH(
      kpt::writeImageAtomic(output, image, true, cancellation.get_token()),
      Catch::Contains("operation cancelled"));
  REQUIRE_FALSE(fs::exists(output));
}

#if defined(__linux__)
TEST_CASE("native publication remains bound to opened file identity",
          "[render][platform]") {
  RenderTempDirectory temp;
  const auto temporary = temp.path / "reserved.tmp";
  const auto output = temp.path / "published.bin";
  auto opened = kpt::platform::openNativeOutputExclusively(temporary);
  REQUIRE(opened);
  auto file = std::move(opened).value();
  REQUIRE(file);
  const bool anonymous = !fs::exists(temporary);
  constexpr std::array<std::uint8_t, 4> original{'k', 'p', 't', '\n'};
  REQUIRE(file->write(original));

  fs::remove(temporary);
  std::ofstream(temporary, std::ios::binary) << "attacker";
  auto published = file->publish(output, true);
  if (!anonymous) {
    // Filesystems without O_TMPFILE use a named fallback. It cannot publish
    // the attacker's replacement, but it also cannot recover the unlinked
    // original through a pathname. Refusal is the secure outcome.
    REQUIRE_FALSE(published);
    REQUIRE_FALSE(fs::exists(output));
    const auto temporary_data = readFile(temporary);
    const std::string temporary_bytes(temporary_data.begin(),
                                      temporary_data.end());
    REQUIRE(temporary_bytes == "attacker");
    return;
  }
  REQUIRE(published);
  REQUIRE(published.value().published);

  const auto output_data = readFile(output);
  const std::string output_bytes(output_data.begin(), output_data.end());
  REQUIRE(output_bytes == "kpt\n");
  const auto temporary_data = readFile(temporary);
  const std::string temporary_bytes(temporary_data.begin(),
                                    temporary_data.end());
  REQUIRE(temporary_bytes == "attacker");
}

TEST_CASE("anonymous native output never owns its candidate pathname",
          "[render][platform]") {
  RenderTempDirectory temp;
  const auto probe_candidate = temp.path / "anonymous-probe.tmp";
  auto probe = kpt::platform::openNativeOutputExclusively(probe_candidate);
  REQUIRE(probe);
  auto probe_file = std::move(probe).value();
  REQUIRE(probe_file);
  const bool anonymous_supported = !fs::exists(probe_candidate);
  probe_file.reset();
  REQUIRE_FALSE(fs::exists(probe_candidate));
  if (!anonymous_supported) {
    SUCCEED("filesystem uses the secure named temporary-file fallback");
    return;
  }

  const auto candidate = temp.path / "candidate.tmp";
  std::ofstream(candidate, std::ios::binary) << "existing";
  auto opened = kpt::platform::openNativeOutputExclusively(candidate);
  REQUIRE(opened);
  auto file = std::move(opened).value();
  REQUIRE(file);
  file.reset();

  const auto candidate_data = readFile(candidate);
  const std::string bytes(candidate_data.begin(), candidate_data.end());
  REQUIRE(bytes == "existing");
}
#endif

#if defined(__APPLE__)
TEST_CASE("apple native output publishes without an existing replace",
          "[render][platform]") {
  RenderTempDirectory temp;
  const auto temporary = temp.path / "named.tmp";
  const auto output = temp.path / "published.bin";
  auto opened = kpt::platform::openNativeOutputExclusively(temporary);
  REQUIRE(opened);
  auto file = std::move(opened).value();
  REQUIRE(file);
  // On Apple the handle is always a named O_EXCL file; the publication binds
  // to that open inode and never replaces an existing destination.
  REQUIRE(fs::exists(temporary));
  constexpr std::array<std::uint8_t, 4> original{'k', 'p', 't', '\n'};
  REQUIRE(file->write(original));

  auto published = file->publish(output, false);
  REQUIRE(published);
  REQUIRE(published.value().published);
  CHECK(published.value().source_identity_bound);

  const auto output_data = readFile(output);
  const std::string output_bytes(output_data.begin(), output_data.end());
  REQUIRE(output_bytes == "kpt\n");

  auto again = kpt::platform::openNativeOutputExclusively(temporary);
  REQUIRE(again);
  auto second = std::move(again).value();
  REQUIRE(second);
  constexpr std::array<std::uint8_t, 4> attacker{'f', 'a', 'k', 'e'};
  REQUIRE(second->write(attacker));
  auto refused = second->publish(output, false);
  REQUIRE(refused);
  REQUIRE_FALSE(refused.value().published);
  const auto preserved = readFile(output);
  const std::string preserved_bytes(preserved.begin(), preserved.end());
  REQUIRE(preserved_bytes == "kpt\n");
  // The unpublished second handle discards its own temporary on teardown;
  // the first publication had moved the original temporary name to output.
  second.reset();
  REQUIRE_FALSE(fs::exists(temporary));
}
#endif

#if defined(_WIN32)
TEST_CASE("windows native output publishes without an existing replace",
          "[render][platform]") {
  RenderTempDirectory temp;
  const auto temporary = temp.path / "named.tmp";
  const auto output = temp.path / "published.bin";
  auto opened = kpt::platform::openNativeOutputExclusively(temporary);
  REQUIRE(opened);
  auto file = std::move(opened).value();
  REQUIRE(file);
  // The Windows handle is a named CREATE_NEW file. Rename-without-replace via
  // SetFileInformationByHandle(FileRenameInfo) publishes that exact open file
  // and refuses an existing destination.
  REQUIRE(fs::exists(temporary));
  constexpr std::array<std::uint8_t, 4> original{'k', 'p', 't', '\n'};
  REQUIRE(file->write(original));

  auto published = file->publish(output, false);
  REQUIRE(published);
  REQUIRE(published.value().published);
  CHECK(published.value().source_identity_bound);

  const auto output_data = readFile(output);
  const std::string output_bytes(output_data.begin(), output_data.end());
  REQUIRE(output_bytes == "kpt\n");

  auto again = kpt::platform::openNativeOutputExclusively(temporary);
  REQUIRE(again);
  auto second = std::move(again).value();
  REQUIRE(second);
  constexpr std::array<std::uint8_t, 4> attacker{'f', 'a', 'k', 'e'};
  REQUIRE(second->write(attacker));
  auto refused = second->publish(output, false);
  REQUIRE(refused);
  REQUIRE_FALSE(refused.value().published);
  const auto preserved = readFile(output);
  const std::string preserved_bytes(preserved.begin(), preserved.end());
  REQUIRE(preserved_bytes == "kpt\n");
  // The unpublished second handle is marked for deletion and vanishes on
  // close instead of leaking into the output directory.
  second.reset();
  REQUIRE_FALSE(fs::exists(temporary));
}
#endif

TEST_CASE("finished native output rejects later writes", "[render][platform]") {
  RenderTempDirectory temp;
  const auto candidate = temp.path / "finished.tmp";
  auto opened = kpt::platform::openNativeOutputExclusively(candidate);
  REQUIRE(opened);
  auto file = std::move(opened).value();
  REQUIRE(file);
  constexpr std::array<std::uint8_t, 1> byte{'x'};
  REQUIRE(file->write(byte));
  REQUIRE(file->finish());
  REQUIRE_FALSE(file->write(byte));
}

TEST_CASE("render colormaps match GUI palette samples", "[render]") {
  using kpt::evaluateRenderColorMap;
  using kpt::RenderColorMap;
  using Color = std::array<float, 3>;
  CHECK(evaluateRenderColorMap(RenderColorMap::Viridis, -1.0F) ==
        Color{0.267004F, 0.004874F, 0.329415F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Viridis, 0.25F) ==
        Color{0.229739F, 0.322361F, 0.545706F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Viridis, 0.5F) ==
        Color{0.127568F, 0.566949F, 0.550556F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Viridis, 0.75F) ==
        Color{0.369214F, 0.788888F, 0.382914F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Viridis, 2.0F) ==
        Color{0.993248F, 0.906157F, 0.143936F});
  const auto between = evaluateRenderColorMap(RenderColorMap::Viridis, 0.125F);
  CHECK(between[0] == Approx(0.2483715));
  CHECK(between[1] == Approx(0.1636175));
  CHECK(between[2] == Approx(0.4375605));

  CHECK(evaluateRenderColorMap(RenderColorMap::Turbo, 0.0F) ==
        Color{0.13572138F, 0.09140261F, 0.10667330F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Plasma, 0.5F) ==
        Color{0.798216F, 0.280197F, 0.469538F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Inferno, 0.5F) ==
        Color{0.735700F, 0.215900F, 0.330200F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Magma, 0.5F) ==
        Color{0.716387F, 0.214982F, 0.475290F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Grayscale, 0.5F) ==
        Color{0.5F, 0.5F, 0.5F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Hot, 0.5F) ==
        Color{1.0F, 0.5F, 0.0F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Jet, 0.5F) ==
        Color{0.0F, 1.0F, 1.0F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Spring, 0.25F) ==
        Color{1.0F, 0.25F, 0.75F});
  CHECK(evaluateRenderColorMap(RenderColorMap::Autumn, 0.25F) ==
        Color{1.0F, 0.25F, 0.0F});
}

TEST_CASE("camera paths ease between views and wrap azimuth", "[render]") {
  using kpt::interpolateCameraAngle;
  const std::array<kpt::CameraAngle, 3> views{
      {{170, 10}, {-170, 50}, {-10, 90}}};
  const auto fixed = interpolateCameraAngle(std::span{views}.first(1), 3, 9);
  CHECK(fixed.azimuth_deg == 170.0F);
  CHECK(fixed.elevation_deg == 10.0F);
  CHECK(interpolateCameraAngle(views, 0, 1).azimuth_deg == 170.0F);
  CHECK(interpolateCameraAngle(views, 0, 9).azimuth_deg == 170.0F);
  CHECK(interpolateCameraAngle(views, 1, 9).azimuth_deg == Approx(173.125));
  const auto crossing = interpolateCameraAngle(views, 2, 9);
  CHECK(crossing.azimuth_deg == Approx(180.0F));
  CHECK(crossing.elevation_deg == Approx(30.0F));
  CHECK(interpolateCameraAngle(views, 4, 9).azimuth_deg == -170.0F);
  const auto rising = interpolateCameraAngle(views, 6, 9);
  CHECK(rising.azimuth_deg == Approx(-90.0F));
  CHECK(rising.elevation_deg == Approx(70.0F));
  CHECK(interpolateCameraAngle(views, 8, 9).elevation_deg == 90.0F);
}

TEST_CASE(
    "camera render uses Viridis for intensity and flat intensity fallback",
    "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT lower{};
  lower.z = -1.0F;
  lower.intensity = 1.0F;
  lower.r = 100;
  cloud->push_back(lower);
  kpt::PointT higher{};
  higher.z = 1.0F;
  higher.r = 160;
  cloud->push_back(higher);

  using RGB8 = std::array<std::uint8_t, 3>;
  const auto contains_color = [](const kpt::ImageRGB8 &image, RGB8 color) {
    for (std::size_t i = 0; i < image.pixels().size(); i += 3) {
      if (std::equal(color.begin(), color.end(), image.pixels().data() + i))
        return true;
    }
    return false;
  };
  kpt::RenderOpts opts;
  opts.width = 32;
  opts.height = 32;
  opts.color_map = kpt::RenderColorMap::Viridis;
  opts.color_mode = kpt::RenderColorMode::Intensity;
  const auto intensity = kpt::renderCameraView(cloud, opts, {0, 0});
  CHECK(intensity.pixel(16, 2)[0] == 68);
  CHECK(intensity.pixel(16, 30)[0] == 253);

  cloud->points.front().intensity = 0.0F;
  const auto fallback = kpt::renderCameraView(cloud, opts, {0, 0});
  CHECK(fallback.pixel(16, 2)[0] == 253);
  CHECK(fallback.pixel(16, 30)[0] == 68);
  opts.color_mode = kpt::RenderColorMode::Z;
  CHECK_FALSE(
      imagesDiffer(fallback, kpt::renderCameraView(cloud, opts, {0, 0})));

  cloud->points.pop_back();
  opts.color_mode = kpt::RenderColorMode::Intensity;
  CHECK(contains_color(kpt::renderCameraView(cloud, opts, {0, 0}),
                       {33, 145, 140}));
  opts.color_mode = kpt::RenderColorMode::RGB;
  CHECK(
      contains_color(kpt::renderCameraView(cloud, opts, {0, 0}), {100, 0, 0}));
}

TEST_CASE("camera render keeps heading near the poles", "[render]") {
  auto cloud = std::make_shared<kpt::PointCloudIRGB>();
  kpt::PointT point{};
  point.x = 2.0F;
  point.r = 255;
  cloud->push_back(point);
  point.x = -2.0F;
  point.r = 0;
  point.g = 255;
  cloud->push_back(point);

  kpt::RenderOpts opts;
  opts.width = 64;
  opts.height = 64;
  opts.color_mode = kpt::RenderColorMode::RGB;
  for (const float elevation : {80.0F, 85.0F, 90.0F}) {
    const auto image = kpt::renderCameraView(cloud, opts, {-90.0F, elevation});
    int red_pixels_on_right = 0;
    int green_pixels_on_left = 0;
    for (int y = 0; y < image.height(); ++y) {
      for (int x = 0; x < image.width(); ++x) {
        const auto *pixel = image.pixel(x, y);
        red_pixels_on_right += pixel[0] == 255 && x > image.width() / 2;
        green_pixels_on_left += pixel[1] == 255 && x < image.width() / 2;
      }
    }
    CAPTURE(elevation);
    CHECK(red_pixels_on_right > 0);
    CHECK(green_pixels_on_left > 0);
  }
}
