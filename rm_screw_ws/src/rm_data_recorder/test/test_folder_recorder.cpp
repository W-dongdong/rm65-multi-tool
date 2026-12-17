#include <gtest/gtest.h>

#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include "rm_data_recorder/folder_session_writer.hpp"

namespace fs = std::filesystem;

namespace rm_data_recorder
{
namespace
{

class TempDirGuard
{
public:
  TempDirGuard()
  {
    const auto now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = fs::temp_directory_path() / ("rm_folder_test_" + std::to_string(now_ns));
    fs::create_directories(path_);
  }

  ~TempDirGuard()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }

  const fs::path & path() const { return path_; }

private:
  fs::path path_;
};

std::vector<std::string> read_lines(const fs::path & p)
{
  std::vector<std::string> lines;
  std::ifstream ifs(p);
  std::string line;
  while (std::getline(ifs, line)) {
    lines.push_back(line);
  }
  return lines;
}

TEST(FolderSessionWriterTest, PathNaming24HourClockAndSanitize)
{
  TempDirGuard tmp;
  EXPECT_EQ(sanitize_session_name(" screw demo #01! "), "screw_demo_01");
  EXPECT_EQ(sanitize_session_name("___"), "");

  std::tm tm_val{};
  tm_val.tm_year = 2026 - 1900;
  tm_val.tm_mon = 12 - 1;
  tm_val.tm_mday = 18;
  tm_val.tm_hour = 14;
  tm_val.tm_min = 35;
  tm_val.tm_sec = 10;
  tm_val.tm_isdst = -1;
  const std::time_t tt = std::mktime(&tm_val);
  const auto tp = std::chrono::system_clock::from_time_t(tt);

  const std::string p1 = build_session_dir_path(tmp.path().string(), "screw_01", tp);
  EXPECT_EQ(
    p1,
    (tmp.path() / "2026" / "12" / "2026-12-18_14-35-10_screw_01").string());

  const std::string p2 = build_session_dir_path(tmp.path().string(), "", tp);
  EXPECT_EQ(
    p2,
    (tmp.path() / "2026" / "12" / "2026-12-18_14-35-10").string());
}

TEST(FolderSessionWriterTest, LazyFoldersCsvAndImagesRoundTrip)
{
  TempDirGuard tmp;
  FolderWriterConfig cfg;
  cfg.output_root_dir = tmp.path().string();
  cfg.min_free_disk_gb = 0.01;
  cfg.jpeg_quality = 95;
  cfg.png_compression = 1;
  cfg.flush_interval_ms = 50;

  FolderSessionWriter writer(cfg);
  SessionStartMeta meta;
  meta.tool_profile = "screwdriver";
  meta.cameras = {{"cam_wrist", "123456"}};
  meta.ros_distro = "humble";
  meta.hostname = "jetson-test";

  auto [ok, session_dir, msg] = writer.start_session("unit_test", true, meta);
  ASSERT_TRUE(ok) << msg;
  ASSERT_TRUE(fs::is_directory(session_dir));

  for (int i = 1; i <= 5; ++i) {
    const int64_t wall_ns = 1700000000000000000LL + i * 5000000LL;
    const int64_t mono_ns = 1000000000LL + i * 5000000LL;
    std::ostringstream oss;
    oss << i << ',' << wall_ns << ',' << mono_ns << ",1.5,2.5,3.5,0.1,0.2,0.3";
    EXPECT_TRUE(writer.enqueue_csv(
      "six_force_raw", "/rm_driver/udp_six_force",
      "seq,recv_wall_ns,recv_mono_ns,fx,fy,fz,mx,my,mz",
      oss.str(), wall_ns, mono_ns));
  }

  // RGB image 32x24 rgb8
  std::vector<uint8_t> rgb_bytes(32 * 24 * 3, 128);
  rgb_bytes[0] = 250;
  rgb_bytes[1] = 10;
  rgb_bytes[2] = 20;
  EXPECT_TRUE(writer.enqueue_image(
    "cam_wrist", false, "/cam_wrist/color/image_raw",
    1700000000100000000LL, 1100000000LL, 1700000000090000000LL,
    32, 24, 32 * 3, "rgb8", rgb_bytes));

  // Depth image 16x12 16UC1 lossless check
  std::vector<uint16_t> depth_u16(16 * 12, 512);
  depth_u16[0] = 0;
  depth_u16[1] = 1234;
  depth_u16[16 * 12 - 1] = 4321;
  std::vector<uint8_t> depth_bytes(depth_u16.size() * 2);
  std::memcpy(depth_bytes.data(), depth_u16.data(), depth_bytes.size());
  EXPECT_TRUE(writer.enqueue_image(
    "cam_wrist", true, "/cam_wrist/aligned_depth_to_color/image_raw",
    1700000000105000000LL, 1105000000LL, 1700000000095000000LL,
    16, 12, 16 * 2, "16UC1", depth_bytes));

  writer.save_camera_info_once("cam_wrist", false, "width: 32\nheight: 24\n");

  auto [stop_ok, stop_dir, stop_msg] = writer.stop_session();
  ASSERT_TRUE(stop_ok) << stop_msg;
  EXPECT_EQ(stop_dir, session_dir);

  const fs::path sdir(session_dir);
  EXPECT_TRUE(fs::is_regular_file(sdir / "session_meta.yaml"));
  EXPECT_TRUE(fs::is_regular_file(sdir / "six_force_raw" / "data.csv"));
  // Unreceived topic must NOT have a phantom folder
  EXPECT_FALSE(fs::exists(sdir / "spacemouse_twist"));

  const auto sf_lines = read_lines(sdir / "six_force_raw" / "data.csv");
  ASSERT_EQ(sf_lines.size(), 6u);
  EXPECT_EQ(sf_lines[0], "seq,recv_wall_ns,recv_mono_ns,fx,fy,fz,mx,my,mz");

  const auto rgb_ts_lines = read_lines(sdir / "cam_wrist" / "rgb_timestamps.csv");
  ASSERT_EQ(rgb_ts_lines.size(), 2u);
  const auto depth_ts_lines = read_lines(sdir / "cam_wrist" / "depth_timestamps.csv");
  ASSERT_EQ(depth_ts_lines.size(), 2u);

  const fs::path jpg_path = sdir / "cam_wrist" / "rgb" / "000001_1700000000100000000.jpg";
  ASSERT_TRUE(fs::is_regular_file(jpg_path));
  cv::Mat decoded_rgb = cv::imread(jpg_path.string(), cv::IMREAD_COLOR);
  EXPECT_EQ(decoded_rgb.cols, 32);
  EXPECT_EQ(decoded_rgb.rows, 24);

  const fs::path png_path = sdir / "cam_wrist" / "depth" / "000001_1700000000105000000.png";
  ASSERT_TRUE(fs::is_regular_file(png_path));
  cv::Mat decoded_depth = cv::imread(png_path.string(), cv::IMREAD_UNCHANGED);
  ASSERT_EQ(decoded_depth.type(), CV_16UC1);
  EXPECT_EQ(decoded_depth.at<uint16_t>(0, 0), 0);
  EXPECT_EQ(decoded_depth.at<uint16_t>(0, 1), 1234);
  EXPECT_EQ(decoded_depth.at<uint16_t>(11, 15), 4321);

  YAML::Node meta_yaml = YAML::LoadFile((sdir / "session_meta.yaml").string());
  EXPECT_EQ(meta_yaml["status"].as<std::string>(), "stopped");
  EXPECT_EQ(meta_yaml["storage_format"].as<std::string>(), "folder_csv_jpeg");
  EXPECT_EQ(meta_yaml["streams"]["six_force_raw"]["count"].as<uint64_t>(), 5u);
  EXPECT_EQ(meta_yaml["streams"]["cam_wrist/rgb"]["count"].as<uint64_t>(), 1u);
  EXPECT_EQ(meta_yaml["streams"]["cam_wrist/depth"]["count"].as<uint64_t>(), 1u);
}

TEST(FolderSessionWriterTest, DepthDisabledRejectsDepthFrames)
{
  TempDirGuard tmp;
  FolderWriterConfig cfg;
  cfg.output_root_dir = tmp.path().string();
  cfg.min_free_disk_gb = 0.01;

  FolderSessionWriter writer(cfg);
  SessionStartMeta meta;
  auto [ok, session_dir, msg] = writer.start_session("no_depth", false, meta);
  ASSERT_TRUE(ok) << msg;

  std::vector<uint8_t> depth_bytes(16 * 12 * 2, 1);
  EXPECT_FALSE(writer.enqueue_image(
    "cam_wrist", true, "/cam_wrist/aligned_depth_to_color/image_raw",
    1700000000105000000LL, 1105000000LL, 1700000000095000000LL,
    16, 12, 32, "16UC1", depth_bytes));

  writer.stop_session();
  EXPECT_FALSE(fs::exists(fs::path(session_dir) / "cam_wrist" / "depth"));
}

}  // namespace
}  // namespace rm_data_recorder
