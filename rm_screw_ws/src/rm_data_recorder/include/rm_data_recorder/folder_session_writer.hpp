#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace rm_data_recorder
{

struct CameraConfigEntry
{
  std::string name;
  std::string serial_no;
};

struct GravitySnapshot
{
  bool valid{false};
  std::string tool_profile{"uncalibrated"};
  std::vector<double> force_bias;
  std::vector<double> gravity_base;
  std::vector<double> com_sensor;
  std::vector<double> torque_bias;
  double residual_force_rms{0.0};
  double residual_torque_rms{0.0};
  std::string calibrated_at;
};

struct FolderWriterConfig
{
  std::string output_root_dir{"~/Desktop/robot_arm/data_recording"};
  double min_free_disk_gb{10.0};
  int jpeg_quality{95};
  int png_compression{1};
  std::size_t max_csv_queue_size{100000};
  std::size_t max_image_queue_size{120};
  int flush_interval_ms{500};
};

struct SessionStartMeta
{
  std::string tool_profile{"uncalibrated"};
  GravitySnapshot gravity_snapshot;
  std::vector<CameraConfigEntry> cameras;
  std::string ros_distro{"unknown"};
  std::string hostname{"unknown"};
};

struct StreamSummary
{
  std::string stream_key;
  std::string topic;
  uint64_t count{0};
  uint64_t dropped_count{0};
  int64_t first_recv_wall_ns{0};
  int64_t last_recv_wall_ns{0};
  int64_t first_recv_mono_ns{0};
  int64_t last_recv_mono_ns{0};
  double avg_hz{0.0};
};

std::string sanitize_session_name(const std::string & name);
std::string expand_user_path(const std::string & path);
std::string format_iso_local_time(std::chrono::system_clock::time_point tp);
std::string build_session_dir_path(
  const std::string & output_root,
  const std::string & clean_name,
  std::chrono::system_clock::time_point tp);

class FolderSessionWriter
{
public:
  explicit FolderSessionWriter(const FolderWriterConfig & config);
  ~FolderSessionWriter();

  FolderSessionWriter(const FolderSessionWriter &) = delete;
  FolderSessionWriter & operator=(const FolderSessionWriter &) = delete;

  /// Start a new categorized folder recording session.
  /// Returns {success, session_dir, message}.
  std::tuple<bool, std::string, std::string> start_session(
    const std::string & session_name,
    bool include_depth,
    const SessionStartMeta & meta);

  /// Stop the active session, drain all queues, flush/close all files, and finalize session_meta.yaml.
  /// Returns {success, session_dir, message}.
  std::tuple<bool, std::string, std::string> stop_session();

  /// Enqueue a formatted CSV row (non-blocking, bounded queue).
  /// Returns false if not recording, queue is full (increments dropped_count), or session mismatch.
  bool enqueue_csv(
    const std::string & stream_key,
    const std::string & topic,
    const std::string & csv_header,
    std::string csv_line,
    int64_t recv_wall_ns,
    int64_t recv_mono_ns);

  /// Enqueue a raw image frame for async JPEG/PNG encoding (non-blocking, bounded queue).
  bool enqueue_image(
    const std::string & cam_name,
    bool is_depth,
    const std::string & topic,
    int64_t recv_wall_ns,
    int64_t recv_mono_ns,
    int64_t header_stamp_ns,
    uint32_t width,
    uint32_t height,
    uint32_t step,
    const std::string & encoding,
    std::vector<uint8_t> data);

  /// Save camera_info YAML once per session for a camera stream.
  void save_camera_info_once(
    const std::string & cam_name,
    bool is_depth,
    const std::string & yaml_content);

  bool is_recording() const;
  std::string session_dir() const;
  std::string session_name() const;
  bool active_include_depth() const;
  double current_duration_sec() const;
  double free_disk_gb() const;
  uint64_t total_dropped() const;
  std::map<std::string, StreamSummary> snapshot_streams() const;

private:
  enum class WriterState
  {
    kIdle,
    kRecording,
    kStopping
  };

  struct CsvTask
  {
    std::string stream_key;
    std::string topic;
    std::string csv_header;
    std::string csv_line;
    int64_t recv_wall_ns{0};
    int64_t recv_mono_ns{0};
  };

  struct ImageTask
  {
    std::string cam_name;
    bool is_depth{false};
    std::string topic;
    uint64_t frame_idx{0};
    int64_t recv_wall_ns{0};
    int64_t recv_mono_ns{0};
    int64_t header_stamp_ns{0};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t step{0};
    std::string encoding;
    std::vector<uint8_t> data;
  };

  struct OpenCsvFile
  {
    std::unique_ptr<std::ofstream> stream;
    std::vector<char> buffer;
    StreamSummary summary;
  };

  void csv_worker_loop(std::string active_session_dir);
  void image_worker_loop(std::string active_session_dir);
  void write_session_meta(
    const std::string & status,
    const std::string & stop_iso,
    double duration_sec,
    const std::map<std::string, StreamSummary> & streams) const;

  FolderWriterConfig config_;
  std::string output_root_;

  mutable std::mutex state_mutex_;
  WriterState state_{WriterState::kIdle};
  std::string session_name_;
  std::string session_dir_;
  bool active_include_depth_{false};
  std::string start_iso_;
  int64_t start_wall_ns_{0};
  int64_t start_mono_ns_{0};
  SessionStartMeta meta_;

  std::mutex csv_mutex_;
  std::condition_variable csv_cv_;
  bool csv_accepting_{false};
  bool csv_worker_stop_{false};
  std::deque<CsvTask> csv_queue_;
  std::unordered_map<std::string, uint64_t> csv_dropped_;
  std::map<std::string, StreamSummary> csv_stats_;
  std::thread csv_worker_;

  std::mutex image_mutex_;
  std::condition_variable image_cv_;
  bool image_accepting_{false};
  bool image_worker_stop_{false};
  std::deque<ImageTask> image_queue_;
  std::unordered_map<std::string, uint64_t> image_frame_counters_;
  std::unordered_map<std::string, uint64_t> image_dropped_;
  std::map<std::string, StreamSummary> image_stats_;
  std::thread image_worker_;

  std::mutex cam_info_mutex_;
  std::unordered_map<std::string, bool> camera_info_written_;

  std::atomic<uint64_t> total_dropped_{0};
};

}  // namespace rm_data_recorder
