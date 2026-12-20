#include "rm_data_recorder/folder_session_writer.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

namespace fs = std::filesystem;

namespace rm_data_recorder
{

namespace
{

constexpr std::size_t kCsvStreamBufBytes = 65536;

bool atomic_write_text(const fs::path & target, const std::string & content)
{
  const fs::path tmp_path = target.string() + ".tmp";
  std::error_code ec;
  {
    std::ofstream ofs(tmp_path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!ofs.is_open()) {
      return false;
    }
    ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
    ofs.flush();
    if (!ofs.good()) {
      ofs.close();
      fs::remove(tmp_path, ec);
      return false;
    }
  }
  fs::rename(tmp_path, target, ec);
  if (ec) {
    std::error_code rm_ec;
    fs::remove(tmp_path, rm_ec);
    return false;
  }
  return true;
}

bool valid_image_buffer(
  uint32_t width,
  uint32_t height,
  std::size_t bpp,
  std::size_t step_bytes,
  std::size_t data_size)
{
  if (width == 0 || height == 0 || bpp == 0) {
    return false;
  }
  const std::size_t min_row_bytes = static_cast<std::size_t>(width) * bpp;
  if (step_bytes != 0 && step_bytes < min_row_bytes) {
    return false;
  }
  const std::size_t row_bytes = (step_bytes != 0) ? step_bytes : min_row_bytes;
  if (static_cast<std::size_t>(height) > std::numeric_limits<std::size_t>::max() / row_bytes) {
    return false;
  }
  return data_size >= static_cast<std::size_t>(height) * row_bytes;
}

void update_stream_stats(
  StreamSummary & summary,
  const std::string & stream_key,
  const std::string & topic,
  int64_t recv_wall_ns,
  int64_t recv_mono_ns)
{
  if (summary.stream_key.empty()) {
    summary.stream_key = stream_key;
    summary.topic = topic;
  }
  if (summary.count == 0) {
    summary.first_recv_wall_ns = recv_wall_ns;
    summary.first_recv_mono_ns = recv_mono_ns;
  }
  summary.last_recv_wall_ns = recv_wall_ns;
  summary.last_recv_mono_ns = recv_mono_ns;
  summary.count += 1;
  if (summary.count >= 2 && summary.last_recv_mono_ns > summary.first_recv_mono_ns) {
    const double span_sec =
      static_cast<double>(summary.last_recv_mono_ns - summary.first_recv_mono_ns) * 1e-9;
    summary.avg_hz = static_cast<double>(summary.count - 1) / span_sec;
  }
}

std::string format_frame_filename(uint64_t frame_idx, int64_t recv_wall_ns, const char * ext)
{
  std::ostringstream oss;
  oss << std::setw(6) << std::setfill('0') << frame_idx << "_" << recv_wall_ns << ext;
  return oss.str();
}

}  // namespace

std::string sanitize_session_name(const std::string & name)
{
  std::string out;
  bool last_underscore = false;
  for (unsigned char ch : name) {
    if (std::isalnum(ch) || ch == '-' || ch == '_') {
      out.push_back(static_cast<char>(ch));
      last_underscore = false;
    } else if (!std::isspace(ch) || !out.empty()) {
      if (!last_underscore && !out.empty()) {
        out.push_back('_');
        last_underscore = true;
      }
    }
  }
  while (!out.empty() && out.front() == '_') {
    out.erase(out.begin());
  }
  while (!out.empty() && out.back() == '_') {
    out.pop_back();
  }
  return out;
}

std::string expand_user_path(const std::string & path)
{
  if (path.empty()) {
    return ".";
  }
  std::string expanded = path;
  if (path[0] == '~' && (path.size() == 1 || path[1] == '/')) {
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
      expanded = std::string(home) + path.substr(1);
    }
  }
  std::error_code ec;
  fs::path abs_path = fs::weakly_canonical(fs::path(expanded), ec);
  if (ec) {
    return fs::absolute(fs::path(expanded)).lexically_normal().string();
  }
  return abs_path.string();
}

std::string format_iso_local_time(std::chrono::system_clock::time_point tp)
{
  const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", &local_tm);
  std::string s(buf);
  if (s.size() >= 5) {
    s.insert(s.size() - 2, ":");
  }
  return s;
}

std::string build_session_dir_path(
  const std::string & output_root,
  const std::string & clean_name,
  std::chrono::system_clock::time_point tp)
{
  const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);

  char stamp_buf[32];
  std::strftime(stamp_buf, sizeof(stamp_buf), "%Y-%m-%d_%H-%M-%S", &local_tm);

  std::string folder_name(stamp_buf);
  if (!clean_name.empty()) {
    folder_name += "_" + clean_name;
  }

  fs::path base_dir = fs::path(output_root) / folder_name;
  if (!fs::exists(base_dir)) {
    return base_dir.string();
  }

  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()).count() % 1000;
  for (int attempt = 0; attempt < 1000; ++attempt) {
    std::ostringstream oss;
    oss << folder_name << "_" << std::setw(3) << std::setfill('0') << ((ms + attempt) % 1000);
    fs::path candidate = fs::path(output_root) / oss.str();
    if (!fs::exists(candidate)) {
      return candidate.string();
    }
  }
  return base_dir.string();
}

FolderSessionWriter::FolderSessionWriter(const FolderWriterConfig & config)
: config_(config),
  output_root_(expand_user_path(config.output_root_dir))
{
}

FolderSessionWriter::~FolderSessionWriter()
{
  stop_session();
}

double FolderSessionWriter::free_disk_gb() const
{
  std::error_code ec;
  fs::create_directories(output_root_, ec);
  fs::space_info info = fs::space(output_root_, ec);
  if (ec) {
    return 0.0;
  }
  return static_cast<double>(info.available) / (1024.0 * 1024.0 * 1024.0);
}

std::tuple<bool, std::string, std::string> FolderSessionWriter::start_session(
  const std::string & session_name,
  bool include_depth,
  const SessionStartMeta & meta)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ == WriterState::kRecording) {
    return {
      false,
      session_dir_,
      "Already recording session '" + session_name_ + "' at " + session_dir_};
  }
  if (state_ == WriterState::kStopping) {
    return {false, session_dir_, "Previous recording session is still stopping"};
  }

  const double free_gb = free_disk_gb();
  if (free_gb < config_.min_free_disk_gb) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Insufficient disk space: " << free_gb << " GB < limit "
        << config_.min_free_disk_gb << " GB";
    return {false, "", oss.str()};
  }

  const auto now_sys = std::chrono::system_clock::now();
  const auto now_mono = std::chrono::steady_clock::now();
  const std::string clean_name = sanitize_session_name(session_name);
  const std::string dir_path = build_session_dir_path(output_root_, clean_name, now_sys);

  std::error_code ec;
  if (!fs::create_directories(dir_path, ec) && ec) {
    return {false, "", "Failed to create session directory '" + dir_path + "': " + ec.message()};
  }

  session_dir_ = dir_path;
  session_name_ = clean_name.empty() ? fs::path(dir_path).filename().string() : clean_name;
  active_include_depth_ = include_depth;
  start_iso_ = format_iso_local_time(now_sys);
  start_wall_ns_ =
    std::chrono::duration_cast<std::chrono::nanoseconds>(now_sys.time_since_epoch()).count();
  start_mono_ns_ =
    std::chrono::duration_cast<std::chrono::nanoseconds>(now_mono.time_since_epoch()).count();
  meta_ = meta;
  total_dropped_.store(0);

  {
    std::lock_guard<std::mutex> cinfo_lock(cam_info_mutex_);
    camera_info_written_.clear();
  }
  {
    std::lock_guard<std::mutex> csv_lock(csv_mutex_);
    csv_queue_.clear();
    csv_dropped_.clear();
    csv_stats_.clear();
    csv_accepting_ = true;
    csv_worker_stop_ = false;
  }
  {
    std::lock_guard<std::mutex> img_lock(image_mutex_);
    image_queue_.clear();
    image_frame_counters_.clear();
    image_dropped_.clear();
    image_stats_.clear();
    image_accepting_ = true;
    image_worker_stop_ = false;
  }

  write_session_meta("recording", "", 0.0, {});

  state_ = WriterState::kRecording;
  const std::string active_dir = session_dir_;
  csv_worker_ = std::thread(&FolderSessionWriter::csv_worker_loop, this, active_dir);
  image_worker_ = std::thread(&FolderSessionWriter::image_worker_loop, this, active_dir);

  return {true, active_dir, "Recording started"};
}

std::tuple<bool, std::string, std::string> FolderSessionWriter::stop_session()
{
  std::thread csv_thread;
  std::thread image_thread;
  std::string finished_dir;
  int64_t start_mono_copy = 0;

  // RECORDING -> STOPPING under state_mutex_, then release state_mutex_ before joining workers.
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ != WriterState::kRecording) {
      return {
        false,
        "",
        state_ == WriterState::kStopping ? "Recording is already stopping" : "No active recording session"};
    }
    state_ = WriterState::kStopping;
    finished_dir = session_dir_;
    start_mono_copy = start_mono_ns_;

    {
      std::lock_guard<std::mutex> csv_lock(csv_mutex_);
      csv_accepting_ = false;
      csv_worker_stop_ = true;
    }
    {
      std::lock_guard<std::mutex> img_lock(image_mutex_);
      image_accepting_ = false;
      image_worker_stop_ = true;
    }

    csv_thread = std::move(csv_worker_);
    image_thread = std::move(image_worker_);
  }

  csv_cv_.notify_all();
  image_cv_.notify_all();

  if (csv_thread.joinable()) {
    csv_thread.join();
  }
  if (image_thread.joinable()) {
    image_thread.join();
  }

  const auto now_sys = std::chrono::system_clock::now();
  const auto now_mono = std::chrono::steady_clock::now();
  const int64_t stop_mono_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(now_mono.time_since_epoch()).count();
  const double duration_sec =
    std::max(0.0, static_cast<double>(stop_mono_ns - start_mono_copy) * 1e-9);
  const std::string stop_iso = format_iso_local_time(now_sys);

  auto merged_streams = snapshot_streams();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    write_session_meta("stopped", stop_iso, duration_sec, merged_streams);
    state_ = WriterState::kIdle;
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2) << "Recording stopped (" << duration_sec << "s)";
  return {true, finished_dir, oss.str()};
}

bool FolderSessionWriter::enqueue_csv(
  const std::string & stream_key,
  const std::string & topic,
  const std::string & csv_header,
  std::string csv_line,
  int64_t recv_wall_ns,
  int64_t recv_mono_ns)
{
  std::lock_guard<std::mutex> lock(csv_mutex_);
  if (!csv_accepting_) {
    return false;
  }
  if (csv_queue_.size() >= config_.max_csv_queue_size) {
    csv_dropped_[stream_key] += 1;
    total_dropped_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  CsvTask task;
  task.stream_key = stream_key;
  task.topic = topic;
  task.csv_header = csv_header;
  task.csv_line = std::move(csv_line);
  task.recv_wall_ns = recv_wall_ns;
  task.recv_mono_ns = recv_mono_ns;
  csv_queue_.push_back(std::move(task));
  csv_cv_.notify_one();
  return true;
}

bool FolderSessionWriter::enqueue_image(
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
  std::vector<uint8_t> data)
{
  const std::string stream_key = cam_name + (is_depth ? "_depth" : "_rgb");
  std::lock_guard<std::mutex> lock(image_mutex_);
  if (!image_accepting_) {
    return false;
  }
  if (is_depth && !active_include_depth_) {
    return false;
  }
  if (image_queue_.size() >= config_.max_image_queue_size) {
    image_dropped_[stream_key] += 1;
    total_dropped_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  const uint64_t frame_idx = ++image_frame_counters_[stream_key];
  ImageTask task;
  task.cam_name = cam_name;
  task.is_depth = is_depth;
  task.topic = topic;
  task.frame_idx = frame_idx;
  task.recv_wall_ns = recv_wall_ns;
  task.recv_mono_ns = recv_mono_ns;
  task.header_stamp_ns = header_stamp_ns;
  task.width = width;
  task.height = height;
  task.step = step;
  task.encoding = encoding;
  task.data = std::move(data);
  image_queue_.push_back(std::move(task));
  image_cv_.notify_one();
  return true;
}

void FolderSessionWriter::save_camera_info_once(
  const std::string & cam_name,
  bool is_depth,
  const std::string & yaml_content)
{
  const std::string key = cam_name + (is_depth ? "_depth" : "_rgb");
  // Hold state_mutex_ for this rare one-shot write to prevent TOCTOU races with stop_session().
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  if (state_ != WriterState::kRecording || session_dir_.empty()) {
    return;
  }
  if (is_depth && !active_include_depth_) {
    return;
  }
  std::lock_guard<std::mutex> cinfo_lock(cam_info_mutex_);
  if (camera_info_written_[key]) {
    return;
  }
  const fs::path info_path =
    fs::path(session_dir_) / (cam_name + (is_depth ? "_depth_camera_info.yaml" : "_rgb_camera_info.yaml"));
  if (atomic_write_text(info_path, yaml_content)) {
    camera_info_written_[key] = true;
  }
}

bool FolderSessionWriter::is_recording() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_ == WriterState::kRecording;
}

std::string FolderSessionWriter::session_dir() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return session_dir_;
}

std::string FolderSessionWriter::session_name() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return session_name_;
}

bool FolderSessionWriter::active_include_depth() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return active_include_depth_;
}

double FolderSessionWriter::current_duration_sec() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ != WriterState::kRecording) {
    return 0.0;
  }
  const int64_t now_mono = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return std::max(0.0, static_cast<double>(now_mono - start_mono_ns_) * 1e-9);
}

uint64_t FolderSessionWriter::total_dropped() const
{
  return total_dropped_.load(std::memory_order_relaxed);
}

std::map<std::string, StreamSummary> FolderSessionWriter::snapshot_streams() const
{
  std::map<std::string, StreamSummary> merged;
  {
    std::lock_guard<std::mutex> csv_lock(const_cast<std::mutex &>(csv_mutex_));
    for (const auto & kv : csv_stats_) {
      merged[kv.first] = kv.second;
    }
    for (const auto & kv : csv_dropped_) {
      merged[kv.first].stream_key = kv.first;
      merged[kv.first].dropped_count = kv.second;
    }
  }
  {
    std::lock_guard<std::mutex> img_lock(const_cast<std::mutex &>(image_mutex_));
    for (const auto & kv : image_stats_) {
      merged[kv.first] = kv.second;
    }
    for (const auto & kv : image_dropped_) {
      merged[kv.first].stream_key = kv.first;
      merged[kv.first].dropped_count = kv.second;
    }
  }
  return merged;
}

void FolderSessionWriter::csv_worker_loop(std::string active_session_dir)
{
  std::unordered_map<std::string, OpenCsvFile> open_files;
  auto last_flush = std::chrono::steady_clock::now();
  const auto flush_interval = std::chrono::milliseconds(std::max(50, config_.flush_interval_ms));
  const fs::path session_root(active_session_dir);

  while (true) {
    std::vector<CsvTask> batch;
    bool should_exit = false;
    {
      std::unique_lock<std::mutex> lock(csv_mutex_);
      csv_cv_.wait_for(lock, flush_interval, [this]() {
        return !csv_queue_.empty() || csv_worker_stop_;
      });
      while (!csv_queue_.empty()) {
        batch.push_back(std::move(csv_queue_.front()));
        csv_queue_.pop_front();
      }
      should_exit = csv_worker_stop_ && csv_queue_.empty();
    }

    if (!batch.empty()) {
      for (const auto & task : batch) {
        auto it = open_files.find(task.stream_key);
        if (it == open_files.end()) {
          fs::path csv_path = session_root / (task.stream_key + "_data.csv");

          OpenCsvFile entry;
          entry.buffer.resize(kCsvStreamBufBytes);
          entry.stream = std::make_unique<std::ofstream>();
          entry.stream->rdbuf()->pubsetbuf(entry.buffer.data(), static_cast<std::streamsize>(entry.buffer.size()));
          entry.stream->open(csv_path, std::ios::out | std::ios::app);
          if (entry.stream->is_open() && entry.stream->good()) {
            *(entry.stream) << task.csv_header << '\n';
          }
          it = open_files.emplace(task.stream_key, std::move(entry)).first;
        }

        bool wrote_row = false;
        if (it->second.stream && it->second.stream->is_open() && it->second.stream->good()) {
          *(it->second.stream) << task.csv_line << '\n';
          wrote_row = it->second.stream->good();
        }
        if (wrote_row) {
          update_stream_stats(
            it->second.summary,
            task.stream_key,
            task.topic,
            task.recv_wall_ns,
            task.recv_mono_ns);
        } else {
          std::lock_guard<std::mutex> lock(csv_mutex_);
          csv_dropped_[task.stream_key] += 1;
          total_dropped_.fetch_add(1, std::memory_order_relaxed);
        }
      }

      std::lock_guard<std::mutex> lock(csv_mutex_);
      for (const auto & kv : open_files) {
        csv_stats_[kv.first] = kv.second.summary;
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if ((now - last_flush) >= flush_interval) {
      for (auto & kv : open_files) {
        if (kv.second.stream && kv.second.stream->is_open() && kv.second.stream->good()) {
          kv.second.stream->flush();
        }
      }
      last_flush = now;
    }

    if (should_exit) {
      break;
    }
  }

  for (auto & kv : open_files) {
    if (kv.second.stream && kv.second.stream->is_open()) {
      kv.second.stream->flush();
      kv.second.stream->close();
    }
  }
}

void FolderSessionWriter::image_worker_loop(std::string active_session_dir)
{
  std::unordered_map<std::string, OpenCsvFile> ts_files;
  auto last_flush = std::chrono::steady_clock::now();
  const auto flush_interval = std::chrono::milliseconds(std::max(50, config_.flush_interval_ms));
  const fs::path session_root(active_session_dir);

  while (true) {
    std::vector<ImageTask> batch;
    bool should_exit = false;
    {
      std::unique_lock<std::mutex> lock(image_mutex_);
      image_cv_.wait_for(lock, flush_interval, [this]() {
        return !image_queue_.empty() || image_worker_stop_;
      });
      while (!image_queue_.empty()) {
        batch.push_back(std::move(image_queue_.front()));
        image_queue_.pop_front();
      }
      should_exit = image_worker_stop_ && image_queue_.empty();
    }

    for (auto & task : batch) {
      const std::string stream_key = task.cam_name + (task.is_depth ? "_depth" : "_rgb");
      if (task.width == 0 || task.height == 0 || task.data.empty()) {
        std::lock_guard<std::mutex> lock(image_mutex_);
        image_dropped_[stream_key] += 1;
        total_dropped_.fetch_add(1, std::memory_order_relaxed);
        continue;
      }
      const std::string sub_folder = stream_key;
      const std::string ts_csv_name = sub_folder + "_timestamps.csv";
      const fs::path img_dir = session_root / sub_folder;

      auto it = ts_files.find(stream_key);
      if (it == ts_files.end()) {
        std::error_code ec;
        fs::create_directories(img_dir, ec);
        OpenCsvFile entry;
        entry.buffer.resize(kCsvStreamBufBytes);
        entry.stream = std::make_unique<std::ofstream>();
        entry.stream->rdbuf()->pubsetbuf(entry.buffer.data(), static_cast<std::streamsize>(entry.buffer.size()));
        entry.stream->open(session_root / ts_csv_name, std::ios::out | std::ios::app);
        if (entry.stream->is_open() && entry.stream->good()) {
          *(entry.stream) << "frame_idx,recv_wall_ns,recv_mono_ns,header_stamp_ns,filename\n";
        }
        it = ts_files.emplace(stream_key, std::move(entry)).first;
      }

      bool wrote_image = false;
      std::string fname;
      const std::size_t step_bytes = task.step > 0 ? static_cast<std::size_t>(task.step) : 0;

      try {
        if (!task.is_depth) {
          fname = format_frame_filename(task.frame_idx, task.recv_wall_ns, ".jpg");
          const fs::path out_path = img_dir / fname;
          const std::vector<int> jpg_params{cv::IMWRITE_JPEG_QUALITY, config_.jpeg_quality};

          if (task.encoding == "rgb8" &&
              valid_image_buffer(task.width, task.height, 3, step_bytes, task.data.size()))
          {
            cv::Mat rgb(
              static_cast<int>(task.height), static_cast<int>(task.width),
              CV_8UC3, task.data.data(), step_bytes);
            cv::Mat bgr;
            cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
            wrote_image = cv::imwrite(out_path.string(), bgr, jpg_params);
          } else if (task.encoding == "bgr8" &&
                     valid_image_buffer(task.width, task.height, 3, step_bytes, task.data.size()))
          {
            cv::Mat bgr(
              static_cast<int>(task.height), static_cast<int>(task.width),
              CV_8UC3, task.data.data(), step_bytes);
            wrote_image = cv::imwrite(out_path.string(), bgr, jpg_params);
          } else if (task.encoding == "mono8" &&
                     valid_image_buffer(task.width, task.height, 1, step_bytes, task.data.size()))
          {
            cv::Mat gray(
              static_cast<int>(task.height), static_cast<int>(task.width),
              CV_8UC1, task.data.data(), step_bytes);
            wrote_image = cv::imwrite(out_path.string(), gray, jpg_params);
          }
        } else {
          fname = format_frame_filename(task.frame_idx, task.recv_wall_ns, ".png");
          const fs::path out_path = img_dir / fname;
          const std::vector<int> png_params{cv::IMWRITE_PNG_COMPRESSION, config_.png_compression};

          if ((task.encoding == "16UC1" || task.encoding == "mono16") &&
              valid_image_buffer(task.width, task.height, 2, step_bytes, task.data.size()))
          {
            cv::Mat depth_u16(
              static_cast<int>(task.height), static_cast<int>(task.width),
              CV_16UC1, task.data.data(), step_bytes);
            wrote_image = cv::imwrite(out_path.string(), depth_u16, png_params);
          } else if (task.encoding == "32FC1" &&
                     valid_image_buffer(task.width, task.height, 4, step_bytes, task.data.size()))
          {
            cv::Mat depth_f32(
              static_cast<int>(task.height), static_cast<int>(task.width),
              CV_32FC1, task.data.data(), step_bytes);
            cv::Mat depth_u16(static_cast<int>(task.height), static_cast<int>(task.width), CV_16UC1);
            for (int r = 0; r < depth_f32.rows; ++r) {
              const float * src_row = depth_f32.ptr<float>(r);
              uint16_t * dst_row = depth_u16.ptr<uint16_t>(r);
              for (int c = 0; c < depth_f32.cols; ++c) {
                const float v_mm = src_row[c] * 1000.0f;
                if (std::isfinite(v_mm) && v_mm > 0.0f) {
                  dst_row[c] = v_mm >= 65535.0f ? 65535 : static_cast<uint16_t>(std::llround(v_mm));
                } else {
                  dst_row[c] = 0;
                }
              }
            }
            wrote_image = cv::imwrite(out_path.string(), depth_u16, png_params);
          }
        }
      } catch (const cv::Exception &) {
        wrote_image = false;
      }

      bool wrote_ts = false;
      if (wrote_image && it->second.stream && it->second.stream->is_open() && it->second.stream->good()) {
        *(it->second.stream)
          << task.frame_idx << ','
          << task.recv_wall_ns << ','
          << task.recv_mono_ns << ','
          << task.header_stamp_ns << ','
          << sub_folder << '/' << fname << '\n';
        wrote_ts = it->second.stream->good();
      }

      if (wrote_image && wrote_ts) {
        update_stream_stats(
          it->second.summary,
          stream_key,
          task.topic,
          task.recv_wall_ns,
          task.recv_mono_ns);
      } else {
        std::lock_guard<std::mutex> lock(image_mutex_);
        image_dropped_[stream_key] += 1;
        total_dropped_.fetch_add(1, std::memory_order_relaxed);
      }
    }

    if (!batch.empty()) {
      std::lock_guard<std::mutex> lock(image_mutex_);
      for (const auto & kv : ts_files) {
        image_stats_[kv.first] = kv.second.summary;
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if ((now - last_flush) >= flush_interval) {
      for (auto & kv : ts_files) {
        if (kv.second.stream && kv.second.stream->is_open() && kv.second.stream->good()) {
          kv.second.stream->flush();
        }
      }
      last_flush = now;
    }

    if (should_exit) {
      break;
    }
  }

  for (auto & kv : ts_files) {
    if (kv.second.stream && kv.second.stream->is_open()) {
      kv.second.stream->flush();
      kv.second.stream->close();
    }
  }
}

void FolderSessionWriter::write_session_meta(
  const std::string & status,
  const std::string & stop_iso,
  double duration_sec,
  const std::map<std::string, StreamSummary> & streams) const
{
  if (session_dir_.empty()) {
    return;
  }

  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "session_name" << YAML::Value << session_name_;
  out << YAML::Key << "session_dir" << YAML::Value << session_dir_;
  out << YAML::Key << "storage_format" << YAML::Value << "folder_csv_jpeg";
  out << YAML::Key << "timestamp_scheme" << YAML::Value
      << "independent_per_topic_host_clock (recv_wall_ns + recv_mono_ns + optional header_stamp_ns)";
  out << YAML::Key << "status" << YAML::Value << status;
  out << YAML::Key << "start_time_iso" << YAML::Value << start_iso_;
  out << YAML::Key << "start_wall_ns" << YAML::Value << start_wall_ns_;
  out << YAML::Key << "start_mono_ns" << YAML::Value << start_mono_ns_;
  if (!stop_iso.empty()) {
    out << YAML::Key << "stop_time_iso" << YAML::Value << stop_iso;
    out << YAML::Key << "duration_sec" << YAML::Value << duration_sec;
  }
  out << YAML::Key << "include_depth" << YAML::Value << active_include_depth_;
  out << YAML::Key << "jpeg_quality" << YAML::Value << config_.jpeg_quality;
  out << YAML::Key << "png_compression" << YAML::Value << config_.png_compression;
  out << YAML::Key << "active_tool_profile" << YAML::Value << meta_.tool_profile;

  out << YAML::Key << "gravity_compensation" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "calibrated" << YAML::Value << meta_.gravity_snapshot.valid;
  out << YAML::Key << "tool_profile" << YAML::Value << meta_.gravity_snapshot.tool_profile;
  if (meta_.gravity_snapshot.valid) {
    out << YAML::Key << "force_bias" << YAML::Value << YAML::Flow << meta_.gravity_snapshot.force_bias;
    out << YAML::Key << "gravity_base" << YAML::Value << YAML::Flow << meta_.gravity_snapshot.gravity_base;
    out << YAML::Key << "com_sensor" << YAML::Value << YAML::Flow << meta_.gravity_snapshot.com_sensor;
    out << YAML::Key << "torque_bias" << YAML::Value << YAML::Flow << meta_.gravity_snapshot.torque_bias;
    out << YAML::Key << "residual_force_rms" << YAML::Value << meta_.gravity_snapshot.residual_force_rms;
    out << YAML::Key << "residual_torque_rms" << YAML::Value << meta_.gravity_snapshot.residual_torque_rms;
    out << YAML::Key << "calibrated_at" << YAML::Value << meta_.gravity_snapshot.calibrated_at;
  }
  out << YAML::EndMap;

  out << YAML::Key << "cameras" << YAML::Value << YAML::BeginSeq;
  for (const auto & cam : meta_.cameras) {
    out << YAML::BeginMap;
    out << YAML::Key << "name" << YAML::Value << cam.name;
    out << YAML::Key << "serial_no" << YAML::Value << cam.serial_no;
    out << YAML::EndMap;
  }
  out << YAML::EndSeq;

  out << YAML::Key << "ros_distro" << YAML::Value << meta_.ros_distro;
  out << YAML::Key << "hostname" << YAML::Value << meta_.hostname;

  if (!streams.empty()) {
    out << YAML::Key << "streams" << YAML::Value << YAML::BeginMap;
    for (const auto & kv : streams) {
      const auto & s = kv.second;
      out << YAML::Key << kv.first << YAML::Value << YAML::BeginMap;
      out << YAML::Key << "topic" << YAML::Value << s.topic;
      out << YAML::Key << "count" << YAML::Value << s.count;
      out << YAML::Key << "dropped_count" << YAML::Value << s.dropped_count;
      out << YAML::Key << "first_recv_wall_ns" << YAML::Value << s.first_recv_wall_ns;
      out << YAML::Key << "last_recv_wall_ns" << YAML::Value << s.last_recv_wall_ns;
      out << YAML::Key << "avg_hz" << YAML::Value << s.avg_hz;
      out << YAML::EndMap;
    }
    out << YAML::EndMap;
  }

  out << YAML::EndMap;

  const fs::path meta_path = fs::path(session_dir_) / "session_meta.yaml";
  atomic_write_text(meta_path, std::string(out.c_str()) + "\n");
}

}  // namespace rm_data_recorder
