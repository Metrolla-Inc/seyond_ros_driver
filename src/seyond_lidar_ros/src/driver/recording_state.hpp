// Metrolla: the playback state of a recording (RECORDING_STATE_FILE, AGENTS.md "Recording
// playback"). Not vendor code. The same file, keys and rules as the Hesai image's
// (HesaiLidar_ROS_2.0 src/manager/recording_state.hpp), so the host reads one format for every vendor.
//
// What the SDK tells the driver (seyond_sdk, read from its source):
// - The end of the last play: StageClientRead::process_job_ (stage_client_read.cpp) calls the
//   message callback with INNO_MESSAGE_CODE_READ_FILE_END ("reach file end") when
//   PcapInput::read_data() returns -3, i.e. after file_rewind + 1 plays. With file_rewind -1 (loop
//   for ever) it never comes. DriverLidar::lidar_message_callback calls End() on it.
// - A rewind: no callback (PcapInput::read_data only logs "rewind file"). So a rewind is a cloud whose
//   start time (the packets' own ts_start_us) is earlier than the one before, the rule the ROS 2
//   adapter's stamp_host_time re-anchor uses too. DriverLidar's publish thread calls OnFrame and Poll.
//
// The file is written atomically: a temporary file in the same directory, fsync, rename.
#pragma once

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <mutex>
#include <string>

namespace metrolla {

inline std::string Rfc3339Utc(std::time_t when) {
  std::tm tm_utc{};
  gmtime_r(&when, &tm_utc);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
  return text;
}

class RecordingState {
 public:
  using Clock = std::chrono::steady_clock;

  static RecordingState& Get() {
    static RecordingState state;
    return state;
  }

  // path: RECORDING_STATE_FILE ("" writes nothing); started_at: the time the contract wrote the
  // first state ("playing", 0 loops) before the driver started.
  void Configure(const std::string& path, const std::string& started_at) {
    std::lock_guard<std::mutex> lock(mutex_);
    path_ = path;
    started_at_ = started_at.empty() ? Rfc3339Utc(std::time(nullptr)) : started_at;
  }

  // Each cloud of a recording, with its start time in seconds (the packets' own clock).
  void OnFrame(double start) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_last_ && start < last_start_ - 0.001) {
      ++loops_;  // the file was rewound: one more complete play
    }
    last_start_ = start;
    have_last_ = true;
  }

  // Called often (the publish thread, at least every 150 ms): after a loop, writes "playing" with
  // the count, at most once a second (a burst of short loops is written as one).
  void Poll(Clock::time_point now = Clock::now()) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (path_.empty() || ended_ || loops_ == written_loops_) return;
    if (wrote_once_ && now - last_write_ < std::chrono::seconds(1)) return;
    WriteLocked("playing", loops_, "");
    written_loops_ = loops_;
    last_write_ = now;
    wrote_once_ = true;
  }

  // The end of the last play (RECORDING_LOOP=0): "ended", every play counted, once.
  void End(std::time_t when = std::time(nullptr)) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ended_) return;
    ended_ = true;
    if (!path_.empty()) WriteLocked("ended", loops_ + 1, Rfc3339Utc(when));
  }

  uint64_t Loops() {
    std::lock_guard<std::mutex> lock(mutex_);
    return loops_;
  }

  bool Ended() {
    std::lock_guard<std::mutex> lock(mutex_);
    return ended_;
  }

 private:
  void WriteLocked(const char* state, uint64_t loops, const std::string& ended_at) {
    std::string body = std::string("{\"state\": \"") + state + "\", \"loops_done\": " +
                       std::to_string(loops) + ", \"started_at\": \"" + started_at_ + "\"";
    if (!ended_at.empty()) body += ", \"ended_at\": \"" + ended_at + "\"";
    body += "}\n";
    const std::string::size_type slash = path_.rfind('/');
    const std::string dir = slash == std::string::npos ? "." : path_.substr(0, slash);
    const std::string base = slash == std::string::npos ? path_ : path_.substr(slash + 1);
    const std::string tmp = dir + "/." + base + "." + std::to_string(getpid()) + ".tmp";
    FILE* out = std::fopen(tmp.c_str(), "w");
    bool ok = out != nullptr;
    if (ok) {
      ok = std::fwrite(body.data(), 1, body.size(), out) == body.size();
      ok = std::fflush(out) == 0 && ok;
      ok = fsync(fileno(out)) == 0 && ok;
      ok = std::fclose(out) == 0 && ok;
    }
    ok = ok && chmod(tmp.c_str(), 0644) == 0 && std::rename(tmp.c_str(), path_.c_str()) == 0;
    if (!ok) {
      std::remove(tmp.c_str());
      if (!warned_) {
        std::cerr << "seyond-driver: cannot write the recording state file " << path_ << std::endl;
        warned_ = true;
      }
    }
  }

  std::mutex mutex_;
  std::string path_;
  std::string started_at_;
  bool have_last_ = false;
  double last_start_ = 0;
  uint64_t loops_ = 0;
  uint64_t written_loops_ = 0;
  bool wrote_once_ = false;
  bool ended_ = false;
  bool warned_ = false;
  Clock::time_point last_write_{};
};

}  // namespace metrolla
