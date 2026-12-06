// Drives src/seyond_lidar_ros/src/driver/recording_state.hpp (the driver's playback state writer)
// without ROS or the SDK.
// Usage: recording_state_test STATE_FILE  -- prints one line per step; tests/unit/test_recording_state.py
// checks them.
#include "recording_state.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

static std::string Read(const std::string& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

int main(int argc, char** argv) {
  using metrolla::RecordingState;
  if (argc != 2) return 2;
  const std::string path = argv[1];
  RecordingState& state = RecordingState::Get();
  state.Configure(path, "2026-12-04T23:10:05Z");
  auto t0 = RecordingState::Clock::now();
  for (double t = 100.0; t < 101.0; t += 0.1) state.OnFrame(t);  // one play, 10 clouds
  state.Poll(t0);
  std::cout << "no-loop-yet " << state.Loops() << " " << (Read(path).empty() ? "none" : Read(path));
  if (Read(path).empty()) std::cout << "\n";
  state.OnFrame(100.0005);  // less than 1 ms back: jitter, not a rewind
  state.OnFrame(100.0);  // rewound
  state.Poll(t0);
  std::cout << "after-loop-1 " << Read(path);
  state.OnFrame(100.1);
  state.OnFrame(100.0);  // a second rewind within the same second
  state.Poll(t0 + std::chrono::milliseconds(500));
  std::cout << "rate-limited " << Read(path);
  state.Poll(t0 + std::chrono::milliseconds(1100));
  std::cout << "after-a-second " << Read(path);
  std::cout << "ended-flag-before " << state.Ended() << "\n";
  state.End(1796425865);
  std::cout << "ended " << Read(path);
  std::cout << "ended-flag-after " << state.Ended() << "\n";
  state.End(1796425999);  // only once
  state.OnFrame(1.0);  // a cloud still queued after the end changes nothing
  state.Poll(t0 + std::chrono::seconds(10));
  std::cout << "still-ended " << Read(path);
  std::cout << "rfc3339 " << metrolla::Rfc3339Utc(0) << "\n";
  // A single play (RECORDING_LOOP=0): no rewind, the end counts one play.
  RecordingState once;
  once.Configure(path + ".once", "2026-12-04T23:10:05Z");
  for (double t = 5.0; t < 6.0; t += 0.1) once.OnFrame(t);
  once.Poll(t0);
  std::cout << "once-before-end " << (Read(path + ".once").empty() ? "none" : "written") << "\n";
  once.End(1796425865);
  std::cout << "once-ended " << Read(path + ".once");
  // No state file: nothing written, nothing fails.
  RecordingState none;
  none.Configure("", "");
  none.OnFrame(1.0);
  none.OnFrame(0.5);
  none.Poll(t0);
  none.End();
  std::cout << "no-file " << none.Loops() << " " << none.Ended() << "\n";
  return 0;
}
