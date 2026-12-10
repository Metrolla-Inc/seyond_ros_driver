// Drives src/seyond_lidar_ros/src/driver/time_source.hpp (the clouds' time source and the repeat
// limiter for the sensor's relayed PTP lines) without ROS or the SDK, with explicit clock values.
// Usage: time_source_test  -- prints one "name value" line per step; tests/unit/test_time_source.py
// checks them.
#include "time_source.hpp"

#include <cstdio>
#include <iostream>
#include <string>

using metrolla::FrameStamper;
using metrolla::RepeatLimiter;
using metrolla::TimeSource;

// Real sensor times (seconds since 1970, as microseconds): an unsynced Robin E1X (1970 + uptime,
// PTP_LOST 14) and a Robin-W on NTP (NTP_LOCKED 11), both read from real captures.
static const double kE1xUs = 1392540154.7;         // 1970-01-01T00:23:12.540Z, in microseconds
static const double kHostUs = 1796795245.0e6;      // 2026-12-09T05:47:25Z
static const double kFrameUs = 100000.0;           // 10 Hz

static void Print(const char *name, const FrameStamper::Stamp &s) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "%.0f %s %d", s.us, s.sensor ? "sensor" : "host", s.changed ? 1 : 0);
  std::cout << name << " " << buf << "\n";
}

int main() {
  // SensorTimeSynced: every sync type, at a 2026 time and a 1970 time.
  for (unsigned t = 0; t < 16; ++t) {
    std::cout << "synced-" << t << "-" << metrolla::SyncTypeName(t) << " "
              << metrolla::SensorTimeSynced(t, kHostUs) << " " << metrolla::SensorTimeSynced(t, kE1xUs) << "\n";
  }
  std::cout << "synced-year-2000 " << metrolla::SensorTimeSynced(7, metrolla::kYear2000Us) << " "
            << metrolla::SensorTimeSynced(7, metrolla::kYear2000Us - 1.0) << "\n";

  // ParseTimeSource.
  for (const char *text : {"auto", "host", "sensor", "ptp", "AUTO", ""}) {
    TimeSource source = TimeSource::kHost;
    const bool ok = metrolla::ParseTimeSource(text, &source);
    std::cout << "parse-" << (*text ? text : "empty") << " " << ok << " " << metrolla::TimeSourceName(source) << "\n";
  }

  // auto, unsynced E1X: host clock every frame; only the first frame is a change.
  {
    FrameStamper st(TimeSource::kAuto);
    Print("auto-unsynced-1", st.Next(kE1xUs, kHostUs, 14));
    Print("auto-unsynced-2", st.Next(kE1xUs + kFrameUs, kHostUs + kFrameUs, 14));
  }
  // auto, synced: the sensor's own time, exactly (the vendor's stamp).
  {
    FrameStamper st(TimeSource::kAuto);
    Print("auto-synced-1", st.Next(kHostUs - 2500.0, kHostUs, 7));
    Print("auto-synced-2", st.Next(kHostUs - 2500.0 + kFrameUs, kHostUs + kFrameUs, 7));
  }
  // auto, the sensor locks while running: host -> sensor. Its frame start is 30 ms before the last
  // host stamp, so it would go back: the switch stamp is last + 1 ms; then the sensor's own time.
  {
    FrameStamper st(TimeSource::kAuto);
    Print("lock-1", st.Next(kE1xUs, kHostUs, 6));
    Print("lock-2", st.Next(kHostUs - 30000.0, kHostUs + kFrameUs, 7));
    Print("lock-3", st.Next(kHostUs + kFrameUs - 30000.0, kHostUs + 2 * kFrameUs, 7));
  }
  // auto, the sensor loses its lock: sensor -> host, the host 150 ms behind: last + 1 ms, then the host.
  {
    FrameStamper st(TimeSource::kAuto);
    Print("lose-1", st.Next(kHostUs + 150000.0, kHostUs, 7));
    Print("lose-2", st.Next(kHostUs + kFrameUs + 150000.0, kHostUs + kFrameUs, 14));
    Print("lose-3", st.Next(kHostUs + 2 * kFrameUs + 150000.0, kHostUs + 2 * kFrameUs, 14));
  }
  // auto: LOCKED but a 1970 time is not synced.
  {
    FrameStamper st(TimeSource::kAuto);
    Print("locked-1970", st.Next(kE1xUs, kHostUs, 7));
  }
  // host: always the host clock, even when synced.
  {
    FrameStamper st(TimeSource::kHost);
    Print("host-1", st.Next(kHostUs - 2500.0, kHostUs, 7));
    Print("host-2", st.Next(kE1xUs, kHostUs + kFrameUs, 14));
  }
  // sensor: always the sensor's time, even 1970 (the vendor's behaviour).
  {
    FrameStamper st(TimeSource::kSensor);
    Print("sensor-1", st.Next(kE1xUs, kHostUs, 14));
    Print("sensor-2", st.Next(kHostUs - 2500.0, kHostUs + kFrameUs, 7));
  }

  // RepeatLimiter: the E1X's rate, one "Waiting for ptp4l..." a second for 150 s.
  {
    RepeatLimiter limiter;
    const auto t0 = RepeatLimiter::Clock::time_point() + std::chrono::hours(1);
    int logged = 0;
    std::string held_at;
    for (int s = 0; s < 150; ++s) {
      uint64_t held = 0;
      if (limiter.Allow(":#  Waiting for ptp#l...", t0 + std::chrono::seconds(s), &held)) {
        ++logged;
        held_at += std::to_string(s) + ":" + std::to_string(held) + ",";
      }
    }
    std::cout << "limiter-150s " << logged << " " << held_at << "\n";
    // Another kind is logged at once.
    uint64_t held = 0;
    std::cout << "limiter-other-kind " << limiter.Allow("best master", t0 + std::chrono::seconds(150), &held)
              << " " << held << "\n";
  }
  // RepeatLimiter: past max_keys, new kinds share one entry.
  {
    RepeatLimiter limiter(std::chrono::seconds(60), 2);
    const auto t0 = RepeatLimiter::Clock::time_point() + std::chrono::hours(1);
    uint64_t held = 0;
    int a = limiter.Allow("a", t0, &held);
    int b = limiter.Allow("b", t0, &held);
    int c = limiter.Allow("c", t0, &held);
    int d = limiter.Allow("d", t0, &held);
    std::cout << "limiter-max-keys " << a << b << c << d << " " << held << "\n";
  }

  // PtpRelayKey on the real E1X lines (driver log, 9 Dec 2026).
  {
    const char *waiting = "[ WARN] CODE=0 2018-03-09 12:47:07.891  502 [FROM_PTP4L]:7999 Waiting for ptp4l...";
    const char *waiting2 = "[ WARN] CODE=0 2018-03-09 12:47:08.892  502 [FROM_PTP4L]:7999 Waiting for ptp4l...";
    const char *master =
        "[ WARN] CODE=0 2018-03-09 12:47:07.674  502 [FROM_PTP4L]:7999 selected local clock 04c3e6.fffe.40d060 as "
        "best master";
    const char *other = "[ WARN] CODE=0   482 command.h:197 command get_fw_state not found at pcs";
    std::string k1, k2, k3, k4 = "unchanged";
    const bool r1 = metrolla::PtpRelayKey(waiting, &k1);
    const bool r2 = metrolla::PtpRelayKey(waiting2, &k2);
    const bool r3 = metrolla::PtpRelayKey(master, &k3);
    const bool r4 = metrolla::PtpRelayKey(other, &k4);
    const bool r5 = metrolla::PtpRelayKey(nullptr, &k4);
    std::cout << "key-waiting " << r1 << " " << k1 << "\n";
    std::cout << "key-same " << (r2 && k1 == k2) << "\n";
    std::cout << "key-master " << r3 << " " << k3 << "\n";
    std::cout << "key-other " << r4 << r5 << " " << k4 << "\n";
  }
  return 0;
}
