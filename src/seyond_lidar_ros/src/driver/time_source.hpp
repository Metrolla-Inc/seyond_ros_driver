// Metrolla: the clouds' time source (TIME_MODE, the YAML key time_source) and a repeat limiter for the
// sensor's relayed PTP log lines. Header only, no ROS and no SDK, so tests/unit/cpp/time_source_test.cc
// can drive it with explicit clock values.
//
// "Synced" is read from every data packet: InnoCommonHeader::timestamp_sync_type, the 4-bit
// enum InnoTimeSyncType (seyond_sdk src/sdk_common/inno_lidar_packet.h). Seen on real sensors: a
// Robin E1X without a grandmaster sent 14 (PTP_LOST) with ts_start_us 1970 + its uptime; a Robin-W
// on NTP sent 11 (NTP_LOCKED) with the right UTC time. The sensor's time is taken only while the
// packet says LOCKED (GPS 4, PTP 7, NTP 11) and the time is after 2000-01-01.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>

namespace metrolla {

constexpr unsigned kSyncGpsLocked = 4;   // INNO_TIME_SYNC_TYPE_GPS_LOCKED
constexpr unsigned kSyncPtpLocked = 7;   // INNO_TIME_SYNC_TYPE_PTP_LOCKED
constexpr unsigned kSyncNtpLocked = 11;  // INNO_TIME_SYNC_TYPE_NTP_LOCKED
// 2000-01-01T00:00:00Z in microseconds since the epoch (ts_start_us is in microseconds).
constexpr double kYear2000Us = 946684800.0 * 1e6;
// At a change of source the stamp is at least the last one + 1 ms.
constexpr double kSwitchStepUs = 1000.0;

inline const char *SyncTypeName(unsigned sync_type) {
  static const char *const names[] = {
      "NONE",       "RECORDED",   "HOST",         "GPS_INIT",  "GPS_LOCKED", "GPS_UNLOCKED",
      "PTP_INIT",   "PTP_LOCKED", "PTP_UNLOCKED", "FILE_INIT", "NTP_INIT",   "NTP_LOCKED",
      "NTP_UNLOCKED", "GPS_LOST", "PTP_LOST",     "NTP_LOST"};
  return sync_type < 16 ? names[sync_type] : "UNKNOWN";
}

inline bool SensorTimeSynced(unsigned sync_type, double sensor_us) {
  return (sync_type == kSyncGpsLocked || sync_type == kSyncPtpLocked || sync_type == kSyncNtpLocked) &&
         sensor_us >= kYear2000Us;
}

enum class TimeSource { kAuto, kHost, kSensor };

// "auto", "host" or "sensor"; false (and *out untouched) for anything else.
inline bool ParseTimeSource(const std::string &text, TimeSource *out) {
  if (text == "auto") {
    *out = TimeSource::kAuto;
  } else if (text == "host") {
    *out = TimeSource::kHost;
  } else if (text == "sensor") {
    *out = TimeSource::kSensor;
  } else {
    return false;
  }
  return true;
}

inline const char *TimeSourceName(TimeSource source) {
  switch (source) {
    case TimeSource::kHost:
      return "host";
    case TimeSource::kSensor:
      return "sensor";
    default:
      return "auto";
  }
}

// One stamp per cloud, in microseconds since the epoch.
//   sensor: the frame's ts_start_us, as the vendor driver does.
//   host:   this host's clock when the frame's first packet reached the driver.
//   auto:   sensor while SensorTimeSynced(), else host. When the source changes, the stamp is
//           max(the new source's time, last stamp + 1 ms), so stamps never go back at a switch.
class FrameStamper {
 public:
  struct Stamp {
    double us;
    bool sensor;   // the sensor's clock was used
    bool changed;  // first frame, or the source differs from the previous frame's
  };

  explicit FrameStamper(TimeSource mode = TimeSource::kAuto) : mode_(mode) {}

  TimeSource mode() const { return mode_; }

  Stamp Next(double sensor_us, double host_us, unsigned sync_type) {
    bool use_sensor = mode_ == TimeSource::kSensor ||
                      (mode_ == TimeSource::kAuto && SensorTimeSynced(sync_type, sensor_us));
    double out = use_sensor ? sensor_us : host_us;
    const bool changed = !have_last_ || use_sensor != last_sensor_;
    if (have_last_ && changed && out < last_us_ + kSwitchStepUs) {
      out = last_us_ + kSwitchStepUs;
    }
    have_last_ = true;
    last_sensor_ = use_sensor;
    last_us_ = out;
    return Stamp{out, use_sensor, changed};
  }

 private:
  TimeSource mode_;
  bool have_last_ = false;
  bool last_sensor_ = false;
  double last_us_ = 0.0;
};

// The first line of each kind is logged; after that at most one per period, which reports how many
// were held back since the last one logged. At most max_keys kinds are tracked; later kinds share one.
class RepeatLimiter {
 public:
  using Clock = std::chrono::steady_clock;

  explicit RepeatLimiter(Clock::duration period = std::chrono::seconds(60), std::size_t max_keys = 64)
      : period_(period), max_keys_(max_keys) {}

  // true: log this line now; *suppressed = lines of this kind held back since the last one logged.
  bool Allow(const std::string &key, Clock::time_point now, uint64_t *suppressed) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = entries_.find(key);
    if (it == entries_.end()) {
      const std::string &slot = entries_.size() < max_keys_ ? key : kOverflowKey;
      it = entries_.find(slot);
      if (it == entries_.end()) {
        entries_[slot] = Entry{now, 0};
        *suppressed = 0;
        return true;
      }
    }
    Entry &entry = it->second;
    if (now - entry.logged >= period_) {
      *suppressed = entry.held;
      entry.logged = now;
      entry.held = 0;
      return true;
    }
    ++entry.held;
    *suppressed = entry.held;
    return false;
  }

 private:
  struct Entry {
    Clock::time_point logged;
    uint64_t held;
  };
  const std::string kOverflowKey = "\x01overflow";
  Clock::duration period_;
  std::size_t max_keys_;
  std::mutex mutex_;
  std::map<std::string, Entry> entries_;
};

// The sensor relays its own ptp4l's log lines as remote messages, tagged [FROM_PTP4L] (a real
// Robin E1X without a grandmaster: "Waiting for ptp4l..." about once a second and "selected local
// clock ... as best master", each with the sensor's own time in front). The key is the text after
// the tag with digit runs folded to '#', so lines differing only in numbers count as one kind.
// false when the message is not a ptp4l line.
inline bool PtpRelayKey(const char *message, std::string *key) {
  static const char kTag[] = "[FROM_PTP4L]";
  if (message == nullptr) {
    return false;
  }
  const std::string text(message);
  const std::size_t at = text.find(kTag);
  if (at == std::string::npos) {
    return false;
  }
  key->clear();
  bool in_digits = false;
  for (std::size_t i = at + sizeof(kTag) - 1; i < text.size(); ++i) {
    const char c = text[i];
    if (c >= '0' && c <= '9') {
      if (!in_digits) {
        key->push_back('#');
      }
      in_digits = true;
    } else {
      key->push_back(c);
      in_digits = false;
    }
  }
  return true;
}

}  // namespace metrolla
