#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace hc::v23 {

// Only the full-body state reader can opt out of reliable delivery. Reset,
// command, permit and safety endpoints have independent QoS profiles.
inline bool best_effort_feedback(bool full_body, const std::string& mode) {
  if (!full_body || mode.empty() || mode == "reliable") return false;
  if (mode == "best_effort") return true;
  throw std::invalid_argument("HC_V23_JOINT_FEEDBACK_QOS must be reliable or best_effort");
}

inline bool full_feedback_ready(bool reset_pending, bool complete,
                                double receipt_age_sec, double timeout_sec,
                                int64_t source_age_ns) {
  return !reset_pending && complete && receipt_age_sec <= timeout_sec &&
         source_age_ns >= -50000000LL && source_age_ns <= 250000000LL;
}

inline bool has_feedback_axes(const std::unordered_set<std::string>& seen,
                              const std::unordered_set<std::string>& required) {
  return std::all_of(required.begin(), required.end(),
                     [&](const auto& name) { return seen.count(name) != 0; });
}

// Reliable readers can receive auxiliary axes in separate messages.
// Best effort must never reconstruct a full pose across dropped samples.
inline bool feedback_axes_valid(const std::unordered_set<std::string>& seen,
                                const std::unordered_set<std::string>& free_axes,
                                const std::unordered_set<std::string>& full_axes,
                                bool best_effort) {
  return has_feedback_axes(seen, free_axes) &&
         (!best_effort || has_feedback_axes(seen, full_axes));
}

struct FullBodyFeedback {
  std::unordered_map<std::string, double> joints;
  int64_t source_ns = 0;
  double received_sec = -std::numeric_limits<double>::infinity();
  bool complete = false;

  void reset() {
    joints.clear();
    source_ns = 0;
    received_sec = -std::numeric_limits<double>::infinity();
    complete = false;
  }

  bool out_of_order(int64_t stamp_ns, int64_t now_ns, bool best_effort) const {
    // Reliable fragments may share a stamp. A backward clock jump invalidates
    // the previous time base, as in the Python reader.
    return source_ns > 0 && source_ns <= now_ns + 50000000LL &&
           (stamp_ns < source_ns || (best_effort && stamp_ns == source_ns));
  }

  // Caller has checked lengths, finite positions, required axes and timestamps.
  void update(const std::vector<std::string>& names, const std::vector<double>& positions,
              const std::unordered_set<std::string>& required, int64_t stamp_ns,
              double now_mono) {
    if (stamp_ns < source_ns) reset();
    for (std::size_t i = 0; i < names.size(); ++i) joints[names[i]] = positions[i];
    source_ns = stamp_ns;
    received_sec = now_mono;
    complete = std::all_of(required.begin(), required.end(),
                           [&](const auto& name) { return joints.count(name) != 0; });
  }
};

struct FeedbackWindow {
  int64_t last_callback_ns = 0;
  int64_t max_gap_ns = 0;
  int64_t max_age_ns = 0;
  int64_t max_tick_age_ns = 0;
  unsigned callbacks = 0;
  unsigned rejected = 0;
  unsigned hold_stale = 0;
  unsigned not_ready = 0;
  unsigned reset_wait = 0;
  unsigned ticks = 0;
  unsigned published = 0;

  void observe(int64_t mono_ns, int64_t source_age_ns) {
    if (last_callback_ns) max_gap_ns = std::max(max_gap_ns, mono_ns - last_callback_ns);
    last_callback_ns = mono_ns;
    ++callbacks;
    max_age_ns = std::max(max_age_ns, source_age_ns);
  }
  void next_window() {
    const int64_t prev = last_callback_ns;
    *this = {};
    last_callback_ns = prev;
  }
};

}  // namespace hc::v23
