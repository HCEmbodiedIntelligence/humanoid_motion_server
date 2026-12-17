#pragma once

#include <cmath>

namespace hc::motion {

// The 20 Hz permit grants at most 300 ms of output. A slower peer heartbeat
// protects controller identity during restarts, never extends this lease.
inline constexpr double kOutputPermitSeconds = 0.3;

inline bool output_permit_fresh(double now, double received,
                                double timeout = kOutputPermitSeconds) {
  const double age = now - received;
  return std::isfinite(timeout) && timeout > 0.0 &&
         age >= 0.0 && age <= timeout && age <= kOutputPermitSeconds;
}

}  // namespace hc::motion
