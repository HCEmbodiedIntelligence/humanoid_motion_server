#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace hc::motion {

struct OwnershipToken {
  std::string session;
  int64_t epoch = 0;
  std::string source;  // "vr" or "motion"

  std::string key() const {
    return "hc1:" + session + ":" + std::to_string(epoch) + ":" + source;
  }

  bool operator==(const OwnershipToken& other) const {
    return session == other.session && epoch == other.epoch &&
           source == other.source;
  }
  bool operator!=(const OwnershipToken& other) const {
    return !(*this == other);
  }
};

std::optional<OwnershipToken> parse_ownership_token(const std::string& key);

struct PermitUpdateResult {
  bool accepted = false;
  bool should_reset = false;
  bool should_send_ack = false;
  bool ack_success = true;
  std::string ack_reason;
};

/**
 * Unified DAgger + legacy permit arbitration state machine for Motion nodes.
 * Handles:
 *  - Legacy permits: "vr:<epoch>" or "motion:<epoch>"
 *  - DAgger permits: "hc1:<session>:<epoch>:<source>#<phase>#<motion_peer>#<teleop_peer>"
 *  - 20 Hz /status/control/ack heartbeats and revoke/cutoff fencing.
 */
class OwnershipWire {
 public:
  explicit OwnershipWire(std::string participant = "motion",
                         double permit_timeout_sec = 1.0);

  const std::string& participant() const { return participant_; }
  const std::string& instance_id() const { return instance_id_; }

  PermitUpdateResult on_permit(const std::string& frame_id,
                               int64_t stamp_ns,
                               int64_t now_ros_ns,
                               double now_mono_sec,
                               bool feedback_fresh);

  bool dagger_active() const { return dagger_active_; }
  const std::string& active_source() const { return active_source_; }
  const std::string& phase() const { return phase_; }
  const std::optional<OwnershipToken>& token() const { return token_; }
  int64_t cutoff_ns() const { return cutoff_ns_; }

  bool has_fresh_permit(double now_mono_sec) const;
  bool channel_permitted(bool is_vr_channel, double now_mono_sec) const;
  bool output_authorized(bool is_vr_channel, double now_mono_sec) const;

  std::string format_ack_json(int64_t now_ros_ns,
                              bool success,
                              const std::string& reason,
                              bool include_token) const;

  std::string wrap_owned_frame_id(const std::string& base_frame) const;

 private:
  std::string participant_;
  std::string instance_id_;
  double permit_timeout_sec_ = 1.0;

  bool dagger_active_ = false;
  std::optional<OwnershipToken> token_;
  std::string phase_;
  std::string active_source_ = "motion";
  std::string last_permit_raw_;
  int64_t last_permit_stamp_ns_ = 0;
  int64_t cutoff_ns_ = 0;
  double last_permit_mono_sec_ = -1e9;
};

}  // namespace hc::motion

