#include "humanoid_motion_server/ownership_wire.hpp"

#include <iomanip>
#include <random>
#include <sstream>
#include <vector>

namespace hc::motion {

namespace {

std::string generate_uuid_hex() {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  std::ostringstream oss;
  oss << std::hex << std::setfill('0') << std::setw(16) << dist(gen)
      << std::setw(16) << dist(gen);
  return oss.str();
}

std::string json_escape(const std::string& value) {
  std::string out;
  out.reserve(value.size() + 8);
  for (char c : value) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          std::ostringstream oss;
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(static_cast<unsigned char>(c));
          out += oss.str();
        } else {
          out += c;
        }
        break;
    }
  }
  return out;
}

std::vector<std::string> split_char(const std::string& input, char delim) {
  std::vector<std::string> parts;
  std::size_t start = 0;
  while (true) {
    const std::size_t pos = input.find(delim, start);
    if (pos == std::string::npos) {
      parts.push_back(input.substr(start));
      break;
    }
    parts.push_back(input.substr(start, pos - start));
    start = pos + 1;
  }
  return parts;
}

}  // namespace

std::optional<OwnershipToken> parse_ownership_token(const std::string& key) {
  const auto parts = split_char(key, ':');
  if (parts.size() != 4 || parts[0] != "hc1" || parts[1].empty()) {
    return std::nullopt;
  }
  if (parts[3] != "vr" && parts[3] != "motion") {
    return std::nullopt;
  }
  try {
    std::size_t parsed = 0;
    const int64_t epoch = std::stoll(parts[2], &parsed);
    if (parsed != parts[2].size() || epoch < 0) {
      return std::nullopt;
    }
    return OwnershipToken{parts[1], epoch, parts[3]};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

OwnershipWire::OwnershipWire(std::string participant, double permit_timeout_sec)
    : participant_(std::move(participant)),
      instance_id_(participant_ + "-" + generate_uuid_hex()),
      permit_timeout_sec_(permit_timeout_sec) {}

PermitUpdateResult OwnershipWire::on_permit(const std::string& frame_id,
                                            int64_t stamp_ns,
                                            int64_t now_ros_ns,
                                            double now_mono_sec,
                                            bool feedback_fresh) {
  PermitUpdateResult res;
  if (frame_id.empty()) {
    return res;
  }
  // Stamp freshness check (tolerates zero stamp only in synthetic unit tests)
  if (stamp_ns > 0 && now_ros_ns > 0) {
    const double age_s = static_cast<double>(now_ros_ns - stamp_ns) * 1e-9;
    if (age_s < -0.1 || age_s > 0.5) {
      return res;
    }
    if (stamp_ns < last_permit_stamp_ns_) {
      return res;
    }
    last_permit_stamp_ns_ = stamp_ns;
  }

  // Case 1: DAgger hc1 permit format: "<token>#<phase>#<peer0>#<peer1>"
  if (frame_id.rfind("hc1:", 0) == 0) {
    const auto parts = split_char(frame_id, '#');
    if (parts.size() != 4) {
      return res;
    }
    const auto parsed = parse_ownership_token(parts[0]);
    const std::string& phase = parts[1];
    if (!parsed.has_value() ||
        (phase != "revoke" && phase != "grant" && phase != "off")) {
      return res;
    }

    const bool changed = (!token_.has_value() || *token_ != *parsed ||
                          phase_ != phase || !dagger_active_);
    res.accepted = true;
    last_permit_mono_sec_ = now_mono_sec;
    last_permit_raw_ = frame_id;

    if (phase == "off") {
      dagger_active_ = false;
      token_.reset();
      phase_.clear();
      active_source_ = "motion";
      cutoff_ns_ = stamp_ns > 0 ? stamp_ns : now_ros_ns;
      res.should_reset = true;
      res.should_send_ack = true;
      res.ack_success = true;
      return res;
    }

    dagger_active_ = true;
    token_ = parsed;
    phase_ = phase;
    active_source_ = parsed->source;
    if (changed) {
      cutoff_ns_ = stamp_ns > 0 ? stamp_ns : now_ros_ns;
      if (phase == "revoke") {
        res.should_reset = true;
      }
      res.should_send_ack = true;
      if (phase == "grant" && !feedback_fresh) {
        res.ack_success = false;
        res.ack_reason = "joint feedback stale";
      } else {
        res.ack_success = true;
      }
    }
    return res;
  }

  // Case 2: Legacy permit format: "vr:<epoch>" or "motion:<epoch>"
  if (dagger_active_) {
    // Ignore legacy permits while DAgger ownership is active.
    return res;
  }
  std::string src;
  if (frame_id.rfind("vr:", 0) == 0 || frame_id == "vr") {
    src = "vr";
  } else if (frame_id.rfind("motion:", 0) == 0 || frame_id == "motion") {
    src = "motion";
  } else {
    return res;
  }

  res.accepted = true;
  last_permit_mono_sec_ = now_mono_sec;
  if (frame_id != last_permit_raw_) {
    last_permit_raw_ = frame_id;
    active_source_ = src;
    cutoff_ns_ = stamp_ns > 0 ? stamp_ns : now_ros_ns;
    res.should_reset = true;
  }
  return res;
}

bool OwnershipWire::has_fresh_permit(double now_mono_sec) const {
  return (now_mono_sec - last_permit_mono_sec_) <= permit_timeout_sec_;
}

bool OwnershipWire::channel_permitted(bool is_vr_channel,
                                      double now_mono_sec) const {
  if (dagger_active_) {
    if (!has_fresh_permit(now_mono_sec) || phase_ != "grant" || !token_.has_value()) {
      return false;
    }
    return is_vr_channel ? (token_->source == "vr") : (token_->source == "motion");
  }
  if (!has_fresh_permit(now_mono_sec)) {
    // Before any permit ever arrives (standalone launch without middleware), allow motion channels.
    if (last_permit_raw_.empty()) {
      return true;
    }
    return false;
  }
  return is_vr_channel ? (active_source_ == "vr") : (active_source_ == "motion");
}

bool OwnershipWire::output_authorized(bool is_vr_channel,
                                      double now_mono_sec) const {
  return channel_permitted(is_vr_channel, now_mono_sec);
}

std::string OwnershipWire::format_ack_json(int64_t now_ros_ns,
                                           bool success,
                                           const std::string& reason,
                                           bool include_token) const {
  std::ostringstream oss;
  oss << "{\"participant\":\"" << json_escape(participant_)
      << "\",\"instance\":\"" << json_escape(instance_id_)
      << "\",\"stamp_ns\":" << now_ros_ns
      << ",\"success\":" << (success ? "true" : "false")
      << ",\"reason\":\"" << json_escape(reason) << "\"";
  if (include_token && token_.has_value() && !phase_.empty()) {
    oss << ",\"token\":\"" << json_escape(token_->key())
        << "\",\"phase\":\"" << json_escape(phase_) << "\"";
  }
  oss << "}";
  return oss.str();
}

std::string OwnershipWire::wrap_owned_frame_id(const std::string& base_frame) const {
  if (!token_.has_value()) {
    return base_frame;
  }
  return token_->key() + "#" + base_frame;
}

}  // namespace hc::motion

