#include "humanoid_motion_server/ownership_wire.hpp"
#include "humanoid_motion_server/permit_lease.hpp"

#include <algorithm>
#include <charconv>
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

std::string OwnershipToken::key() const {
  if (controller_instance.empty()) {
    return "hc1:" + session + ":" + std::to_string(epoch) + ":" + source;
  }
  return "hc1:" + controller_instance + ":" + session + ":" +
         std::to_string(epoch) + ":" + source + ":" + intervention_id;
}

std::optional<OwnershipToken> parse_ownership_token(const std::string& key) {
  const auto fields = split_char(key, ':');
  const bool bound = fields.size() == 6;
  if ((!bound && fields.size() != 4) || fields[0] != "hc1") return std::nullopt;

  OwnershipToken token;
  token.session = fields[bound ? 2 : 1];
  token.source = fields[bound ? 4 : 3];
  if (token.session.empty()) return std::nullopt;
  if (bound) {
    token.controller_instance = fields[1];
    token.intervention_id = fields[5];
    if (token.controller_instance.empty() ||
        (token.source == "vr") != !token.intervention_id.empty()) return std::nullopt;
  }
  if (token.source != "vr" && token.source != "motion" && !(bound && token.source.empty())) {
    return std::nullopt;
  }
  const auto& digits = fields[bound ? 3 : 2];
  const char* end = digits.data() + digits.size();
  const auto parsed = std::from_chars(digits.data(), end, token.epoch);
  if (parsed.ec != std::errc{} || parsed.ptr != end || token.epoch < 0 ||
      std::to_string(token.epoch) != digits) return std::nullopt;
  return token;
}

OwnershipWire::OwnershipWire(std::string participant, double peer_timeout_sec, bool standalone)
    : participant_(std::move(participant)),
      instance_id_(participant_ + "-" + generate_uuid_hex()),
      peer_timeout_sec_(peer_timeout_sec),
      standalone_(standalone) {}

PermitUpdateResult OwnershipWire::on_permit(const std::string& frame_id,
                                            int64_t stamp_ns,
                                            int64_t now_ros_ns,
                                            double now_mono_sec,
                                            bool feedback_fresh) {
  PermitUpdateResult res;
  if (frame_id.empty() || !std::isfinite(now_mono_sec) || now_ros_ns <= 0 ||
      stamp_ns <= last_permit_stamp_ns_) {
    return res;
  }
  const double age_s = static_cast<double>(now_ros_ns - stamp_ns) / 1e9;
  if (age_s < -0.1 || age_s > kOutputPermitSeconds) return res;
  // A delayed permit consumes part of its output budget. Future stamps never
  // add time. Keep the receive timestamp separate for controller fencing.
  const bool expired = !has_fresh_permit(now_mono_sec);
  const double issued = now_mono_sec - std::max(0.0, age_s);

  if (frame_id.rfind("hc1:", 0) == 0) {
    const auto parts = split_char(frame_id, '#');
    if (parts.size() != 4) return res;
    const auto parsed = parse_ownership_token(parts[0]);
    const auto& phase = parts[1];
    if (!parsed || (phase != "revoke" && phase != "grant" && phase != "off")) return res;
    const bool bound = !parsed->controller_instance.empty();
    const bool was_bound = token_ && !token_->controller_instance.empty();
    if (!bound && (!standalone_ || was_bound)) return res;
    if (bound) {
      if (parts[2] != instance_id_ || age_s < -0.05) return res;
      const bool same = was_bound && *parsed == *token_;
      if (phase == "grant") {
        // A grant acknowledges exactly the preceding revoke, including the
        // controller, session and intervention that acquired this epoch.
        if (!same || phase_ == "off" || parsed->source.empty()) return res;
      } else if (was_bound) {
        if (same) {
          if (phase != phase_) return res;
        } else if (parsed->controller_instance == token_->controller_instance) {
          if (parsed->epoch <= token_->epoch) return res;
        } else if (phase != "revoke" ||
                   (dagger_active_ && !(now_mono_sec - last_permit_mono_sec_ > peer_timeout_sec_))) {
          // On controller restart, wait for the old lease to end. A new
          // controller must establish its own epoch through a revoke.
          return res;
        }
      }
      if (phase == "off" && !parsed->source.empty()) return res;
    }
    const bool ready = phase == "grant" && feedback_fresh;
    // A repeated grant can arrive after expiry but before the next heartbeat.
    // Reset the receiver in that gap even when the token did not change.
    const bool changed = !token_ || *token_ != *parsed || phase_ != phase ||
                         ready != grant_ready_ || (ready && expired);
    grant_ready_ = ready;
    res.accepted = true;
    last_permit_stamp_ns_ = stamp_ns;
    last_permit_mono_sec_ = now_mono_sec;
    permit_issued_mono_sec_ = issued;
    last_permit_raw_ = frame_id;
    dagger_active_ = phase != "off";
    active_source_ = dagger_active_ ? parsed->source : "motion";
    // Keep the modern OFF token as an epoch fence and for the acknowledgement.
    token_ = (bound || dagger_active_) ? parsed : std::nullopt;
    phase_ = token_ ? phase : "";
    if (changed) {
      cutoff_ns_ = stamp_ns;
      res.should_reset = true;
    }
    // Re-ack a bound permit even if the first ACK was lost.
    res.should_send_ack = bound || changed;
    if (phase == "grant" && !feedback_fresh) {
      res.ack_success = false;
      res.ack_reason = "joint feedback stale";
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
  last_permit_stamp_ns_ = stamp_ns;
  last_permit_mono_sec_ = now_mono_sec;
  permit_issued_mono_sec_ = issued;
  if (expired || frame_id != last_permit_raw_) {
    last_permit_raw_ = frame_id;
    active_source_ = src;
    cutoff_ns_ = stamp_ns;
    res.should_reset = true;
  }
  return res;
}

bool OwnershipWire::has_fresh_permit(double now_mono_sec) const {
  return now_mono_sec >= last_permit_mono_sec_ &&
         output_permit_fresh(now_mono_sec, permit_issued_mono_sec_, peer_timeout_sec_);
}

bool OwnershipWire::channel_permitted(bool is_vr_channel,
                                      double now_mono_sec) const {
  if (dagger_active_) {
    if (!grant_ready_ || !has_fresh_permit(now_mono_sec) || phase_ != "grant" || !token_.has_value()) {
      return false;
    }
    return is_vr_channel ? (token_->source == "vr") : (token_->source == "motion");
  }
  if (!has_fresh_permit(now_mono_sec)) {
    // A standalone node can run without a permit publisher.
    if (last_permit_raw_.empty()) {
      return standalone_;
    }
    return false;
  }
  // OFF closes both outputs until an ordinary permit is issued.
  if (phase_ == "off" && last_permit_raw_.rfind("hc1:", 0) == 0) return false;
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

std::string OwnershipWire::heartbeat_ack(int64_t now_ros_ns, double now_mono_sec, bool feedback_fresh) {
  const bool grant = dagger_active_ && phase_ == "grant";
  const bool expired = grant && !has_fresh_permit(now_mono_sec);
  if (grant && (!feedback_fresh || expired)) grant_ready_ = false;
  const bool ok = !grant || grant_ready_;
  const std::string reason = ok ? "" : (expired ? "permission expired" : "grant requires fresh joint feedback");
  return format_ack_json(now_ros_ns, ok, reason, dagger_active_);
}

std::string OwnershipWire::wrap_owned_frame_id(const std::string& base_frame) const {
  if (!token_.has_value()) {
    return base_frame;
  }
  return token_->key() + "#" + base_frame;
}

}  // namespace hc::motion

