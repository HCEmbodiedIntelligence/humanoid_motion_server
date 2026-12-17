#pragma once

#include <string>
#include <unordered_map>

namespace hc::motion {

// Goal acceptance and worker installation run separately. A newer goal from
// any MoveJ/P/L channel supersedes only the pending goal for that same group.
// Caller holds the motion node's state lock for all operations.
template <typename GoalId>
class PendingMoveGoals {
 public:
  void remember(const std::string& group, const GoalId& id) {
    pending_.insert_or_assign(group, id);
  }

  bool take(const std::string& group, const GoalId& id) {
    auto it = pending_.find(group);
    if (it == pending_.end() || it->second != id) return false;
    pending_.erase(it);
    return true;
  }

  void clear() { pending_.clear(); }

 private:
  std::unordered_map<std::string, GoalId> pending_;
};

}  // namespace hc::motion
