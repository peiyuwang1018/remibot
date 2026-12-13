#pragma once

#include "products.hpp"
#include <chrono>
#include <algorithm>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace remibot
{
class Backoff
{
public:
  Backoff(int first, int cap, int attempts) : first_(first), cap_(cap), attempts_(attempts), next_(first)
  {
    if (first < 20 || cap < first || cap > 60000 || attempts < 0 || attempts > 1000) {
      throw std::invalid_argument("Invalid recovery retry policy");
    }
  }
  std::optional<std::chrono::milliseconds> retry()
  {
    if (used_ == attempts_) {return std::nullopt;}
    ++used_;
    const auto wait = std::chrono::milliseconds(next_);
    next_ = std::min(cap_, next_ * 2);
    return wait;
  }
  void reset() {used_ = 0; next_ = first_;}
private:
  int first_, cap_, attempts_, next_, used_ = 0;
};

class FaultPlan
{
public:
  FaultPlan() = default;
  explicit FaultPlan(const std::string & spec)
  {
    std::istringstream input(spec);
    for (std::string field; std::getline(input, field, ',');) {
      std::istringstream part(field);
      std::string name;
      long long start, length;
      char colon;
      std::getline(part, name, ':');
      if (!(part >> start >> colon >> length) || colon != ':' || part.peek() != EOF ||
        start < 0 || length < 1 || start > 3600000 || length > 3600000 ||
        (name != "init" && name != "timeout" && name != "disconnect" && name != "exception" &&
        name != "invalid" && name != "stale" && name != "timestamp" && name != "processing_delay"))
      {
        throw std::invalid_argument("Fault format is kind:start_ms:duration_ms");
      }
      if (!rules_.empty() && start < rules_.back().end) {
        throw std::invalid_argument("Fault windows must be ordered and disjoint");
      }
      rules_.push_back({name, start, start + length});
    }
  }
  bool empty() const {return rules_.empty();}
  bool has(std::string_view name, Ns elapsed) const
  {
    const auto millis = elapsed / 1000000;
    for (const auto & rule : rules_) {
      if (millis >= rule.start && millis < rule.end) {return rule.name == name;}
    }
    return false;
  }
private:
  struct Rule {std::string name; Ns start, end;};
  std::vector<Rule> rules_;
};
}
