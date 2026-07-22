#include "mrm_safety_monitor/health_evaluator.hpp"
namespace mrm {
HealthStatus HealthEvaluator::update(double now_sec, double last_seen_sec) {
  const double age = now_sec - last_seen_sec;
  if (age <= cfg_.timeout_sec) {
    miss_count_ = 0;
    return HealthStatus::OK;
  }
  ++miss_count_;
  if (miss_count_ >= cfg_.consecutive_miss_threshold) return HealthStatus::LOST;
  return HealthStatus::SUSPECT;
}
}  // namespace mrm
