#pragma once
namespace mrm {
enum class HealthStatus { OK, SUSPECT, LOST };
struct MonitorConfig {
  double timeout_sec;              // sample older than this = stale
  int consecutive_miss_threshold;  // this many stale ticks in a row = LOST
};
class HealthEvaluator {
 public:
  explicit HealthEvaluator(MonitorConfig cfg) : cfg_(cfg) {}
  HealthStatus update(double now_sec, double last_seen_sec);
  int miss_count() const { return miss_count_; }
 private:
  MonitorConfig cfg_;
  int miss_count_ = 0;
};
}  // namespace mrm
