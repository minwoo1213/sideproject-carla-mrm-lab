#include "mrm_aeb/aeb_reflex.hpp"
namespace mrm {
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg) {
  const int c = (r.obstacle_class < 4) ? r.obstacle_class : 0;   // clamp; unknown-index=0
  const bool approaching = r.closing_speed_mps > 0.0f;
  if (r.obstacle_present && approaching &&
      (r.ttc_s < cfg.ttc_threshold[c] || r.distance_m < cfg.min_dist[c]))
    return Cmd{0.0f, planned.w};                                 // hard brake, hold steer
  return planned;
}
}  // namespace mrm
