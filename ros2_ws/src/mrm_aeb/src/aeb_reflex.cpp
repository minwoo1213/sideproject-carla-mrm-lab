#include "mrm_aeb/aeb_reflex.hpp"
namespace mrm {
Cmd aeb_override(const CollisionRisk& r, const Cmd& planned, const AebCfg& cfg) {
  if (r.obstacle_present && (r.ttc_s < cfg.ttc_threshold || r.distance_m < cfg.min_dist))
    return Cmd{0.0f, planned.w};   // hard brake, hold steer
  return planned;
}
}  // namespace mrm
