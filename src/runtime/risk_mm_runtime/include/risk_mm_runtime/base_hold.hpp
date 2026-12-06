#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace risk_mm {
struct BaseHoldReference {
  double velocity{0},yaw_rate{0};
  double longitudinal_error{0},lateral_error{0},yaw_error{0};
};
// Uses the retained base_link heading, as do the shared wheel inverse and
// trajectory executor. This command has no lateral velocity component.
// Lateral error remains part of the monitored/finite-horizon state enclosure;
// this feedback alone does not establish planar asymptotic stabilization.
inline BaseHoldReference stationaryBaseFeedback(const std::array<double,3>& target,
    const std::array<double,3>& measured,double velocity_limit,double yaw_rate_limit){
  for(double v:target)if(!std::isfinite(v))throw std::invalid_argument("nonfinite base hold target");
  for(double v:measured)if(!std::isfinite(v))throw std::invalid_argument("nonfinite base hold observation");
  if(!std::isfinite(velocity_limit)||velocity_limit<=0||!std::isfinite(yaw_rate_limit)||yaw_rate_limit<=0)
    throw std::invalid_argument("invalid base hold limits");
  const double dx=target[0]-measured[0],dy=target[1]-measured[1];
  const double c=std::cos(measured[2]),s=std::sin(measured[2]);
  BaseHoldReference result;
  result.longitudinal_error=c*dx+s*dy;result.lateral_error=-s*dx+c*dy;
  result.yaw_error=std::remainder(target[2]-measured[2],2.*M_PI);
  // Same gains as the existing trajectory feedback, without a terminal
  // deadband that would leave a persistent hold-position error uncorrected.
  result.velocity=std::clamp(2.5*result.longitudinal_error,-velocity_limit,velocity_limit);
  result.yaw_rate=std::clamp(1.2*result.yaw_error,-yaw_rate_limit,yaw_rate_limit);
  return result;
}
} // namespace risk_mm
