#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace remani_planner {
// A septic position progress with prescribed endpoint speed, zero endpoint
// acceleration and jerk. This concerns the scalar seed, not robot safety.
inline double sharedProgressMinimumSpeed(double length,double duration,double initial,double terminal) {
  if(!std::isfinite(length)||length<=0.||!std::isfinite(duration)||duration<=0.||
     !std::isfinite(initial)||initial<=0.||!std::isfinite(terminal)||terminal<=0.)
    throw std::invalid_argument("invalid shared progress boundary");
  const double k0=initial*duration/length,k1=terminal*duration/length,middle=7.-3.*(k0+k1);
  double minimum=std::min(initial,terminal);
  // q'(u)=60*u^2*(1-u)^2*((middle-k0)+(k0+k1-2*middle)*u).
  // Thus the endpoints and at most one interior stationary point suffice.
  const double denominator=k0+k1-2.*middle;
  if(denominator!=0.) {
    const double u=(k0-middle)/denominator;
    if(u>0. && u<1.) {
      std::array<double,7> work{k0,k0,k0,middle,k1,k1,k1};
      for(size_t remaining=6;remaining>0;--remaining)
        for(size_t j=0;j<remaining;++j)work[j]=(1.-u)*work[j]+u*work[j+1];
      minimum=std::min(minimum,length/duration*work[0]);
    }
  }
  return minimum;
}

inline double sharedProgressDurationLimit(double length,double initial,double terminal,double floor) {
  if(!std::isfinite(floor)||floor<0.||floor>std::min(initial,terminal))
    throw std::invalid_argument("invalid shared progress speed floor");
  sharedProgressMinimumSpeed(length,1.,initial,terminal); // Validate boundaries.
  // The coefficient hull gives a sufficient lower duration bound. Evaluation
  // at u=1/2 gives a necessary upper bound. The physical speed at each interior
  // u decreases with duration: L*A(u)/T+B(u), A=140*u^3*(1-u)^3 >= 0.
  double low=7.*length/(3.*(initial+terminal)+floor);
  double high=70.*length/(19.*(initial+terminal)+32.*floor);
  for(int iteration=0;iteration<48;++iteration) {
    const double mid=.5*(low+high);
    if(sharedProgressMinimumSpeed(length,mid,initial,terminal)>=floor)low=mid;
    else high=mid;
  }
  return low;
}
}
