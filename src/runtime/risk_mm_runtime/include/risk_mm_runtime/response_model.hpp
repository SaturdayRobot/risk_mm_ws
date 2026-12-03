#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace risk_mm {
// y[k+1]-y[k] = alpha*(u[k-delay]-y[k]) + bias + w[k].
// Each convex polygon is an exact strip intersection, conditional on |w|<=epsilon.
// Unobserved, inconsistent or insufficiently excited models cannot grant safety.
class ResponseSet {
public:
  struct Point {double alpha,bias;};
  struct Interval {double lower,upper;};
  struct Hypothesis {unsigned delay;std::vector<Point> polygon;};
  ResponseSet(double alpha_lo,double alpha_hi,double bias_limit,double epsilon,
              unsigned maximum_delay=3):epsilon_(epsilon) {
    if(!std::isfinite(alpha_lo)||!std::isfinite(alpha_hi)||alpha_lo<0||alpha_hi<=alpha_lo||
       !std::isfinite(bias_limit)||bias_limit<=0||!std::isfinite(epsilon)||epsilon<=0||maximum_delay>100)
      throw std::invalid_argument("invalid bounded response prior");
    for(unsigned d=0;d<=maximum_delay;++d)
      models_.push_back({d,{{alpha_lo,-bias_limit},{alpha_hi,-bias_limit},
                             {alpha_hi,bias_limit},{alpha_lo,bias_limit}}});
  }
  bool valid()const{return !models_.empty();}
  const std::vector<Hypothesis>& hypotheses()const{return models_;}
  std::size_t observations()const{return observations_;}
  double epsilon()const{return epsilon_;}
  double excitation()const{return excitation_;}
  // History is newest first and must contain every supported delay. The caller
  // resets history at ownership changes, clock jumps, stale data and time gaps.
  Interval predict(double y,const std::vector<double>& history)const {
    std::vector<Interval> intervals;for(double u:history)intervals.push_back({u,u});
    return predictInterval({y,y},intervals);
  }
  // Affine in theta at fixed endpoints and affine in y/u at fixed theta.
  // Vertices x interval endpoints therefore enclose the complete one-step image.
  Interval predictInterval(Interval y,const std::vector<Interval>& history)const {
    auto check_interval=[](Interval v){if(!std::isfinite(v.lower)||!std::isfinite(v.upper)||v.lower>v.upper)
      throw std::invalid_argument("invalid response interval");};
    check_interval(y);for(auto u:history)check_interval(u);
    if(!valid())throw std::runtime_error("inconsistent response set");
    Interval result{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
    for(const auto &h:models_){
      if(h.delay>=history.size())throw std::invalid_argument("incomplete response history");
      for(const auto &p:h.polygon)for(double state:{y.lower,y.upper})
        for(double input:{history[h.delay].lower,history[h.delay].upper}){
          double value=(1.-p.alpha)*state+p.alpha*input+p.bias;
          result.lower=std::min(result.lower,value-epsilon_);
          result.upper=std::max(result.upper,value+epsilon_);
        }
    }
    // Numerical guard is separate from the calibrated disturbance bound.
    result.lower-=1e-12;result.upper+=1e-12;
    return result;
  }
  // past_inputs=[u[k-1],u[k-2],...]; planned_inputs=[u[k],u[k+1],...].
  // The commands are AFTER the known slew limiter. Keeping theta/state
  // correlations would tighten this outer tube; discarding them is conservative.
  std::vector<Interval> rollout(Interval initial,std::vector<Interval> past_inputs,
                                const std::vector<Interval>& planned_inputs)const {
    std::vector<Interval> tube{initial};
    for(auto u:planned_inputs){past_inputs.insert(past_inputs.begin(),u);
      tube.push_back(predictInterval(tube.back(),past_inputs));past_inputs.pop_back();}
    return tube;
  }
  // Sufficient scalar invariance under constant reference and input memory
  // already at that reference. A transient delayed input needs its own tube.
  double constantHoldMargin(double radius)const {
    if(!valid())throw std::runtime_error("inconsistent response set");
    if(!std::isfinite(radius)||radius<=0)throw std::invalid_argument("invalid hold radius");
    double worst=0;
    for(const auto &h:models_)for(const auto &p:h.polygon)
      worst=std::max(worst,std::abs(1.-p.alpha)*radius+std::abs(p.bias)+epsilon_);
    return radius-worst-1e-12;
  }
  bool update(double y,double next,const std::vector<double>& history){
    check(y,history);if(!std::isfinite(next))throw std::invalid_argument("nonfinite response");
    for(auto &h:models_){
      const double phi=history[h.delay]-y,z=next-y;
      h.polygon=clip(h.polygon,phi,1.,z+epsilon_);
      h.polygon=clip(h.polygon,-phi,-1.,-z+epsilon_);
    }
    models_.erase(std::remove_if(models_.begin(),models_.end(),[](const auto &h){return h.polygon.empty();}),models_.end());
    ++observations_;excitation_+=std::pow(history[0]-y,2);return valid();
  }
private:
  void check(double y,const std::vector<double>& history)const{
    if(!std::isfinite(y))throw std::invalid_argument("nonfinite response state");
    for(double u:history)if(!std::isfinite(u))throw std::invalid_argument("nonfinite response input");
    for(const auto &h:models_)if(h.delay>=history.size())throw std::invalid_argument("incomplete response history");
  }
  static std::vector<Point> clip(const std::vector<Point>& poly,double a,double b,double c){
    std::vector<Point> out;if(poly.empty())return out;
    auto value=[=](Point p){return a*p.alpha+b*p.bias-c;};
    Point last=poly.back();double lv=value(last);
    for(Point p:poly){const double pv=value(p);
      if((pv<=0)!=(lv<=0)){const double t=lv/(lv-pv);
        out.push_back({last.alpha+t*(p.alpha-last.alpha),last.bias+t*(p.bias-last.bias)});}
      if(pv<=0)out.push_back(p);
      last=p;lv=pv;
    }return out;
  }
  double epsilon_,excitation_{0};std::size_t observations_{0};
  std::vector<Hypothesis> models_;
};
} // namespace risk_mm
