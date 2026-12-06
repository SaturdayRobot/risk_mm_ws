#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace risk_mm {
// Delta y+ = a*(u_delayed-y) + g*(y-y_previous) + b [+ c*Delta u_delayed] + w.
// Interval contractors retain an OUTER box of each strip intersection. They
// discard correlations, so nonempty boxes alone do not prove consistency.
class MemoryResponseSet {
public:
  struct Interval {double lower, upper;};
  using Box=std::vector<Interval>; // a, g, b [, input-increment coefficient]
  struct Hypothesis {unsigned delay;Box box;};
  struct StateBox {Interval position,increment;};
  MemoryResponseSet(Box prior,double epsilon,unsigned max_delay=3):epsilon_(epsilon){
    if(prior.size()!=3&&prior.size()!=4)throw std::invalid_argument("unknown response basis");
    dimensions_=prior.size();for(auto v:prior)check(v);
    if(!std::isfinite(epsilon)||epsilon<=0||max_delay>100)
      throw std::invalid_argument("invalid memory response prior");
    for(unsigned d=0;d<=max_delay;++d)models_.push_back({d,prior});
  }
  bool valid()const{return !models_.empty();}
  const std::vector<Hypothesis>& hypotheses()const{return models_;}
  static Interval add(Interval a,Interval b){return {down(a.lower+b.lower),up(a.upper+b.upper)};}
  static Interval multiply(Interval a,Interval b){
    const double v[]{a.lower*b.lower,a.lower*b.upper,a.upper*b.lower,a.upper*b.upper};
    return {down(*std::min_element(v,v+4)),up(*std::max_element(v,v+4))};
  }
  Interval predict(double y,double previous,const std::vector<double>& history)const{
    checkInput(y,previous,history);
    if(!valid())throw std::runtime_error("empty response set");
    Interval out{INFINITY,-INFINITY};
    for(const auto &h:models_){auto value=add({y,y},dot(h.box,features(y,previous,history,h.delay)));
      out.lower=std::min(out.lower,down(value.lower-epsilon_));
      out.upper=std::max(out.upper,up(value.upper+epsilon_));}
    return out;
  }
  bool update(double y,double previous,double next,const std::vector<double>& history){
    checkInput(y,previous,history);
    if(!std::isfinite(next))throw std::invalid_argument("nonfinite response observation");
    for(auto &h:models_){
      const auto phi=features(y,previous,history,h.delay);
      const Interval target{down(next-y-epsilon_-1e-12),up(next-y+epsilon_+1e-12)};
      contract(h.box,phi,target);
    }
    models_.erase(std::remove_if(models_.begin(),models_.end(),[](const auto &h){return empty(h.box);}),models_.end());
    return valid();
  }
  // Shared strip contractor, also used by vector-state response rows.
  // A nonempty box is an outer approximation, not a feasibility certificate.
  static bool contract(Box &box,const std::vector<double> &phi,Interval target){
      if(box.empty()||box.size()!=phi.size())throw std::invalid_argument("strip dimensions differ");
      check(target);for(double x:phi)if(!std::isfinite(x))throw std::invalid_argument("nonfinite strip regressor");
      if(empty(box))return false;
      // Each contraction follows by isolating one coefficient in the observed
      // strip and enclosing all other coefficients. Repeating only tightens.
      for(unsigned pass=0;pass<8;++pass){
        bool changed=false;
        for(unsigned j=0;j<box.size();++j){
          if(phi[j]==0)continue;
          Interval rest{0,0};
          for(unsigned k=0;k<box.size();++k)if(k!=j)rest=add(rest,multiply(box[k],{phi[k],phi[k]}));
          Interval candidate= multiply({down(target.lower-rest.upper),up(target.upper-rest.lower)},
                                      {down(1./phi[j]),up(1./phi[j])});
          auto &v=box[j];const auto old=v;
          v={std::max(v.lower,candidate.lower),std::min(v.upper,candidate.upper)};
          if(v.lower>v.upper)break;
          changed=changed||old.lower!=v.lower||old.upper!=v.upper;
        }
        if(empty(box)||!changed)break;
      }
      // Zero regressors and a strip disjoint from the complete box also reject.
      if(!empty(box)){auto image=dot(box,phi);
        if(image.upper<target.lower||image.lower>target.upper)box[0]={1,0};}
      return !empty(box);
  }
  // Coordinates are relative to a fixed reference. Input intervals include
  // that same reference subtraction. Parameter and state correlations are
  // discarded conservatively; a wide tube is never accepted by shrinking it.
  StateBox predictStateBox(StateBox state,const std::vector<Interval>& history)const{
    check(state.position);check(state.increment);for(auto u:history)check(u);
    if(!valid())throw std::runtime_error("empty response set");
    StateBox out{{INFINITY,-INFINITY},{INFINITY,-INFINITY}};
    for(const auto &h:models_){
      if(h.delay+(dimensions_==4?1:0)>=history.size())throw std::invalid_argument("incomplete interval command history");
      const auto a=h.box[0],g=h.box[1],b=h.box[2],u=history[h.delay];
      Interval common=add(add(multiply(g,state.increment),multiply(a,u)),b);
      if(dimensions_==4){auto old=history[h.delay+1];
        common=add(common,multiply(h.box[3],{down(u.lower-old.upper),up(u.upper-old.lower)}));}
      common=add(common,{-epsilon_,epsilon_});
      const auto position=add(multiply({down(1.-a.upper),up(1.-a.lower)},state.position),common);
      const auto increment=add(multiply({-a.upper,-a.lower},state.position),common);
      out.position.lower=std::min(out.position.lower,position.lower);out.position.upper=std::max(out.position.upper,position.upper);
      out.increment.lower=std::min(out.increment.lower,increment.lower);out.increment.upper=std::max(out.increment.upper,increment.upper);
    }
    return out;
  }
  // past=[u[k-1],u[k-2],...], future=[u[k],u[k+1],...]. Bounds apply
  // after the known driver limiter; reference/limiter memory is caller-owned.
  std::vector<StateBox> rollout(StateBox initial,std::vector<Interval> past,
      const std::vector<Interval>& future)const{
    check(initial.position);check(initial.increment);
    std::vector<StateBox> result{initial};
    for(auto u:future){past.insert(past.begin(),u);result.push_back(predictStateBox(result.back(),past));past.pop_back();}
    return result;
  }
private:
  static double down(double x){return std::nextafter(x,-INFINITY);}
  static double up(double x){return std::nextafter(x,INFINITY);}
  static bool empty(const Box& box){return std::any_of(box.begin(),box.end(),[](auto v){return v.lower>v.upper;});}
  static void check(Interval v){if(!std::isfinite(v.lower)||!std::isfinite(v.upper)||v.lower>v.upper)
    throw std::invalid_argument("invalid memory response interval");}
  void checkInput(double y,double previous,const std::vector<double>& history)const{
    if(!std::isfinite(y)||!std::isfinite(previous))throw std::invalid_argument("nonfinite memory state");
    for(double u:history)if(!std::isfinite(u))throw std::invalid_argument("nonfinite command history");
    for(const auto &h:models_)if(h.delay+(dimensions_==4?1:0)>=history.size())throw std::invalid_argument("incomplete command history");
  }
  std::vector<double> features(double y,double previous,const std::vector<double>& history,unsigned delay)const{
    std::vector<double> result{history[delay]-y,y-previous,1.};
    if(dimensions_==4)result.push_back(history[delay]-history[delay+1]);
    return result;
  }
  static Interval dot(const Box& box,const std::vector<double>& phi){
    Interval out{0,0};for(unsigned j=0;j<box.size();++j)out=add(out,multiply(box[j],{phi[j],phi[j]}));return out;
  }
  double epsilon_;
  unsigned dimensions_;
  std::vector<Hypothesis> models_;
};
} // namespace risk_mm
