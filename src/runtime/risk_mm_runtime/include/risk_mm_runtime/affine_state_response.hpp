#pragma once
#include "risk_mm_runtime/memory_response.hpp"
#include <utility>

namespace risk_mm {
// z+ = z + D*[z;1] + w. Each row retains an outer parameter box of
// observed strips. State coordinates, scaling, timing and validity domain
// belong to the caller. Neither empirical noise nor box nonemptiness is a
// whole-body safety certificate.
class AffineStateResponseSet {
public:
  using Interval=MemoryResponseSet::Interval;
  using Box=MemoryResponseSet::Box;
  using Parameters=std::vector<Box>;
  AffineStateResponseSet(Parameters prior,std::vector<double> epsilon)
      :rows_(std::move(prior)),epsilon_(std::move(epsilon)) {
    if(rows_.empty()||epsilon_.size()!=rows_.size())throw std::invalid_argument("affine state dimensions differ");
    for(size_t j=0;j<rows_.size();++j){
      if(rows_[j].size()!=rows_.size()+1||!std::isfinite(epsilon_[j])||epsilon_[j]<=0.)
        throw std::invalid_argument("invalid affine response prior or noise");
      for(auto x:rows_[j])check(x);
    }
  }
  size_t dimensions()const{return rows_.size();}
  bool valid()const{return valid_;}
  const Parameters& parameters()const{return rows_;}
  std::vector<Interval> predictBox(const Box &state)const {
    if(!valid_)throw std::runtime_error("empty affine response set");
    if(state.size()!=dimensions())throw std::invalid_argument("affine state dimensions differ");
    for(auto x:state)check(x);
    std::vector<Interval> result;
    for(size_t j=0;j<dimensions();++j){
      auto value=rows_[j].back();
      for(size_t k=0;k<dimensions();++k){
        auto coefficient=rows_[j][k];
        if(k==j)coefficient=MemoryResponseSet::add(coefficient,{1.,1.});
        value=MemoryResponseSet::add(value,MemoryResponseSet::multiply(coefficient,state[k]));
      }
      value=MemoryResponseSet::add(value,{-epsilon_[j],epsilon_[j]});check(value);result.push_back(value);
    }
    return result;
  }
  std::vector<Interval> predict(const std::vector<double>& state)const {
    Box box;for(double x:state)box.push_back({x,x});return predictBox(box);
  }
  bool update(const std::vector<double>& state,const std::vector<double>& next){
    if(state.size()!=dimensions()||next.size()!=dimensions())throw std::invalid_argument("affine observation dimensions differ");
    for(const auto &values:{state,next})for(double x:values)if(!std::isfinite(x))
      throw std::invalid_argument("nonfinite affine observation");
    if(!valid_)return false;
    auto phi=state;phi.push_back(1.);
    for(size_t j=0;j<dimensions();++j){
      const double delta=next[j]-state[j];
      const Interval target{std::nextafter(delta-epsilon_[j]-1e-12,-INFINITY),
                            std::nextafter(delta+epsilon_[j]+1e-12,INFINITY)};
      if(!MemoryResponseSet::contract(rows_[j],phi,target))valid_=false;
    }
    return valid_;
  }
private:
  static void check(Interval x){
    if(!std::isfinite(x.lower)||!std::isfinite(x.upper)||x.lower>x.upper)
      throw std::invalid_argument("invalid affine interval");
  }
  Parameters rows_;
  std::vector<double> epsilon_;
  bool valid_{true};
};
} // namespace risk_mm
