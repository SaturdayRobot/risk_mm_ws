#pragma once
#include <Eigen/Core>
#include <stdexcept>
#include <vector>

namespace remani_planner {
// x = x_fixed + E*z. Only base knots, durations and gear angles vary.
class FixedArmProjection {
  Eigen::VectorXd fixed_;
  std::vector<int> active_;
 public:
  FixedArmProjection(const Eigen::VectorXd &full,const std::vector<int> &pieces):fixed_(full) {
    if(pieces.empty())throw std::invalid_argument("empty fixed-arm trajectory");
    int offset=0;
    for(int n:pieces) {
      if(n<2)throw std::invalid_argument("fixed-arm trajectory needs inner knots");
      for(int k=0;k<n-1;++k){active_.push_back(offset);active_.push_back(offset+1);offset+=8;}
    }
    for(int n:pieces)for(int k=0;k<n;++k)active_.push_back(offset++);
    for(size_t k=1;k<pieces.size();++k){active_.push_back(offset);active_.push_back(offset+1);offset+=8;}
    for(size_t k=1;k<pieces.size();++k)active_.push_back(offset++);
    if(offset!=full.size())throw std::invalid_argument("fixed-arm variable layout mismatch");
  }
  Eigen::VectorXd gather(const Eigen::VectorXd &full) const {
    if(full.size()!=fixed_.size())throw std::invalid_argument("fixed-arm gradient size");
    Eigen::VectorXd out(active_.size());
    for(size_t i=0;i<active_.size();++i)out[i]=full[active_[i]];
    return out;
  }
  Eigen::VectorXd expand(const Eigen::VectorXd &reduced) const {
    if(reduced.size()!=static_cast<int>(active_.size()))throw std::invalid_argument("fixed-arm reduced size");
    auto out=fixed_;
    for(size_t i=0;i<active_.size();++i)out[active_[i]]=reduced[i];
    return out;
  }
};
}
