#include "optimizer/fixed_arm_projection.hpp"
#include <Eigen/Dense>
#include <random>
#include <iostream>
#include <stdexcept>
int main(){
 std::mt19937 rng(42);std::normal_distribution<double> normal;double max_error=0.;int checks=0;
 for(int gears=1;gears<=4;++gears)for(int run=0;run<12;++run){
  std::vector<int> pieces(gears);int sum=0;for(int &n:pieces){n=2+rng()%5;sum+=n;}
  int full_count=9*sum+gears-9;Eigen::VectorXd initial(full_count);
  for(int i=0;i<full_count;++i)initial[i]=normal(rng);
  remani_planner::FixedArmProjection projection(initial,pieces);Eigen::VectorXd z=projection.gather(initial);
  if(z.size()!=3*sum+gears-3)throw std::runtime_error("wrong dimension reduction");
  Eigen::MatrixXd A(full_count,full_count);for(int i=0;i<A.size();++i)A.data()[i]=normal(rng)/full_count;
  Eigen::VectorXd b=Eigen::VectorXd::Ones(full_count);
  auto cost=[&](const Eigen::VectorXd &y){auto x=projection.expand(y);return (A*x-b).squaredNorm()+x.array().sin().sum();};
  auto x=projection.expand(z);Eigen::VectorXd full_gradient=2.*A.transpose()*(A*x-b)+x.array().cos().matrix();auto gradient=projection.gather(full_gradient);
  for(int i=0;i<z.size();++i){auto plus=z,minus=z;plus[i]+=1e-6;minus[i]-=1e-6;double numeric=(cost(plus)-cost(minus))/2e-6;double e=std::abs(numeric-gradient[i])/(1.+std::abs(numeric)+std::abs(gradient[i]));max_error=std::max(max_error,e);++checks;}
  Eigen::VectorXd changed=z;changed.array()+=.4;auto expanded=projection.expand(changed);if((projection.gather(expanded)-changed).norm()!=0)throw std::runtime_error("round trip failed");
  int offset=0;for(int n:pieces)for(int k=0;k<n-1;++k){for(int j=2;j<8;++j)if(expanded[offset+j]!=initial[offset+j])throw std::runtime_error("arm knot changed");offset+=8;}
  offset+=sum;for(int k=1;k<gears;++k){for(int j=2;j<8;++j)if(expanded[offset+j]!=initial[offset+j])throw std::runtime_error("gear arm changed");offset+=8;}
 }
 int rejected=0;for(const auto &p:std::vector<std::vector<int>>{{},{1},{2,1}}){try{remani_planner::FixedArmProjection bad(Eigen::VectorXd::Zero(10),p);}catch(const std::invalid_argument&){++rejected;}}
 if(max_error>1e-6 || rejected!=3)throw std::runtime_error("projection check failed");
 std::cout<<"{\"status\":\"passed\",\"gradient_components\":"<<checks<<",\"maximum_relative_error\":"<<max_error<<",\"negative_cases\":"<<rejected<<"}\n";
}
