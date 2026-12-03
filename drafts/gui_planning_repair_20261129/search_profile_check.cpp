#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <cassert>
struct Log{}; namespace rclcpp { Log get_logger(const char*){return {};} }
#define RCLCPP_ERROR(...) do{}while(0)
double max_vel_=1.,max_acc_=.4,min_turning_radius_=.3,curvatureDisCoe_=.4;
double evaluateCurvatureWeightedDistance(const Eigen::Vector2d &state1, const Eigen::Vector2d &state2, const double &yaw1, const double &yaw2){
  Eigen::Vector2d diff = state2 - state1;
  double EuDis = diff.norm();
  double siny = sin(yaw1), cosy = cos(yaw1);
  if(EuDis<1e-9)return curvatureDisCoe_*std::abs(std::remainder(yaw2-yaw1,2*M_PI));
  const Eigen::Vector2d tangent(cosy,siny);
  if(std::min((diff-EuDis*tangent).norm(),(diff+EuDis*tangent).norm())/EuDis<0.01){
    return EuDis;
  }
  
  Eigen::Matrix2d A;
  Eigen::Vector2d b;

  A << cosy,siny,2*diff[0],2*diff[1];
  b << state1[0]*cosy+state1[1]*siny,diff.dot(state1+state2);
  b = A.colPivHouseholderQr().solve(b);
  double radius = (b-state1).norm();
  // std::cout<<"state1:"<<state1.transpose()<<"  "<<yaw1<<"  state2:"<<state2.transpose()<<"  "<<yaw2<<"   radius"<<radius<<std::endl;
  if(radius < min_turning_radius_){
    // std::cout<<"radius<min_turning_radius:"<<curvatureDisCoe_ * std::min(std::min(fabs(yaw2-yaw1),fabs(yaw2-yaw1+M_PI*2)),fabs(yaw2-yaw1-M_PI*2))<<std::endl;
    return curvatureDisCoe_ * std::min(std::min(fabs(yaw2-yaw1),fabs(yaw2-yaw1+M_PI*2)),fabs(yaw2-yaw1-M_PI*2));
  }
  // std::cout<<"noline EuDis:"<<EuDis<<std::endl;
  return EuDis;
}

double evaluateDuration(const double &length, const double &startV, const double &endV){
  double critical_len; 
  if(startV > max_vel_ || endV > max_vel_){
    RCLCPP_ERROR(rclcpp::get_logger("remani"), "kinoAstar:evaluateDuration:start or end vel is larger that the limit!");
  }
  double temp_max_acc = max_acc_ * 0.7;
  double temp_max_vel = max_vel_ * 1.0;
  double startv2 = pow(startV, 2);
  double endv2   = pow(endV, 2);
  double maxv2   = pow(temp_max_vel, 2);
  critical_len = (maxv2 - startv2) /(2 * temp_max_acc) + (maxv2 - endv2) / (2 * temp_max_acc);
  if(length >= critical_len){
    return (temp_max_vel - startV) / temp_max_acc + (temp_max_vel - endV) / temp_max_acc + (length - critical_len) / temp_max_vel;
  }
  else{
    double tmpv = sqrt(0.5 * (startv2 + endv2 + 2 * temp_max_acc * length));
    return (tmpv - startV) / temp_max_acc + (tmpv - endV) / temp_max_acc;
  }
}

double evaluateLength(const double &curt, const double &locallength, const double &localtime, const double &startV, const double &endV){
  const double profile_acc=max_acc_*0.7; // Same profile as evaluateDuration.
  if(curt<=0.)return 0.;
  if(curt>=localtime)return locallength;
  double critical_len; 
  if(startV > max_vel_ || endV > max_vel_){
    // std::cout << startV << ", " << endV << ", " << max_vel_ << std::endl;
    // RCLCPP_ERROR(rclcpp::get_logger("remani"), "kinoAstar:evaluateLength:start or end vel is larger that the limit!");
  }
  double startv2 = pow(startV, 2);
  double endv2 = pow(endV, 2);
  double maxv2 = pow(max_vel_, 2);
  critical_len = (maxv2 - startv2) / (2 * profile_acc) + (maxv2 - endv2) / (2 * profile_acc);
  if(locallength >= critical_len){// 如果locallength距离比critical_len大，则为加速到到最大速度再减速
    double t1 = (max_vel_-startV)/profile_acc;
    double t2 = t1+(locallength-critical_len)/max_vel_;
    if(curt<=t1){
      return startV*curt + 0.5*profile_acc*pow(curt,2);
    }else if(curt<=t2){
      return startV*t1 + 0.5*profile_acc*pow(t1,2)+(curt-t1)*max_vel_;
    }else{
      return startV*t1 + 0.5*profile_acc*pow(t1,2) + (t2-t1)*max_vel_ + max_vel_*(curt-t2)-0.5*profile_acc*pow(curt-t2,2);
    }
  }else{
    double tmpv = sqrt(0.5*(startv2+endv2+2*profile_acc*locallength));
    double tmpt = (tmpv-startV)/profile_acc;
    if(curt<=tmpt){
      return startV*curt+0.5*profile_acc*pow(curt,2);
    }
    else{
      return startV*tmpt+0.5*profile_acc*pow(tmpt,2) + tmpv*(curt-tmpt)-0.5*profile_acc*pow(curt-tmpt,2);
    }
  }
}

int main(){int checks=0;for(double length:{.05,.6,2.,10.})for(double v:{0.,.02}){double T=evaluateDuration(length,v,0.);double prev=0.;for(int i=0;i<=1000;++i){double d=evaluateLength(T*i/1000.,length,T,v,0.);assert(std::isfinite(d)&&d>=prev-1e-10&&d<=length+1e-10);prev=d;++checks;}assert(std::abs(prev-length)<1e-10);}Eigen::Vector2d a(0,0),b(.6,0),c(-.6,0);assert(std::abs(evaluateCurvatureWeightedDistance(a,b,0,0)-.6)<1e-10);assert(std::abs(evaluateCurvatureWeightedDistance(a,c,0,0)-.6)<1e-10);assert(std::isfinite(evaluateCurvatureWeightedDistance(a,a,0,0)));std::cout<<"{\"status\":\"passed\",\"profile_samples\":"<<checks<<",\"scope\":\"compiled actual source scalar methods; independent of ROS simulation\"}"<<std::endl;}
