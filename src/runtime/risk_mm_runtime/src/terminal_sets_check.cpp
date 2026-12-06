#include "risk_mm_runtime/terminal_sets.hpp"
#include "risk_mm_runtime/base_hold.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <random>

using namespace risk_mm;
void require(bool value,const char *why){if(!value)throw std::runtime_error(why);}
void baseHoldSelfTest(){
  const auto forward=stationaryBaseFeedback({.01,0,0},{0,0,0},1.,1.8);
  const auto reverse=stationaryBaseFeedback({-.01,0,0},{0,0,0},1.,1.8);
  require(std::abs(forward.velocity-.025)<1e-14&&reverse.velocity==-forward.velocity,"longitudinal sign incorrect");
  const auto rotated=stationaryBaseFeedback({0,.01,M_PI_2},{0,0,M_PI_2},1.,1.8);
  require(std::abs(rotated.velocity-forward.velocity)<1e-14,"world/body rotation incorrect");
  const auto lateral=stationaryBaseFeedback({0,.01,0},{0,0,0},1.,1.8);
  require(lateral.velocity==0&&lateral.yaw_rate==0&&lateral.lateral_error==.01,"lateral limitation hidden");
  const auto wrapped=stationaryBaseFeedback({0,0,-M_PI+.01},{0,0,M_PI-.01},1.,1.8);
  require(std::abs(wrapped.yaw_rate-.024)<1e-13,"wrapped heading correction incorrect");
  const auto saturated=stationaryBaseFeedback({100,0,1},{0,0,0},.1,.2);
  require(saturated.velocity==.1&&saturated.yaw_rate==.2,"task cap exceeded");
  bool rejected=false;try{stationaryBaseFeedback({0,0,0},{NAN,0,0},1,1);}catch(...){rejected=true;}
  require(rejected,"nonfinite base observation accepted");
  rejected=false;try{stationaryBaseFeedback({0,0,0},{0,0,0},0,1);}catch(...){rejected=true;}
  require(rejected,"zero velocity cap accepted");
  // Exact ideal sampled straight-line/yaw projection. This checks the
  // implemented sign/gains, not the Gazebo dynamics or whole-plane stability.
  double x=.02,yaw=.02;
  for(unsigned k=0;k<100;++k){auto u=stationaryBaseFeedback({0,0,0},{x,0,yaw},1,1.8);
    x+=.02*u.velocity*std::cos(yaw);yaw+=.02*u.yaw_rate;}
  require(std::abs(x)<.001&&std::abs(yaw)<.002,"ideal controlled projections did not contract");
  std::cout<<"{\"status\":\"passed\",\"scope\":\"stationary feedback coordinate/limit checks; ideal controlled projections only\",\"whole_body_confirmed\":false}\n";
}
void selfTest(){
  // Coupling matters: independent scalar checks cannot establish this bound.
  std::vector<std::vector<double>> M{{.5,.1},{.15,.6}};
  std::vector<double> d{.001,.002};auto box=constructTerminalBox(M,d,{.03,.03});
  require(box.confirmed,"contractive coupled model rejected");
  auto image=terminalImage(M,d,box.radius);
  for(unsigned i=0;i<2;++i)require(image[i]<=box.radius[i],"inclusion failed");
  std::mt19937 rng(7241);std::uniform_real_distribution<double> unit(-1,1);
  for(unsigned k=0;k<10000;++k){
    double x=unit(rng)*box.radius[0],y=unit(rng)*box.radius[1];
    require(std::abs(.5*x+.1*y+unit(rng)*d[0])<=box.radius[0],"image escaped");
    require(std::abs(.15*x+.6*y+unit(rng)*d[1])<=box.radius[1],"coupled image escaped");
  }
  require(!constructTerminalBox({{1.}},{.001},{.03}).confirmed,"drift accepted");
  require(!constructTerminalBox({{.9,.3},{.3,.9}},{.001,.001},{.03,.03}).confirmed,"unstable coupling accepted");
  require(!constructTerminalBox(M,d,{.0001,.0001}).confirmed,"small domain accepted");
  StateBox entry;require(intersectBoxes({{-.02,-.03},{.02,.03}},{{-.01,-.01},{.04,.01}},entry),"entry rejected");
  require(containsBox({{-.02,-.03},{.02,.03}},entry),"entry not inside hold");
  require(!intersectBoxes({{0.},{1.}},{{2.},{3.}},entry),"empty entry accepted");
  // H=[-2,2] is invariant for x+=.5x+1, but its nonempty intersection
  // with the entry set [-2,0] is not invariant while waiting.
  require(intersectBoxes({{-2.},{2.}},{{-2.},{0.}},entry),"intersection missing");
  require(!containsBox(entry,{{0.},{1.}}),"unsafe waiting intersection accepted");
  std::vector<std::vector<double>> coupled(33,std::vector<double>(33,0.));
  for(unsigned i=0;i<33;++i){coupled[i][i]=.5;coupled[i][(i+1)%33]=.05;}
  auto full=constructTerminalBox(coupled,std::vector<double>(33,.001),std::vector<double>(33,.03));
  require(full.confirmed,"33-dimensional coupled enclosure rejected");
  bool rejected=false;try{terminalImage({{-1.}},{.1},{.1});}catch(...){rejected=true;}
  require(rejected,"negative uncertainty bound accepted");
  std::cout<<"{\"status\":\"passed\",\"image_samples\":10000,\"scope\":\"conditional interval-box mathematics; no robot certificate\"}\n";
}
int main(int argc,char **argv){try{
  if(argc==2 && std::string(argv[1])=="--base-hold-self-test"){baseHoldSelfTest();return 0;}
  if(argc==2 && std::string(argv[1])=="--self-test"){selfTest();return 0;}
  if(argc!=3)throw std::invalid_argument("usage: terminal_sets_check RESPONSE_MODEL.yaml REPORT.yaml");
  auto input=YAML::LoadFile(argv[1]);YAML::Node report;
  report["source_response_model"]=argv[1];report["response_status"]=input["status"];
  report["scope"]="necessary arm-projection audit; missing whole-body dynamics and geometry cannot be accepted";
  report["whole_body_confirmed"]=false;report["automatic_switch_permission"]=false;
  std::vector<std::vector<double>> M(6,std::vector<double>(6,0.));std::vector<double> disturbance(6),ceiling(6,.03);
  for(unsigned i=0;i<6;++i){
    auto row=input["channels"][i];require(row["channel"].as<std::string>()=="arm_"+std::to_string(i+1),"unexpected channel order");
    double coefficient=0,bias=0;const double epsilon=row["epsilon_frozen"].as<double>();
    require(std::isfinite(epsilon)&&epsilon>0,"invalid frozen disturbance");
    require(row["calibrated_polygons"].IsSequence()&&row["calibrated_polygons"].size()>0,"missing calibrated set");
    for(auto h:row["calibrated_polygons"])for(auto vertex:h["vertices"]){
      const double alpha=vertex[0].as<double>(),b=vertex[1].as<double>();
      require(std::isfinite(alpha)&&std::isfinite(b),"nonfinite parameter set");
      coefficient=std::max(coefficient,std::abs(1.-alpha));bias=std::max(bias,std::abs(b));
    }
    M[i][i]=coefficient;disturbance[i]=outwardAdd(bias,epsilon);
    YAML::Node condition;condition["channel"]=row["channel"];
    condition["original_correlated_hold_condition"]=row["constant_input_hold_condition"];
    condition["noncontracting_hypothesis"]=coefficient>=1.;condition["frozen_disturbance"]=epsilon;
    report["arm_conditions"].push_back(condition);
  }
  auto result=constructTerminalBox(M,disturbance,ceiling);
  report["arm_projection_box_confirmed"]=result.confirmed;
  report["candidate_radius"]=result.radius;report["image_radius"]=result.image_radius;report["iterations"]=result.iterations;
  report["reason"]="whole-body response/observation enclosure, robust self-collision, intersample constraints and invariant entry subset remain unverified";
  report["status"]="unconfirmed";
  std::ofstream output(argv[2]);if(!output)throw std::runtime_error("report unavailable");output<<report<<'\n';
  std::cout<<"whole_body_confirmed=false; report="<<argv[2]<<'\n';return 2;
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
