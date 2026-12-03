#include "risk_mm_runtime/collision_model.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
int main(int argc,char **argv){
 if(argc!=3)return 2;
 auto input=YAML::LoadFile(argv[1]);auto model=risk_mm::loadCollisionModel(input["urdf"].as<std::string>(),input["srdf"].as<std::string>());
 moveit::core::RobotState state(model);state.setToDefaultValues();YAML::Node out;size_t bad=0;
 for(const auto &row:input["states"]){
  auto p=row["position"].as<std::array<double,9>>();auto st=row["steer"].as<std::array<double,4>>();auto wh=row["wheels"].as<std::array<double,4>>();auto root=row["root"].as<std::array<double,3>>();std::string reason;
  if(!risk_mm::setCollisionState(state,p,st,wh,reason,root[0],root[1],root[2]))throw std::runtime_error(reason);
  if(state.satisfiesBounds())continue;
  ++bad;YAML::Node r;r["id"]=row["id"];
  for(auto *j:model->getJointModels())if(!state.satisfiesBounds(j)){
   YAML::Node x;x["name"]=j->getName();x["type"]=int(j->getType());
   for(size_t i=0;i<j->getVariableCount();++i){x["values"].push_back(state.getJointPositions(j)[i]);x["lower"].push_back(j->getVariableBounds()[i].min_position_);x["upper"].push_back(j->getVariableBounds()[i].max_position_);}
   r["bad_joints"].push_back(x);
  }out["rejected"].push_back(r);
 }
 out["states"]=input["states"].size();out["rejected_count"]=bad;std::ofstream file(argv[2]);file<<out<<'\n';std::cout<<"states="<<input["states"].size()<<" rejected="<<bad<<'\n';
}
