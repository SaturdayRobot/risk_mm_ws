#include "risk_mm_runtime/collision_model.hpp"
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <tinyxml2.h>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace risk_mm {
namespace {
std::string readModel(const std::string &file) {
  std::ifstream input(file);
  if(!input)throw std::runtime_error("Missing collision model: "+file);
  return std::string(std::istreambuf_iterator<char>(input),{});
}
}
moveit::core::RobotModelPtr loadCollisionModel(const std::string &urdf_file,const std::string &srdf_file) {
  const auto urdf=urdf::parseURDF(readModel(urdf_file));
  if(!urdf || urdf->getName()!="rangermini_xarm6")throw std::runtime_error("Invalid current robot model");
  tinyxml2::XMLDocument semantic;
  const auto text=readModel(srdf_file);
  if(semantic.Parse(text.c_str())!=tinyxml2::XML_SUCCESS || !semantic.RootElement())
    throw std::runtime_error("Invalid collision semantics");
  // Validation-only floating root; no physical URDF or published TF change.
  auto *joint=semantic.NewElement("virtual_joint");joint->SetAttribute("name","validation_world_joint");
  joint->SetAttribute("type","floating");joint->SetAttribute("parent_frame","world");joint->SetAttribute("child_link","base_link");
  semantic.RootElement()->InsertEndChild(joint);
  tinyxml2::XMLPrinter printer;semantic.Print(&printer);
  auto srdf=std::make_shared<srdf::Model>();
  if(!srdf->initString(*urdf,printer.CStr()))throw std::runtime_error("Cannot load current SRDF");
  return std::make_shared<moveit::core::RobotModel>(urdf,srdf);
}
const std::array<std::string,4> &supportContactLinks() {
  static const std::array<std::string,4> names{"wheel_fl","wheel_fr","wheel_rl","wheel_rr"};
  return names;
}
bool setCollisionState(moveit::core::RobotState &state,const std::array<double,9> &position,
                       const std::array<double,4> &steer,const std::array<double,4> &wheels,
                       std::string &reason,double z,double roll,double pitch) {
  for(double value:position)if(!std::isfinite(value)){reason="nonfinite collision state";return false;}
  if(!std::isfinite(z)||!std::isfinite(roll)||!std::isfinite(pitch)) {reason="nonfinite root attitude";return false;}
  for(size_t i=0;i<4;++i)if(!std::isfinite(steer[i])||!std::isfinite(wheels[i])) {
    reason="nonfinite wheel state";return false;
  }
  Eigen::Isometry3d root=Eigen::Isometry3d::Identity();root.translation()=Eigen::Vector3d(position[0],position[1],z);
  root.linear()=(Eigen::AngleAxisd(position[2],Eigen::Vector3d::UnitZ())*
                 Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())*
                 Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
  state.setJointPositions("validation_world_joint",root);
  for(int i=0;i<6;++i)state.setVariablePosition("xarm6_joint"+std::to_string(i+1),position[i+3]);
  const std::array<std::string,4> names{"fl","fr","rl","rr"};
  for(size_t i=0;i<4;++i) {
    state.setVariablePosition("joint_steer_"+names[i],steer[i]);
    state.setVariablePosition("joint_wheel_"+names[i],wheels[i]);
  }
  state.update();reason.clear();return true;
}
}
