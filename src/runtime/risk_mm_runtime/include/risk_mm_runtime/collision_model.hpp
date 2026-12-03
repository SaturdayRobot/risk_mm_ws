#pragma once
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <array>
#include <string>

namespace risk_mm {
moveit::core::RobotModelPtr loadCollisionModel(const std::string &urdf_file,const std::string &srdf_file);
const std::array<std::string,4> &supportContactLinks();
bool setCollisionState(moveit::core::RobotState &,const std::array<double,9> &,
                       const std::array<double,4> &steer,const std::array<double,4> &wheels,
                       std::string &reason,double z=0.,double roll=0.,double pitch=0.);
}
