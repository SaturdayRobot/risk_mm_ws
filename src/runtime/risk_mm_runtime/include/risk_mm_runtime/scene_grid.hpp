#pragma once
#include "risk_mm_runtime/world_scene.hpp"
#include <mm_config/mm_config.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

namespace risk_mm {
// The selected complete world determines the grid extent before allocation.
// Preserve the existing floor alignment and resolution; do not crop a large
// selected world to the default workshop parameters.
inline void configureSceneGrid(const WorldScene &scene,rclcpp::Node &node) {
  const auto &b=scene.bounds();
  const std::vector<rclcpp::Parameter> parameters{
    {"grid_map.map_size_x",b[1]-b[0]}, {"grid_map.map_size_y",b[3]-b[2]},
    {"grid_map.map_size_z",b[5]-scene.floorHeight()},
    {"grid_map.origin_x",b[0]}, {"grid_map.origin_y",b[2]},
    {"grid_map.ground_height",scene.floorHeight()-.05},
    {"grid_map.use_global_map",true}};
  for(const auto &parameter:parameters) {
    if(!node.has_parameter(parameter.get_name()))node.declare_parameter(parameter.get_name(),parameter.get_parameter_value());
    const auto result=node.set_parameter(parameter);
    if(!result.successful)throw std::runtime_error("cannot configure complete scene grid: "+result.reason);
  }
}
// The caller owns an immutable, complete WorldScene and supplies the matching
// externally managed snapshot. Runtime scene freshness/version gates remain
// mandatory before accepting or executing a plan. WorldScene outlives model.
inline void bindStaticEquipmentRefinement(const WorldScene &scene,const std::shared_ptr<GridMap> &map,
    const std::shared_ptr<remani_planner::MMConfig> &model,rclcpp::Node &node) {
  bool external=false;double ceiling=0.;
  node.get_parameter("grid_map.external_snapshots",external);
  node.get_parameter("grid_map.virtual_ceil_height",ceiling);
  if(!external || !std::isfinite(ceiling) || ceiling<=scene.floorHeight())
    throw std::runtime_error("static equipment refinement requires a complete externally managed scene");
  model->setEquipmentDistanceRefinement([&scene,map,ceiling](const Eigen::Vector3d &point,double radius)->std::optional<double>{
    if(!map->mapReady() || point.z()+radius>=ceiling)return std::nullopt;
    return scene.equipmentDistance(point,radius);
  });
}

}
