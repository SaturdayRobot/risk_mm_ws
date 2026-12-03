#pragma once
#include "risk_mm_runtime/validation.hpp"
#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

namespace risk_mm {
struct CollisionEnvelope {
  std::string id,link;
  Eigen::Isometry3d link_from_box;
  Eigen::Vector3d half_size;
  bool support_contact{false};
};
struct PosedEnvelope {
  std::string id,link;
  Eigen::Isometry3d world_from_box;
  Eigen::Vector3d half_size;
};
struct EnvironmentMargin {
  std::string part,obstacle,kind;
  double lower_m{0},required_m{0},margin_m{0},normalized_margin{0};
  double uncertainty_m{0};
};
struct GeometryStateBox {
  std::array<double,9> position_half_width{};
  std::array<double,4> steer_half_width{},wheel_half_width{};
  double z_half_width{0},roll_half_width{0},pitch_half_width{0};
};
struct EnvironmentGeometryReport {
  std::vector<PosedEnvelope> boxes;
  std::vector<EnvironmentMargin> constraints;
  double minimum_margin_m{0},wall_s{0};
  bool environment_confirmed{false};
  bool state_box_applied{false};
};

// Known static geometry only. State uncertainty, self-collision, freshness and
// conversion feasibility must be checked by their respective consumers.
class ConstraintGeometry {
  class Implementation;
  std::unique_ptr<Implementation> impl_;
 public:
  ConstraintGeometry(const WorldScene &,const std::string &urdf_file,const std::string &srdf_file);
  ~ConstraintGeometry();
  const std::vector<CollisionEnvelope> &envelopes() const;
  const std::string &signature() const;
  EnvironmentGeometryReport evaluate(const MeshState &,double required_m,double scale_m,
                                     double numerical_guard_m=1e-8,double z=0.,double roll=0.,double pitch=0.);
  EnvironmentGeometryReport evaluateBox(const MeshState &,const GeometryStateBox &,double required_m,double scale_m,
                                        double numerical_guard_m=1e-8,double z=0.,double roll=0.,double pitch=0.);
};
}
