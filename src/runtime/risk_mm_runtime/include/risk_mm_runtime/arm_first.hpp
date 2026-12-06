#pragma once
#include "risk_mm_runtime/execution.hpp"
#include "risk_mm_runtime/collision_model.hpp"
#include <cstdint>

namespace risk_mm {
struct ArmFirstSettings {
  std::array<double,6> stow{};
  double stow_tolerance{.03},hold_s{.2},arm_search_s{3.},joint_edge_step{.01};
  double base_budget_ms{3000.},turning_radius{.4},maximum_time_scale{8.};
  std::uint32_t seed{42};
};
struct ArmFirstPlan {
  Task task;
  Plan retract,transit;
  std::string failure;
  bool validated{false};
  double planning_wall_s{0},validation_wall_s{0};
  ValidationReport retract_validation,transit_validation;
};
class ArmFirstPlanner {
  std::shared_ptr<MeshScene> scene_;
  moveit::core::RobotModelPtr model_;
  RemaniPlanner &base_;
  ArmFirstSettings settings_;
 public:
  ArmFirstPlanner(std::shared_ptr<MeshScene>,const std::string &urdf,const std::string &srdf,
                  RemaniPlanner &,ArmFirstSettings);
  ArmFirstPlan plan(const Task &,const RobotFeedback &,const ValidationLimits &);
};
struct ArmFirstEvent {std::string phase;double ros_s;std::array<double,9> measured;};
class ArmFirstExecutor final : public Executor {
  std::shared_ptr<ActuatorPort> actuator_;
  std::shared_ptr<MeshScene> scene_;
  CoupledExecutor phase_executor_;
  ArmFirstSettings settings_;
  ValidationLimits model_limits_;
  std::shared_ptr<const ArmFirstPlan> plan_;
  std::string id_;
  ExecutionReport report_;
  std::vector<ArmFirstEvent> events_;
  double prepared_s_{0},hold_begin_s_{0},hold_first_stamp_{-1},hold_last_stamp_{-1};
  void enter(const std::string &);
 public:
  ArmFirstExecutor(std::shared_ptr<ActuatorPort>,std::shared_ptr<MeshScene>,ValidationLimits,ArmFirstSettings);
  bool prepare(std::shared_ptr<const Plan>,std::string,std::string &) override;
  bool prepare(std::shared_ptr<const ArmFirstPlan>,std::string,std::string &);
  void tick(bool environment_current) override;
  void cancel(const std::string &) override;
  bool busy() const {return static_cast<bool>(plan_);}
  const ExecutionReport &report() const override {return report_;}
  const std::vector<ArmFirstEvent> &events() const {return events_;}
};
}
