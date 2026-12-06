#include "risk_mm_runtime/arm_first.hpp"
#include "risk_mm_runtime/time_scaling.hpp"
#include "risk_mm_runtime/base_hold.hpp"
#include <mm_model/wheel_kinematics.hpp>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace risk_mm {
namespace {
namespace ob=ompl::base;
namespace og=ompl::geometric;
class SeededSampler final : public ob::RealVectorStateSampler {
 public: SeededSampler(const ob::StateSpace *space,std::uint32_t seed):RealVectorStateSampler(space){rng_.setLocalSeed(seed);}
};
class SeededConnect final : public og::RRTConnect {
 public: SeededConnect(const ob::SpaceInformationPtr &si,std::uint32_t seed):RRTConnect(si){rng_.setLocalSeed(seed);}
};
class RetractTrajectory final : public Trajectory {
  std::vector<std::array<double,9>> knots_;
  std::vector<double> times_{0.};
 public:
  RetractTrajectory(std::vector<std::array<double,9>> knots,const ValidationLimits &limits):knots_(std::move(knots)) {
    for(size_t i=1;i<knots_.size();++i) {
      double delta=0.;for(int j=3;j<9;++j)delta=std::max(delta,std::abs(knots_[i][j]-knots_[i-1][j]));
      // Quintic smoothstep: max s'=15/8, max |s''|=10/sqrt(3).
      const double duration=1.05*std::max({.1,1.875*delta/limits.arm_velocity,
          std::sqrt((10./std::sqrt(3.))*delta/limits.arm_acceleration)});
      times_.push_back(times_.back()+duration);
    }
  }
  double duration() const override{return times_.back();}
  std::vector<double> boundaries() const override{return times_;}
  TrajectoryState evaluate(double t) const override {
    if(!std::isfinite(t)||t<0.||t>duration()+1e-8)throw std::out_of_range("retract trajectory time");
    t=std::min(t,duration());size_t i=0;while(i+2<times_.size() && t>times_[i+1])++i;
    const double d=times_[i+1]-times_[i],u=(t-times_[i])/d;
    const double s=u*u*u*(10.+u*(-15.+6.*u));
    const double v=30.*u*u*(1.-u)*(1.-u)/d;
    const double a=60.*u*(1.-u)*(1.-2.*u)/(d*d);
    const double jerk=(60.-360.*u+360.*u*u)/(d*d*d);
    TrajectoryState out;out.position=knots_[i];
    for(int j=3;j<9;++j){const double q=knots_[i+1][j]-knots_[i][j];out.position[j]+=s*q;out.velocity[j]=v*q;out.acceleration[j]=a*q;out.jerk[j]=jerk*q;}
    return out;
  }
};
void samplePlan(Plan &plan,double step) {
  plan.points.clear();const double duration=plan.trajectory->duration();
  const int n=std::max(1,static_cast<int>(std::ceil(duration/step)));
  for(int i=0;i<=n;++i){const double t=duration*i/n;plan.points.push_back({t,plan.trajectory->evaluate(t).position});}
}
bool stopped(const RobotFeedback &state) {
  if(std::hypot(state.velocity[0],state.velocity[1])>.02 || std::abs(state.velocity[2])>.03)return false;
  for(int i=3;i<9;++i)if(std::abs(state.velocity[i])>.03)return false;
  return true;
}
}
ArmFirstPlanner::ArmFirstPlanner(std::shared_ptr<MeshScene> scene,const std::string &urdf,const std::string &srdf,
    RemaniPlanner &base,ArmFirstSettings settings):scene_(std::move(scene)),model_(loadCollisionModel(urdf,srdf)),base_(base),settings_(settings) {
  for(double q:settings_.stow)if(!std::isfinite(q))throw std::invalid_argument("nonfinite unique stow");
  for(double x:{settings_.stow_tolerance,settings_.hold_s,settings_.arm_search_s,settings_.joint_edge_step,
                settings_.base_budget_ms,settings_.turning_radius,settings_.maximum_time_scale})
    if(!std::isfinite(x)||x<=0.)throw std::invalid_argument("positive finite ARM_FIRST settings required");
}
ArmFirstPlan ArmFirstPlanner::plan(const Task &task,const RobotFeedback &measured,const ValidationLimits &limits) {
  const auto begin=std::chrono::steady_clock::now();ArmFirstPlan result;result.task=task;result.retract.mode="arm_first_arm";result.transit.mode="arm_first_base";
  auto finish=[&](const std::string &failure){result.failure=failure;result.planning_wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()-result.validation_wall_s;return result;};
  if(!measured.valid || measured.model_signature!=task.model_signature || !stopped(measured) || task.moving_start)
    return finish("ARM_FIRST requires fresh matching measured stop");
  for(int i=0;i<6;++i)if(std::abs(task.goal[i+3]-settings_.stow[i])>1e-6)
    return finish("ARM_FIRST terminal arm must equal the unique stow");
  Task retract=task;retract.goal=task.start;retract.stop_at_goal=true;retract.require_start_boundary=true;
  for(int i=0;i<6;++i)retract.goal[i+3]=settings_.stow[i];
  auto space=std::make_shared<ob::RealVectorStateSpace>(6);ob::RealVectorBounds bounds(6);
  for(int i=0;i<6;++i){const auto &b=model_->getVariableBounds("xarm6_joint"+std::to_string(i+1));bounds.setLow(i,b.min_position_);bounds.setHigh(i,b.max_position_);}
  space->setBounds(bounds);space->setLongestValidSegmentFraction(std::min(1.,settings_.joint_edge_step/space->getMaximumExtent()));
  const auto seed=settings_.seed;space->setStateSamplerAllocator([seed](const ob::StateSpace *s){return std::make_shared<SeededSampler>(s,seed);});
  og::SimpleSetup setup(space);
  setup.setStateValidityChecker([&](const ob::State *state){auto pose=retract.start;const auto *v=state->as<ob::RealVectorStateSpace::StateType>();for(int i=0;i<6;++i)pose[i+3]=v->values[i];std::string reason;return scene_->valid(pose,task.start_steer,task.start_wheel_position,reason,measured.base_z,measured.roll,measured.pitch);});
  ob::ScopedState<> start(space),goal(space);for(int i=0;i<6;++i){start[i]=retract.start[i+3];goal[i]=retract.goal[i+3];}
  setup.setStartAndGoalStates(start,goal);auto planner=std::make_shared<SeededConnect>(setup.getSpaceInformation(),seed);planner->setRange(.3);setup.setPlanner(planner);
  const auto solved=setup.solve(settings_.arm_search_s);
  if(solved!=ob::PlannerStatus::EXACT_SOLUTION)return finish("fixed-base stow RRTConnect did not find an exact path");
  auto path=setup.getSolutionPath();
  std::vector<std::array<double,9>> knots;
  size_t vertex=0;int shortcut_checks=0;
  while(vertex<path.getStateCount()) {
    auto pose=retract.start;const auto *v=path.getState(vertex)->as<ob::RealVectorStateSpace::StateType>();for(int i=0;i<6;++i)pose[i+3]=v->values[i];knots.push_back(pose);
    if(vertex+1==path.getStateCount())break;
    size_t next=vertex+1;
    for(size_t candidate=path.getStateCount()-1;candidate>vertex+1 && shortcut_checks<30;--candidate) {
      ++shortcut_checks;if(setup.getSpaceInformation()->checkMotion(path.getState(vertex),path.getState(candidate))){next=candidate;break;}
    }
    vertex=next;
  }
  if(knots.size()<2)knots={retract.start,retract.goal};
  result.retract.task=retract;result.retract.mode="arm_first_arm";
  result.retract.source_validation="fixed-base RRTConnect; sampled full mesh joint edges";
  result.retract.trajectory=std::make_shared<RetractTrajectory>(std::move(knots),limits);samplePlan(result.retract,limits.sample_s);
  SampledValidator validator(scene_,limits,task.model_signature,task.map_revision);std::string reason;
  auto validation_begin=std::chrono::steady_clock::now();
  const bool retract_valid=validator.validate(result.retract,reason);
  result.retract_validation=validator.report();result.validation_wall_s+=std::chrono::duration<double>(std::chrono::steady_clock::now()-validation_begin).count();
  if(!retract_valid)return finish("retract validation: "+reason);
  Task transit=task;transit.start=retract.goal;transit.start_velocity.fill(0.);transit.start_acceleration.fill(0.);transit.start_jerk.fill(0.);transit.require_start_boundary=true;
  base_.setForwardOnly(true,settings_.turning_radius);base_.setComputeBudgetMs(settings_.base_budget_ms);base_.setCandidateTimeCheck({});
  if(std::hypot(transit.start[0]-transit.goal[0],transit.start[1]-transit.goal[1])<1e-9 &&
     std::abs(std::remainder(transit.start[2]-transit.goal[2],2*M_PI))<1e-9) {
    result.transit.task=transit;result.transit.mode="arm_first_base";
    result.transit.source_validation="zero-displacement stow hold";
    result.transit.trajectory=std::make_shared<RetractTrajectory>(std::vector<std::array<double,9>>{transit.start,transit.goal},limits);samplePlan(result.transit,limits.sample_s);
  }else result.transit=base_.planFixedArm(transit);
  if(!result.transit.failure.empty())return finish("fixed-stow base planning: "+result.transit.failure);
  validation_begin=std::chrono::steady_clock::now();
  bool valid=validator.validate(result.transit,reason);
  if(!valid && timingViolation(reason)) {
    TimeAdaptation timing;std::string detail;
    auto adjusted=adaptCandidateTime(result.transit,limits,settings_.maximum_time_scale,"uniform",timing,detail);
    if(adjusted){result.transit=*adjusted;valid=validator.validate(result.transit,reason);}
    else reason=detail;
  }
  result.transit_validation=validator.report();result.validation_wall_s+=std::chrono::duration<double>(std::chrono::steady_clock::now()-validation_begin).count();
  if(!valid)return finish("fixed-stow transit validation: "+reason);
  result.validated=true;return finish("");
}
ArmFirstExecutor::ArmFirstExecutor(std::shared_ptr<ActuatorPort> actuator,std::shared_ptr<MeshScene> scene,
    ValidationLimits limits,ArmFirstSettings settings):actuator_(actuator),scene_(scene),phase_executor_(actuator,scene,limits,ExecutionLimits{}),settings_(settings),model_limits_(limits) {}
bool ArmFirstExecutor::prepare(std::shared_ptr<const Plan>,std::string,std::string &reason) {reason="ARM_FIRST requires both separately validated phases";return false;}
void ArmFirstExecutor::enter(const std::string &phase) {report_.phase=phase;events_.push_back({phase,actuator_->rosTime(),actuator_->feedback().position});}
bool ArmFirstExecutor::prepare(std::shared_ptr<const ArmFirstPlan> plan,std::string id,std::string &reason) {
  if(!plan || !plan->validated || !plan->failure.empty() || busy()){reason="validated complete ARM_FIRST and idle executor required";return false;}
  if(!phase_executor_.prepare(std::make_shared<const Plan>(plan->retract),id,reason))return false;
  plan_=std::move(plan);id_=std::move(id);report_={};events_.clear();prepared_s_=actuator_->rosTime();hold_first_stamp_=hold_last_stamp_=-1;enter("RETRACTING");return true;
}
void ArmFirstExecutor::cancel(const std::string &reason) {phase_executor_.cancel(reason);actuator_->hold(reason);report_.reason=reason;report_.success=false;report_.finish_ros_s=actuator_->rosTime();enter("HOLD");plan_.reset();}
void ArmFirstExecutor::tick(bool environment_current) {
  if(!plan_)return;
  const auto measured=actuator_->feedback();const double now=actuator_->rosTime();
  if(!environment_current || !measured.valid || measured.model_signature!=plan_->task.model_signature || now<prepared_s_ || measured.owner_plan!=id_ || !measured.owner_fault.empty()) {cancel("ARM_FIRST environment, feedback or ownership invalid");return;}
  report_.elapsed_ros_s=now-prepared_s_;
  if(report_.phase=="RETRACTING" || report_.phase=="STOW_HOLD") {
    if(std::hypot(measured.position[0]-plan_->task.start[0],measured.position[1]-plan_->task.start[1])>.025 ||
       std::abs(std::remainder(measured.position[2]-plan_->task.start[2],2*M_PI))>.03){cancel("base drift during fixed-base retract/hold");return;}
  }
  if(report_.phase=="STOW_HOLD") {
    std::string reason;
    if(now-hold_begin_s_>5.){cancel("measured stow/stop hold confirmation timed out");return;}
    if(!scene_->valid(measured.position,measured.steer,measured.wheel_position,reason,measured.base_z,measured.roll,measured.pitch)){cancel("measured stow hold: "+reason);return;}
    ActuatorCommand command;command.plan_id=id_;command.model_signature=plan_->task.model_signature;command.map_revision=plan_->task.map_revision;command.arm=settings_.stow;
    const auto speed=plan_->task.speed_limits;
    const auto feedback=stationaryBaseFeedback(
        {plan_->task.start[0],plan_->task.start[1],plan_->task.start[2]},
        {measured.position[0],measured.position[1],measured.position[2]},
        speed[0]>0?std::min(speed[0],model_limits_.base_velocity):model_limits_.base_velocity,
        speed[1]>0?std::min(speed[1],model_limits_.base_yaw_rate):model_limits_.base_yaw_rate);
    command.base_velocity_reference=feedback.velocity;command.base_yaw_rate_reference=feedback.yaw_rate;
    const auto wheels=mm_model::inverse(feedback.velocity,0.,feedback.yaw_rate,model_limits_.wheel_positions,
        model_limits_.wheel_radius,model_limits_.wheel_velocity,measured.steer);
    command.steer=wheels.steer;command.wheel_velocity=wheels.speed;
    if(!actuator_->apply(command,reason)){cancel(reason);return;}
    bool ready=stopped(measured);for(int i=0;i<6;++i)ready=ready && std::abs(measured.position[i+3]-settings_.stow[i])<=settings_.stow_tolerance;
    if(!ready)hold_first_stamp_=-1.;
    else if(measured.stamp_ros_s>hold_last_stamp_) {if(hold_first_stamp_<0.)hold_first_stamp_=measured.stamp_ros_s;hold_last_stamp_=measured.stamp_ros_s;}
    if(ready && hold_first_stamp_>=0. && hold_last_stamp_-hold_first_stamp_>=settings_.hold_s) {
      if(!phase_executor_.prepare(std::make_shared<const Plan>(plan_->transit),id_,reason)){
        if(phase_executor_.preparationState()==PreparationState::AwaitingStop) {
          hold_first_stamp_=hold_last_stamp_=-1.;return;
        }
        cancel("stow-to-transit entry: "+reason);return;
      }
      enter("TRANSIT_ALIGNING");
    }
    return;
  }
  const bool retracting=report_.phase=="RETRACTING";
  if(!retracting)for(int i=0;i<6;++i)if(std::abs(measured.position[i+3]-settings_.stow[i])>settings_.stow_tolerance){cancel("measured arm left stow during transit");return;}
  phase_executor_.tick(environment_current);const auto &state=phase_executor_.report();
  report_.max_base_error_m=std::max(report_.max_base_error_m,state.max_base_error_m);report_.max_arm_error_rad=std::max(report_.max_arm_error_rad,state.max_arm_error_rad);
  if(state.started && !report_.started){report_.started=true;report_.start_ros_s=state.start_ros_s;}
  if(state.phase=="HOLD"){cancel(state.reason);return;}
  if(retracting && state.completed){report_.segments_completed=1;hold_begin_s_=now;enter("STOW_HOLD");return;}
  if(!retracting) {
    if(state.completed){report_.completed=report_.success=true;report_.segments_completed=2;report_.finish_ros_s=now;enter("COMPLETED");plan_.reset();}
    else {const std::string phase=state.phase=="ALIGNING"?"TRANSIT_ALIGNING":state.phase=="SETTLING"?"FINAL_CONFIRMING":"TRANSIT";if(report_.phase!=phase)enter(phase);}
  }
}
}
