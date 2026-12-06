#include "mm_bringup/sim_control.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace {
void require(bool value,const char *why){if(!value)throw std::runtime_error(why);}
class GuardActuator final : public risk_mm::ActuatorPort {
 public:
  risk_mm::RobotFeedback state;
  int reservations{0};
  double rosTime() const override{return 1.;}
  risk_mm::RobotFeedback feedback() const override{return state;}
  bool reserve(const std::string &,const std::string &,unsigned long,std::string &) override{++reservations;return true;}
  bool apply(const risk_mm::ActuatorCommand &,std::string &) override{return false;}
  void hold(const std::string &) override{}
};
class StationaryTrajectory final : public risk_mm::Trajectory {
 public:
  double duration() const override{return .02;}
  std::vector<double> boundaries() const override{return {0.,.02};}
  risk_mm::TrajectoryState evaluate(double) const override{return {};}
};
void preparationChecks(){
  auto actuator=std::make_shared<GuardActuator>();actuator->state.valid=true;actuator->state.model_signature="guard_fixture";
  auto plan=std::make_shared<risk_mm::Plan>();plan->mode="arm_first_base";plan->task.model_signature="guard_fixture";plan->task.map_revision=1;
  plan->trajectory=std::make_shared<StationaryTrajectory>();
  risk_mm::CoupledExecutor executor(actuator,nullptr,risk_mm::ValidationLimits{},risk_mm::ExecutionLimits{});
  std::string reason;
  actuator->state.valid=false;
  require(!executor.prepare(plan,"guard",reason) && executor.preparationState()==risk_mm::PreparationState::Rejected,"invalid feedback was classified as waiting");
  actuator->state.valid=true;actuator->state.velocity[8]=.04;
  require(!executor.prepare(plan,"guard",reason) && executor.preparationState()==risk_mm::PreparationState::AwaitingStop && actuator->reservations==0,"moving feedback bypassed stop or lost waiting classification");
  actuator->state.velocity[8]=0.;
  require(executor.prepare(plan,"guard",reason) && executor.preparationState()==risk_mm::PreparationState::Ready && actuator->reservations==1,"measured stop did not permit preparation");
}
}
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try {
    preparationChecks();
    auto peer=std::make_shared<rclcpp::Node>("actuator_dispatch_probe");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(peer);
    auto spin=[&](double seconds){
      const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
      while(std::chrono::steady_clock::now()<end){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    };
    spin(1.);
    require(peer->count_publishers("/joint_states")==0 && peer->count_publishers("/clock")==0,
            "test domain already has plant or clock publishers");
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides({rclcpp::Parameter("use_sim_time",true),
      rclcpp::Parameter("validation.arm_velocity",2.),rclcpp::Parameter("validation.steer_rate",1.8),
      rclcpp::Parameter("validation.wheel_velocity",10.),rclcpp::Parameter("validation.wheel_acceleration",5.)});
    auto control=risk_mm::make_sim_control(options,"dispatch_fixture");executor.add_node(control.node);
    auto clock=peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock",10);
    auto joints=peer->create_publisher<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS());
    auto odom=peer->create_publisher<nav_msgs::msg::Odometry>("/ground_truth/odom",rclcpp::SensorDataQoS());
    std::vector<double> arm,steer,wheels;
    using Array=std_msgs::msg::Float64MultiArray;
    auto a=peer->create_subscription<Array>("/arm_position_controller/commands",10,[&](Array::SharedPtr m){arm=m->data;});
    auto s=peer->create_subscription<Array>("/steer_position_controller/commands",10,[&](Array::SharedPtr m){steer=m->data;});
    auto w=peer->create_subscription<Array>("/wheel_velocity_controller/commands",10,[&](Array::SharedPtr m){wheels=m->data;});
    const auto robot=YAML::LoadFile(ament_index_cpp::get_package_share_directory("mm_bringup")+"/config/robot.yaml");
    const auto drive=YAML::LoadFile(ament_index_cpp::get_package_share_directory("mm_bringup")+"/config/manual_control.yaml");
    const double first_dt=1./drive["rate_hz"].as<double>();
    const auto initial=robot["display_arm"].as<std::vector<double>>();
    auto step=[&](double time,bool feedback=true,double arm_velocity=0.){
      const builtin_interfaces::msg::Time stamp=rclcpp::Time(static_cast<int64_t>(std::llround(time*1e9)),RCL_ROS_TIME);
      rosgraph_msgs::msg::Clock c;c.clock=stamp;clock->publish(c);spin(.04);
      if(feedback){
        sensor_msgs::msg::JointState j;j.header.stamp=stamp;
        for(int i=0;i<6;++i){j.name.push_back("xarm6_joint"+std::to_string(i+1));j.position.push_back(initial[i]);}
        for(auto prefix:{"joint_steer_","joint_wheel_"})for(auto suffix:{"fl","fr","rl","rr"}){j.name.push_back(std::string(prefix)+suffix);j.position.push_back(0.);}
        j.velocity.resize(14,0.);j.velocity[4]=arm_velocity;joints->publish(j);
        nav_msgs::msg::Odometry o;o.header.stamp=stamp;o.header.frame_id="world";o.child_frame_id="base_link";o.pose.pose.orientation.w=1.;odom->publish(o);
      }
      spin(.08);
    };
    spin(1.);step(.98);step(1.);step(1.02);
    std::string reason;require(control.actuator->feedback().valid,"synthetic feedback did not become ready");
    require(control.actuator->reserve("probe_1","dispatch_fixture",1,reason),reason.c_str());
    risk_mm::ActuatorCommand command;command.plan_id="probe_1";command.model_signature="dispatch_fixture";command.map_revision=1;
    std::copy(initial.begin(),initial.end(),command.arm.begin());command.arm[0]+=.5;command.steer.fill(.5);command.wheel_velocity.fill(5.);
    require(control.actuator->apply(command,reason),reason.c_str());spin(.15);
    require(arm.size()==6 && steer.size()==4 && wheels.size()==4,"automatic outputs absent without another clock tick");
    require(std::abs(arm[0]-initial[0]-2.*first_dt)<1e-9 && std::abs(steer[0]-1.8*first_dt)<1e-9 && std::abs(wheels[0]-5.*first_dt)<1e-9,"first-call rate limits changed");
    require(control.actuator->apply(command,reason),reason.c_str());spin(.10);
    require(std::abs(arm[0]-initial[0]-2.*first_dt)<1e-9 && std::abs(wheels[0]-5.*first_dt)<1e-9,"same ROS instant spent rate-limit time twice");
    step(1.04);require(control.actuator->apply(command,reason),reason.c_str());spin(.10);
    require(std::abs(arm[0]-initial[0]-2.*(first_dt+.02))<1e-9 && std::abs(wheels[0]-5.*(first_dt+.02))<1e-9,"elapsed ROS time did not bound next command");
    step(1.70,false);
    require(std::abs(wheels[0])<1e-12,"stale feedback did not publish zero wheels");
    require(!control.actuator->apply(command,reason),"stale feedback accepted automatic command");
    control.actuator->hold("fixture reset");step(1.72);step(1.74);
    require(control.actuator->reserve("probe_2","dispatch_fixture",1,reason),reason.c_str());command.plan_id="probe_2";
    const double before=arm[0];std::copy(arm.begin(),arm.end(),command.arm.begin());command.arm[0]+=.001;
    require(control.actuator->apply(command,reason),reason.c_str());spin(.10);
    require(std::abs(arm[0]-before-.001*-std::expm1(-first_dt/drive["automatic_arm_filter_time_s"].as<double>()))<1e-10,"causal arm smoothing incorrect");
    step(1.94);
    require(!control.actuator->feedback().owner_fault.empty() && std::abs(wheels[0])<1e-12,"command watchdog failed");
    require(!control.actuator->apply(command,reason),"faulted ownership accepted automatic command");
    control.actuator->hold("velocity guard reset");step(1.96);step(1.98);
    require(control.actuator->reserve("probe_3","dispatch_fixture",1,reason),reason.c_str());command.plan_id="probe_3";
    require(control.actuator->apply(command,reason),reason.c_str());step(2.00,true,3.2);
    require(!control.actuator->apply(command,reason),"measured URDF overspeed accepted automatic command");spin(.08);
    require(!control.actuator->feedback().owner_fault.empty() && std::abs(wheels[0])<1e-12,"measured URDF overspeed did not zero wheels and fault ownership");
    control.actuator->hold("fixture complete");
    std::cout<<"{\"status\":\"passed\",\"checks\":[\"invalid_feedback_rejected\",\"moving_feedback_waits_without_reservation\",\"stopped_feedback_ready\",\"immediate_dispatch\",\"first_rate_caps\",\"same_stamp_budget\",\"elapsed_ros_budget\",\"causal_arm_smoothing\",\"stale_feedback_zero\",\"stale_command_rejected\",\"watchdog_zero\",\"faulted_command_rejected\",\"measured_overspeed_rejected\",\"overspeed_fault_zero\"]}\n";
    executor.remove_node(control.node);executor.remove_node(peer);rclcpp::shutdown();return 0;
  } catch(const std::exception &e){std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1;}
}
