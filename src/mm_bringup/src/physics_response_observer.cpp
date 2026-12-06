// SPDX-License-Identifier: GPL-3.0-or-later
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <zlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>

namespace gazebo {
// Passive snapshots at explicitly named Gazebo events. No command or service
// interface, and no assumptions about ROS publication or internal PID state.
class PhysicsResponseObserver final : public SystemPlugin {
  struct Snapshot {
    std::array<double,14> position{},velocity{},effort{};
    std::array<double,7> base_pose_xyzw{};
    std::array<double,6> base_world_twist{};
  };
  const std::array<std::string,14> names_{{
    "xarm6_joint1","xarm6_joint2","xarm6_joint3","xarm6_joint4","xarm6_joint5","xarm6_joint6",
    "joint_steer_fl","joint_steer_fr","joint_steer_rl","joint_steer_rr",
    "joint_wheel_fl","joint_wheel_fr","joint_wheel_rl","joint_wheel_rr"}};
  physics::WorldPtr world_;
  physics::ModelPtr model_;
  physics::LinkPtr base_;
  std::array<physics::JointPtr,14> joints_;
  event::ConnectionPtr before_,after_;
  std::mutex mutex_;
  gzFile file_{nullptr};
  Snapshot pre_;
  double stamp_{0.},last_stamp_{-1.},dt_{0.};
  std::uint64_t rows_{0},write_ns_{0},before_ns_{0};
  bool pending_{false},failed_{false};
  static std::uint64_t steadyNs(){
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  bool write(const std::string &text){
    if(!file_)return false;
    const auto begin=steadyNs();const auto line=text+'\n';
    const bool ok=line.size()<=static_cast<size_t>(std::numeric_limits<int>::max())&&
        gzwrite(file_,line.data(),static_cast<unsigned>(line.size()))==static_cast<int>(line.size());
    write_ns_+=steadyNs()-begin;
    if(!ok){failed_=true;gzerr<<"Physics response trace write failed\n";}
    return ok;
  }
  void fail(const std::string &reason){
    failed_=true;std::ostringstream out;out<<"{\"type\":\"error\",\"reason\":"<<std::quoted(reason)<<'}';
    write(out.str());gzerr<<"Physics response observer: "<<reason<<'\n';
  }
  template<class Values> static void array(std::ostream &out,const char *name,const Values &values){
    out<<std::quoted(name)<<":[";bool first=true;
    for(double value:values){if(!std::isfinite(value))throw std::runtime_error("nonfinite physics observation");
      if(!first)out<<',';
      out<<value;first=false;}
    out<<']';
  }
  static void snapshotJson(std::ostream &out,const Snapshot &s){
    out<<'{';array(out,"position",s.position);out<<',';array(out,"velocity",s.velocity);
    out<<',';array(out,"effort",s.effort);out<<',';array(out,"base_pose_xyzw",s.base_pose_xyzw);
    out<<',';array(out,"base_world_twist",s.base_world_twist);out<<'}';
  }
  Snapshot snapshot()const{
    Snapshot s;
    for(size_t j=0;j<joints_.size();++j){s.position[j]=joints_[j]->Position(0);
      s.velocity[j]=joints_[j]->GetVelocity(0);s.effort[j]=joints_[j]->GetForce(0);}
    const auto pose=base_->WorldPose();const auto linear=base_->WorldLinearVel(),angular=base_->WorldAngularVel();
    s.base_pose_xyzw={{pose.Pos().X(),pose.Pos().Y(),pose.Pos().Z(),pose.Rot().X(),pose.Rot().Y(),pose.Rot().Z(),pose.Rot().W()}};
    s.base_world_twist={{linear.X(),linear.Y(),linear.Z(),angular.X(),angular.Y(),angular.Z()}};
    return s;
  }
  bool bind(const common::UpdateInfo &info){
    if(!world_)world_=physics::get_world(info.worldName);
    if(!world_)return false;
    auto candidate=world_->ModelByName("rangermini");if(!candidate)return false;
    std::array<physics::JointPtr,14> joints;
    for(size_t j=0;j<names_.size();++j){joints[j]=candidate->GetJoint(names_[j]);if(!joints[j])return false;}
    auto base=candidate->GetLink("base_link");if(!base)return false;
    model_=candidate;joints_=std::move(joints);base_=base;
    std::ostringstream out;out<<std::setprecision(17)<<"{\"type\":\"model\",\"world\":"<<std::quoted(info.worldName)
      <<",\"model\":\"rangermini\",\"nominal_physics_step_s\":"<<world_->Physics()->GetMaxStepSize()<<'}';
    return write(out.str());
  }
  void beforePhysics(const common::UpdateInfo &info){
    std::lock_guard<std::mutex> lock(mutex_);if(failed_)return;
    try{
      if(!model_&&!bind(info))return;
      if(pending_)throw std::runtime_error("unpaired before-physics event");
      stamp_=info.simTime.Double();
      if(!std::isfinite(stamp_)||(last_stamp_>=0.&&stamp_<=last_stamp_))throw std::runtime_error("physics time did not advance");
      dt_=last_stamp_<0.?0.:stamp_-last_stamp_;pre_=snapshot();before_ns_=steadyNs();pending_=true;
    }catch(const std::exception &e){fail(e.what());}
  }
  void afterPhysics(){
    std::lock_guard<std::mutex> lock(mutex_);if(failed_||!pending_)return;
    try{
      if(world_->SimTime().Double()!=stamp_)throw std::runtime_error("physics event times differ");
      const auto post=snapshot();const auto after_ns=steadyNs();
      std::ostringstream out;out<<std::setprecision(17)<<"{\"type\":\"sample\",\"index\":"<<rows_
        <<",\"world_update_ros_s\":"<<stamp_<<",\"dt_s\":"<<dt_
        <<",\"before_steady_ns\":"<<before_ns_<<",\"after_steady_ns\":"<<after_ns
        <<",\"before_physics\":";snapshotJson(out,pre_);out<<",\"world_update_end\":";snapshotJson(out,post);out<<'}';
      if(write(out.str())){++rows_;last_stamp_=stamp_;}pending_=false;
    }catch(const std::exception &e){fail(e.what());}
  }
public:
  void Load(int,char **)override{
    const char *value=std::getenv("RISK_MM_PHYSICS_RESPONSE");
    if(!value||!std::filesystem::path(value).is_absolute())throw std::runtime_error("absolute physics trace path required");
    const int fd=::open(value,O_WRONLY|O_CREAT|O_EXCL,0644);
    if(fd<0)throw std::runtime_error("physics trace must be a new writable file");
    file_=gzdopen(fd,"wb1");if(!file_){::close(fd);throw std::runtime_error("cannot open compressed physics trace");}
    std::ostringstream out;out<<"{\"type\":\"header\",\"schema\":1,\"scope\":\"passive phase-labelled physics observations; no control interface\","
      <<"\"time_semantics\":\"world event cycle label, not simultaneous pre/post states\",\"joint_names\":[";
    for(size_t j=0;j<names_.size();++j){if(j)out<<',';out<<std::quoted(names_[j]);}out<<"]}";
    if(!write(out.str()))throw std::runtime_error("cannot write physics trace header");
    before_=event::Events::ConnectBeforePhysicsUpdate([this](const common::UpdateInfo &info){beforePhysics(info);});
    after_=event::Events::ConnectWorldUpdateEnd([this](){afterPhysics();});
  }
  ~PhysicsResponseObserver()override{
    before_.reset();after_.reset();std::lock_guard<std::mutex> lock(mutex_);
    if(file_){std::ostringstream out;out<<"{\"type\":\"footer\",\"status\":\""<<(failed_||pending_?"failed":"completed")
      <<"\",\"rows\":"<<rows_<<",\"observer_write_wall_ns\":"<<write_ns_<<'}';write(out.str());
      if(gzclose(file_)!=Z_OK)gzerr<<"Physics response trace close failed\n";
      file_=nullptr;}
  }
};
GZ_REGISTER_SYSTEM_PLUGIN(PhysicsResponseObserver)
} // namespace gazebo
