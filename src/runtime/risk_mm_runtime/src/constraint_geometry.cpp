#include "risk_mm_runtime/constraint_geometry.hpp"
#include "risk_mm_runtime/collision_model.hpp"
#include <geometric_shapes/shapes.h>
#include <openssl/sha.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

namespace risk_mm {
namespace {
double separation(const PosedEnvelope &a,const PosedEnvelope &b) {
  const auto ra=a.world_from_box.linear(),rb=b.world_from_box.linear();
  const Eigen::Vector3d delta=b.world_from_box.translation()-a.world_from_box.translation();
  double lower=-std::numeric_limits<double>::infinity();
  auto project=[&](Eigen::Vector3d axis) {
    const double norm=axis.norm();if(norm<1e-12)return;
    axis/=norm;
    const double radius_a=(ra.transpose()*axis).cwiseAbs().dot(a.half_size);
    const double radius_b=(rb.transpose()*axis).cwiseAbs().dot(b.half_size);
    lower=std::max(lower,std::abs(axis.dot(delta))-radius_a-radius_b);
  };
  for(int i=0;i<3;++i){project(ra.col(i));project(rb.col(i));}
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)project(ra.col(i).cross(rb.col(j)));
  if(!std::isfinite(lower))throw std::runtime_error("Nonfinite box separation lower bound");
  return lower;
}
std::string digest(const std::string &text) {
  unsigned char data[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(text.data()),text.size(),data);
  std::ostringstream out;out<<std::hex<<std::setfill('0');
  for(auto value:data)out<<std::setw(2)<<static_cast<unsigned>(value);
  return out.str();
}
}
class ConstraintGeometry::Implementation {
 public:
  moveit::core::RobotModelPtr model;
  moveit::core::RobotState state;
  std::vector<CollisionEnvelope> envelopes;
  std::vector<PosedEnvelope> obstacles;
  std::array<double,6> bounds;
  double floor;
  std::string signature;
  Implementation(const WorldScene &world,const std::string &urdf,const std::string &srdf)
    :model(loadCollisionModel(urdf,srdf)),state(model),bounds(world.bounds()),floor(world.floorHeight()) {
    state.setToDefaultValues();
    std::ostringstream identity;identity<<std::setprecision(17)<<content_sha256(urdf)<<content_sha256(srdf);
    for(const auto *link:model->getLinkModelsWithCollisionGeometry()) {
      const auto &geometries=link->getShapes();const auto &origins=link->getCollisionOriginTransforms();
      if(geometries.size()!=origins.size())throw std::runtime_error("Incomplete collision origins");
      for(size_t i=0;i<geometries.size();++i) {
        if(geometries[i]->type!=shapes::MESH)throw std::runtime_error("Unsupported current robot collision geometry");
        const auto &mesh=static_cast<const shapes::Mesh &>(*geometries[i]);
        if(mesh.vertex_count==0)throw std::runtime_error("Empty collision mesh");
        Eigen::Vector3d low=Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),high=-low;
        for(unsigned j=0;j<mesh.vertex_count;++j) {
          const Eigen::Vector3d point=Eigen::Map<const Eigen::Vector3d>(mesh.vertices+3*j);
          if(!point.allFinite())throw std::runtime_error("Nonfinite collision mesh vertex");
          low=low.cwiseMin(point);high=high.cwiseMax(point);
        }
        if((high.array()<=low.array()).any())throw std::runtime_error("Degenerate collision mesh bounds");
        CollisionEnvelope box;box.id=link->getName()+"/"+std::to_string(i);box.link=link->getName();
        box.link_from_box=origins[i]*Eigen::Translation3d((low+high)/2.);box.half_size=(high-low)/2.;
        const auto &supports=supportContactLinks();
        box.support_contact=std::find(supports.begin(),supports.end(),box.link)!=supports.end();
        identity<<box.id<<box.link_from_box.matrix()<<box.half_size;
        envelopes.push_back(std::move(box));
      }
    }
    if(envelopes.empty())throw std::runtime_error("Missing robot collision envelopes");
    identity<<"|world|"<<world.signature()<<"|floor|"<<floor;
    for(double bound:bounds)identity<<'|'<<bound;
    for(const auto &box:world.boxes()) {
      PosedEnvelope obstacle;obstacle.id=box.name;obstacle.world_from_box=Eigen::Isometry3d::Identity();
      obstacle.world_from_box.translation()=box.center;obstacle.half_size=box.size/2.;obstacles.push_back(obstacle);
      identity<<'|'<<box.name<<'|'<<box.center<<'|'<<box.size;
    }
    signature="environment_geometry_v1:"+digest(identity.str());
  }
};
ConstraintGeometry::ConstraintGeometry(const WorldScene &world,const std::string &urdf,const std::string &srdf)
  :impl_(std::make_unique<Implementation>(world,urdf,srdf)) {}
ConstraintGeometry::~ConstraintGeometry()=default;
const std::vector<CollisionEnvelope> &ConstraintGeometry::envelopes() const{return impl_->envelopes;}
const std::string &ConstraintGeometry::signature() const{return impl_->signature;}
EnvironmentGeometryReport ConstraintGeometry::evaluate(const MeshState &sample,double required,double scale,
                                                       double guard,double z,double roll,double pitch) {
  const auto start=std::chrono::steady_clock::now();
  if(!std::isfinite(required)||required<0 || !std::isfinite(scale)||scale<=0 || !std::isfinite(guard)||guard<=0)
    throw std::invalid_argument("Invalid geometric margin, scale or numerical guard");
  std::string reason;
  if(!setCollisionState(impl_->state,sample.position,sample.steer,sample.wheels,reason,z,roll,pitch))
    throw std::invalid_argument(reason);
  if(!impl_->state.satisfiesBounds())throw std::invalid_argument("URDF joint bound violation");
  EnvironmentGeometryReport result;result.minimum_margin_m=std::numeric_limits<double>::infinity();
  auto append=[&](const std::string &part,const std::string &other,const std::string &kind,double lower,double clearance) {
    const double margin=lower-guard-clearance;
    if(!std::isfinite(margin)||!std::isfinite(margin/scale))throw std::runtime_error("Nonfinite environment constraint");
    result.constraints.push_back({part,other,kind,lower-guard,clearance,margin,margin/scale});
    result.minimum_margin_m=std::min(result.minimum_margin_m,margin);
  };
  for(const auto &local:impl_->envelopes) {
    PosedEnvelope box;box.id=local.id;box.link=local.link;box.half_size=local.half_size;
    box.world_from_box=impl_->state.getGlobalLinkTransform(local.link)*local.link_from_box;
    result.boxes.push_back(box);
    double closest=std::numeric_limits<double>::infinity();std::string limiting;
    for(const auto &obstacle:impl_->obstacles) {
      const double lower=separation(box,obstacle);
      if(lower<closest){closest=lower;limiting=obstacle.id;}
    }
    append(box.id,limiting,"obstacle",closest,required);
    const Eigen::Vector3d extent=box.world_from_box.linear().cwiseAbs()*box.half_size;
    const Eigen::Vector3d low=box.world_from_box.translation()-extent,high=box.world_from_box.translation()+extent;
    const auto &b=impl_->bounds;
    double boundary=std::min({low.x()-b[0],b[1]-high.x(),low.y()-b[2],b[3]-high.y(),b[5]-high.z()});
    if(!local.support_contact || b[4]>impl_->floor+guard)boundary=std::min(boundary,low.z()-b[4]);
    append(box.id,"known_map_bounds","map_boundary",boundary,0.);
    if(!local.support_contact)append(box.id,"support_plane","ground",low.z()-impl_->floor,required);
  }
  result.environment_confirmed=result.minimum_margin_m>=0.;
  result.wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  return result;
}
EnvironmentGeometryReport ConstraintGeometry::evaluateBox(const MeshState &sample,const GeometryStateBox &box,
                                                          double required,double scale,double guard,double z,double roll,double pitch) {
  const auto start=std::chrono::steady_clock::now();
  auto validWidth=[](double value) {
    if(!std::isfinite(value)||value<0)throw std::invalid_argument("State half widths must be finite and nonnegative");
  };
  for(double v:box.position_half_width)validWidth(v);
  for(double v:box.steer_half_width)validWidth(v);
  for(double v:box.wheel_half_width)validWidth(v);
  for(double v:{box.z_half_width,box.roll_half_width,box.pitch_half_width})validWidth(v);
  auto result=evaluate(sample,required,scale,guard,z,roll,pitch);
  std::map<std::string,double> widths;
  auto jointWidth=[&](const std::string &name,double center,double width) {
    const auto &bounds=impl_->model->getVariableBounds(name);
    if(bounds.position_bounded_ && (center-width<bounds.min_position_ || center+width>bounds.max_position_))
      throw std::invalid_argument("State box exceeds joint position bounds: "+name);
    widths[name]=width;
  };
  for(size_t i=0;i<6;++i)jointWidth("xarm6_joint"+std::to_string(i+1),sample.position[i+3],box.position_half_width[i+3]);
  const std::array<std::string,4> names{"fl","fr","rl","rr"};
  for(size_t i=0;i<4;++i) {
    jointWidth("joint_steer_"+names[i],sample.steer[i],box.steer_half_width[i]);
    jointWidth("joint_wheel_"+names[i],sample.wheels[i],box.wheel_half_width[i]);
  }
  auto chord=[](double radius,double half_width) {return 2.*radius*std::sin(std::min(half_width,M_PI)/2.);};
  std::map<std::string,double> motion;
  for(const auto &part:impl_->envelopes) {
    double radius=part.link_from_box.translation().norm()+part.half_size.norm();
    double displacement=std::hypot(std::hypot(box.position_half_width[0],box.position_half_width[1]),box.z_half_width);
    const auto *link=impl_->model->getLinkModel(part.link);
    while(link->getName()!="base_link") {
      const auto *joint=link->getParentJointModel();
      if(joint->getType()==moveit::core::JointModel::REVOLUTE)displacement+=chord(radius,widths.at(joint->getName()));
      else if(joint->getType()!=moveit::core::JointModel::FIXED)throw std::runtime_error("Unsupported uncertain kinematic joint");
      radius+=link->getJointOriginTransform().translation().norm();
      link=joint->getParentLinkModel();
      if(!link)throw std::runtime_error("Incomplete uncertain kinematic chain");
    }
    displacement+=chord(radius,box.position_half_width[2])+chord(radius,box.roll_half_width)+chord(radius,box.pitch_half_width);
    if(!std::isfinite(displacement))throw std::runtime_error("Nonfinite geometry displacement bound");
    motion[part.id]=displacement;
  }
  result.minimum_margin_m=std::numeric_limits<double>::infinity();
  for(auto &constraint:result.constraints) {
    constraint.uncertainty_m=motion.at(constraint.part);
    constraint.lower_m-=constraint.uncertainty_m;constraint.margin_m-=constraint.uncertainty_m;
    constraint.normalized_margin=constraint.margin_m/scale;
    if(!std::isfinite(constraint.normalized_margin))throw std::runtime_error("Nonfinite tightened geometry margin");
    result.minimum_margin_m=std::min(result.minimum_margin_m,constraint.margin_m);
  }
  result.state_box_applied=true;result.environment_confirmed=result.minimum_margin_m>=0.;
  result.wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  return result;
}
}
