#include "risk_mm_runtime/collision_model.hpp"
#include "risk_mm_runtime/validation.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometric_shapes/shapes.h>
#include <yaml-cpp/yaml.h>
#include <tinyxml2.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>

namespace {
using Vector=Eigen::Matrix<double,6,1>;
template<int N> Eigen::Matrix<double,N,1> finite(const YAML::Node &n) {
  if(!n.IsSequence() || n.size()!=N)throw std::runtime_error("invalid observation vector");
  Eigen::Matrix<double,N,1> x;
  for(int i=0;i<N;++i)x[i]=n[i].as<double>();
  if(!x.allFinite())throw std::runtime_error("nonfinite observation vector");
  return x;
}
template<class Derived> YAML::Node node(const Eigen::MatrixBase<Derived> &x) {
  YAML::Node n;for(Eigen::Index i=0;i<x.size();++i)n.push_back(x.derived().coeff(i));return n;
}
bool boxHit(const Eigen::Vector3d &p,const Eigen::Vector3d &d,const Eigen::Vector3d &half,double length) {
  double lo=.05,hi=length-.005;
  for(int i=0;i<3;++i) {
    if(std::abs(d[i])<1e-12) {if(std::abs(p[i])>half[i])return false;continue;}
    double a=(-half[i]-p[i])/d[i],b=(half[i]-p[i])/d[i];if(a>b)std::swap(a,b);
    lo=std::max(lo,a);hi=std::min(hi,b);if(lo>hi)return false;
  }
  return hi>=lo;
}
bool triangleHit(const Eigen::Vector3d &p,const Eigen::Vector3d &d,const Eigen::Vector3d &a,
                 const Eigen::Vector3d &b,const Eigen::Vector3d &c,double length) {
  const Eigen::Vector3d e=b-a,f=c-a,h=d.cross(f);const double det=e.dot(h);
  if(std::abs(det)<1e-12)return false;
  const Eigen::Vector3d s=p-a;const double u=s.dot(h)/det;if(u<0. || u>1.)return false;
  const Eigen::Vector3d q=s.cross(e);const double v=d.dot(q)/det;if(v<0. || u+v>1.)return false;
  const double t=f.dot(q)/det;return t>.05 && t<length-.005;
}
bool shapeHit(const shapes::Shape &shape,const Eigen::Vector3d &p,const Eigen::Vector3d &d,double length) {
  if(shape.type==shapes::MESH) {
    const auto &m=static_cast<const shapes::Mesh &>(shape);
    for(unsigned i=0;i<m.triangle_count;++i) {
      Eigen::Vector3d v[3];for(int k=0;k<3;++k)v[k]=Eigen::Map<const Eigen::Vector3d>(m.vertices+3*m.triangles[3*i+k]);
      if(triangleHit(p,d,v[0],v[1],v[2],length))return true;
    }
  } else if(shape.type==shapes::BOX) {
    const auto &b=static_cast<const shapes::Box &>(shape);
    return boxHit(p,d,Eigen::Map<const Eigen::Vector3d>(b.size)/2.,length);
  } else if(shape.type==shapes::SPHERE) {
    const double radius=static_cast<const shapes::Sphere &>(shape).radius;
    const double b=p.dot(d),c=p.squaredNorm()-radius*radius,discriminant=b*b-c;
    if(discriminant>=0.)for(double t:{-b-std::sqrt(discriminant),-b+std::sqrt(discriminant)})
      if(t>.05 && t<length-.005)return true;
  } else if(shape.type==shapes::CYLINDER) {
    const auto &c=static_cast<const shapes::Cylinder &>(shape);
    const double a=d.head<2>().squaredNorm(),b=p.head<2>().dot(d.head<2>()),
                 f=p.head<2>().squaredNorm()-c.radius*c.radius,disc=b*b-a*f;
    if(a>1e-12 && disc>=0.)for(double t:{(-b-std::sqrt(disc))/a,(-b+std::sqrt(disc))/a})
      if(t>.05 && t<length-.005 && std::abs(p.z()+t*d.z())<=c.length/2.)return true;
    if(std::abs(d.z())>1e-12)for(double z:{-c.length/2.,c.length/2.}) {
      const double t=(z-p.z())/d.z();
      if(t>.05 && t<length-.005 && (p+t*d).head<2>().squaredNorm()<=c.radius*c.radius)return true;
    }
  } else throw std::runtime_error("unsupported robot shape in visibility check");
  return false;
}
class CameraGoal {
  risk_mm::WorldScene &world_;
  moveit::core::RobotModelPtr model_;
  moveit::core::RobotState state_;
  Eigen::Matrix<double,6,1> low_,high_;
  double horizontal_tangent_{0.},vertical_tangent_{0.};
 public:
  CameraGoal(risk_mm::WorldScene &world,const std::string &urdf,const std::string &srdf)
      :world_(world),model_(risk_mm::loadCollisionModel(urdf,srdf)),state_(model_) {
    state_.setToDefaultValues();
    if(!model_->hasLinkModel("head_camera_optical_frame"))throw std::runtime_error("camera optical frame missing");
    for(int j=0;j<6;++j) {
      const auto &b=model_->getVariableBounds("xarm6_joint"+std::to_string(j+1));
      low_[j]=b.min_position_+.02;high_[j]=b.max_position_-.02;
    }
    tinyxml2::XMLDocument xml;
    if(xml.LoadFile(urdf.c_str())!=tinyxml2::XML_SUCCESS)throw std::runtime_error("cannot read camera calibration");
    for(auto *g=xml.RootElement()->FirstChildElement("gazebo");g;g=g->NextSiblingElement("gazebo")) {
      if(!g->Attribute("reference") || std::string(g->Attribute("reference"))!="head_camera_link")continue;
      auto *sensor=g->FirstChildElement("sensor");auto *c=sensor?sensor->FirstChildElement("camera"):nullptr;
      if(!c)continue;
      const double fov=c->FirstChildElement("horizontal_fov")->DoubleText();
      const auto *im=c->FirstChildElement("image");
      const int width=im->FirstChildElement("width")->IntText(),height=im->FirstChildElement("height")->IntText();
      if(!std::isfinite(fov) || fov<=0. || fov>=M_PI || width<=0 || height<=0 ||
         std::abs(c->FirstChildElement("clip")->FirstChildElement("near")->DoubleText()-.05)>1e-8)
        throw std::runtime_error("unsupported camera calibration");
      horizontal_tangent_=std::tan(fov/2.);vertical_tangent_=horizontal_tangent_*height/width;
    }
    if(horizontal_tangent_<=0.)throw std::runtime_error("head camera calibration missing");
  }
  bool inView(const Eigen::Vector3d &p) const {
    return p.z()>.05 && std::abs(p.x())<=p.z()*horizontal_tangent_ && std::abs(p.y())<=p.z()*vertical_tangent_;
  }
  Eigen::Isometry3d pose(const Eigen::Vector3d &base,const Vector &arm,double z=0.,double roll=0.,double pitch=0.) {
    std::array<double,9> p{};for(int i=0;i<3;++i)p[i]=base[i];for(int i=0;i<6;++i)p[i+3]=arm[i];
    std::string reason;if(!risk_mm::setCollisionState(state_,p,{},{},reason,z,roll,pitch))throw std::runtime_error(reason);
    return state_.getGlobalLinkTransform("head_camera_optical_frame");
  }
  Vector solve(const Eigen::Vector3d &base,const Eigen::Vector3d &position,
               const Eigen::Vector3d &direction,Vector arm) {
    const Vector reference=arm;
    arm=arm.cwiseMax(low_).cwiseMin(high_);
    double damping=1e-3;
    auto residual=[&](const Vector &q) {
      const auto t=pose(base,q);Vector e;e.head<3>()=(t.translation()-position)*3.;
      e.tail<3>()=t.linear().col(2)-direction;return e;
    };
    for(int iteration=0;iteration<220;++iteration) {
      const Vector error=residual(arm);if(error.norm()<1e-5)break;
      Eigen::Matrix<double,6,6> jac;
      for(int j=0;j<6;++j) {Vector q=arm;q[j]+=1e-5;jac.col(j)=(residual(q)-error)/1e-5;}
      Vector step=-(jac.transpose()*jac+damping*Eigen::Matrix<double,6,6>::Identity()).ldlt().solve(jac.transpose()*error);
      if(!step.allFinite())break;
      if(step.norm()>.3)step*=.3/step.norm();
      const Vector q=(arm+step).cwiseMax(low_).cwiseMin(high_);
      if(residual(q).squaredNorm()<error.squaredNorm()) {arm=q;damping=std::max(1e-7,damping*.6);}
      else damping=std::min(1e5,damping*4.);
    }
    for(int j=0;j<6;++j) {
      double best=arm[j];
      for(int turns=-2;turns<=2;++turns) {
        const double trial=arm[j]+turns*2.*M_PI;
        if(trial>=low_[j] && trial<=high_[j] && std::abs(trial-reference[j])<std::abs(best-reference[j]))best=trial;
      }
      arm[j]=best;
    }
    return arm;
  }
  bool visible(const Eigen::Isometry3d &camera,const Eigen::Vector3d &target,std::string &reason) {
    const Eigen::Vector3d delta=target-camera.translation();const double length=delta.norm();
    if(length<=.055){reason="target inside camera near clip";return false;}
    const auto direction=delta/length;
    for(const auto &box:world_.boxes())
      if(boxHit(camera.translation()-box.center,direction,box.size/2.,length)) {
        reason="external occlusion by "+box.name;return false;
      }
    // Test the physical robot meshes as well; a clear environment ray alone
    // cannot establish that the camera sees past its own arm and housing.
    for(const auto *link:model_->getLinkModelsWithCollisionGeometry()) {
      const auto &shapes=link->getShapes();
      for(size_t k=0;k<shapes.size();++k) {
        const auto inv=state_.getCollisionBodyTransform(link,k).inverse();
        if(shapeHit(*shapes[k],inv*camera.translation(),inv.linear()*direction,length)) {
          reason="robot occlusion by "+link->getName();return false;
        }
      }
    }
    reason.clear();return true;
  }
  bool observe(const YAML::Node &task,const Eigen::Isometry3d &pose,YAML::Node &row,std::string &why) {
    const auto target=finite<3>(task["target"]),normal0=finite<3>(task["normal"]);
    if(normal0.norm()<1e-6)throw std::runtime_error("zero observation normal");
    const Eigen::Vector3d normal=normal0.normalized(),delta=pose.translation()-target;
    const double range=delta.norm(),distance=task["standoff_m"].as<double>();
    const double tolerance=task["standoff_tolerance_m"]?task["standoff_tolerance_m"].as<double>():.06;
    const double limit=task["incidence_max_rad"]?task["incidence_max_rad"].as<double>():.20;
    const double half=task["patch_half_size_m"]?task["patch_half_size_m"].as<double>():.05;
    if(!std::isfinite(distance) || distance<.15 || distance>2. || !std::isfinite(tolerance) || tolerance<0. ||
       !std::isfinite(limit) || limit<0. || limit>M_PI/2. || !std::isfinite(half) || half<=0. || half>.25)
      throw std::runtime_error("invalid observation bounds");
    const double incidence=std::acos(std::clamp(delta.normalized().dot(normal),-1.,1.));
    row["range_m"]=range;row["incidence_rad"]=incidence;
    if(range<=.055 || std::abs(range-distance)>tolerance || incidence>limit) {why="viewing range or incidence exceeds task bounds";return false;}
    if(!inView(pose.inverse()*target)){why="target centre outside camera field of view";return false;}
    if(!visible(pose,target,why))return false;
    Eigen::Vector3d u=normal.cross(Eigen::Vector3d::UnitZ());if(u.norm()<1e-6)u=Eigen::Vector3d::UnitX();u.normalize();
    const Eigen::Vector3d v=normal.cross(u).normalized();
    for(double a:{-half,half})for(double b:{-half,half}) {
      const Eigen::Vector3d point=target+a*u+b*v;
      if(!inView(pose.inverse()*point)){why="target patch outside camera field of view";return false;}
      if(!visible(pose,point,why))return false;
    }
    why.clear();return true;
  }

};
}
// Offline camera-target compilation. Its output is a task goal, never a motion
// command or an ARM_FIRST posture library; every resulting path needs planning.
int main(int argc,char **argv) {
  if(argc!=3){std::cerr<<"usage: observation_goal_probe input.yaml report.yaml\n";return 2;}
  rclcpp::init(argc,argv);YAML::Node report;report["status"]="failed";int result=1;
  report["scope"]="offline URDF camera IK, sampled target visibility and complete mesh state checks; no path or execution claim";
  try {
    const auto input=YAML::LoadFile(argv[1]);report["spec_sha256"]=risk_mm::content_sha256(argv[1]);
    const auto urdf=input["robot_urdf_file"].as<std::string>(),srdf=input["robot_srdf_file"].as<std::string>();
    risk_mm::WorldScene world(input["world_file"].as<std::string>(),input["world_metadata_file"].as<std::string>());
    CameraGoal camera(world,urdf,srdf);risk_mm::MeshScene scene(world,urdf,srdf,.01);
    report["world_sha256"]=world.signature();report["urdf_sha256"]=risk_mm::content_sha256(urdf);
    Vector seed=finite<6>(input["seed_arm"]);size_t solved=0;
    if(input["equipment_queries"])for(const auto &query:input["equipment_queries"]) {
      YAML::Node row;row["id"]=query["id"];
      const auto distance=world.equipmentDistance(finite<3>(query["point"]),query["radius"].as<double>());
      row["known"]=bool(distance);if(distance)row["distance_m"]=*distance;
      report["equipment_queries"].push_back(row);
    }
    if(input["probes"])for(const auto &probe:input["probes"]) {
      const auto base=finite<3>(probe["base_model"]);const auto arm=finite<6>(probe["arm"]);
      const auto pose=camera.pose(base,arm);YAML::Node row;row["id"]=probe["id"];
      row["camera_position"]=node(pose.translation());row["optical_z"]=node(pose.linear().col(2));
      std::array<double,9> p{};for(int j=0;j<3;++j)p[j]=base[j];for(int j=0;j<6;++j)p[j+3]=arm[j];
      std::string why;row["mesh_valid"]=scene.valid(p,{},{},why);row["reason"]=why;report["probes"].push_back(row);
    }
    if(input["observations"])for(const auto &task:input["observations"]) {
      YAML::Node row;row["id"]=task["id"];const auto target=finite<3>(task["target"]),normal0=finite<3>(task["normal"]);
      if(normal0.norm()<1e-6)throw std::runtime_error("zero target normal");
      const Eigen::Vector3d normal=normal0.normalized();
      const double distance=task["standoff_m"].as<double>();
      if(!std::isfinite(distance) || distance<.15 || distance>2.)throw std::runtime_error("invalid observation standoff");
      const auto nominal=finite<3>(task["base_control"]);
      const Eigen::Vector2d extent=task["base_region_half_width_m"]?finite<2>(task["base_region_half_width_m"]):Eigen::Vector2d::Zero();
      const double heading_range=task["heading_tolerance_rad"]?task["heading_tolerance_rad"].as<double>():0.;
      if((extent.array()<0.).any() || (extent.array()>.3).any() || !std::isfinite(heading_range) || heading_range<0. || heading_range>.2)
        throw std::runtime_error("invalid observation base region");
      Eigen::Vector3d tangent=normal.cross(Eigen::Vector3d::UnitZ());if(tangent.norm()<1e-6)tangent=Eigen::Vector3d::UnitX();tangent.normalize();
      const Eigen::Vector3d vertical=normal.cross(tangent).normalized();
      const auto begin=std::chrono::steady_clock::now();bool accepted=false;std::string why="IK goal not reached";
      YAML::Node candidates;
      for(int attempt=0;attempt<64;++attempt) {
        Eigen::Vector3d base=nominal;
        if(attempt) {base[0]+=extent[0]*std::sin(attempt*2.39996322973);base[1]+=extent[1]*std::cos(attempt*2.39996322973);
          base[2]+=heading_range*std::sin(attempt*1.41421356237);}
        Eigen::Vector3d model_base=base;model_base[2]=std::remainder(base[2]-M_PI,2*M_PI);
        const double trial_distance=distance+(attempt?.04*std::sin(attempt*1.73205080757):0.);
        const Eigen::Vector3d desired_position=target+trial_distance*normal+
          (attempt?.08*std::sin(attempt*.754877666):0.)*tangent+(attempt?.05*std::cos(attempt*.56984029):0.)*vertical;
        const Eigen::Vector3d desired_direction=(target-desired_position).normalized();
        Vector proposal=seed;
        if(attempt)for(int j=0;j<6;++j)proposal[j]+=.55*std::sin((attempt+1)*(j+1)*1.61803398875);
        const Vector q=camera.solve(model_base,desired_position,desired_direction,proposal);
        const auto pose=camera.pose(model_base,q);
        const double position_error=(pose.translation()-desired_position).norm();
        const double angle_error=std::acos(std::clamp(pose.linear().col(2).dot(desired_direction),-1.,1.));
        row["position_error_m"]=position_error;row["axis_error_rad"]=angle_error;
        row["camera_position"]=node(pose.translation());row["optical_z"]=node(pose.linear().col(2));row["arm"]=node(q);row["attempts"]=attempt+1;
        if(position_error>.012 || angle_error>.035)continue;
        std::array<double,9> p{};for(int j=0;j<3;++j)p[j]=model_base[j];for(int j=0;j<6;++j)p[j+3]=q[j];
        if(!scene.valid(p,{},{},why) || !camera.observe(task,pose,row,why))continue;
        YAML::Node candidate=YAML::Clone(row);candidate["base_control"]=node(base);candidate["valid"]=true;candidate["reason"]="";
        candidate["standoff_m"]=(pose.translation()-target).norm();candidates.push_back(candidate);
        accepted=true;why.clear();
      }
      if(accepted){row=YAML::Clone(candidates[0]);++solved;}
      row["candidates"]=candidates;row["valid"]=accepted;row["reason"]=accepted?"":why;row["target"]=node(target);
      row["normal"]=node(normal);row["standoff_m"]=distance;row["wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
      report["observations"].push_back(row);
    }
    if(input["evaluations"])for(const auto &sample:input["evaluations"]) {
      const auto base=finite<3>(sample["base_model"]);const auto arm=finite<6>(sample["arm"]);
      const Eigen::Vector3d attitude=sample["root_height_roll_pitch"]?finite<3>(sample["root_height_roll_pitch"]):Eigen::Vector3d::Zero();
      const auto pose=camera.pose(base,arm,attitude[0],attitude[1],attitude[2]);YAML::Node row;
      row["id"]=sample["id"];row["observation_id"]=sample["observation_id"];
      row["camera_position"]=node(pose.translation());row["optical_z"]=node(pose.linear().col(2));
      const auto task=sample["task"];const auto nominal=finite<3>(task["base_control"]);
      const auto extent=finite<2>(task["base_region_half_width_m"]);
      std::string why;bool valid=std::abs(base[0]-nominal[0])<=extent[0]+.02 && std::abs(base[1]-nominal[1])<=extent[1]+.02 &&
        std::abs(std::remainder(base[2]+M_PI-nominal[2],2*M_PI))<=task["heading_tolerance_rad"].as<double>()+.02;
      if(!valid)why="outside declared base viewing region plus 0.02 tracking tolerance";
      std::array<double,9> p{};for(int j=0;j<3;++j)p[j]=base[j];for(int j=0;j<6;++j)p[j+3]=arm[j];
      std::array<double,4> steer{},wheels{};
      if(sample["steer"]){const auto q=finite<4>(sample["steer"]);std::copy(q.data(),q.data()+4,steer.begin());}
      if(sample["wheels"]){const auto q=finite<4>(sample["wheels"]);std::copy(q.data(),q.data()+4,wheels.begin());}
      valid=valid && scene.valid(p,steer,wheels,why,attitude[0],attitude[1],attitude[2]) && camera.observe(task,pose,row,why);
      row["valid"]=valid;row["reason"]=why;report["evaluations"].push_back(row);
    }
    report["solved"]=solved;report["status"]="completed";result=0;
  } catch(const std::exception &e){report["reason"]=e.what();}
  std::ofstream out(argv[2]);out<<report<<'\n';if(!out)result=1;
  rclcpp::shutdown();return result;
}
