#include "risk_mm_runtime/validation.hpp"
#include "risk_mm_runtime/constraint_geometry.hpp"
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>
#include <mm_model/wheel_kinematics.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>

namespace {
template<class Derived> YAML::Node matrixNode(const Eigen::MatrixBase<Derived> &matrix) {
  YAML::Node node;
  for(Eigen::Index r=0;r<matrix.rows();++r)for(Eigen::Index c=0;c<matrix.cols();++c)
    node.push_back(matrix(r,c));
  return node;
}
template<size_t N> std::array<double,N> finiteArray(const YAML::Node &node) {
  if(!node.IsSequence() || node.size()!=N)throw std::runtime_error("invalid state vector dimension");
  std::array<double,N> out;
  for(size_t i=0;i<N;++i) {
    out[i]=node[i].as<double>();
    if(!std::isfinite(out[i]))throw std::runtime_error("nonfinite state vector");
  }
  return out;
}
}
// Batch static geometry inspection for validation fixtures, not a planner.
int main(int argc,char **argv) {
  if(argc!=3){std::cerr<<"usage: scene_state_probe input.yaml report.yaml\n";return 2;}
  rclcpp::init(argc,argv);
  YAML::Node report;report["status"]="failed";report["scope"]="independent full URDF mesh state checks; no path planning, execution or continuous safety claim";
  int result=1;
  try {
    const auto input=YAML::LoadFile(argv[1]);
    const auto world_file=input["world_file"].as<std::string>();
    const auto metadata=input["world_metadata_file"].as<std::string>();
    const auto urdf=input["robot_urdf_file"].as<std::string>(),srdf=input["robot_srdf_file"].as<std::string>();
    const double padding=input["collision_padding"].as<double>();
    if(!std::isfinite(padding) || padding<0.)throw std::runtime_error("invalid collision padding");
    risk_mm::WorldScene world(world_file,metadata);
    const int workers=input["batch_workers"]?input["batch_workers"].as<int>():1;
    risk_mm::MeshScene scene(world,urdf,srdf,padding,workers);report["batch_workers"]=workers;
    std::unique_ptr<risk_mm::ConstraintGeometry> geometry;
    if(input["compute_constraint_geometry"] && input["compute_constraint_geometry"].as<bool>()) {
      geometry=std::make_unique<risk_mm::ConstraintGeometry>(world,urdf,srdf);
      report["constraint_geometry_signature"]=geometry->signature();
      report["constraint_geometry_scope"]="rigid solid outer boxes and known static environment only; self-collision, state uncertainty and time coverage checked separately";
      for(const auto &box:geometry->envelopes()) {
        YAML::Node row;row["id"]=box.id;row["link"]=box.link;
        row["link_from_box_row_major"]=matrixNode(box.link_from_box.matrix());
        row["half_size"]=matrixNode(box.half_size);row["support_contact"]=box.support_contact;
        report["collision_envelopes"].push_back(row);
      }
    }
    report["world_sha256"]=world.signature();report["robot_urdf_sha256"]=risk_mm::content_sha256(urdf);
    report["robot_srdf_sha256"]=risk_mm::content_sha256(srdf);report["collision_padding"]=padding;
    const auto states=input["states"];
    if(!states.IsSequence() || states.size()==0)throw std::runtime_error("nonempty states fixture required");
    size_t accepted=0;const auto begin=std::chrono::steady_clock::now();
    std::array<double,4> previous_steer=input["initial_steer"]?finiteArray<4>(input["initial_steer"]):std::array<double,4>{};
    std::array<double,4> wheel_position=input["initial_wheel_position"]?finiteArray<4>(input["initial_wheel_position"]):std::array<double,4>{};
    std::array<double,4> previous_speed{};
    std::vector<risk_mm::MeshState> samples;
    std::vector<std::array<double,3>> roots;
    bool explicit_roots=false;
    double previous_time=0.;bool first=true;
    for(const auto &entry:states) {
      const auto root=entry["root_height_roll_pitch"]?finiteArray<3>(entry["root_height_roll_pitch"]):std::array<double,3>{};
      if(entry["root_height_roll_pitch"]) {
        if(geometry)throw std::runtime_error("explicit root pose is supported by mesh checks only, not planar constraint geometry");
        explicit_roots=true;
      }
      if(geometry && !entry["velocity"] && (!entry["steer"] || !entry["wheel_position"]))
        throw std::runtime_error("constraint geometry requires explicit steering and wheel position");
      if(geometry && entry["velocity"] && (!input["initial_steer"] || !input["initial_wheel_position"]))
        throw std::runtime_error("constraint geometry requires explicit initial wheel state");
      const auto position=finiteArray<9>(entry["position"]);
      auto steer=entry["steer"]?finiteArray<4>(entry["steer"]):std::array<double,4>{};
      auto wheels=entry["wheel_position"]?finiteArray<4>(entry["wheel_position"]):std::array<double,4>{};
      if(entry["velocity"]) {
        const auto velocity=finiteArray<9>(entry["velocity"]);
        const auto contacts=finiteArray<8>(input["wheel_positions"]);
        const double radius=input["wheel_radius"].as<double>(),time=entry["time_s"].as<double>();
        if(!std::isfinite(time) || time<previous_time || !std::isfinite(radius) || radius<=0.)throw std::runtime_error("invalid counterfactual trajectory time/wheel radius");
        const double vx=std::cos(position[2])*velocity[0]+std::sin(position[2])*velocity[1];
        const auto solution=mm_model::inverse(vx,0.,velocity[2],contacts,radius,std::numeric_limits<double>::infinity(),previous_steer);
        const double dt=time-previous_time;
        if(!first)for(size_t j=0;j<4;++j)wheel_position[j]+=.5*(previous_speed[j]+solution.speed[j])*dt;
        steer=solution.steer;wheels=wheel_position;previous_steer=steer;previous_speed=solution.speed;previous_time=time;first=false;
      }
      samples.push_back({position,steer,wheels});
      roots.push_back(root);
    }
    std::vector<std::string> reasons;
    if(explicit_roots) {
      reasons.resize(samples.size());report["mesh_evaluation_workers"]=1;
      report["root_pose_scope"]="per-state measured height, roll and pitch; missing root values default to planar zero";
      for(size_t i=0;i<samples.size();++i)
        scene.valid(samples[i].position,samples[i].steer,samples[i].wheels,reasons[i],roots[i][0],roots[i][1],roots[i][2]);
    }else reasons=scene.checkBatch(samples);
    for(size_t i=0;i<samples.size();++i) {
      const bool valid=reasons[i].empty();
      YAML::Node item;item["id"]=states[i]["id"].as<std::string>();item["valid"]=valid;item["reason"]=reasons[i];
      item["position"]=samples[i].position;report["states"].push_back(item);accepted+=valid;
      if(explicit_roots)report["states"][i]["root_height_roll_pitch"]=roots[i];
      if(geometry) {
        const double clearance=input["required_clearance_m"].as<double>(),scale=input["normalization_scale_m"].as<double>();
        const double guard=input["geometry_numerical_guard_m"]?input["geometry_numerical_guard_m"].as<double>():1e-8;
        risk_mm::EnvironmentGeometryReport value;
        if(input["constraint_state_box"]) {
          const auto node=input["constraint_state_box"];risk_mm::GeometryStateBox uncertainty;
          uncertainty.position_half_width=finiteArray<9>(node["position_half_width"]);
          uncertainty.steer_half_width=finiteArray<4>(node["steer_half_width"]);
          uncertainty.wheel_half_width=finiteArray<4>(node["wheel_half_width"]);
          const auto root=finiteArray<3>(node["root_z_roll_pitch_half_width"]);
          uncertainty.z_half_width=root[0];uncertainty.roll_half_width=root[1];uncertainty.pitch_half_width=root[2];
          value=geometry->evaluateBox(samples[i],uncertainty,clearance,scale,guard);
        }else value=geometry->evaluate(samples[i],clearance,scale,guard);
        YAML::Node row;row["id"]=states[i]["id"].as<std::string>();row["environment_confirmed"]=value.environment_confirmed;
        row["minimum_margin_m"]=value.minimum_margin_m;row["wall_s"]=value.wall_s;
        row["state_box_applied"]=value.state_box_applied;
        for(const auto &box:value.boxes) {
          YAML::Node posed;posed["id"]=box.id;posed["link"]=box.link;
          posed["world_from_box_row_major"]=matrixNode(box.world_from_box.matrix());
          posed["half_size"]=matrixNode(box.half_size);row["posed_envelopes"].push_back(posed);
        }
        for(const auto &constraint:value.constraints) {
          YAML::Node margin;margin["part"]=constraint.part;margin["obstacle"]=constraint.obstacle;margin["kind"]=constraint.kind;
          margin["lower_m"]=constraint.lower_m;margin["required_m"]=constraint.required_m;
          margin["margin_m"]=constraint.margin_m;margin["normalized_margin"]=constraint.normalized_margin;
          margin["uncertainty_m"]=constraint.uncertainty_m;
          row["constraints"].push_back(margin);
        }
        report["constraint_states"].push_back(row);
      }
    }
    report["geometry_wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
    report["accepted_states"]=accepted;report["rejected_states"]=states.size()-accepted;
    // Rejections are data, not tool errors. The fixture consumer asserts its
    // expected positives and negatives explicitly.
    report["status"]="completed";result=0;
  }catch(const std::exception &error){report["reason"]=error.what();}
  std::ofstream out(argv[2]);out<<report<<'\n';
  if(!out){std::cerr<<"cannot write geometry report\n";result=1;}
  std::cout<<"scene_state_probe status="<<report["status"].as<std::string>()<<" report="<<argv[2]<<'\n';
  rclcpp::shutdown();return result;
}
