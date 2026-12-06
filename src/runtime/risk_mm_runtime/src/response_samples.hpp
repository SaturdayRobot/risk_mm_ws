#pragma once
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <map>
#include <cstdint>
namespace response_data {
struct Sample{double y,next;std::vector<double> u;YAML::Node context;double previous{0};};
using Channels=std::array<std::vector<Sample>,14>;
std::vector<std::string> owners(const std::string& value){
  std::istringstream stream(value);std::vector<std::string> result;std::string token;
  while(std::getline(stream,token,',')){if(token.empty())throw std::invalid_argument("empty calibration owner");result.push_back(token);}
  if(result.empty())throw std::invalid_argument("missing calibration owners");
  return result;
}
Channels read(const std::string& file,const std::string& owner,YAML::Node info,const std::string& scope){
  std::ifstream stream(file);if(!stream)throw std::runtime_error("response log missing: "+file);
  std::vector<YAML::Node> rows;std::vector<std::size_t> source_lines;
  std::string line,signature;auto selected=owners(owner);
  std::size_t line_number=0;
  while(std::getline(stream,line)){
    ++line_number;YAML::Node n;
    try{n=YAML::Load(line);}catch(const YAML::ParserException&){
      if(!stream.eof())throw;
      info["incomplete_final_record_rejected_at_line"]=line_number;break;
    }
    if(!n["valid"].as<bool>()||std::find(selected.begin(),selected.end(),n["owner_plan"].as<std::string>())==selected.end())continue;
    if(signature.empty())signature=n["model_signature"].as<std::string>();
    if(signature!=n["model_signature"].as<std::string>())throw std::runtime_error("mixed model signatures");
    rows.push_back(n);source_lines.push_back(line_number);
  }
  Channels out;std::size_t rejected=0;
  std::map<std::string,std::vector<std::pair<double,std::string>>> events;
  const bool phase_scoped=scope=="fixed_base"||scope=="phase_hold";
  if(phase_scoped)for(const auto &id:selected){
    const auto path=std::filesystem::path(file).parent_path()/"arm_first"/id/"execution.yaml";
    auto execution=YAML::LoadFile(path.string());
    if(!execution["execution_completed"].as<bool>()||!execution["success"].as<bool>())throw std::runtime_error("incomplete phase-scoped execution");
    if(scope=="phase_hold"){
      auto planning=YAML::LoadFile((std::filesystem::path(file).parent_path()/"arm_first"/id/"planning.yaml").string());
      for(auto point:planning["retract"]["candidate"])for(unsigned j=0;j<3;++j)
        if(std::abs(point["position"][j].as<double>()-planning["retract"]["start"][j].as<double>())>1e-9)
          throw std::runtime_error("phase_hold nominal base reference moves");
    }
    for(auto event:execution["phase_events"])events[id].push_back({event["ros_s"].as<double>(),event["phase"].as<std::string>()});
  }
  auto y=[](const YAML::Node& n,unsigned c){
    return c<6?n["measured_state"][c+3].as<double>():c<10?n["measured_steer"][c-6].as<double>():n["measured_wheel_velocity"][c-10].as<double>();};
  auto u=[](const YAML::Node& n,unsigned c){
    return c<6?n["applied_arm"][c].as<double>():c<10?n["applied_steer"][c-6].as<double>():n["applied_wheel_velocity"][c-10].as<double>();};
  for(std::size_t i=3;i+1<rows.size();++i){
    if(phase_scoped){
      auto phase_at=[&](std::size_t index){std::string phase;double stamp=rows[index]["ros_s"].as<double>();
        for(const auto &event:events.at(rows[index]["owner_plan"].as<std::string>()))if(event.first<=stamp)phase=event.second;
        return phase;};
      auto fixed=[](const std::string& phase){return phase=="RETRACTING"||phase=="STOW_HOLD";};
      if(!fixed(phase_at(i))||!fixed(phase_at(i+1)))continue;
      if(scope=="fixed_base"&&(std::abs(rows[i]["base_velocity_reference"].as<double>())>1e-8||
         std::abs(rows[i]["base_yaw_rate_reference"].as<double>())>1e-8))
        throw std::runtime_error("fixed-base scope contains a moving reference");
    }
    bool good=true;
    for(std::size_t j=i-3;j<=i;++j){
      double dt=rows[j+1]["ros_s"].as<double>()-rows[j]["ros_s"].as<double>();
      double stamp=rows[j]["joint_stamp_ros_s"].as<double>();
      good=good&&std::abs(dt-.02)<.002&&rows[j]["ros_s"].as<double>()-stamp>=-1e-8&&
        rows[j]["ros_s"].as<double>()-stamp<=.04&&
        std::abs(rows[j+1]["joint_stamp_ros_s"].as<double>()-stamp-.02)<.002;
      good=good&&rows[j]["owner_plan"].as<std::string>()==rows[j+1]["owner_plan"].as<std::string>();
    }
    if(!good){++rejected;continue;}
    YAML::Node context;
    context["source_file"]=file;context["source_line"]=source_lines[i];context["next_source_line"]=source_lines[i+1];
    context["sample_pair_index_zero_based"]=out[0].size();context["owner_plan"]=rows[i]["owner_plan"].as<std::string>();
    context["ros_s"]=rows[i]["ros_s"].as<double>();context["next_ros_s"]=rows[i+1]["ros_s"].as<double>();
    context["joint_stamp_ros_s"]=rows[i]["joint_stamp_ros_s"].as<double>();
    context["next_joint_stamp_ros_s"]=rows[i+1]["joint_stamp_ros_s"].as<double>();
    context["steady_ns"]=rows[i]["steady_ns"].as<std::int64_t>();
    context["next_steady_ns"]=rows[i+1]["steady_ns"].as<std::int64_t>();
    for(unsigned d=0;d<=3;++d)context["input_source_lines_newest_first"].push_back(source_lines[i-d]);
    for(unsigned c=0;c<14;++c){Sample s{y(rows[i],c),y(rows[i+1],c),{},context};
      s.previous=y(rows[i-1],c);
      for(unsigned d=0;d<=3;++d)s.u.push_back(u(rows[i-d],c));
      out[c].push_back(s);
    }
  }
  info["source"]=file;info["owner"]=owner;info["model_signature"]=signature;
  info["scope"]=scope;
  info["rows"]=rows.size();info["accepted_pairs"]=out[0].size();info["rejected_timing_pairs"]=rejected;
  return out;
}
} // namespace response_data
