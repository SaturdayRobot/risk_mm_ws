#include "risk_mm_runtime/affine_state_response.hpp"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <random>
#include <set>

namespace {
using Set=risk_mm::AffineStateResponseSet;
constexpr size_t n=18;
constexpr double period=.002;
const std::string scope="joint_qv_effort_constant_stow_2ms";
void require(bool ok,const char *reason){if(!ok)throw std::runtime_error(reason);}
struct Sample {std::vector<double> current,next;YAML::Node context;};
std::vector<double> vector(const YAML::Node &node,size_t size){
  auto out=node.as<std::vector<double>>();require(out.size()==size,"vector dimensions differ");
  for(double x:out)require(std::isfinite(x),"nonfinite vector");
  return out;
}
YAML::Node boxes(const Set &set){YAML::Node out(YAML::NodeType::Sequence);
  for(const auto &row:set.parameters()){YAML::Node r(YAML::NodeType::Sequence);
    for(auto v:row){YAML::Node pair;pair.push_back(v.lower);pair.push_back(v.upper);r.push_back(pair);}out.push_back(r);}return out;
}
std::vector<Sample> read(const YAML::Node &manifest,YAML::Node info){
  require(manifest["scope"].as<std::string>()==scope&&manifest["sampling_s"].as<double>()==period,"incorrect joint response scope or period");
  const auto scales=vector(manifest["scales"],n);for(double s:scales)require(s>0.,"nonpositive state scale");
  std::vector<Sample> samples;size_t rows=0,rejected=0;std::set<std::string> owners;
  for(auto trial:manifest["trials"]){
    const auto path=trial["raw_joint_trace"].as<std::string>(),owner=trial["owner"].as<std::string>();
    require(owners.insert(owner).second,"duplicate trial owner");
    const auto reference=vector(trial["reference"],6);
    const double begin=trial["unforced_begin_ros_s"].as<double>(),end=trial["hold_end_ros_s"].as<double>();
    require(std::isfinite(begin)&&std::isfinite(end)&&begin<end,"invalid unforced window");
    struct Row{double stamp;std::vector<double> state;size_t line;};std::vector<Row> data;
    std::ifstream stream(path);require(static_cast<bool>(stream),"missing raw joint trace");std::string text;size_t line=0;
    while(std::getline(stream,text)){
      ++line;const auto record=YAML::Load(text);const double stamp=record["stamp_ros_s"].as<double>();
      require(std::isfinite(stamp),"nonfinite joint timestamp");if(!(begin<stamp&&stamp<end))continue;
      auto names=record["names"].as<std::vector<std::string>>();std::set<std::string> unique(names.begin(),names.end());
      require(unique.size()==names.size(),"duplicate raw joint names");
      auto q=vector(record["position"],names.size()),v=vector(record["velocity"],names.size()),f=vector(record["effort"],names.size());
      Row row{stamp,std::vector<double>(n),line};
      for(size_t j=0;j<6;++j){auto it=std::find(names.begin(),names.end(),"xarm6_joint"+std::to_string(j+1));
        require(it!=names.end(),"missing arm joint");const auto k=std::distance(names.begin(),it);
        row.state[j]=(q[k]-reference[j])/scales[j];row.state[j+6]=v[k]/scales[j+6];row.state[j+12]=f[k]/scales[j+12];
      }
      for(double x:row.state)require(std::abs(x)<=1.,"observed state outside declared joint response domain");
      require(data.empty()||stamp>data.back().stamp,"joint time did not advance");data.push_back(std::move(row));++rows;
    }
    const auto before=samples.size();
    for(size_t k=1;k+1<data.size();++k){const auto &previous=data[k-1],&current=data[k],&next=data[k+1];
      if(std::abs(current.stamp-previous.stamp-period)>1e-6||std::abs(next.stamp-current.stamp-period)>1e-6){++rejected;continue;}
      for(size_t j=0;j<6;++j)require(std::abs(current.state[j]-previous.state[j])*scales[j]<=.03,"memory increment outside declared domain");
      YAML::Node context;context["source_file"]=path;context["owner"]=owner;context["source_line"]=current.line;context["joint_ros_s"]=current.stamp;
      samples.push_back({current.state,next.state,context});
    }
    require(samples.size()-before>=30,"insufficient unforced observations in trial");
  }
  require(samples.size()>=30,"insufficient joint response samples");
  info["accepted_pairs"]=samples.size();info["rows"]=rows;info["rejected_timing_pairs"]=rejected;return samples;
}
Set makeSet(const YAML::Node &model){
  const auto range=vector(model["coefficient_prior"],2),bias=vector(model["bias_prior"],2);
  require(range[0]==-32.&&range[1]==32.&&bias[0]==-1.&&bias[1]==1.,"undeclared parameter prior");
  Set::Parameters prior(n,Set::Box(n+1,{range[0],range[1]}));for(auto &r:prior)r.back()={bias[0],bias[1]};
  return Set(prior,vector(model["epsilon_normalized"],n));
}
void selfTest(){
  constexpr size_t d=3;const std::vector<std::vector<double>> theta{{-.2,.02,-.01,.001},{.03,-.3,.01,-.002},{-.01,.04,-.25,.003}};
  Set set(Set::Parameters(d,Set::Box(d+1,{-1.,1.})),std::vector<double>(d,.005));
  std::mt19937 rng(79);std::uniform_real_distribution<double> random(-.4,.4);size_t transitions=0,tube_samples=0;
  for(int k=0;k<250;++k){std::vector<double> x(d),next(d);for(double &v:x)v=random(rng);
    for(size_t j=0;j<d;++j){next[j]=x[j]+theta[j].back()+.005*random(rng);for(size_t i=0;i<d;++i)next[j]+=theta[j][i]*x[i];}
    const auto prediction=set.predict(x);for(size_t j=0;j<d;++j)require(prediction[j].lower<=next[j]&&next[j]<=prediction[j].upper,"true affine transition escaped");
    require(set.update(x,next),"true affine model rejected");
    for(size_t j=0;j<d;++j)for(size_t i=0;i<=d;++i)require(set.parameters()[j][i].lower<=theta[j][i]&&theta[j][i]<=set.parameters()[j][i].upper,"true coefficient excluded");
    ++transitions;
  }
  for(int run=0;run<50;++run){std::vector<double> x(d,0.);Set::Box state(d,{-.01,.01});
    for(int step=0;step<20;++step){auto bounds=set.predictBox(state);std::vector<double> next(d);
      for(size_t j=0;j<d;++j){next[j]=x[j]+theta[j].back()+.005*random(rng);for(size_t i=0;i<d;++i)next[j]+=theta[j][i]*x[i];
        require(bounds[j].lower<=next[j]&&next[j]<=bounds[j].upper,"true affine tube escaped");++tube_samples;}
      state=bounds;x=next;
    }
  }
  bool rejected=false;try{set.update({0.,0.,NAN},{0.,0.,0.});}catch(const std::invalid_argument&){rejected=true;}require(rejected,"nonfinite observation accepted");
  rejected=false;try{set.predict({0.});}catch(const std::invalid_argument&){rejected=true;}require(rejected,"incomplete state accepted");
  require(!set.update({0.,0.,0.},{100.,0.,0.}),"contradictory response accepted");
  rejected=false;try{set.predict({0.,0.,0.});}catch(const std::runtime_error&){rejected=true;}require(rejected,"empty model predicted");
  std::cout<<"{\"status\":\"passed\",\"transitions\":"<<transitions<<",\"tube_samples\":"<<tube_samples<<",\"negative_checks\":4}\n";
}
}
int main(int argc,char **argv){
  if(argc==2&&std::string(argv[1])=="--self-test"){try{selfTest();return 0;}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
  YAML::Node report;report["status"]="failed";report["whole_body_confirmed"]=false;report["automatic_switch_permission"]=false;
  const bool calibrate=argc==4&&std::string(argv[1])=="--calibrate";
  const bool validate=argc==5&&std::string(argv[1])=="--validate";const char *destination=calibrate?argv[3]:validate?argv[4]:nullptr;
  try{
    require(destination,"usage: --self-test | --calibrate MANIFEST MODEL | --validate MODEL MANIFEST REPORT");
    const auto manifest=YAML::LoadFile(calibrate?argv[2]:argv[3]);
    auto samples=read(manifest,report[calibrate?"training":"holdout"]);
    report["schema"]=1;report["scope"]=scope;report["sampling_s"]=period;report["dimensions"]=n;
    report["state_basis"]="six position errors, six reported velocities, six reported efforts; normalized by declared physical scales";
    report["scales"]=manifest["scales"];report["model_signature"]=manifest["model_signature"];
    report["assumption"]="empirical affine closure in declared constant-H domain; reported effort is not the internal PID integral or an external torque measurement";
    if(calibrate){
      report["coefficient_prior"]=std::vector<double>{-32.,32.};report["bias_prior"]=std::vector<double>{-1.,1.};
      Eigen::MatrixXd X(samples.size(),n+1),Y(samples.size(),n);
      for(size_t i=0;i<samples.size();++i){for(size_t j=0;j<n;++j){X(i,j)=samples[i].current[j];Y(i,j)=samples[i].next[j]-samples[i].current[j];}X(i,n)=1.;}
      Eigen::VectorXd norm=X.colwise().norm();for(int j=0;j<norm.size();++j)norm[j]=std::max(norm[j],1e-12);
      Eigen::MatrixXd scaled=X*norm.cwiseInverse().asDiagonal();Eigen::JacobiSVD<Eigen::MatrixXd> svd(scaled,Eigen::ComputeThinU|Eigen::ComputeThinV);svd.setThreshold(1e-10);
      require(svd.rank()==n+1,"joint response design is rank deficient");
      Eigen::MatrixXd coefficients=norm.cwiseInverse().asDiagonal()*svd.solve(Y),residual=Y-X*coefficients;
      report["design_rank"]=svd.rank();report["scaled_condition_number"]=svd.singularValues()[0]/svd.singularValues()[n];
      const auto scales=vector(manifest["scales"],n);std::vector<double> eps,physical;
      for(size_t j=0;j<n;++j){const double e=1.2*residual.col(j).cwiseAbs().maxCoeff()+1e-5/scales[j];eps.push_back(e);physical.push_back(e*scales[j]);
        YAML::Node row;for(size_t k=0;k<=n;++k){const double c=coefficients(k,j);require(c>=(k==n?-1.:-32.)&&c<=(k==n?1.:32.),"nominal fit outside declared parameter prior");row.push_back(c);}report["nominal_delta_coefficients"].push_back(row);}
      report["epsilon_rule"]="1.2 times maximum calibration residual plus 1e-5 in each physical coordinate's units";
      report["epsilon_normalized"]=eps;report["epsilon_physical"]=physical;
      auto set=makeSet(report);for(const auto &s:samples){require(set.update(s.current,s.next),"calibration strips rejected");YAML::Node row;row["current"]=s.current;row["next"]=s.next;row["context"]=s.context;report["calibration_transitions"].push_back(row);}
      report["calibrated_outer_boxes"]=boxes(set);
      Eigen::MatrixXd transition=Eigen::MatrixXd::Identity(n,n)+coefficients.topRows(n).transpose();Eigen::EigenSolver<Eigen::MatrixXd> eigen(transition,false);
      require(eigen.info()==Eigen::Success,"nominal spectrum computation failed");
      report["nominal_spectral_radius_diagnostic"]=eigen.eigenvalues().cwiseAbs().maxCoeff();report["nominal_spectrum_is_parameter_family_certificate"]=false;
      report["status"]="calibrated_empirical_joint_state";
    }else{
      const auto model=YAML::LoadFile(argv[2]);require(model["scope"].as<std::string>()==scope&&model["sampling_s"].as<double>()==period,"model scope differs");
      require(vector(model["scales"],n)==vector(manifest["scales"],n),"state scales differ");
      require(model["model_signature"].as<std::string>()==manifest["model_signature"].as<std::string>(),"robot model differs");
      auto set=makeSet(model);for(auto s:model["calibration_transitions"])require(set.update(vector(s["current"],n),vector(s["next"],n)),"invalid frozen calibration");
      YAML::Emitter computed,stored;computed<<boxes(set);stored<<model["calibrated_outer_boxes"];require(std::string(computed.c_str())==stored.c_str(),"frozen parameter boxes differ from replay");
      auto online=set;const auto eps=vector(model["epsilon_normalized"],n);std::vector<size_t> misses(n),point_misses(n);std::vector<double> maximum_ratio(n);
      for(const auto &s:samples){const auto bounds=set.predict(s.current);auto phi=s.current;phi.push_back(1.);
        for(size_t j=0;j<n;++j){if(s.next[j]<bounds[j].lower||s.next[j]>bounds[j].upper)++misses[j];const auto coefficients=vector(model["nominal_delta_coefficients"][j],n+1);
          double predicted=s.current[j];for(size_t k=0;k<=n;++k)predicted+=coefficients[k]*phi[k];const double ratio=std::abs(s.next[j]-predicted)/eps[j];maximum_ratio[j]=std::max(maximum_ratio[j],ratio);if(ratio>1.)++point_misses[j];}
        if(online.valid()&&!online.update(s.current,s.next)&&!report["first_online_rejection"])report["first_online_rejection"]=s.context;
      }
      report["outer_misses_per_coordinate"]=misses;report["point_misses_per_coordinate"]=point_misses;report["maximum_point_error_over_epsilon"]=maximum_ratio;
      report["outer_covered_coordinates"]=std::count(misses.begin(),misses.end(),0);report["point_covered_coordinates"]=std::count(point_misses.begin(),point_misses.end(),0);
      report["online_outer_set_not_rejected"]=online.valid();report["outer_nonempty_is_feasibility_certificate"]=false;
      report["status"]=std::all_of(misses.begin(),misses.end(),[](size_t v){return v==0;})&&online.valid()?"passed_empirical_joint_state_outer_coverage":"joint_state_model_mismatch";
    }
  }catch(const std::exception &e){report["status"]="failed";report["reason"]=e.what();}
  if(destination){std::ofstream file(destination);file<<report<<'\n';if(!file)return 1;}
  std::cout<<"status="<<report["status"].as<std::string>()<<'\n';return report["status"].as<std::string>()=="failed"?1:report["status"].as<std::string>()=="joint_state_model_mismatch"?2:0;
}
