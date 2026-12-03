#include "risk_mm_runtime/response_model.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <fstream>
#include <iostream>
#include <string>
#include <memory>
#include <sstream>
#include <filesystem>
#include <map>

using risk_mm::ResponseSet;
namespace {
struct Sample{double y,next;std::vector<double> u;};
using Channels=std::array<std::vector<Sample>,14>;
std::vector<std::string> owners(const std::string& value){
  std::istringstream stream(value);std::vector<std::string> result;std::string token;
  while(std::getline(stream,token,',')){if(token.empty())throw std::invalid_argument("empty calibration owner");result.push_back(token);}
  if(result.empty())throw std::invalid_argument("missing calibration owners");
  return result;
}
Channels read(const std::string& file,const std::string& owner,YAML::Node info,const std::string& scope){
  std::ifstream stream(file);if(!stream)throw std::runtime_error("response log missing: "+file);
  std::vector<YAML::Node> rows;std::string line,signature;auto selected=owners(owner);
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
    rows.push_back(n);
  }
  Channels out;std::size_t rejected=0;
  std::map<std::string,std::vector<std::pair<double,std::string>>> events;
  if(scope=="fixed_base")for(const auto &id:selected){
    const auto path=std::filesystem::path(file).parent_path()/"arm_first"/id/"execution.yaml";
    auto execution=YAML::LoadFile(path.string());
    if(!execution["execution_completed"].as<bool>()||!execution["success"].as<bool>())throw std::runtime_error("incomplete phase-scoped execution");
    for(auto event:execution["phase_events"])events[id].push_back({event["ros_s"].as<double>(),event["phase"].as<std::string>()});
  }
  auto y=[](const YAML::Node& n,unsigned c){
    return c<6?n["measured_state"][c+3].as<double>():c<10?n["measured_steer"][c-6].as<double>():n["measured_wheel_velocity"][c-10].as<double>();};
  auto u=[](const YAML::Node& n,unsigned c){
    return c<6?n["applied_arm"][c].as<double>():c<10?n["applied_steer"][c-6].as<double>():n["applied_wheel_velocity"][c-10].as<double>();};
  for(std::size_t i=3;i+1<rows.size();++i){
    if(scope=="fixed_base"){
      auto phase_at=[&](std::size_t index){std::string phase;double stamp=rows[index]["ros_s"].as<double>();
        for(const auto &event:events.at(rows[index]["owner_plan"].as<std::string>()))if(event.first<=stamp)phase=event.second;
        return phase;};
      auto fixed=[](const std::string& phase){return phase=="RETRACTING"||phase=="STOW_HOLD";};
      if(!fixed(phase_at(i))||!fixed(phase_at(i+1)))continue;
      if(std::abs(rows[i]["base_velocity_reference"].as<double>())>1e-8||
         std::abs(rows[i]["base_yaw_rate_reference"].as<double>())>1e-8)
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
    for(unsigned c=0;c<14;++c){Sample s{y(rows[i],c),y(rows[i+1],c),{}};
      for(unsigned d=0;d<=3;++d)s.u.push_back(u(rows[i-d],c));
      out[c].push_back(s);
    }
  }
  info["source"]=file;info["owner"]=owner;info["model_signature"]=signature;
  info["scope"]=scope;
  info["rows"]=rows.size();info["accepted_pairs"]=out[0].size();info["rejected_timing_pairs"]=rejected;
  return out;
}
struct Fit{double alpha,bias,max_error,sse;unsigned delay;};
Fit fit(const std::vector<Sample>& samples,double bias_limit){
  Fit best{0,0,1e99,1e99,0};
  for(unsigned d=0;d<=3;++d){
    double xx=0,x=0,z=0,xz=0;
    for(const auto &s:samples){double a=s.u[d]-s.y,b=s.next-s.y;xx+=a*a;x+=a;z+=b;xz+=a*b;}
    double n=samples.size(),den=xx-x*x/n;
    double alpha=den>1e-16?std::clamp((xz-x*z/n)/den,0.,1.5):0.;
    double bias=std::clamp((z-alpha*x)/n,-bias_limit,bias_limit),maxerr=0,sse=0;
    for(const auto &s:samples){double err=s.next-s.y-alpha*(s.u[d]-s.y)-bias;maxerr=std::max(maxerr,std::abs(err));sse+=err*err;}
    if(maxerr<best.max_error)best={alpha,bias,maxerr,sse,d};
  }return best;
}
void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
void selfTest(){
  ResponseSet m(0,1.5,.1,.001,3);double y=0;std::vector<double> history(4,0);
  double before=m.predict(y,history).upper-m.predict(y,history).lower;
  unsigned checks=0;
  for(unsigned k=0;k<240;++k){history.insert(history.begin(),.5*std::sin(.31*k));history.pop_back();
    double next=y+.35*(history[2]-y)+.006+.0005*std::sin(.77*k);
    auto p=m.predict(y,history);require(next>=p.lower-1e-12&&next<=p.upper+1e-12,"true response escaped");
    require(m.update(y,next,history),"true bounded model removed");
    bool retained=false;for(const auto &h:m.hypotheses())if(h.delay==2){
      // A point is retained iff its response satisfies every observed strip.
      retained=true;for(std::size_t i=0;i<h.polygon.size();++i){auto a=h.polygon[i],b=h.polygon[(i+1)%h.polygon.size()];
        require((b.alpha-a.alpha)*(.006-a.bias)-(b.bias-a.bias)*(.35-a.alpha)>=-1e-10,"true parameter excluded");}
    }require(retained,"true delay removed");y=next;++checks;
  }
  auto p=m.predict(y,history);require(p.upper-p.lower<before,"feedback did not tighten prediction");
  ResponseSet broad(.2,.4,.001,.0001,3);
  require(broad.constantHoldMargin(.03)>0,"valid constant-input hold set rejected");
  ResponseSet no_contraction(0,1.5,.001,.0001,3);
  require(no_contraction.constantHoldMargin(.03)<0,"noncontracting model certified");
  std::vector<ResponseSet::Interval> past(4,{-.01,.01}),future;
  for(unsigned k=0;k<40;++k){double u=.5*std::sin(.3*k);future.push_back({u-.01,u+.01});}
  auto tube=broad.rollout({-.02,.02},past,future);
  unsigned tube_checks=0;
  for(unsigned trial=0;trial<100;++trial){double state=-.02+.04*trial/99.;std::vector<double> memory(4,0.);
    double alpha=.2+.2*trial/99.,bias=-.001+.002*trial/99.;
    for(unsigned k=0;k<40;++k){memory.insert(memory.begin(),future[k].lower+.02*((trial+k)%11)/10.);
      state=(1-alpha)*state+alpha*memory[trial%4]+bias+.0001*std::sin(trial+k);
      require(state>=tube[k+1].lower&&state<=tube[k+1].upper,"trajectory escaped interval tube");memory.pop_back();++tube_checks;}
  }
  require(tube_checks==4000,"missing tube samples");
  require(!m.update(y,y+100,history),"inconsistent observation accepted");
  bool rejected=false;try{m.predict(y,history);}catch(...){rejected=true;}require(rejected,"empty set predicted");
  ResponseSet unknown(0,1.5,.1,.001);require(unknown.observations()==0&&unknown.excitation()==0,"unknown model marked identified");
  rejected=false;try{unknown.predict(0,{});}catch(...){rejected=true;}require(rejected,"missing history accepted");
  rejected=false;try{unknown.update(0,NAN,history);}catch(...){rejected=true;}require(rejected,"NaN accepted");
  std::cout<<"{\"status\":\"passed\",\"synthetic_transitions\":"<<checks<<",\"tube_samples\":"<<tube_checks<<",\"checks\":[\"true_parameter_retention\",\"true_delay_retention\",\"prediction_tightening\",\"interval_tube_containment\",\"constant_input_hold_condition\",\"noncontracting_hold_rejection\",\"inconsistency_rejection\",\"unobserved_state\",\"missing_history\",\"nonfinite_rejection\"]}\n";
}
}
int main(int argc,char** argv){try{
  if(argc==2&&std::string(argv[1])=="--self-test"){selfTest();return 0;}
  if(argc!=6&&argc!=7)throw std::invalid_argument("usage: response_identification TRAIN_LOG HOLDOUT_LOG TRAIN_OWNER HOLDOUT_OWNER REPORT.yaml [all|fixed_base]");
  const std::string scope=argc==7?argv[6]:"all";
  if(scope!="all"&&scope!="fixed_base")throw std::invalid_argument("unknown identification scope");
  if(std::string(argv[1])==argv[2])for(const auto &a:owners(argv[3]))for(const auto &b:owners(argv[4]))
    if(a==b)throw std::invalid_argument("calibration and holdout owners overlap");
  YAML::Node report;auto train=read(argv[1],argv[3],report["training"],scope);auto test=read(argv[2],argv[4],report["holdout"],scope);
  require(report["training"]["model_signature"].as<std::string>()==report["holdout"]["model_signature"].as<std::string>(),"train/holdout version mismatch");
  report["model"]="delta_y = alpha * (applied_u_delayed - y) + bias + w";
  report["sample_period_s"]=.02;report["maximum_delay_samples"]=3;report["alpha_prior"].push_back(0.);report["alpha_prior"].push_back(1.5);
  report["bound_origin"]="1.2 * calibration maximum absolute residual + numerical floor; frozen before holdout";
  report["scope"]="empirical conditional actuator response; no global disturbance certificate or switching permission";
  report["continuous_safety_claim"]=false;unsigned covered=0,consistent=0,excited=0;
  for(unsigned c=0;c<14;++c){YAML::Node n;std::string name=(c<6?"arm_":c<10?"steer_":"wheel_")+std::to_string(c<6?c+1:c<10?c-5:c-9);n["channel"]=name;
    require(train[c].size()>=30&&test[c].size()>=30,"insufficient independent calibration/holdout samples");
    double bias_limit=c<10?.1:1.;auto f=fit(train[c],bias_limit);
    double eps=1.2*f.max_error+(c<10?1e-5:1e-3);
    ResponseSet m(0,1.5,bias_limit,eps,3);
    for(const auto &s:train[c])require(m.update(s.y,s.next,s.u),"calibration consistent set empty");
    n["bias_prior_abs"]=bias_limit;n["epsilon_frozen"]=eps;n["calibration_fit_alpha"]=f.alpha;n["calibration_fit_bias"]=f.bias;n["calibration_fit_delay"]=f.delay;
    if(c<6){n["constant_input_hold_radius_rad"]=.03;n["constant_input_hold_margin_rad"]=m.constantHoldMargin(.03);
      n["constant_input_hold_condition"]=m.constantHoldMargin(.03)>=0.;}
    n["training_pairs"]=train[c].size();n["holdout_pairs"]=test[c].size();n["training_excitation_energy"]=m.excitation();
    double ulo=1e99,uhi=-1e99,mean=0,square=0;
    for(const auto &s:train[c]){ulo=std::min(ulo,s.u[0]);uhi=std::max(uhi,s.u[0]);double phi=s.u[f.delay]-s.y;mean+=phi;square+=phi*phi;}
    mean/=train[c].size();double variance=std::max(0.,square/train[c].size()-mean*mean);
    n["input_span"]=uhi-ulo;n["gain_regressor_variance"]=variance;
    // A diagnostic separating gain from bias, not a persistence-of-excitation proof.
    n["excited"]=uhi-ulo>(c<10?.02:.2)&&variance>(c<10?1e-8:1e-6);
    if(n["excited"].as<bool>())++excited;
    auto frozen=m;unsigned misses=0,online_misses=0;double width0=0,width1=0,max_excess=0;
    for(const auto &s:test[c]){
      auto p=frozen.predict(s.y,s.u);width0+=p.upper-p.lower;
      double excess=std::max({0.,p.lower-s.next,s.next-p.upper});if(excess>1e-12){++misses;max_excess=std::max(max_excess,excess);}
      if(m.valid()){auto a=m.predict(s.y,s.u);width1+=a.upper-a.lower;
        if(s.next<a.lower-1e-12||s.next>a.upper+1e-12)++online_misses;
        m.update(s.y,s.next,s.u);
      }
    }
    n["frozen_holdout_misses"]=misses;n["frozen_holdout_max_excess"]=max_excess;
    n["online_holdout_misses"]=online_misses;n["feedback_set_nonempty"]=m.valid();
    if(m.valid()&&online_misses==0)++consistent;
    n["frozen_mean_prediction_width"]=width0/test[c].size();
    if(m.valid())n["feedback_mean_prediction_width"]=width1/test[c].size();
    n["calibrated_delays"]=YAML::Node(YAML::NodeType::Sequence);for(const auto &h:frozen.hypotheses()){n["calibrated_delays"].push_back(h.delay);
      YAML::Node hnode;hnode["delay"]=h.delay;for(const auto &p:h.polygon){YAML::Node v;v.push_back(p.alpha);v.push_back(p.bias);hnode["vertices"].push_back(v);}n["calibrated_polygons"].push_back(hnode);}
    n["holdout_covered"]=misses==0;if(misses==0)++covered;
    report["channels"].push_back(n);
  }
  report["holdout_covered_channels"]=covered;report["excited_channels"]=excited;
  report["feedback_consistent_channels"]=consistent;
  report["status"]=covered==14&&consistent==14?"passed_empirical_holdout":"model_mismatch_detected";
  std::ofstream output(argv[5]);require(bool(output),"report output unavailable");output<<report<<'\n';
  std::cout<<"covered="<<covered<<"/14 consistent="<<consistent<<"/14 excited="<<excited<<"/14 report="<<argv[5]<<'\n';
  return covered==14&&consistent==14?0:2;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
