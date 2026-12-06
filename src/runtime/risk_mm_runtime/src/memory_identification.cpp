#include "risk_mm_runtime/memory_response.hpp"
#include "response_samples.hpp"
#include <Eigen/Dense>
#include <iostream>
#include <random>
#include <chrono>

using risk_mm::MemoryResponseSet;
using namespace response_data;
namespace {
void require(bool v,const char *why){if(!v)throw std::runtime_error(why);}
void save(const YAML::Node& report,const char *path){std::ofstream f(path);if(!f)throw std::runtime_error("cannot write report");f<<report<<'\n';}
std::string name(unsigned c){return c<6?"arm_"+std::to_string(c+1):c<10?"steer_"+std::to_string(c-5):"wheel_"+std::to_string(c-9);}
YAML::Node boxes(const MemoryResponseSet &set){
  YAML::Node out(YAML::NodeType::Sequence);
  for(const auto &h:set.hypotheses()){YAML::Node n;n["delay"]=h.delay;
    for(auto v:h.box){YAML::Node pair;pair.push_back(v.lower);pair.push_back(v.upper);n["bounds"].push_back(pair);}out.push_back(n);}
  return out;
}
Channels readHold(const std::string &file,YAML::Node info){
  const auto manifest=YAML::LoadFile(file);
  require(manifest["scope"].as<std::string>()=="constant_stow_2ms","invalid hold manifest scope");
  require(manifest["sampling_s"].as<double>()==.002,"hold sampling must be 2ms");
  Channels result;std::size_t rejected=0,rows=0;
  info["source"]=file;info["scope"]="constant_stow_2ms";
  info["model_signature"]=manifest["model_signature"].as<std::string>();
  for(auto trial:manifest["trials"]){
    const auto path=trial["raw_joint_trace"].as<std::string>();
    const auto owner=trial["owner"].as<std::string>();
    const auto reference=trial["reference"].as<std::vector<double>>();
    const double begin=trial["unforced_begin_ros_s"].as<double>(),end=trial["hold_end_ros_s"].as<double>();
    require(reference.size()==6&&std::isfinite(begin)&&std::isfinite(end)&&begin<end,"invalid hold interval");
    for(double r:reference)require(std::isfinite(r),"nonfinite hold reference");
    struct Row {double stamp;std::array<double,6> position;std::size_t line;};
    std::vector<Row> data;std::ifstream stream(path);require(static_cast<bool>(stream),"missing joint trace");
    std::string text;std::size_t number=0;
    while(std::getline(stream,text)){
      ++number;const auto row=YAML::Load(text);const double stamp=row["stamp_ros_s"].as<double>();
      require(std::isfinite(stamp),"nonfinite joint stamp");
      if(!(begin<stamp&&stamp<end))continue;
      const auto names=row["names"].as<std::vector<std::string>>();
      const auto positions=row["position"].as<std::vector<double>>();
      require(names.size()==positions.size(),"incomplete joint positions");
      Row sample;sample.stamp=stamp;sample.line=number;
      for(unsigned c=0;c<6;++c){const auto name="xarm6_joint"+std::to_string(c+1);
        const auto found=std::find(names.begin(),names.end(),name);
        require(found!=names.end()&&std::count(names.begin(),names.end(),name)==1,"missing or duplicate arm joint");
        sample.position[c]=positions[std::distance(names.begin(),found)];
        require(std::isfinite(sample.position[c])&&std::abs(sample.position[c]-reference[c])<=.12,"hold joint outside local domain");}
      if(!data.empty())require(stamp>data.back().stamp,"hold trace time did not advance");
      data.push_back(sample);++rows;
    }
    for(std::size_t i=1;i+1<data.size();++i){
      const auto &previous=data[i-1],&current=data[i],&next=data[i+1];
      if(std::abs(current.stamp-previous.stamp-.002)>1e-6||std::abs(next.stamp-current.stamp-.002)>1e-6){++rejected;continue;}
      YAML::Node context;context["source_file"]=path;context["source_line"]=current.line;
      context["previous_source_line"]=previous.line;context["next_source_line"]=next.line;
      context["owner_plan"]=owner;context["ros_s"]=current.stamp;context["next_ros_s"]=next.stamp;
      for(unsigned c=0;c<6;++c){
        require(std::abs(current.position[c]-previous.position[c])<=.03,"hold memory outside local domain");
        result[c].push_back({current.position[c],next.position[c],std::vector<double>(4,reference[c]),context,previous.position[c]});}
    }
  }
  info["rows"]=rows;info["accepted_pairs"]=result[0].size();info["rejected_timing_pairs"]=rejected;
  return result;
}
MemoryResponseSet restore(const YAML::Node& channel){
  auto data=channel["calibrated_boxes"];require(data.IsSequence()&&data.size()>0,"missing calibrated boxes");
  // Restore by replaying the frozen calibration observations, then check that
  // the serialized boxes agree. This also prevents accepting a forged subset.
  auto prior=channel["prior"];MemoryResponseSet::Box box;
  for(unsigned j=0;j<prior.size();++j)box.push_back({prior[j][0].as<double>(),prior[j][1].as<double>()});
  MemoryResponseSet result(box,channel["epsilon_frozen"].as<double>(),box.size()==4?2:3);
  for(unsigned pass=0;pass<8;++pass)for(auto s:channel["calibration_transitions"])
    result.update(s[0].as<double>(),s[1].as<double>(),s[2].as<double>(),s[3].as<std::vector<double>>());
  YAML::Emitter computed,stored;computed<<boxes(result);stored<<data;
  require(std::string(computed.c_str())==stored.c_str(),"calibrated boxes do not match replay");return result;
}
void selfTest(){
  const MemoryResponseSet::Box prior{{-.5,1.5},{-.5,1.5},{-.02,.02}};
  MemoryResponseSet set(prior,.0002);double y=0,previous=0;std::vector<double> inputs(4,0.);
  unsigned checks=0;double first_width=0,last_width=0;
  std::mt19937 generator(204);std::uniform_real_distribution<double> command(-.2,.2);
  for(unsigned k=0;k<500;++k){inputs.insert(inputs.begin(),command(generator));inputs.pop_back();
    const auto p=set.predict(y,previous,inputs);if(k==0)first_width=p.upper-p.lower;
    const double next=y+.35*(inputs[2]-y)+.6*(y-previous)+.001+.0001*std::sin(k*.53);
    require(p.lower<=next&&next<=p.upper,"true memory response escaped prediction");
    require(set.update(y,previous,next,inputs),"true memory model rejected");
    bool retained=false;for(const auto &h:set.hypotheses())if(h.delay==2){
      const double truth[]{.35,.6,.001};retained=true;
      for(unsigned j=0;j<3;++j)require(h.box[j].lower<=truth[j]&&truth[j]<=h.box[j].upper,"true parameter excluded");}
    require(retained,"true delay excluded");previous=y;y=next;++checks;
  }
  auto prediction=set.predict(y,previous,inputs);last_width=prediction.upper-prediction.lower;
  require(last_width<first_width,"feedback did not tighten memory prediction");
  require(!set.update(y,previous,y+100,inputs),"conflicting memory response accepted");
  bool rejected=false;try{set.predict(y,previous,inputs);}catch(...){rejected=true;}require(rejected,"empty model predicted");
  MemoryResponseSet flat(prior,.0002);require(!flat.update(0,0,1,std::vector<double>(4,0)),"zero regressor conflict accepted");
  rejected=false;try{flat.update(NAN,0,0,inputs);}catch(...){rejected=true;}require(rejected,"NaN accepted");
  MemoryResponseSet missing(prior,.0002);rejected=false;try{missing.predict(0,0,{});}catch(...){rejected=true;}require(rejected,"missing history accepted");
  auto augmented_prior=prior;augmented_prior.push_back({-1.,1.});
  MemoryResponseSet input_memory(augmented_prior,.0002,2);y=previous=0.;inputs.assign(4,0.);
  for(unsigned k=0;k<500;++k){inputs.insert(inputs.begin(),command(generator));inputs.pop_back();
    auto p=input_memory.predict(y,previous,inputs);
    double next=y+.35*(inputs[1]-y)+.6*(y-previous)+.001+.2*(inputs[1]-inputs[2])+.0001*std::cos(k*.31);
    require(p.lower<=next&&next<=p.upper,"two-tap response escaped prediction");
    require(input_memory.update(y,previous,next,inputs),"true input-memory model rejected");
    bool retained=false;for(auto h:input_memory.hypotheses())if(h.delay==1){retained=true;
      const double truth[]{.35,.6,.001,.2};for(unsigned j=0;j<4;++j)
        require(h.box[j].lower<=truth[j]&&truth[j]<=h.box[j].upper,"input-memory true coefficient excluded");}
    require(retained,"input-memory delay rejected");previous=y;y=next;
  }
  require(!input_memory.update(y,previous,y+100,inputs),"input-memory conflict accepted");
  MemoryResponseSet short_history(augmented_prior,.0002,2);rejected=false;
  try{short_history.predict(0,0,std::vector<double>(3));}catch(...){rejected=true;}require(rejected,"missing second command tap accepted");
  unsigned tube_samples=0;
  for(bool input_tap:{false,true}){
    MemoryResponseSet::Box bounds{{.3,.4},{.4,.6},{-.001,.001}};
    if(input_tap)bounds.push_back({-.2,.2});
    MemoryResponseSet tube_model(bounds,.0002,input_tap?2:3);
    std::vector<MemoryResponseSet::Interval> past(4,{-.01,.01}),future;
    for(unsigned k=0;k<25;++k){const double u=.1*std::sin(k*.4);future.push_back({u-.01,u+.01});}
    const auto tube=tube_model.rollout({{-.01,.01},{-.001,.001}},past,future);
    for(unsigned trial=0;trial<100;++trial){
      double position=-.01+.02*trial/99.,increment=-.001+.002*trial/99.;std::vector<double> history(4,0.);
      const double alpha=.3+.1*trial/99.,gamma=.4+.2*trial/99.,bias=-.001+.002*trial/99.,kappa=-.2+.4*trial/99.;
      for(unsigned k=0;k<future.size();++k){history.insert(history.begin(),future[k].lower+.02*((trial+k)%11)/10.);history.pop_back();
        const unsigned delay=trial%(input_tap?3:4);
        increment=alpha*(history[delay]-position)+gamma*increment+bias+
            (input_tap?kappa*(history[delay]-history[delay+1]):0.)+.0002*std::sin(trial+k);
        position+=increment;
        require(position>=tube[k+1].position.lower&&position<=tube[k+1].position.upper,"position escaped input-memory tube");
        require(increment>=tube[k+1].increment.lower&&increment<=tube[k+1].increment.upper,"increment escaped input-memory tube");++tube_samples;
      }
    }
  }
  std::cout<<"{\"status\":\"passed\",\"transitions\":"<<checks<<",\"input_memory_transitions\":500,\"tube_samples\":"<<tube_samples<<",\"first_width\":"<<first_width<<",\"last_width\":"<<last_width<<"}\n";
}
}
int main(int argc,char **argv){try{
  if(argc==2&&std::string(argv[1])=="--self-test"){selfTest();return 0;}
  const auto started=std::chrono::steady_clock::now();
  if(argc==5&&std::string(argv[1])=="--hold-tube"){
    auto model=YAML::LoadFile(argv[2]);const int steps=std::stoi(argv[4]);require(steps>0&&steps<=1000,"invalid finite horizon");
    YAML::Node report;report["source_model"]=argv[2];report["whole_body_confirmed"]=false;report["automatic_switch_permission"]=false;
    report["scope"]="conditional arm-only finite waiting candidate; constant reference and flushed command history required";
    report["initial_position_radius_rad"]=.001;report["initial_increment_radius_rad"]=.0001;
    report["maximum_position_radius_rad"]=.03;report["maximum_increment_radius_rad"]=.03;
    report["steps"]=steps;report["sampling_s"]=model["sampling_s"]?model["sampling_s"].as<double>():.02;
    report["increment_is_instantaneous_velocity"]=false;unsigned contained=0;
    for(unsigned c=0;c<6;++c){auto row=model["channels"][c];require(row["channel"].as<std::string>()==name(c),"unexpected arm channel");
      auto response=restore(row);auto state=MemoryResponseSet::StateBox{{-.001,.001},{-.0001,.0001}};
      std::vector<MemoryResponseSet::Interval> history(4,{0,0});YAML::Node out;out["channel"]=name(c);unsigned valid_steps=0;
      for(int k=0;k<steps;++k){state=response.predictStateBox(state,history);
        YAML::Node image;image["step"]=k+1;image["position_lower"]=state.position.lower;image["position_upper"]=state.position.upper;
        image["increment_lower"]=state.increment.lower;image["increment_upper"]=state.increment.upper;out["tube"].push_back(image);
        if(state.position.lower<-.03||state.position.upper>.03||state.increment.lower<-.03||state.increment.upper>.03){out["first_rejected_step"]=k+1;break;}
        ++valid_steps;
      }
      out["contained_steps"]=valid_steps;out["candidate_contained"]=valid_steps==static_cast<unsigned>(steps);contained+=valid_steps==static_cast<unsigned>(steps);report["channels"].push_back(out);
    }
    report["arm_candidate_contained_channels"]=contained;report["status"]=contained==6?"conditional_arm_candidate_contained":"finite_wait_candidate_unconfirmed";
    report["wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();save(report,argv[3]);return contained==6?0:2;
  }
  const bool hold_calibration=argc==4&&std::string(argv[1])=="--calibrate-hold";
  if((argc==7&&std::string(argv[1])=="--calibrate")||hold_calibration){
    YAML::Node report;const std::string scope=hold_calibration?"constant_stow_2ms":argv[5];
    auto samples=hold_calibration?readHold(argv[2],report["training"]):read(argv[2],argv[3],report["training"],scope);
    require(hold_calibration||scope=="all"||scope=="fixed_base"||scope=="phase_hold","unknown scope");
    const bool input_memory=!hold_calibration&&std::string(argv[6])=="frozen_v2_input_memory";
    require(hold_calibration||input_memory||std::string(argv[6])=="frozen_v1","unknown protocol");
    const unsigned dimensions=input_memory?4:3,maximum_delay=input_memory?2:3;
    report["schema"]=input_memory?2:1;
    report["model"]=input_memory?"delta_y = alpha*(u_delayed-y) + gamma*(y-y_previous) + bias + kappa*(u_delayed-u_previous_delayed) + w":"delta_y = alpha*(applied_u_delayed-y) + gamma*(y-y_previous) + bias + w";
    report["status"]="calibrated_empirical";report["scope"]=scope;report["whole_body_confirmed"]=false;
    report["sampling_s"]=hold_calibration?.002:.02;
    report["epsilon_rule"]="1.2 * calibration maximum absolute point residual + (position 1e-5, wheel speed 1e-3)";
    report["parameter_representation"]="outer boxes of strip intersections; nonempty is not proof of feasibility";
    for(unsigned c=0;c<(hold_calibration?6u:14u);++c){
      const auto &data=samples[c];require(data.size()>=30,"insufficient calibration samples");
      double best=INFINITY;unsigned delay=0;Eigen::VectorXd coefficient=Eigen::VectorXd::Zero(dimensions);double minimum_sv=0.;
      for(unsigned d=0;d<=maximum_delay;++d){
        Eigen::MatrixXd X(data.size(),dimensions);Eigen::VectorXd target(data.size());
        for(std::size_t k=0;k<data.size();++k){const auto &s=data[k];X(k,0)=s.u[d]-s.y;X(k,1)=s.y-s.previous;X(k,2)=1.;
          if(input_memory)X(k,3)=s.u[d]-s.u[d+1];
          target[k]=s.next-s.y;}
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(X,Eigen::ComputeThinU|Eigen::ComputeThinV);auto fit=svd.solve(target).eval();
        const double error=(X*fit-target).cwiseAbs().maxCoeff();
        if(error<best){best=error;coefficient=fit;delay=d;minimum_sv=svd.singularValues().minCoeff();}
      }
      const double epsilon=1.2*best+(c<10?1e-5:1e-3),bias_limit=c<10?.1:1.;
      MemoryResponseSet::Box prior{{-2.,3.},{-2.,2.},{-bias_limit,bias_limit}};
      if(input_memory)prior.push_back({-3.,3.});
      MemoryResponseSet set(prior,epsilon,maximum_delay);
      for(unsigned pass=0;pass<8;++pass)for(const auto &s:data)set.update(s.y,s.previous,s.next,s.u);
      require(set.valid(),"calibration contradicts declared parameter prior");
      YAML::Node row;row["channel"]=name(c);row["epsilon_frozen"]=epsilon;row["point_delay"]=delay;
      for(auto v:prior){YAML::Node pair;pair.push_back(v.lower);pair.push_back(v.upper);row["prior"].push_back(pair);}
      for(unsigned j=0;j<dimensions;++j)row["point_coefficients"].push_back(coefficient[j]);
      row["point_maximum_calibration_residual"]=best;row["regression_smallest_singular_value"]=minimum_sv;
      double low=INFINITY,high=-INFINITY;for(const auto &s:data){low=std::min(low,s.u[0]);high=std::max(high,s.u[0]);
        YAML::Node transition;transition.push_back(s.y);transition.push_back(s.previous);transition.push_back(s.next);transition.push_back(s.u);row["calibration_transitions"].push_back(transition);}
      row["input_span"]=high-low;row["calibrated_boxes"]=boxes(set);report["channels"].push_back(row);
    }
    report["wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();save(report,hold_calibration?argv[3]:argv[4]);return 0;
  }
  const bool hold_validation=argc==5&&std::string(argv[1])=="--validate-hold";
  if((argc==6&&std::string(argv[1])=="--validate")||hold_validation){
    auto model=YAML::LoadFile(argv[2]);YAML::Node report;
    const int schema=model["schema"].as<int>();
    require((schema==1||schema==2)&&model["status"].as<std::string>()=="calibrated_empirical","invalid calibration model");
    require(hold_validation==(model["scope"].as<std::string>()=="constant_stow_2ms"),"validation sampling/scope mismatch");
    auto samples=hold_validation?readHold(argv[3],report["holdout"]):read(argv[3],argv[4],report["holdout"],model["scope"].as<std::string>());
    require(report["holdout"]["model_signature"].as<std::string>()==model["training"]["model_signature"].as<std::string>(),"model signature mismatch");
    if(!hold_validation&&std::string(argv[3])==model["training"]["source"].as<std::string>())
      for(const auto &a:owners(argv[4]))for(const auto &b:owners(model["training"]["owner"].as<std::string>()))require(a!=b,"holdout overlaps calibration");
    unsigned covered=0,retained=0,point_covered=0;
    const unsigned channel_count=hold_validation?6u:14u;
    for(unsigned c=0;c<channel_count;++c){auto row=model["channels"][c];require(row["channel"].as<std::string>()==name(c),"unexpected channel");
      const auto frozen=restore(row);auto online=frozen;const double epsilon=row["epsilon_frozen"].as<double>();
      auto coef=row["point_coefficients"].as<std::vector<double>>();const unsigned delay=row["point_delay"].as<unsigned>();
      unsigned misses=0,point_misses=0;YAML::Node out;out["channel"]=name(c);
      require(samples[c].size()>=30,"insufficient holdout samples");
      for(const auto &s:samples[c]){
        const auto p=frozen.predict(s.y,s.previous,s.u);const double excess=std::max({0.,p.lower-s.next,s.next-p.upper});
        if(excess>1e-12){++misses;if(!out["first_frozen_miss"]){auto witness=YAML::Clone(s.context);witness["measured_previous"]=s.previous;witness["measured_current"]=s.y;witness["measured_next"]=s.next;witness["prediction_lower"]=p.lower;witness["prediction_upper"]=p.upper;witness["excess"]=excess;out["first_frozen_miss"]=witness;}}
        require(coef.size()==(schema==2?4:3),"coefficient dimension mismatch");
        const double predicted=s.y+coef[0]*(s.u[delay]-s.y)+coef[1]*(s.y-s.previous)+coef[2]+(schema==2?coef[3]*(s.u[delay]-s.u[delay+1]):0.);
        const double point_excess=std::abs(s.next-predicted)-epsilon;
        if(point_excess>1e-12){++point_misses;auto witness=YAML::Clone(s.context);witness["measured_previous"]=s.previous;witness["measured_next"]=s.next;
          witness["point_prediction"]=predicted;witness["excess"]=point_excess;
          if(!out["first_point_miss"])out["first_point_miss"]=witness;
          if(!out["worst_point_miss"]||point_excess>out["worst_point_miss"]["excess"].as<double>())out["worst_point_miss"]=witness;}
        if(online.valid()&&!online.update(s.y,s.previous,s.next,s.u))out["first_feedback_conflict"]=YAML::Clone(s.context);
      }
      out["samples"]=samples[c].size();out["frozen_box_misses"]=misses;out["frozen_point_misses"]=point_misses;
      out["feedback_not_rejected"]=online.valid();out["updated_boxes"]=boxes(online);
      covered+=misses==0;point_covered+=point_misses==0;retained+=online.valid();report["channels"].push_back(out);
    }
    report["frozen_box_covered_channels"]=covered;report["frozen_point_covered_channels"]=point_covered;report["feedback_not_rejected_channels"]=retained;
    report["status"]=covered==channel_count&&retained==channel_count?"passed_empirical_outer_coverage":"model_mismatch_detected";
    report["whole_body_confirmed"]=false;report["automatic_switch_permission"]=false;
    report["scope"]="empirical response validation; box nonrejection is weaker than exact parameter feasibility";
    report["sampling_s"]=hold_validation?.002:.02;
    report["wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();save(report,hold_validation?argv[4]:argv[5]);
    return covered==channel_count&&retained==channel_count?0:2;
  }
  throw std::invalid_argument("usage: --self-test | --calibrate LOG OWNERS MODEL.yaml SCOPE PROTOCOL | --validate MODEL.yaml LOG OWNERS REPORT.yaml | --calibrate-hold MANIFEST MODEL.yaml | --validate-hold MODEL.yaml MANIFEST REPORT.yaml");
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
