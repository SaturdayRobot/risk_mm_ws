#include <risk_mm_runtime/task_goals.hpp>
#include <yaml-cpp/yaml.h>
#include <iostream>
int main(int argc,char **argv){
 if(argc!=3)return 2;YAML::Node report;bool all=true;
 for(const auto &item:std::vector<std::pair<std::string,int>>{{"count_0",-1},{"count_42",42},{"count_256",256},{"count_257",-1},{"duplicate",-1},{"nonfinite",-1}}){
  YAML::Node row;row["case"]=item.first;bool passed=false;
  try{auto goals=risk_mm::loadTaskGoals(std::string(argv[1])+"/"+item.first+".yaml","s8_factory_hall_v1",argv[2]);row["loaded"]=goals.size();passed=item.second>=0 && int(goals.size())==item.second;}
  catch(const std::exception &e){row["reason"]=e.what();passed=item.second<0;}
  row["passed"]=passed;all=all&&passed;report["cases"].push_back(row);
 }
 report["status"]=all?"passed":"failed";std::cout<<report<<std::endl;return all?0:1;
}
