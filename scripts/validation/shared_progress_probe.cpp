#include <optimizer/shared_progress.hpp>
#include <iomanip>
#include <iostream>
int main() {
  double length,initial,terminal,floor,duration;
  std::cout<<std::setprecision(17);
  while(std::cin>>length>>initial>>terminal>>floor>>duration) {
    try {const double minimum=remani_planner::sharedProgressMinimumSpeed(length,duration,initial,terminal);
      const double limit=remani_planner::sharedProgressDurationLimit(length,initial,terminal,floor);
      std::cout<<minimum<<' '<<limit<<'\n';}
    catch(const std::exception &){std::cout<<"invalid\n";}
  }
}
