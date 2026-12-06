#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace risk_mm {
// Conditional on a proven complete error-state enclosure |e+| <= M|e|+d.
// This object does not identify M/d or certify a physical robot by itself.
struct TerminalBoxResult {
  bool confirmed{false};
  std::vector<double> radius,image_radius;
  unsigned iterations{0};
};
inline double outwardAdd(double a,double b) {
  if(a==0. && b==0.)return 0.;
  return std::nextafter(a+b,std::numeric_limits<double>::infinity());
}
inline double outwardProduct(double a,double b) {
  if(a==0. || b==0.)return 0.;
  return std::nextafter(a*b,std::numeric_limits<double>::infinity());
}
inline std::vector<double> terminalImage(const std::vector<std::vector<double>>& M,
    const std::vector<double>& d,const std::vector<double>& radius) {
  const auto n=d.size();
  if(!n || M.size()!=n || radius.size()!=n)throw std::invalid_argument("terminal state dimension");
  std::vector<double> image(n);
  for(std::size_t i=0;i<n;++i){
    if(M[i].size()!=n || !std::isfinite(d[i]) || d[i]<0. ||
       !std::isfinite(radius[i]) || radius[i]<0.)throw std::invalid_argument("invalid terminal bound");
    image[i]=d[i];
    for(std::size_t j=0;j<n;++j){
      if(!std::isfinite(M[i][j]) || M[i][j]<0. || !std::isfinite(radius[j]) || radius[j]<0.)
        throw std::invalid_argument("invalid terminal coupling");
      image[i]=outwardAdd(image[i],outwardProduct(M[i][j],radius[j]));
    }
  }
  return image;
}
// Increasing search for a sufficient invariant box, bounded by the caller's
// independently valid local domain. Failure is not physical infeasibility.
inline TerminalBoxResult constructTerminalBox(const std::vector<std::vector<double>>& M,
    const std::vector<double>& d,const std::vector<double>& ceiling,unsigned budget=1000) {
  if(!budget || ceiling.size()!=d.size())throw std::invalid_argument("invalid terminal search");
  for(double r:ceiling)if(!std::isfinite(r)||r<0.)throw std::invalid_argument("invalid terminal ceiling");
  TerminalBoxResult out;out.radius=d;
  for(unsigned k=0;k<budget;++k){
    out.iterations=k+1;out.image_radius=terminalImage(M,d,out.radius);
    bool contained=true;
    for(std::size_t i=0;i<d.size();++i){
      if(out.radius[i]>ceiling[i] || out.image_radius[i]>ceiling[i])return out;
      contained=contained && out.image_radius[i]<=out.radius[i];
    }
    if(contained){out.confirmed=true;return out;}
    for(std::size_t i=0;i<d.size();++i)
      if(out.image_radius[i]>out.radius[i])out.radius[i]=
        std::min(ceiling[i],outwardAdd(outwardProduct(out.image_radius[i],1.001),1e-12));
  }
  return out;
}
struct StateBox {std::vector<double> lower,upper;};
inline void validateBox(const StateBox& b) {
  if(b.lower.empty() || b.lower.size()!=b.upper.size())throw std::invalid_argument("state box dimension");
  for(std::size_t i=0;i<b.lower.size();++i)
    if(!std::isfinite(b.lower[i]) || !std::isfinite(b.upper[i]) || b.lower[i]>b.upper[i])
      throw std::invalid_argument("invalid state box");
}
inline bool containsBox(const StateBox& outer,const StateBox& inner) {
  validateBox(outer);validateBox(inner);
  if(outer.lower.size()!=inner.lower.size())throw std::invalid_argument("state box mismatch");
  for(std::size_t i=0;i<outer.lower.size();++i)
    if(inner.lower[i]<outer.lower[i] || inner.upper[i]>outer.upper[i])return false;
  return true;
}
inline bool intersectBoxes(const StateBox& hold,const StateBox& entry,StateBox& result) {
  validateBox(hold);validateBox(entry);
  if(hold.lower.size()!=entry.lower.size())throw std::invalid_argument("entry state dimension");
  StateBox intersection=hold;
  for(std::size_t i=0;i<hold.lower.size();++i){
    intersection.lower[i]=std::max(hold.lower[i],entry.lower[i]);
    intersection.upper[i]=std::min(hold.upper[i],entry.upper[i]);
    if(intersection.lower[i]>intersection.upper[i])return false;
  }
  result=std::move(intersection);return true;
}
} // namespace risk_mm
