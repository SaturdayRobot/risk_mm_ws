#include <path_searching/state_key.hpp>
#include <map>
#include <vector>
#include <limits>
#include <stdexcept>
#include <iostream>
int main(){
 std::vector<int> layers{std::numeric_limits<int>::min(),-1,0,127,128,255,256,4096,std::numeric_limits<int>::max()};
 std::string previous;
 for(int x:layers){auto k=mani_sample::layerKey(x);if(!previous.empty() && !(previous<k))throw std::runtime_error("layer order");previous=k;}
 std::map<std::string,int> pool;
 for(int i=0;i<5000;++i){pool.emplace(mani_sample::layerKey(i)+":0:1:-1",i);pool.emplace(mani_sample::layerKey(i)+":1:0:-1",i);}
 if(pool.size()!=10000)throw std::runtime_error("layer aliases");
 for(int i=0;i<5000;++i){auto first=pool.lower_bound(mani_sample::layerKey(i));auto end=pool.lower_bound(mani_sample::layerKey(i+1));int n=0;for(;first!=end;++first){if(first->second!=i)throw std::runtime_error("cross-layer retrieval");++n;}if(n!=2)throw std::runtime_error("lost node");}
 if(std::string(1,0)!=std::string(1,256))throw std::runtime_error("expected old regression not reproduced");
 std::cout<<"{\"status\":\"passed\",\"signed_edge_cases\":9,\"layers\":5000,\"nodes\":10000,\"old_0_256_alias_reproduced\":true,\"full_range_order\":true,\"all_lower_bound_ranges_correct\":true}\n";
}
