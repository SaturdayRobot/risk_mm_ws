#pragma once
#include <limits>
#include <string>

namespace mani_sample {
// Keep the layer prefix unique and lexicographically ordered over all int
// layers. A one-byte prefix aliases 0 and 256 in long search paths.
inline std::string layerKey(int layer) {
  const auto value=static_cast<long long>(layer)-std::numeric_limits<int>::min();
  auto text=std::to_string(value);
  return std::string(10-text.size(),'0')+text+":";
}
}
