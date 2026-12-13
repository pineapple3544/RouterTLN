#include "el/path_residual.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <stdexcept>

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  if(argc!=3)throw std::invalid_argument("expected checkpoint and held-out fixtures");
  el::scenario::PathResidual model(argv[1]);
  std::ifstream fixture(argv[2]);
  const auto examples=nlohmann::json::parse(fixture);
  for(const auto& row:examples){
    bool changed=false;
    std::array<float,4> actual{};
    auto features=row.at("features").get<el::scenario::PathFeatures>();
    auto expected=row.at("knots_m").get<std::array<float,4>>();
    if(!model.predict(features,actual,changed)||changed!=row.at("gate").get<bool>())
      throw std::runtime_error("path residual gate differs from training inference");
    for(int i=0;i<4;++i)if(std::abs(actual[i]-expected[i])>1.e-5f)
      throw std::runtime_error("path residual knot differs from training inference");
  }
}
