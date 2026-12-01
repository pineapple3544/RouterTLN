#include "el/path_residual.hpp"
#include <torch/torch.h>
namespace el::scenario {
struct PathResidual::Impl {
  torch::nn::Sequential net{torch::nn::Linear(180,128),torch::nn::ReLU(),torch::nn::Linear(128,96),
                            torch::nn::ReLU(),torch::nn::Linear(96,5)};
};
PathResidual::PathResidual(const std::string& weights){
  if(weights.empty())return;
  impl_=std::make_unique<Impl>();
  torch::load(impl_->net,weights,torch::kCPU);
  impl_->net->eval();
  PathFeatures zero{};std::array<float,4> knots{};bool changed=false;
  if(!predict(zero,knots,changed))throw std::runtime_error("invalid path residual");
}
PathResidual::~PathResidual()=default;
bool PathResidual::predict(const PathFeatures& x,std::array<float,4>& knots,bool& changed)const{
  torch::InferenceMode guard;
  auto input=torch::from_blob(const_cast<float*>(x.data()),{1,180},torch::kFloat32);
  auto out=impl_->net->forward(input).contiguous();
  const float* raw=out.data_ptr<float>();
  for(int i=0;i<5;++i)if(!std::isfinite(raw[i]))return false;
  changed=raw[4]>=0; // trained sigmoid cutoff 0.5
  for(int i=0;i<4;++i)knots[i]=changed?raw[i]:0.f;
  return true;
}
}
