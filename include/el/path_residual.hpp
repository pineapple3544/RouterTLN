#pragma once
#include "el/scenario_plan.hpp"
#include <memory>
#include <string>
namespace el::scenario {
using PathFeatures=std::array<float,180>;
class PathResidual {
 public:
  explicit PathResidual(const std::string& weights);
  ~PathResidual();
  // enabled 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool enabled()const{return bool(impl_);}
  bool predict(const PathFeatures&,std::array<float,4>& knots,bool& changed)const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
bool associate_path(const Frame&,const Request&,const Path&,PathFeatures&,Hypothesis&,std::array<int,2>&);
void finish_path_features(const Frame&,const Request&,const Path&,const Hypothesis&,PathFeatures&);
struct ReuseCandidate {
  const Frame* frame;
  const Path* path;
  int rank;
  double expires;
};
enum class Repair { network, geometry };
struct ReuseDecision {
  Path path{};
  int rank=-1, eligible=0, raw_checks=0, repair_checks=0, inferences=0, changes=0;
  bool repaired=false, budget_expired=false;
};
ReuseDecision original_first(const Request&,const std::vector<ReuseCandidate>&,const PathResidual&,
                             Repair,double repair_deadline,double (*now)());
bool path_inputs(const Frame& source,const Request& current,const Path& prior,
                 PathFeatures& features,Hypothesis& fitted,std::array<int,2>& sides);
bool validate_correction(const Frame& source,const Request& current,const Path& prior,
                         const Hypothesis& fitted,const std::array<int,2>& sides,
                         const std::array<float,4>& knots,Path& result);
}
