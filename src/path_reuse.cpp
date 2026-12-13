#include "el/path_residual.hpp"
#include <algorithm>
#include <cmath>

namespace el::scenario {
namespace {
struct Matched {
  ReuseCandidate source{};
  Hypothesis observed{};
  std::array<int,2> sides{};
  PathFeatures features{};
};

// Move the nearest knots with the observed lateral displacement of the box.
// Keep one proposal per candidate and the same deadline as neural repair.
// geometric_offsets 함수는 KN_Yeon 담당 (Git 이력 기준)
std::array<float,4> geometric_offsets(const Matched& match){
  std::array<float,4> offsets{};
  for(int k=0;k<4;++k){
    float strongest=0;
    for(int j=0;j<match.observed.count;++j){
      const auto* box=match.features.data()+7*j;
      const float weight=std::max(0.f,1.f-std::abs(box[0]*48-(k+1)*span)/span);
      if(weight>strongest){
        strongest=weight;
        offsets[k]=weight*std::clamp(box[4],-.12f,.12f);
      }
    }
  }
  return offsets;
}
}

// original_first 함수는 KN_Yeon 담당 (Git 이력 기준)
ReuseDecision original_first(const Request& req,const std::vector<ReuseCandidate>& candidates,
                            const PathResidual& model,Repair repair,double deadline,double (*now)()){
  ReuseDecision result;
  std::array<Matched,4> matches{};
  auto test=[&](const Matched& match,const std::array<float,4>& delta,bool corrected){
    const auto& source=match.source;
    if(!validate_correction(*source.frame,req,*source.path,match.observed,match.sides,delta,result.path))return false;
    const double decision=now();
    if(decision>source.expires || (corrected && decision>=deadline))return false;
    result.rank=source.rank;
    result.path.created=source.path->created;
    result.path.generation=req.generation;
    result.repaired=corrected;
    return true;
  };
  if(req.returns.size()<2)return result;
  for(const auto& c:candidates){
    if(now()>c.expires)continue;
    auto& match=matches[result.eligible];
    if(!associate_path(*c.frame,req,*c.path,match.features,match.observed,match.sides))continue;
    match.source=c;
    ++result.eligible;
    ++result.raw_checks;
    if(test(match,{},false))return result;
    if(result.eligible==int(matches.size()))break;
  }
  for(int i=0;i<result.eligible;++i){
    auto& match=matches[i];
    const auto& c=match.source;
    const double start=now();
    if(start>=deadline){result.budget_expired=true;break;}
    if(start>c.expires)continue;
    std::array<float,4> delta{};
    if(repair==Repair::geometry){
      delta=geometric_offsets(match);
    }else{
      finish_path_features(*c.frame,req,*c.path,match.observed,match.features);
      if(now()>=deadline){result.budget_expired=true;break;}
      ++result.inferences;
      bool changed=false;
      if(!model.predict(match.features,delta,changed)||!changed)continue;
    }
    if(std::none_of(delta.begin(),delta.end(),[](float d){return d!=0;}))continue;
    ++result.changes;
    ++result.repair_checks;
    if(test(match,delta,true))return result;
  }
  result.budget_expired=result.eligible && now()>=deadline;
  return result;
}
}
