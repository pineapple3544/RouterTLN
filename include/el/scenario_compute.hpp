#pragma once
#include <algorithm>
#include <limits>

namespace el::scenario {
enum class ComputeLevel { fixed, full, reduced, primary_only };

// compute_name 함수는 KN_Yeon 담당 (Git 이력 기준)
inline const char* compute_name(ComputeLevel level){
  switch(level){
    case ComputeLevel::fixed: return "off";
    case ComputeLevel::full: return "full";
    case ComputeLevel::reduced: return "reduced";
    case ComputeLevel::primary_only: return "primary_only";
  }
  return "unknown";
}

// Owned by the control thread. Require sustained headroom to restore each tier.
class ComputeGovernor {
 public:
  // level 함수는 KN_Yeon 담당 (Git 이력 기준)
  ComputeLevel level() const { return level_; }
  // enable 함수는 KN_Yeon 담당 (Git 이력 기준)
  void enable(bool enabled){
    if(!enabled || level_==ComputeLevel::fixed){
      level_=enabled?ComputeLevel::full:ComputeLevel::fixed;
      healthy_=0;
    }
  }
  // observe 함수는 KN_Yeon 담당 (Git 이력 기준)
  void observe(double elapsed_ms,double deadline_ms){
    if(level_==ComputeLevel::fixed)return;
    if(elapsed_ms>=deadline_ms){
      level_=ComputeLevel::primary_only;
    }else if(elapsed_ms>=.8*deadline_ms){
      if(level_==ComputeLevel::full)level_=ComputeLevel::reduced;
    }else if(elapsed_ms<=.6*deadline_ms && level_!=ComputeLevel::full){
      if(++healthy_<8)return;
      level_=level_==ComputeLevel::primary_only?ComputeLevel::reduced:ComputeLevel::full;
    }
    healthy_=0;
  }
  // allow_smoothing 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool allow_smoothing(double elapsed_ms,double deadline_ms) const {
    return level_==ComputeLevel::fixed ||
           (level_!=ComputeLevel::primary_only && elapsed_ms<.8*deadline_ms);
  }
 private:
  ComputeLevel level_=ComputeLevel::fixed;
  int healthy_=0;
};

// Times are monotonic seconds. Budget includes the primary solve and, when
// adaptive, reserves the last fifth of the request interval for a fresh plan.
struct SpeculationLimits {
  double until;
  int refinements,batch,hypothesis_cap;
};
// speculation_limits 함수는 KN_Yeon 담당 (Git 이력 기준)
inline SpeculationLimits speculation_limits(ComputeLevel level,double started,double submitted,
                                            double period,double budget_ms,int full_batch){
  const bool reduced=level==ComputeLevel::reduced;
  double until=started+.001*budget_ms*(reduced?.5:1.);
  if(level!=ComputeLevel::fixed)until=std::min(until,submitted+.8*period);
  if(level==ComputeLevel::primary_only)return {started,0,0,0};
  return {until,reduced?6:24,reduced?1:full_batch,reduced?2:std::numeric_limits<int>::max()};
}
}
