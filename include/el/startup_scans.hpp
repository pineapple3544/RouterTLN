#pragma once
#include <cmath>

namespace el {
// Respond to new frames without running a second controller thread.
// Keep the watchdog tick even if the bridge stops advancing. A burst
// can contribute intermediate scans for registration but no commands
// on duplicated or nearly simultaneous sensor stamps.
// due_on_scan 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool due_on_scan(double elapsed,double stamp,double previous,double held){
  if(elapsed>=.025)return true;
  return elapsed>=.006 && stamp-previous>=.006 && stamp>held;
}

// Prior to any motion the bridge can send sensor data before its first
// physics step, then pause to initialize. Wait at zero until both clocks
// show a continuous stream. Never use this gate to rearm a running car.
class StartupScans {
  // The simulator may emit scans for more than two seconds before
  // pausing to initialize physics. A pause restarts both idle timers.
  static constexpr double window_s=4.;
  double start_received_=-1, start_stamp_=-1;
  double received_=-1, stamp_=-1;

 public:
  // reset 함수는 KN_Yeon 담당 (Git 이력 기준)
  void reset(){*this=StartupScans{};}

  // ready 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool ready(double received,double stamp,double age){
    if(!std::isfinite(received) || !std::isfinite(stamp) || !(age>=0 && age<=.15)){
      reset();
      return false;
    }
    if(stamp==stamp_)return false;
    if(start_received_<0 || received<received_ || stamp<stamp_ ||
       stamp-stamp_>.15 || received-received_>.15){
      start_received_=received;
      start_stamp_=stamp;
    }
    stamp_=stamp;
    received_=received;
    return stamp-start_stamp_>=window_s && received-start_received_>=window_s;
  }
};
} // namespace el
