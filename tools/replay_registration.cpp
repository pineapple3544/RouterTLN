#include "el/scan_localizer.hpp"
#include "el/scenarios.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace el;

int main(int argc,char** argv){
  if(argc!=4 && argc!=5){std::cerr<<"usage: el_replay_registration MAP WAYPOINTS TRACE [--verify-motion]\n";return 2;}
  Memory walls(argv[1]);Track track(argv[2]);orient_track(track,false);
  if(argc==5 && std::string(argv[4])!="--verify-motion")return 2;
  ScanLocalizer estimator(walls,argc==5);
  std::ifstream input(argv[3],std::ios::binary);
  if(!input)return 2;
  std::cout<<"stamp,dt,pred_m,fit_m,pred_v,fit_v,loss,prior_used,cmd_speed,cmd_steer,accepted,reason,x,y,yaw\n"<<std::setprecision(15);
  Scan frame;frame.explicit_angles=true;
  Control command{};
  double last_accepted=-1;
  while(input.peek()!=std::char_traits<char>::eof()){
    input.read(reinterpret_cast<char*>(&frame.stamp),sizeof(frame.stamp));
    for(float* value:{&command.steer,&command.speed,&frame.range_max})
      input.read(reinterpret_cast<char*>(value),sizeof(float));
    for(auto* a:{&frame.ranges,&frame.valid,&frame.angles})
      input.read(reinterpret_cast<char*>(a->data()),beams*sizeof(float));
    if(!input){std::cerr<<"truncated scan record\n";return 1;}
    RegistrationFit fit{};
    // An alternative estimator can accept a frame the recorded controller
    // rejected. Its normal ROS entry point would then skip a repeated stamp.
    const bool skipped=frame.stamp<=last_accepted;
    const auto pose=skipped?std::optional<State>{}:estimator.update(frame,track,command,&fit);
    if(pose)last_accepted=frame.stamp;
    std::cout<<frame.stamp<<','<<fit.dt<<','<<fit.pred_m<<','<<fit.fit_m<<','<<fit.pred_v<<','<<fit.fit_v<<','<<fit.loss<<','<<fit.previous_prior<<','<<command.speed<<','<<command.steer<<','<<bool(pose)<<','<<(skipped?"skipped_stamp":pose?"ok":estimator.rejection())<<','<<(pose?pose->x:0)<<','<<(pose?pose->y:0)<<','<<(pose?pose->yaw:0)<<'\n';
  }
}
