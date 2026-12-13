#include "el/scenario_plan.hpp"
#include "el/scenario_guide.hpp"
#include "el/path_residual.hpp"
#include "el/scenario_motion_search.hpp"
#include "el/passage_search.hpp"
#include <iostream>
#include <vector>
#include <stdexcept>
using namespace el::scenario;
// require 함수는 KN_Yeon 담당 (Git 이력 기준)
static void require(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(){
  std::vector<uint8_t> cells(300*100,Free);
  MapView map{cells.data(),300,100,.04f,-2,-2};
  Frame frame{};frame.car.v=1.f;
  for(int i=0;i<points;++i)frame.ref[i]={i*station_step,0,0,-.55f,.55f,-.8f,.8f};
  Path p;require(evaluate(frame,map,{},0,p)<invalid_cost,"clear line");
  require(p.p[points-1].speed==0,"terminal stop profile");
  {
    Hypothesis prior_box;prior_box.count=1;prior_box.boxes[0]={2,.55f,.15f};
    Path prior,corrected;
    require(evaluate(frame,map,prior_box,0,prior)<invalid_cost,"clear right-side prior");
    Request current;current.frame=frame;current.map=map;current.cells=cells;
    PathFeatures input;Hypothesis fitted;std::array<int,2> side{};
    current.returns={{{1.94f,.53f}}};
    require(!path_inputs(frame,current,prior,input,fitted,side),"association needs two returns");
    current.returns.push_back({1.95f,.55f});
    require(path_inputs(frame,current,prior,input,fitted,side),"matched same-side prior");
    require(side[0]==-1&&input[5]==-1&&input[6]==2.f/12&&input[7]==0,"obstacle slot encoding");
    std::array<float,4> delta={-.06f,-.05f,0,0};
    require(validate_correction(frame,current,prior,fitted,side,delta,corrected),"safe lateral correction");
    require(fabsf(corrected.p[12].y-prior.p[12].y-delta[0])<1.e-5f,"first predicted knot changes geometry");
    require(corrected.p[48].speed==0&&corrected.path_corrected,"corrected path brakes to rest");
    side[0]=1;
    require(!validate_correction(frame,current,prior,fitted,side,delta,corrected),"reject passage-side change");
    side[0]=-1;current.frame.car.y=1;
    require(!validate_correction(frame,current,prior,fitted,side,delta,corrected),"reject disconnected current pose");
    current.frame.car=frame.car;
    for(int y=0;y<map.height;++y)current.cells[y*map.width+100]=Occupied;
    require(!validate_correction(frame,current,prior,fitted,side,delta,corrected),"reject newly occupied corridor");
  }
  require(evaluate(frame,map,{},lattice_candidates,p)<invalid_cost,"forward rollout on clear line");
  require(p.p[points-1].speed==0,"rollout keeps terminal stop");
  for(int i=1;i<points;++i){
    const float ds=p.p[i].s-p.p[i-1].s;
    require(ds>0 && fabsf(atanf(.3302f*p.p[i].kappa))<=.39f,"rollout steering bound");
  }
  Hypothesis h{};h.count=1;h.boxes[0]={3,0,.30f};
  require(evaluate(frame,map,h,0,p)==invalid_cost,"nominal collides");
  bool bypass=false;for(int k=1;k<candidates&&!bypass;++k)bypass=evaluate(frame,map,h,k,p)<invalid_cost;
  require(bypass,"bypass exists");
  PathPoint car{};
  h.boxes[0]={0,.30f,.30f};
  require(collision(map,h,car,0),"30 cm square corner at 45 degrees");
  h.boxes[0].y=.33f;
  require(!collision(map,h,car,0),"outside circumscribed footprint");
  cells[50*300+125]=Occupied;PathPoint hit{};hit.x=3;hit.y=0;
  require(collision(map,{},hit,.04f),"actual obstacle cell");
  auto guided_frame=frame;
  require(build_observed_guide(guided_frame,map),"connected guide around observed obstacle");
  require(fabsf(guided_frame.guide[24])>.15f,"guide clears the observed obstacle");
  auto connected=search_motion(guided_frame,map);
  require(connected.candidate>=0&&connected.p[points-1].speed==0,"steering sequence has braking reserve");
  for(const auto& q:connected.p)require(!collision(map,{},q,0),"steering sequence clears occupied cells");
  {
    PassageField field(map,guided_frame);
    const Path pass=search_passage(guided_frame,map,field);
    require(pass.candidate>=0 && pass.p[points-1].speed==0,"forward pass must reach the goal section");
    for(const auto& q:pass.p){
      require(!collision(map,{},q,.04f),"pass intersects inflated obstacle");
      auto nose=q;nose.x+=.13f*cosf(q.yaw);nose.y+=.13f*sinf(q.yaw);
      require(!collision(map,{},nose,.02f),"front clearance on a pass");
    }
  }
  cells[50*300+125]=Free;
  // A near-field trajectory can terminate at rest before a blocked far section.
  for(int y=0;y<100;++y)cells[y*300+162]=Occupied;
  auto blocked_frame=frame;
  require(!build_observed_guide(blocked_frame,map),"no guide through full-width wall");
  PassageField closed(map,blocked_frame);
  require(search_passage(blocked_frame,map,closed).candidate<0,"no pass through full-width wall");
  for(int k=0;k<candidates;++k)
    require(evaluate(frame,map,{},k,p)==invalid_cost,"full horizon must reject barrier");
  Frame short_frame=frame;short_frame.spacing=station_step*.5f;
  for(int i=0;i<points;++i)short_frame.ref[i].x=i*short_frame.spacing;
  require(evaluate(short_frame,map,{},0,p)<invalid_cost&&p.p[points-1].speed==0,
          "short horizon must preserve terminal braking");
  std::cout<<"scenario geometry tests passed\n";
}
