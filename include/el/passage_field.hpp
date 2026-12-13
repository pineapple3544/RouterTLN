#pragma once
#include "el/scenario_plan.hpp"
#include <algorithm>
#include <queue>
#include <utility>
#include <vector>
namespace el::scenario {
// Cost-to-go through the current observed map. This is a search heuristic;
// feasibility is still checked with an oriented vehicle and steering limits.
class PassageField {
  float res_,x0_,y0_;
  int w_,h_;
  std::vector<float> clearance_,cost_,line_,side_cost_;
  // index 함수는 KN_Yeon 담당 (Git 이력 기준)
  int index(float x,float y)const{
    int u=int(floorf((x-x0_)/res_)),v=int(floorf((y-y0_)/res_));
    return u>=0&&v>=0&&u<w_&&v<h_?v*w_+u:-1;
  }
 public:
  // PassageField 함수는 KN_Yeon 담당 (Git 이력 기준)
  PassageField(MapView map,const Frame& frame,const std::vector<PassPreference>& sides={}):res_(2*map.resolution),x0_(map.x0),y0_(map.y0),
      w_(map.width/2),h_(map.height/2),clearance_(w_*h_,100.f),cost_(w_*h_,INFINITY),line_(w_*h_,12.f),side_cost_(w_*h_,0){
    for(const auto& ref:frame.ref){
      const int k=index(ref.x,ref.y);if(k>=0)line_[k]=0;
    }
    std::vector<uint8_t> unseen(w_*h_);
    for(int y=0;y<h_;++y)for(int x=0;x<w_;++x){
      const int k=y*w_+x,i=2*y*map.width+2*x;
      const float wx=x0_+(x+.5f)*res_,wy=y0_+(y+.5f)*res_;
      for(const auto& side:sides){
        const float dx=wx-side.x,dy=wy-side.y;
        const float along=dx*side.tx+dy*side.ty,lat=dy*side.tx-dx*side.ty;
        if(fabsf(along)<1.15f && fabsf(lat)<2.3f && lat*side.bias<0.f)
          side_cost_[k]+=fabsf(side.bias)*(1.f-fabsf(along)/1.15f);
      }
      unseen[k]=map.data[i]==Unknown && map.data[i+1]==Unknown &&
                map.data[i+map.width]==Unknown && map.data[i+map.width+1]==Unknown;
      if(!x||!y||x+1==w_||y+1==h_||map.data[i]==Occupied||map.data[i+1]==Occupied||
         map.data[i+map.width]==Occupied||map.data[i+map.width+1]==Occupied)
        clearance_[k]=0;
    }
    for(int dir:{1,-1})for(int row=1;row<h_-1;++row)for(int col=1;col<w_-1;++col){
      int y=dir>0?row:h_-1-row,x=dir>0?col:w_-1-col,k=y*w_+x,prev=k-dir*w_;
      line_[k]=std::min({line_[k],line_[k-dir]+res_,line_[prev]+res_,line_[prev+1]+1.4142f*res_,line_[prev-1]+1.4142f*res_});
      clearance_[k]=std::min({clearance_[k],clearance_[k-dir]+res_,clearance_[prev]+res_,
                              clearance_[prev+1]+1.4142f*res_,clearance_[prev-1]+1.4142f*res_});
    }
    using CellCost=std::pair<float,int>;
    std::priority_queue<CellCost,std::vector<CellCost>,std::greater<CellCost>> frontier;
    const auto& goal=frame.ref[points-1];
    // The destination is a cross-section: a box at a single waypoint must
    // not invalidate all the lanes which reach that station.
    for(float d=goal.lo;d<=goal.hi;d+=res_*.5f){
      const int k=index(goal.x-d*sinf(goal.yaw),goal.y+d*cosf(goal.yaw));
      if(k<0||clearance_[k]<.17f)continue;
      const float c=.25f*fabsf(d);
      if(c<cost_[k]){cost_[k]=c;frontier.emplace(c,k);}
    }
    while(!frontier.empty()){
      auto [c,k]=frontier.top();frontier.pop();
      if(c!=cost_[k]||c>22.f)continue;
      for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
        if(!dx&&!dy)continue;
        const int n=k+dy*w_+dx;
        if(clearance_[n]<.155f)continue;
        const float squeeze=fmaxf(0.f,.53f-clearance_[n]);
        const float step=res_*(dx&&dy?1.4142f:1.f)*(1.f+side_cost_[n]+14.f*squeeze*squeeze+.35f*unseen[n]+1.8f*fmaxf(0.f,line_[n]-.45f));
        if(c+step<cost_[n]){cost_[n]=c+step;frontier.emplace(c+step,n);}
      }
    }
  }
  // distance 함수는 KN_Yeon 담당 (Git 이력 기준)
  float distance(float x,float y)const{
    const int k=index(x,y);
    return k>=0?std::min(25.f,cost_[k]):25.f;
  }
  // side_cost 함수는 KN_Yeon 담당 (Git 이력 기준)
  float side_cost(float x,float y)const{
    const int k=index(x,y);return k>=0?side_cost_[k]:0.f;
  }
  // line_distance 함수는 KN_Yeon 담당 (Git 이력 기준)
  float line_distance(float x,float y)const{
    const int k=index(x,y);return k>=0?line_[k]:12.f;
  }
  // clearance 함수는 KN_Yeon 담당 (Git 이력 기준)
  float clearance(float x,float y)const{
    const int k=index(x,y);return k>=0?clearance_[k]:0.f;
  }
};
}
