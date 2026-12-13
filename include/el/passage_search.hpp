#pragma once
#include "el/passage_field.hpp"
#include "el/passage_dynamics.hpp"
#include <array>
#include <unordered_map>
namespace el::scenario {
// Hybrid A* may take a longer arc than the reference at an occluded hairpin.
// Its terminal section, collision checks and speed profile are map-relative.
struct PassageGate {
  float x,y,tx,ty;
  int side;
  // allows 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool allows(float px,float py)const{
    const float dx=px-x,dy=py-y;
    return fabsf(dx*tx+dy*ty)>.16f || side*(dy*tx-dx*ty)>0;
  }
};
// search_clearance_class 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Path search_clearance_class(const Frame& frame,MapView map,const PassageField& field,float reserve,const Path* prior,int prior_near,bool fine=false,bool dynamic=false,const PassageGate* gate=nullptr,float approach_speed=0){
  struct Node {float x,y,yaw,steer,cost,length;int parent;float target;float rate=0,slip=0;};
  using Open=std::pair<float,int>;
  std::priority_queue<Open,std::vector<Open>,std::greater<Open>> open;
  std::vector<Node> nodes;nodes.reserve(9000);
  std::unordered_map<uint64_t,float> visited;visited.reserve(8000);
  const float ds=fine?.045f:.10f,sel_speed=fmaxf(fine?.55f:1.8f,frame.car.v);
  const float cell=fine?.06f:.12f,angle_bin=fine?.08f:.14f,steer_bin=fine?.105f:.17f;
  const PassageDynamics dynamics(dynamic?sel_speed:3.f,dynamic?ds:0.f);
  // An entry planned at cruise speed for the entire chicane misses
  // steering room gained while braking. Integrate the responses once per
  // distance, then share them across branches at equal arc length.
  std::vector<float> speeds;
  std::vector<PassageDynamics> slowing;
  if(dynamic && approach_speed>0 && frame.brake>0){
    const float target=fmaxf(1.5f,approach_speed);
    for(int i=0;i*ds<9.f+3*ds;++i){
      const float v=sqrtf(fmaxf(target*target,sel_speed*sel_speed-2*frame.brake*i*ds));
      speeds.push_back(v);
      slowing.emplace_back(v,ds);
      if(v<=target+.001f)break;
    }
  }
  auto advance=[&](Node& n,float target,bool delayed){
    const float initial=n.steer;
    const int i=speeds.empty()?0:std::min(int(std::lround(n.length/ds)),int(speeds.size()-1));
    const float speed=speeds.empty()?sel_speed:speeds[i];
    if(!delayed)n.steer+=clamp(target-n.steer,-2.9f*ds/speed,2.9f*ds/speed);
    if(dynamic){
      const auto end=(slowing.empty()?dynamics:slowing[i]).step(n.rate,n.slip,.5f*(initial+n.steer));
      const float direction=n.yaw+.5f*(end.turn+n.slip+end.slip);
      n.x+=ds*cosf(direction);n.y+=ds*sinf(direction);n.yaw=wrap(n.yaw+end.turn);
      n.length+=ds;n.rate=end.rate;n.slip=end.slip;return;
    }
    const float turn=ds*tanf(n.steer)/.3302f;
    n.x+=ds*cosf(n.yaw+.5f*turn);n.y+=ds*sinf(n.yaw+.5f*turn);n.yaw=wrap(n.yaw+turn);n.length+=ds;
  };
  auto key=[&](const Node& n){
    const unsigned x=unsigned(fmaxf(0.f,(n.x-map.x0)/cell)),y=unsigned(fmaxf(0.f,(n.y-map.y0)/cell));
    const unsigned yaw=unsigned((wrap(n.yaw)+3.14160f)/angle_bin),steer=unsigned((n.steer+.42f)/steer_bin);
    return (uint64_t(y)<<32)|(uint64_t(x)<<16)|(yaw<<4)|steer;
  };
  nodes.push_back({frame.car.x,frame.car.y,frame.car.yaw,frame.car.steer,0,0,-1,frame.car.steer,frame.car.yaw_rate,frame.slip});
  open.emplace(0,0);
  const auto& goal=frame.ref[points-1];
  std::array<PathPoint,18> prior_samples{};
  int prior_count=0;
  if(prior && prior_near>=0){
    int j=prior_near;
    for(int i=0;i<int(prior_samples.size());++i){
      const float along=prior->p[prior_near].s+(i+1)*ds;
      while(j<points-1 && prior->p[j].s<along)++j;
      if(j==points-1 || collision(map,{},prior->p[j],.09f)){prior_count=0;break;}
      prior_samples[prior_count++]=prior->p[j];
    }
  }
  int chosen=-1;
  const std::array<float,7> actions=fine?std::array<float,7>{0.f,-.16f,.16f,-.30f,.30f,-.40f,.40f}:std::array<float,7>{0.f,-.13f,.13f,-.26f,.26f,-.39f,.39f};
  for(int expanded=0;!open.empty() && expanded<(approach_speed>0?2600:gate?900:(fine?6800:3800));++expanded){
    const int parent=open.top().second;open.pop();
    const Node from=nodes[parent];
    if(parent && from.cost>visited[key(from)]+.001f)continue;
    const float gx=from.x-goal.x,gy=from.y-goal.y;
    const float along=gx*cosf(goal.yaw)+gy*sinf(goal.yaw);
    const float lateral=-gx*sinf(goal.yaw)+gy*cosf(goal.yaw);
    if(from.length>2 && fabsf(along)<.30f && lateral>=goal.lo && lateral<=goal.hi &&
       fabsf(wrap(from.yaw-goal.yaw))<.72f){chosen=parent;break;}
    if(from.length>9.f)continue;
    for(float target:actions){
      Node n=from;n.parent=parent;n.target=target;
      float risk=0;bool safe=true;
      for(int sub=0;sub<3;++sub){
        advance(n,target,!parent && !sub);
        if(gate && !gate->allows(n.x,n.y)){safe=false;break;}
        const float c=cosf(n.yaw),s=sinf(n.yaw);
        const float clear=std::min({field.clearance(n.x-.24f*c,n.y-.24f*s),
                                    field.clearance(n.x,n.y),field.clearance(n.x+.38f*c,n.y+.38f*s)});
        const float pad=.07f+reserve*fminf(1.f,n.length/.65f);
        if(clear<.34f+reserve){
          PathPoint pose{};pose.x=n.x;pose.y=n.y;pose.yaw=n.yaw;
          if(collision(map,{},pose,pad)){safe=false;break;}
          pose.x+=.13f*c;pose.y+=.13f*s;
          if(collision(map,{},pose,pad-.025f)){safe=false;break;}
        }
        const float squeeze=fmaxf(0.f,.52f-clear);
        risk+=ds*(field.side_cost(n.x,n.y)+14.f*squeeze*squeeze+.34f*fabsf(target)+1.8f*fmaxf(0.f,field.line_distance(n.x,n.y)-.45f));
        const int slot=int(std::lround(n.length/ds))-1;
        if(slot>=0 && slot<prior_count){
          const auto& ref=prior_samples[slot];
          const float lateral=-(n.x-ref.x)*sinf(ref.yaw)+(n.y-ref.y)*cosf(ref.yaw);
          const float heading=wrap(n.yaw-ref.yaw);
          risk+=ds*(2.5f*fabsf(lateral)+.9f*fabsf(heading));
        }
      }
      if(!safe)continue;
      n.cost+=3*ds+risk+.18f*fabsf(target-from.steer);
      const auto k=key(n);auto [it,inserted]=visited.emplace(k,n.cost);
      if(!inserted && it->second<=n.cost)continue;
      it->second=n.cost;
      const float remaining=field.distance(n.x,n.y);
      open.emplace(n.cost+1.65f*remaining,int(nodes.size()));nodes.push_back(n);
    }
  }
  if(chosen<0)return {};
  std::vector<float> controls;
  for(int j=chosen;j>0;j=nodes[j].parent)controls.push_back(nodes[j].target);
  std::reverse(controls.begin(),controls.end());
  Node n=nodes[0];Path path;path.candidate=candidates+1;path.passage_reserve=reserve;path.tight_dynamic=dynamic;
  const int count=int(controls.size())*3;
  int at=0;
  for(int i=0;i<points;++i){
    const int step=std::lround(i*float(count)/(points-1));
    while(at<step){advance(n,controls[at/3],at==0);++at;}
    auto& p=path.p[i];p.x=n.x;p.y=n.y;p.yaw=n.yaw;p.s=n.length;
    p.kappa=tanf(n.steer)/.3302f;p.speed=fminf(frame.cap,sqrtf(frame.lateral_accel/fmaxf(.01f,fabsf(p.kappa))));
  }
  path.p[points-1].speed=0;
  for(int i=points-2;i>=0;--i){
    auto& p=path.p[i];const auto& q=path.p[i+1];
    p.speed=fminf(p.speed,sqrtf(q.speed*q.speed+2.f*frame.brake*(q.s-p.s)));
  }
  path.cost=nodes[chosen].cost;return path;
}

// search_passage 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Path search_passage(const Frame& frame,MapView map,const PassageField& field,
                           const Path* prior=nullptr,int prior_near=0,bool dynamic=false){
  Path best;float score=INFINITY;
  for(float extra:{.15f,.075f,0.f}){
    auto path=search_clearance_class(frame,map,field,extra,prior,prior_near,false,dynamic);
    if(path.candidate<0)continue;
    const float cost=path.cost+5.f*(.15f-extra);
    if(cost<score){best=path;score=cost;}
    // A narrower class is only useful for a substantial detour.
    if(path.p[points-1].s<1.12f*frame.spacing*(points-1))break;
  }
  return best;
}
}
