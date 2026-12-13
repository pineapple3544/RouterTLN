#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>
#include "el/lap_epoch.hpp"

namespace berlin {
// This state belongs only to RViz. It never publishes a pose or an obstacle.
template<class Marker>
class LapBoxes {
  struct Waypoint { float x,y,s; };
  std::vector<Waypoint> route_;
  el::LapEpoch finish_;
  std::vector<Marker> boxes_, previous_;

  // nearest 함수는 KN_Yeon 담당
  static size_t nearest(const std::vector<Marker>& boxes, const Marker& m) {
    size_t best=boxes.size();
    double distance=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<boxes.size();++i) {
      const auto& a=boxes[i].pose.position;
      const auto& b=m.pose.position;
      const double d=std::hypot(a.x-b.x,a.y-b.y);
      // Scale the association gate with the measured footprint.
      if(d<distance && d<.5*(boxes[i].scale.x+m.scale.x)) {
        distance=d;
        best=i;
      }
    }
    return best;
  }

  // supported 함수는 KN_Yeon 담당
  static bool supported(const Marker& m,const Marker& scan) {
    const auto& q=m.pose.orientation;
    const double c=1-2*q.z*q.z,s=2*q.z*q.w;
    const double half=m.scale.x*.5;
    const double tolerance=std::min(.05,half*.4);
    int hits=0;
    for(const auto& p:scan.points) {
      const double dx=p.x-m.pose.position.x,dy=p.y-m.pose.position.y;
      const double edge=std::max(std::abs(dx*c+dy*s),std::abs(dy*c-dx*s));
      if(std::abs(edge-half)<=tolerance && ++hits>=2)return true;
    }
    return false;
  }

public:
  // load 함수는 KN_Yeon 담당
  void load(const std::string& file) {
    std::ifstream in(file);
    route_.clear();
    in>>finish_.yaw>>finish_.left>>finish_.right;
    Waypoint w;
    while(in>>w.x>>w.y>>w.s)route_.push_back(w);
    if(route_.size()<2 || route_.back().s<=0 || finish_.left<=0 || finish_.right<=0)
      throw std::runtime_error("Invalid map finish geometry");
    finish_.x=route_.front().x;
    finish_.y=route_.front().y;
    finish_.length=route_.back().s;
    reset();
  }

  // reset 함수는 KN_Yeon 담당
  void reset() {
    boxes_.clear();
    previous_.clear();
    finish_.reset();
    // RViz can attach just after the first line crossing. LapEpoch also
    // requires half a circuit of progress, so initial line jitter is harmless.
    finish_.armed=true;
  }

  // beginFrame 함수는 KN_Yeon 담당
  bool beginFrame(double x,double y) {
    double best=std::numeric_limits<double>::infinity(),station=0;
    for(const auto& w:route_) {
      const double d=(x-w.x)*(x-w.x)+(y-w.y)*(y-w.y);
      if(d<best){best=d;station=w.s;}
    }
    const bool jump=finish_.initialized && std::hypot(x-finish_.last_x,y-finish_.last_y)>1.5;
    if(jump)reset();
    const bool crossing=finish_.update(x,y,station);
    if(crossing) {
      previous_=std::move(boxes_);
      boxes_.clear();
    }
    return crossing || jump;
  }

  // observe 함수는 KN_Yeon 담당
  void observe(const Marker& m,const Marker& scan) {
    if(!(m.scale.x>0) || !std::isfinite(m.pose.position.x) ||
       !std::isfinite(m.pose.position.y))return;
    auto i=nearest(boxes_,m);
    if(i<boxes_.size()) {
      boxes_[i]=m;
      return;
    }
    // The short-lived tracker can still report a box from before respawn.
    // For a coincident old site require fresh rays past the line, not a
    // repeated cached track. New locations are admitted on the first frame.
    if(nearest(previous_,m)<previous_.size() &&
       (finish_.progress<m.scale.x || !supported(m,scan)))return;
    boxes_.push_back(m);
  }

  // entries 함수는 KN_Yeon 담당
  const std::vector<Marker>& entries() const {return boxes_;}
};
}  // namespace berlin
