#include "lap_boxes.hpp"
#include <OgreQuaternion.h>
#include <OgreVector3.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <cstdlib>
#include <stdexcept>
#include <memory>
#include <string>
#include <unordered_map>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/ros_topic_display.hpp>
#include <rviz_default_plugins/displays/marker/marker_common.hpp>
#include <rviz_default_plugins/robot/link_updater.hpp>
#include <rviz_default_plugins/robot/robot.hpp>
#include <urdf/model.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace berlin {
using Marker = visualization_msgs::msg::Marker;
using Batch = visualization_msgs::msg::MarkerArray;
using Clock = std::chrono::steady_clock;
using Toggle = rviz_common::properties::BoolProperty;
namespace robot = rviz_default_plugins::robot;

// The course URDF gives offsets from the rear axle. No TF lookups and no
// simulated wheel angles. Continuous joints are shown in their neutral pose.
struct LocalLinks final : robot::LinkUpdater {
  struct Part { Ogre::Vector3 p; Ogre::Quaternion q; };
  std::unordered_map<std::string,Part> parts;
  Ogre::Vector3 position{Ogre::Vector3::ZERO};
  Ogre::Quaternion heading{Ogre::Quaternion::IDENTITY};

  // visit 함수는 KN_Yeon 담당
  void visit(const urdf::Link &link, const Part &parent) {
    parts.emplace(link.name, parent);
    for (const auto &child : link.child_links) {
      const auto &t=child->parent_joint->parent_to_joint_origin_transform;
      const auto &p=t.position;
      const auto &q=t.rotation;
      visit(*child, {parent.p+parent.q*Ogre::Vector3(p.x,p.y,p.z),
                     parent.q*Ogre::Quaternion(q.w,q.x,q.y,q.z)});
    }
  }

  // getLinkTransforms 함수는 KN_Yeon 담당
  bool getLinkTransforms(const std::string &name, Ogre::Vector3 &p, Ogre::Quaternion &q,
                         Ogre::Vector3 &cp, Ogre::Quaternion &cq) const override {
    auto it=parts.find(name);
    if (it==parts.end()) return false;
    cp=p=position+heading*it->second.p;
    cq=q=heading*it->second.q;
    return true;
  }
};

class EstimatedCar : public rviz_common::RosTopicDisplay<Batch> {
  bool flat_;
  LapBoxes<Marker> memory_;
  size_t shown_=0;
  bool dirty_=false;
  LocalLinks links_;
  std::unique_ptr<robot::Robot> car_;
  rviz_default_plugins::displays::MarkerCommon markers_{this};
  Toggle *scan_=new Toggle("Ego Scan",true,"LiDAR returns projected by the tracker",this);
  Toggle *boxes_=new Toggle("Obstacles",true,"LiDAR boxes remembered until the next lap",this);
  Toggle *line_=new Toggle("Global Waypoints",false,"Static Berlin reference line",this);
  Toggle *edges_=new Toggle("Track Bounds",false,"Static Berlin track boundaries",this);
  Marker route_,bounds_;
  bool route_on_=false,bounds_on_=false;
  Clock::time_point last_{};
  Batch::ConstSharedPtr latest_;

  // staticLayer 함수는 KN_Yeon 담당
  void staticLayer(Marker &layer, const char *name, bool line) {
    layer.header.frame_id="map";
    layer.ns=name;
    layer.id=1;
    layer.type=line?Marker::LINE_STRIP:Marker::POINTS;
    layer.pose.orientation.w=1.;
    layer.scale.x=layer.scale.y=line?.035:.05;
    layer.color.r=line?.08:.14;
    layer.color.g=line?.72:.48;
    layer.color.b=line?.48:.94;
    layer.color.a=.85;
    std::ifstream f(std::string(std::getenv("BERLIN_DISPLAY_DIR"))+"/"+name+".txt");
    geometry_msgs::msg::Point pt;
    pt.z=.012;
    while (f>>pt.x>>pt.y) layer.points.push_back(pt);
    if(line && !layer.points.empty()) layer.points.push_back(layer.points.front());
  }

  // showLayer 함수는 KN_Yeon 담당
  void showLayer(Marker &layer, bool &shown, bool enabled) {
    if(shown==enabled) return;
    layer.action=enabled?Marker::ADD:Marker::DELETE;
    markers_.addMessage(std::make_shared<Marker>(layer));
    shown=enabled;
  }

  // drawBoxes 함수는 KN_Yeon 담당
  void drawBoxes() {
    const auto& saved=memory_.entries();
    const size_t count=boxes_->getBool()?saved.size():0;
    if(!dirty_ && count==shown_)return;
    for(size_t i=0;i<std::max(count,shown_);++i) {
      auto m=std::make_shared<Marker>();
      if(i<count) {
        *m=saved[i];
        m->lifetime={};
      } else {
        m->header.frame_id="map";
        m->action=Marker::DELETE;
      }
      m->ns="LiDAR lap obstacles";
      m->id=static_cast<int>(i);
      markers_.addMessage(m);
    }
    shown_=count;
    dirty_=false;
  }

public:
  // EstimatedCar 함수는 KN_Yeon 담당
  explicit EstimatedCar(bool flat=false):flat_(flat) {}

  // onInitialize 함수는 KN_Yeon 담당
  void onInitialize() override {
    RTDClass::onInitialize();
    markers_.initialize(context_,scene_node_);
    urdf::Model model;
    const char *dir=std::getenv("BERLIN_DISPLAY_DIR");
    if(!dir)throw std::runtime_error("Missing Berlin display assets");
    memory_.load(std::string(dir)+"/finish.txt");
    staticLayer(route_,"route",true);
    staticLayer(bounds_,"bounds",false);
    if(flat_)return;
    if(!model.initFile(std::string(dir)+"/ego.urdf") || !model.getRoot())
      throw std::runtime_error("Course ego_racecar.xacro was not loaded");
    links_.visit(*model.getRoot(),{Ogre::Vector3::ZERO,Ogre::Quaternion::IDENTITY});
    car_=std::make_unique<robot::Robot>(scene_node_,context_,"Course vehicle",this);
    car_->load(model,true,false,false,false);
    car_->setVisualVisible(true);
    car_->setVisible(false);
    std::cerr<<"Berlin course model loaded: "<<links_.parts.size()<<" links"<<std::endl;
  }

  // reset 함수는 KN_Yeon 담당
  void reset() override {
    RTDClass::reset();
    markers_.clearMarkers();
    memory_.reset();
    dirty_=false;
    shown_=0;
    latest_.reset();
    last_={};
    route_on_=bounds_on_=false;
    if(car_) car_->setVisible(false);
  }

  // processMessage 함수는 KN_Yeon 담당
  void processMessage(Batch::ConstSharedPtr msg) override {
    if(msg->markers.size()<3 || msg->markers[0].type!=Marker::CUBE ||
       msg->markers[1].type!=Marker::ARROW || msg->markers[2].type!=Marker::POINTS) return;
    for(const auto &m:msg->markers) if(m.header.frame_id!="map") return;
    // Process every delivered batch, including detections between renders.
    const auto& m=msg->markers;
    const auto& p=m.front().pose.position;
    const auto old=memory_.entries().size();
    const bool cleared=memory_.beginFrame(p.x,p.y);
    if(cleared)std::cerr<<"LiDAR lap display cleared: "<<old<<" boxes"<<std::endl;
    for(size_t i=3;i<m.size();++i)
      if(m[i].type==Marker::CUBE && m[i].action==Marker::ADD)memory_.observe(m[i],m[2]);
    const auto count=memory_.entries().size();
    if(count>(cleared?0:old))std::cerr<<"LiDAR lap display retained: "<<count<<" boxes"<<std::endl;
    dirty_=dirty_ || cleared || m.size()>3;
    latest_=msg;
    last_=Clock::now();
  }

  // update 함수는 KN_Yeon 담당
  void update(float dt,float ros_dt) override {
    if(latest_) {
      const auto& m=latest_->markers;
      if(flat_) {
        markers_.addMessage(std::make_shared<Marker>(m[0]));
        markers_.addMessage(std::make_shared<Marker>(m[1]));
      } else if(car_) {
        const auto& p=m.front().pose;
        links_.position=Ogre::Vector3(p.position.x,p.position.y,0);
        links_.heading=Ogre::Quaternion(p.orientation.w,0,0,p.orientation.z);
        car_->update(links_);
        car_->setVisible(true);
      }
      if(scan_->getBool()) {
        auto copy=std::make_shared<Marker>(m[2]);
        copy->ns="Ego Scan";
        if(!flat_) {
          copy->color.r=copy->color.g=copy->color.b=1.0;
          copy->scale.x=copy->scale.y=.045;
        }
        markers_.addMessage(copy);
      }
      latest_.reset();
    } else if(car_ && Clock::now()-last_>std::chrono::milliseconds(180)) {
      car_->setVisible(false);
    }
    drawBoxes();
    showLayer(route_,route_on_,line_->getBool());
    showLayer(bounds_,bounds_on_,edges_->getBool());
    markers_.update(dt,ros_dt);
  }
};
class FlatCar final : public EstimatedCar {
public:
  // FlatCar 함수는 KN_Yeon 담당
  FlatCar():EstimatedCar(true) {}
};
}
PLUGINLIB_EXPORT_CLASS(berlin::FlatCar,rviz_common::Display)
PLUGINLIB_EXPORT_CLASS(berlin::EstimatedCar,rviz_common::Display)
