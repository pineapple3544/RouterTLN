#pragma once
#include "el/dynamics.hpp"
#include <algorithm>
#include <limits>
#include <optional>
#include <eigen3/Eigen/Cholesky>

namespace el {
// A 20 ms actuator delay can span several high-rate scans. Keep the
// steering targets that are still in flight, including a fractional
// interval at each end when successive frame intervals differ.
class SteeringDelay {
  struct Target {double after; float angle;};
  std::deque<Target> pending_;
  float applied_=0;
 public:
  // reset 함수는 KN_Yeon 담당 (Git 이력 기준)
  void reset(){pending_.clear();applied_=0;}
  // advance 함수는 KN_Yeon 담당 (Git 이력 기준)
  float advance(float wheel,float target,double dt){
    pending_.push_back({.020,target});
    double cursor=0;
    auto integrate=[&](double interval){
      const float step=3.2f*float(interval);
      wheel+=clamp(applied_-wheel,-step,step);
    };
    while(!pending_.empty() && pending_.front().after<=dt){
      const auto next=pending_.front();
      integrate(next.after-cursor);
      cursor=next.after;applied_=next.angle;
      pending_.pop_front();
    }
    integrate(dt-cursor);
    for(auto& item:pending_)item.after-=dt;
    return wheel;
  }
};

// Scan-to-static-map localization. No pose, obstacle annotations, simulator
// state, initial waypoint or reset pose enters the measurement model.
struct RegistrationFit {float dt=0,pred_m=0,fit_m=0,pred_v=0,fit_v=0,loss=0;bool previous_prior=false;};
class ScanLocalizer {
  friend struct OfflineSnapshot;
  struct Point {float x,y;};
  std::vector<float> field_;
  int width_=0,height_=0;
  float res_=0,x0_=0,y0_=0;
  State pose_{};
  double stamp_=-1;
  State preceding_fit_{};
  double preceding_stamp_=-1;
  SteeringDelay actuator_;
  bool locked_=false;
  bool used_motion_prior_=false;
  bool verify_motion_=false;
  float last_fit_loss_=0;
  std::vector<Point> previous_points_;
  std::vector<float> previous_bearings_;
  const char* rejection_="none";
  // reject 함수는 KN_Yeon 담당 (Git 이력 기준)
  std::optional<State> reject(const char* reason){rejection_=reason;return {};}

  // distance 함수는 KN_Yeon 담당 (Git 이력 기준)
  float distance(float x,float y,float* gx=nullptr,float* gy=nullptr) const {
    const float fx=(x-x0_)/res_-.5f,fy=(y-y0_)/res_-.5f;
    if(!(fx>=0 && fy>=0 && fx<width_-1 && fy<height_-1))return 1.f;
    const int j=int(fx),i=int(fy),k=i*width_+j;
    const float u=fx-j,v=fy-i;
    const float a=field_[k],b=field_[k+1],c=field_[k+width_],d=field_[k+width_+1];
    if(gx)*gx=((1-v)*(b-a)+v*(d-c))/res_;
    if(gy)*gy=((1-u)*(c-a)+u*(d-b))/res_;
    return (1-v)*(a+u*(b-a))+v*(c+u*(d-c));
  }
  // loss 함수는 KN_Yeon 담당 (Git 이력 기준)
  float loss(const State& s,const std::vector<Point>& points,int stride,float limit)const{
    const float c=cosf(s.yaw),h=sinf(s.yaw);
    float total=0;int n=0;
    for(size_t i=0;i<points.size();i+=stride){
      const auto& p=points[i];
      const float e=distance(s.x+c*p.x-h*p.y,s.y+h*p.x+c*p.y);
      total+=std::min(fabsf(e),limit);++n;
    }
    return total/std::max(1,n);
  }
  // refine 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool refine(State& s,const std::vector<Point>& points,float window,int iterations,
              const Point* translation_axis=nullptr)const{
    for(int it=0;it<iterations;++it){
      const float c=cosf(s.yaw),h=sinf(s.yaw);
      Eigen::Matrix3f H=Eigen::Matrix3f::Identity()*.025f;
      Eigen::Vector3f g=Eigen::Vector3f::Zero();int kept=0;
      for(auto p:points){
        const float dx=c*p.x-h*p.y,dy=h*p.x+c*p.y;
        float gx=0,gy=0;
        const float e=distance(s.x+dx,s.y+dy,&gx,&gy);
        if(fabsf(e)>=window)continue;
        Eigen::Vector3f J(gx,gy,gy*dx-gx*dy);
        if(translation_axis){
          J.x()=gx*translation_axis->x+gy*translation_axis->y;
          J.y()=0;
        }
        const float weight=std::min(1.f,.04f/std::max(.001f,fabsf(e)));
        H.noalias()+=weight*J*J.transpose();g+=weight*e*J;++kept;
      }
      if(kept<int(points.size()/3))return false;
      const Eigen::Vector3f step=H.ldlt().solve(-g);
      if(!step.allFinite())return false;
      const float shift=clamp(step.x(),-.12f,.12f);
      if(translation_axis){
        s.x+=shift*translation_axis->x;
        s.y+=shift*translation_axis->y;
      }else{
        s.x+=shift;
        s.y+=clamp(step.y(),-.12f,.12f);
      }
      s.yaw=wrap(s.yaw+clamp(step.z(),-.10f,.10f));
      if(step.squaredNorm()<1e-8f)break;
    }
    return true;
  }
  // Verify the map-derived transform against surfaces measured in the last
  // accepted scan. Point-to-line residuals avoid mistaking a different ray
  // on the same wall for longitudinal motion.
  // scan_agrees 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool scan_agrees(const State& candidate, const std::vector<Point>& points, Eigen::Vector3f* increment=nullptr,float* quality=nullptr) const {
    if(previous_points_.size()<30)return false;
    const float c=cosf(pose_.yaw),s=sinf(pose_.yaw);
    const float dx=candidate.x-pose_.x,dy=candidate.y-pose_.y;
    const float tx=c*dx+s*dy,ty=-s*dx+c*dy;
    const float a=wrap(candidate.yaw-pose_.yaw),ca=cosf(a),sa=sinf(a);
    Eigen::Matrix3f information=Eigen::Matrix3f::Zero();
    Eigen::Vector3f gradient=Eigen::Vector3f::Zero();
    float sum_sq=0;int count=0;
    for(const Point& p:points){
      const float rx=ca*p.x-sa*p.y,ry=sa*p.x+ca*p.y;
      const float x=tx+rx,y=ty+ry;
      const float bearing=atan2f(y,x-.27f);
      const auto it=std::lower_bound(previous_bearings_.begin(),previous_bearings_.end(),bearing);
      if(it==previous_bearings_.begin() || it==previous_bearings_.end())continue;
      const size_t i=it-previous_bearings_.begin();
      if(previous_bearings_[i]-previous_bearings_[i-1]>.06f)continue;
      const auto& l=previous_points_[i-1];const auto& r=previous_points_[i];
      const float ex=r.x-l.x,ey=r.y-l.y,len=hypotf(ex,ey);
      if(len<.005f || len>.5f)continue;
      const float nx=-ey/len,ny=ex/len;
      const float along=((x-l.x)*ex+(y-l.y)*ey)/len;
      const float error=(x-l.x)*nx+(y-l.y)*ny;
      if(along<-.025f || along>len+.025f || fabsf(error)>.15f)continue;
      Eigen::Vector3f jac(nx,ny,rx*ny-ry*nx);
      information.noalias()+=jac*jac.transpose();
      gradient+=jac*error;sum_sq+=error*error;++count;
    }
    if(count<int(points.size()/2) || sum_sq>count*.04f*.04f)return false;
    // The forward component must be independently observable even if lateral
    // position and heading are allowed to change.
    Eigen::LDLT<Eigen::Matrix3f> factor(information);
    if(!factor.isPositive() || factor.vectorD().minCoeff()<.001f)return false;
    const Eigen::Vector3f correction=factor.solve(-gradient);
    if(factor.solve(Eigen::Vector3f::UnitX()).x()>=.5f || !correction.allFinite())return false;
    if(increment)*increment=correction;
    if(quality)*quality=(sum_sq+(points.size()-count)*.04f*.04f)/points.size();
    const float shift=hypotf(correction.x(),correction.y()),angle=fabsf(correction.z());
    return shift<.045f && angle<.025f;
  }
  // A delayed timestamp can span one simulation step even at full speed.
  // Measure forward travel from the two scans instead of prescribing it
  // from elapsed wall time or accepting a backward map alignment.
  // measured_forward 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool measured_forward(State& target,const State& prior,const std::vector<Point>& points,float dt)const{
    const float c=cosf(pose_.yaw),h=sinf(pose_.yaw);
    const float distance=fminf(.75f,fmaxf(pose_.v,prior.v)*dt+.04f);
    float backward=INFINITY;scan_agrees(target,points,nullptr,&backward);
    float best=backward;State chosen{};bool found=false;
    for(float travel=.025f;travel<=distance;travel+=.055f){
      const float angle=clamp(pose_.yaw_rate*travel/fmaxf(.5f,pose_.v),-.45f,.45f);
      State trial=prior;trial.x=pose_.x+travel*cosf(pose_.yaw+.5f*angle);
      trial.y=pose_.y+travel*sinf(pose_.yaw+.5f*angle);trial.yaw=wrap(pose_.yaw+angle);
      for(int i=0;i<4;++i){
        Eigen::Vector3f step=Eigen::Vector3f::Zero();float error=INFINITY;
        const bool agrees=scan_agrees(trial,points,&step,&error);
        if(!std::isfinite(error))break;
        if(agrees && i>0){
          const float forward=(trial.x-pose_.x)*c+(trial.y-pose_.y)*h;
          const float residual=loss(trial,points,1,.12f);
          if(forward>.008f && hypotf(trial.x-pose_.x,trial.y-pose_.y)<=distance+.025f &&
             fabsf(wrap(trial.yaw-pose_.yaw))<=14.f*dt && residual<=.065f && error<best){
            best=error;chosen=trial;found=true;
          }
        }
        trial.x+=c*step.x()-h*step.y();trial.y+=h*step.x()+c*step.y();
        trial.yaw=wrap(trial.yaw+step.z());
      }
    }
    if(!found || best>=.97f*backward)return false;
    target=chosen;return true;
  }
  // remember_scan 함수는 KN_Yeon 담당 (Git 이력 기준)
  void remember_scan(const std::vector<Point>& points){
    if(!verify_motion_)return;
    previous_points_=points;
    previous_bearings_.clear();
    for(const auto& p:points)previous_bearings_.push_back(atan2f(p.y,p.x-.27f));
  }
  // initialize 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool initialize(const Track& track,const std::vector<Point>& points,State& result)const{
    struct Hypothesis {State pose;float score;};
    std::vector<Hypothesis> candidates;
    for(size_t j=0;j<track.points.size();j+=4){
      const auto& w=track.points[j];
      for(float lateral:{-.8f,-.4f,0.f,.4f,.8f}){
        State s{w.x-sinf(w.yaw)*lateral,w.y+cosf(w.yaw)*lateral};
        if(distance(s.x,s.y)<.14f)continue;
        for(int k=0;k<24;++k){
          s.yaw=wrap(w.yaw+k*pi/12);
          candidates.push_back({s,loss(s,points,5,.35f)});
        }
      }
    }
    const size_t n=std::min<size_t>(64,candidates.size());
    std::partial_sort(candidates.begin(),candidates.begin()+n,candidates.end(),
                      [](const auto& a,const auto& b){return a.score<b.score;});
    std::vector<Hypothesis> fits;
    for(size_t i=0;i<n;++i){
      auto s=candidates[i].pose;
      if(refine(s,points,.35f,10))fits.push_back({s,loss(s,points,1,.12f)});
    }
    if(fits.empty())return false;
    auto best=std::min_element(fits.begin(),fits.end(),[](auto a,auto b){return a.score<b.score;});
    if(best->score>.055f)return false;
    for(auto h:fits)
      if(h.score<best->score+.006f && (hypotf(h.pose.x-best->pose.x,h.pose.y-best->pose.y)>.7f ||
         fabsf(wrap(h.pose.yaw-best->pose.yaw))>.4f))return false;
    result=best->pose;return true;
  }
 public:
  // ScanLocalizer 함수는 KN_Yeon 담당 (Git 이력 기준)
  ScanLocalizer(const Memory& empty_map,bool verify_motion=false):verify_motion_(verify_motion){
    std::vector<uint8_t> map;
    empty_map.copy_occupancy(map,width_,height_,res_,x0_,y0_);
    // Signed chamfer distance in metres, interpolated between cell centres.
    auto transform=[&](bool occupied){
      std::vector<float> d(map.size());
      for(size_t i=0;i<map.size();++i)d[i]=bool(map[i])==occupied?0.f:1e5f;
      for(int sweep:{1,-1}){
        for(int i=0;i<height_;++i)for(int j=0;j<width_;++j){
          const int y=sweep==1?i:height_-1-i,x=sweep==1?j:width_-1-j,k=y*width_+x;
          const int px=x-sweep,py=y-sweep;
          if(px>=0 && px<width_)d[k]=std::min(d[k],d[y*width_+px]+1);
          if(py<0 || py>=height_)continue;
          d[k]=std::min(d[k],d[py*width_+x]+1);
          for(int dx:{-1,1})if(x+dx>=0 && x+dx<width_)d[k]=std::min(d[k],d[py*width_+x+dx]+1.414214f);
        }
      }
      return d;
    };
    field_=transform(true);const auto free=transform(false);
    for(size_t i=0;i<map.size();++i)field_[i]=(map[i]?(.5f-free[i]):(field_[i]-.5f))*res_;
  }
  // locked 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool locked()const{return locked_;}
  // reset 함수는 KN_Yeon 담당 (Git 이력 기준)
  void reset(){preceding_stamp_=-1;actuator_.reset();locked_=false;used_motion_prior_=false;stamp_=-1;pose_={};previous_points_.clear();previous_bearings_.clear();}
  // rejection 함수는 KN_Yeon 담당 (Git 이력 기준)
  const char* rejection()const{return rejection_;}
  // Never relax update()'s 150 ms limit or drive directly from a gap.
  // A short loss may be registered at zero command, provided the new scan
  // independently fits both the map and the previous measured surfaces.
  static constexpr double max_recovery_s=.40;
  // register_after_gap 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool register_after_gap(const Scan& scan,const Track& track,Control previous){
    if(!locked_ || !verify_motion_ || !(scan.stamp-stamp_>.15 &&
       scan.stamp-stamp_<=max_recovery_s))return false;
    return match(scan,track,previous,nullptr,true).has_value();
  }
  // update 함수는 KN_Yeon 담당 (Git 이력 기준)
  std::optional<State> update(const Scan& scan,const Track& track,Control previous,RegistrationFit* diagnostic=nullptr){
    return match(scan,track,previous,diagnostic,false);
  }
 private:
  // match 함수는 KN_Yeon 담당 (Git 이력 기준)
  std::optional<State> match(const Scan& scan,const Track& track,Control previous,
                             RegistrationFit* diagnostic,bool gap){
    std::vector<Point> points;points.reserve(beams);
    for(int i=0;i<beams;++i){
      const float r=scan.ranges[i];
      if(scan.valid[i]<.5f || !(r>.08f && r<scan.range_max-.03f))continue;
      const float a=scan.explicit_angles?scan.angles[i]:scan.angle_min+i*(scan.angle_max-scan.angle_min)/(beams-1);
      points.push_back({.27f+r*cosf(a),r*sinf(a)});
    }
    if(points.size()<30 || !std::isfinite(scan.stamp))return reject("coverage");
    if(!locked_){
      if(!initialize(track,points,pose_))return reject("initial_pose");
      locked_=true;stamp_=scan.stamp;if(verify_motion_)last_fit_loss_=loss(pose_,points,1,.12f);remember_scan(points);return pose_;
    }
    const float dt=scan.stamp-stamp_;
    if(!gap && !(dt>0 && dt<=.15f))return reject("scan_interval");
    const State prior=predict_command_tick(pose_,previous,dt);
    State next=prior;
    const bool fitted=refine(next,points,.18f,5);
    float fit_loss=fitted?loss(next,points,1,.12f):std::numeric_limits<float>::infinity();
    if(verify_motion_ && (fit_loss>.065f || fit_loss>last_fit_loss_+.5f*res_ || hypotf(prior.x-pose_.x,prior.y-pose_.y)>.21f)){
      // An irregular source interval can put the predicted pose outside the
      // map optimizer's convergence region. Seed along the same motion arc
      // and independently verify any alternative against the preceding scan.
      for(float fraction:{0.f,.5f}){
        State alternative=prior;
        alternative.x=pose_.x+fraction*(prior.x-pose_.x);
        alternative.y=pose_.y+fraction*(prior.y-pose_.y);
        alternative.yaw=wrap(pose_.yaw+fraction*wrap(prior.yaw-pose_.yaw));
        if(!refine(alternative,points,.18f,5))continue;
        const float score=loss(alternative,points,1,.12f);
        if(score<=.065f && score+.1f*res_<fit_loss && scan_agrees(alternative,points)){
          next=alternative;
          fit_loss=score;
        }
      }
    }
    // During a rapid change of heading the velocity vector can point away
    // from the front wheels. Extrapolate the last measured rigid motion as
    // an alternative map-fit seed. Require agreement with the last scan.
    if(verify_motion_ && preceding_stamp_>=0 && (fit_loss>.065f || (fit_loss>.045f && fit_loss>last_fit_loss_+.5f*res_))){
      const float last_dt=float(stamp_-preceding_stamp_);
      const float rotation=wrap(pose_.yaw-preceding_fit_.yaw);
      if(last_dt>.003f && fabsf(rotation)/last_dt>1.f){
        const float scale=clamp(dt/last_dt,.25f,4.f);
        const float turn=clamp(rotation*scale,-.60f,.60f);
        const float c=cosf(.5f*(rotation+turn)),h=sinf(.5f*(rotation+turn));
        const float dx=pose_.x-preceding_fit_.x,dy=pose_.y-preceding_fit_.y;
        for(float factor:{1.f,.65f,1.35f}){
          State trial=prior;
          trial.x=pose_.x+scale*(c*dx-h*dy);
          trial.y=pose_.y+scale*(h*dx+c*dy);
          trial.yaw=wrap(pose_.yaw+factor*turn);
          if(!refine(trial,points,.18f,6))continue;
          const float score=loss(trial,points,1,.12f);
          if(score+.002f<fit_loss && score<=.065f && scan_agrees(trial,points)){
            next=trial;fit_loss=score;
          }
        }
      }
    }
    // Check nearby map-alignment basins when several surfaces disagree.
    // A growing absolute map bias affects consecutive frames together.
    State motion_origin=pose_;
    if(verify_motion_ && fit_loss>.023f && !previous_points_.empty()){
      State best=next;
      float best_loss=loss(next,points,4,.09f);
      for(float yaw:{-.07f,0.f,.07f}){
        for(float dx:{-.20f,-.10f,0.f,.10f,.20f})for(float dy:{-.20f,-.10f,0.f,.10f,.20f}){
          State trial=next;trial.x+=dx;trial.y+=dy;trial.yaw=wrap(trial.yaw+yaw);
          const float score=loss(trial,points,4,.09f);
          if(score<best_loss){best_loss=score;best=trial;}
        }
      }
      if(refine(best,points,.15f,5)){
        const float score=loss(best,points,1,.12f);
        const float dx=best.x-next.x,dy=best.y-next.y,angle=wrap(best.yaw-next.yaw);
        const float shift=hypotf(dx,dy);
        if(score+.002f<fit_loss && score<.065f && shift<.31f && fabsf(angle)<.13f){
          // Apply the same rigid correction to the preceding pose, then
          // require independent static-map support in that scan as well.
          State origin=pose_;
          const float ux=pose_.x-next.x,uy=pose_.y-next.y,c=cosf(angle),h=sinf(angle);
          origin.x=best.x+c*ux-h*uy;origin.y=best.y+h*ux+c*uy;origin.yaw=wrap(origin.yaw+angle);
          const float old_score=loss(pose_,previous_points_,1,.12f);
          if(loss(origin,previous_points_,1,.12f)+.001f<old_score && scan_agrees(next,points)){
            const float q=fminf(1.f,.045f/fmaxf(.001f,shift));
            motion_origin.x+=q*(origin.x-pose_.x);motion_origin.y+=q*(origin.y-pose_.y);
            motion_origin.yaw=wrap(pose_.yaw+q*angle);
            next.x+=q*dx;next.y+=q*dy;next.yaw=wrap(next.yaw+q*angle);
            fit_loss=loss(next,points,1,.12f);
          }
        }
      }
    }
    if(gap){
      // A stalled simulator can advance one physics tick despite a large
      // stamp jump. Search from the last fit as well as the predicted pose.
      // Disallow a jump down a straight even if both walls still match.
      const float reach=fminf(1.5f,.10f+fmaxf(pose_.v,prior.v)*dt);
      float best=INFINITY;
      State choice{};
      auto consider=[&](const State& trial){
        const float dx=trial.x-pose_.x,dy=trial.y-pose_.y;
        if(hypotf(dx,dy)>reach || dx*cosf(pose_.yaw)+dy*sinf(pose_.yaw)<-.015f ||
           fabsf(wrap(trial.yaw-pose_.yaw))>.65f)return;
        float score=loss(trial,points,1,.12f),error=INFINITY;
        if(score>.065f || !scan_agrees(trial,points,nullptr,&error))return;
        score+=sqrtf(error);
        if(score<best){best=score;choice=trial;}
      };
      if(fit_loss<=.065f)consider(next);
      for(float d=0;d<=reach;d+=.12f){
        const float a=clamp(pose_.yaw_rate*d/fmaxf(.5f,pose_.v),-.65f,.65f);
        State trial=prior;
        trial.x=pose_.x+d*cosf(pose_.yaw+.5f*a);
        trial.y=pose_.y+d*sinf(pose_.yaw+.5f*a);
        trial.yaw=wrap(pose_.yaw+a);
        if(refine(trial,points,.18f,5))consider(trial);
      }
      if(!std::isfinite(best))return reject("gap_registration");
      next=choice;motion_origin=pose_;fit_loss=loss(next,points,1,.12f);
      // The source clock may have skipped without physical acceleration.
      // Keep speed conservative until the next independent observation.
      next.v=fmaxf(next.v,pose_.v);
    }
    if(!(fit_loss<=.065f)){
      if(diagnostic){diagnostic->dt=dt;diagnostic->loss=fit_loss;}
      return reject(fitted?"residual":"map_fit");
    }
    auto forward_speed=[&]{
      const float mid=motion_origin.yaw+.5f*wrap(next.yaw-motion_origin.yaw);
      return ((next.x-motion_origin.x)*cosf(mid)+(next.y-motion_origin.y)*sinf(mid))/dt;
    };
    if(!gap && verify_motion_ && dt>.035f && pose_.v>1.f && forward_speed()*dt<.008f &&
       measured_forward(next,prior,points,dt)){
      motion_origin=pose_;fit_loss=loss(next,points,1,.12f);
    }
    float v=forward_speed();
    if(diagnostic){
      const float mid=pose_.yaw+.5f*wrap(prior.yaw-pose_.yaw);
      *diagnostic={dt,(prior.x-pose_.x)*cosf(mid)+(prior.y-pose_.y)*sinf(mid),v*dt,prior.v,v,fit_loss,used_motion_prior_};
    }
    float rate=wrap(next.yaw-motion_origin.yaw)/dt;
    if(fabsf(rate)>14.f)return reject("yaw_rate");
    const bool inconsistent=fabsf(v-next.v)>3.f;
    // A geometrically matching scan can still be older than its stamp. In a
    // forward-only run, a car moving faster than its maximum braking delta
    // cannot have travelled backwards during this interval. A backward pose
    // would also turn the guard's measured slip angle by nearly pi.
    const float travel=hypotf(next.x-pose_.x,next.y-pose_.y);
    const bool opposite_displacement=v*dt<-.15f*res_ && prior.v*dt>.5f*res_;
    const bool reversed=v<0 && (travel>.015f || opposite_displacement) && pose_.v>9.51f*dt;
    const bool supported=verify_motion_ && (inconsistent || reversed) &&
      travel<=.15f+std::max(pose_.v,prior.v)*dt && scan_agrees(next,points);
    if(supported && reversed)return reject("reverse_scan_order");
    const bool confirmed=inconsistent && supported;
    if(gap && (reversed || (inconsistent && !confirmed)))return reject("gap_motion");
    if(inconsistent && !confirmed){
      // Scan matching can slide along a corridor even with a low residual.
      // A forward displacement can also imply impossible deceleration.
      // Constrain only longitudinal travel and require the lateral/yaw fit
      // to pass the same residual check before accepting one such scan.
      const bool longitudinal_jump=v<std::max(0.f,pose_.v-9.51f*dt) || v>std::max(prior.v,previous.speed);
      if(used_motion_prior_ || !longitudinal_jump || prior.v<=0 || previous.speed<=0)return reject("ambiguous_motion");
      if(hypotf(next.x-prior.x,next.y-prior.y)>.18f)return reject("position_jump");
      const float mid=pose_.yaw+.5f*wrap(prior.yaw-pose_.yaw);
      const Point lateral{-sinf(mid),cosf(mid)};
      next=prior;
      if(!refine(next,points,.18f,5,&lateral))return reject("constrained_map_fit");
      const float constrained_loss=loss(next,points,1,.12f);
      if(!(constrained_loss<=std::min(.065f,fit_loss+.25f*res_)) ||
         hypotf(next.x-prior.x,next.y-prior.y)>res_)return reject("constrained_residual");
      v=forward_speed();
      rate=wrap(next.yaw-pose_.yaw)/dt;
      if(fabsf(v-next.v)>3.f || fabsf(rate)>14.f)return reject("constrained_motion");
    }
    used_motion_prior_=inconsistent && !confirmed;
    // A scan pair can validate a displacement without providing an accurate
    // instantaneous velocity when the simulator stamps are unevenly spaced.
    if(confirmed)v=clamp(v,prior.v-9.51f*dt,prior.v+9.51f*dt);
    // Retain the speed filter's 25 ms time response across faster scans.
    const float retain=verify_motion_?powf(.82f,fminf(1.f,dt/.025f)):.82f;
    next.v=std::max(0.f,retain*next.v+(1-retain)*v);
    if(verify_motion_ && next.v>.5f){
      // A short timestamp interval can contain a normal physics step. Estimate
      // curvature per metre before converting it back to a yaw rate.
      const float forward=forward_speed()*dt;
      if(forward>.012f)
        rate=next.v*wrap(next.yaw-motion_origin.yaw)/forward;
      else
        rate=prior.v*tanf(prior.steer)/.3302f;
      const float inferred=atanf(.3302f*rate/next.v);
      const float steer=clamp(inferred,pose_.steer-3.2f*dt,pose_.steer+3.2f*dt);
      rate=next.v*tanf(steer)/.3302f;
    }
    next.yaw_rate=.40f*pose_.yaw_rate+.60f*rate;
    next.steer=next.v>.2f?clamp(atanf(.3302f*next.yaw_rate/next.v),-.4f,.4f):previous.steer;
    if(verify_motion_)next.steer=actuator_.advance(pose_.steer,previous.steer,scan.stamp-stamp_);
    preceding_fit_=pose_;preceding_stamp_=stamp_;
    pose_=next;stamp_=scan.stamp;last_fit_loss_=fit_loss;remember_scan(points);return pose_;
  }
};
}
