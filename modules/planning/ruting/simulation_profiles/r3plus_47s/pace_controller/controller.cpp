#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <deque>
#include "tracking.hpp"
#include "motion.hpp"
#include <cmath>
#include <limits>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pharmacy {
using Parent = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
class AckermannTransit : public Parent {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    Parent::configure(parent, name, tf, costmap);
    auto node = parent.lock();
    const auto key = name + ".minimum_turning_radius";
    if (!node->has_parameter(key)) node->declare_parameter<double>(key, 0.);
    radius_ = node->get_parameter(key).as_double();
    if (!std::isfinite(radius_) || radius_ <= 0.)
      throw std::runtime_error("Invalid transit minimum turning radius");
    const auto direction_key = name + ".enforce_path_direction";
    if (!node->has_parameter(direction_key)) node->declare_parameter<bool>(direction_key, false);
    enforce_direction_ = node->get_parameter(direction_key).as_bool();
    const auto preview_key = name + ".curvature_preview_dist";
    const auto left_gain_key = name + ".left_feedforward_gain";
    const auto speed_key = name + ".section_speed_limit";
    if (!node->has_parameter(preview_key)) node->declare_parameter<double>(preview_key, .10);
    if (!node->has_parameter(left_gain_key)) node->declare_parameter<double>(left_gain_key, 1.55);
    if (!node->has_parameter(speed_key)) node->declare_parameter<double>(speed_key, .15);
    preview_dist_ = node->get_parameter(preview_key).as_double();
    left_gain_ = node->get_parameter(left_gain_key).as_double();
    section_speed_ = node->get_parameter(speed_key).as_double();
    if (!std::isfinite(preview_dist_) || preview_dist_ <= 0. ||
        !std::isfinite(left_gain_) || left_gain_ <= 0. ||
        !std::isfinite(section_speed_) || section_speed_ < .08)
      throw std::runtime_error("Invalid pickup tracking parameters");
  }
  void setPlan(const nav_msgs::msg::Path &path) override {
    Parent::setPlan(path);
    pickup_blocked_ = false;
    pickup_clearing_ = false;
    direction_ = 0;
    progress_ = 0;
    section_ = path;
    for (size_t i = 1; enforce_direction_ && i < path.poses.size(); ++i) {
      const auto &start = path.poses[i-1].pose;
      const auto &end = path.poses[i].pose.position;
      const double dx = end.x - start.position.x;
      const double dy = end.y - start.position.y;
      if (std::hypot(dx, dy) < .002) continue;
      const double heading = 2 * std::atan2(start.orientation.z, start.orientation.w);
      const int sign = dx * std::cos(heading) + dy * std::sin(heading) > 0 ? 1 : -1;
      if (direction_ && sign != direction_) {
        throw nav2_core::PlannerException("Pickup section contains an unexpected direction change");
      }
      direction_ = sign;
    }
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped &pose, const geometry_msgs::msg::Twist &velocity,
      nav2_core::GoalChecker *checker) override {
    if (enforce_direction_ && direction_ > 0)
      return followForwardSection(pose, velocity);
    auto requested = Parent::computeVelocityCommands(pose, velocity, checker);
    const double speed = requested.twist.linear.x;
    if (enforce_direction_ && speed * direction_ < 0.) {
      requested.twist.linear.x = requested.twist.angular.z = 0.;
      return requested;
    }
    const double limit = std::abs(speed)/radius_;
    const double yaw = std::clamp(requested.twist.angular.z, -limit, limit);
    if (yaw != requested.twist.angular.z) {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      if (isCollisionImminent(pose, speed, yaw, std::numeric_limits<double>::infinity()))
        throw nav2_core::PlannerException("Collision predicted on achievable transit arc");
      requested.twist.angular.z = yaw;
    }
    return requested;
  }
private:
  double radius_ = 0.;
  bool enforce_direction_ = false;
  double preview_dist_ = .10;
  double left_gain_ = 1.55;
  double section_speed_ = .15;
  int direction_ = 0;
  size_t progress_ = 0;
  using SteadyClock = std::chrono::steady_clock;
  SteadyClock::time_point blocked_since_, clear_since_;
  bool pickup_blocked_ = false, pickup_clearing_ = false;
  nav_msgs::msg::Path section_;

  geometry_msgs::msg::TwistStamped followForwardSection(
      const geometry_msgs::msg::PoseStamped &pose, const geometry_msgs::msg::Twist &velocity) {
    std::lock_guard<std::mutex> guard(mutex_);
    geometry_msgs::msg::PoseStamped map_pose;
    if (!transformPose(section_.header.frame_id, pose, map_pose))
      throw nav2_core::PlannerException("Missing pickup tracking pose");
    const auto &position = map_pose.pose.position;
    const auto &points = section_.poses;
    const auto heading = [](const auto &p) {
      return 2. * std::atan2(p.orientation.z, p.orientation.w);
    };
    const double yaw = heading(map_pose.pose);
    double fraction = 0., nearest = std::numeric_limits<double>::infinity();
    size_t index = progress_;
    for (size_t i = progress_; i + 1 < points.size() && i < progress_ + 12; ++i) {
      const auto &a = points[i].pose.position;
      const auto &b = points[i+1].pose.position;
      const double dx = b.x-a.x, dy = b.y-a.y;
      const double length2 = dx*dx+dy*dy;
      if (length2 < 1e-8) continue;
      const double t = std::clamp(((position.x-a.x)*dx + (position.y-a.y)*dy)/length2, 0., 1.);
      const double error = std::hypot(a.x+t*dx-position.x, a.y+t*dy-position.y);
      if (error < nearest) {
        nearest = error;
        index = i;
        fraction = t;
      }
    }
    progress_ = index;
    if (nearest > .16)
      throw nav2_core::PlannerException("Pickup lateral deviation exceeded tracking limit");
    const auto &a = points[index].pose;
    const auto &b = points[index+1].pose;
    const double ref_yaw = heading(a) + fraction * std::remainder(heading(b)-heading(a), 2*M_PI);
    const double ex = a.position.x + fraction*(b.position.x-a.position.x)-position.x;
    const double ey = a.position.y + fraction*(b.position.y-a.position.y)-position.y;
    const double cross = -std::sin(ref_yaw)*ex + std::cos(ref_yaw)*ey;

    const double first_length = std::hypot(b.position.x-a.position.x, b.position.y-a.position.y);
    const double preview = preview_dist_ + .30 * std::abs(velocity.linear.x);
    double ahead = preview;
    size_t i = index;
    double t = fraction;
    while (i+1 < points.size()) {
      const auto &from = points[i].pose.position;
      const auto &to = points[i+1].pose.position;
      const double length = std::hypot(to.x-from.x, to.y-from.y);
      if (length > 1e-5 && ahead < (1.-t)*length) {
        t += ahead/length;
        break;
      }
      ahead -= (1.-t)*length;
      ++i;
      t = 0.;
    }
    const auto next = std::min(i+1, points.size()-1);
    const double future_yaw = heading(points[i].pose) +
        t*std::remainder(heading(points[next].pose)-heading(points[i].pose), 2*M_PI);
    const double horizon = next == i ? preview-ahead : preview;
    const double feedforward = horizon > .02 ? std::remainder(future_yaw-ref_yaw, 2*M_PI)/horizon : 0.;
    const double curve = std::clamp((feedforward > 0. ? left_gain_ : 1.55)*feedforward + 16.0*cross +
        3.2*std::remainder(ref_yaw-yaw, 2*M_PI), -1./radius_, 1./radius_);

    double remaining = (1.-fraction)*first_length;
    for (size_t j = index+1; j+1 < points.size(); ++j) {
      const auto &from = points[j].pose.position;
      const auto &to = points[j+1].pose.position;
      remaining += std::hypot(to.x-from.x, to.y-from.y);
    }
    const double speed = remaining < .015 ? 0. :
        std::min(desired_linear_vel_, std::clamp(.65*remaining, .08, section_speed_));
    const double angular = speed*curve;
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    const auto now = SteadyClock::now();
    if (isCollisionImminent(pose, speed, angular, std::numeric_limits<double>::infinity())) {
      if (!pickup_blocked_) {
        blocked_since_ = now;
        pickup_blocked_ = true;
        RCLCPP_WARN(logger_, "Pickup arc blocked; stopping to recheck");
      }
      pickup_clearing_ = false;
    } else if (pickup_blocked_) {
      if (!pickup_clearing_) {
        clear_since_ = now;
        pickup_clearing_ = true;
      }
      if (now - clear_since_ >= std::chrono::milliseconds(200)) {
        pickup_blocked_ = pickup_clearing_ = false;
        RCLCPP_INFO(logger_, "Pickup arc clear; resuming selected path");
      }
    }
    if (pickup_blocked_) {
      if (now - blocked_since_ >= std::chrono::milliseconds(1500))
        throw nav2_core::PlannerException("Pickup tracking arc did not clear while stopped");
      return command;
    }
    command.twist.linear.x = speed;
    command.twist.angular.z = angular;
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 500,
      "pickup p=%.3f,%.3f,%.3f cross=%.3f remaining=%.3f cmd=%.3f,%.3f",
      position.x, position.y, yaw, cross, remaining, speed, angular);
    return command;
  }
};
struct Sample { double x, y, yaw, speed, command, curvature; };
using Parameters = std::array<double,8>;
using Error = std::array<double,3>;
using Jacobian = std::array<Parameters,3>;
struct Section : std::vector<Sample> {
  Parameters parameters{};
  std::array<Error,8> gain{};
  std::vector<Jacobian> jacobian;
  int direction = 1;
  bool approach_c = false;
};

class Pace : public Parent {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    Parent::configure(parent, name, tf, costmap);
    auto node = parent.lock();
    applied_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/pharmacy/chassis_cmd",10,[this](geometry_msgs::msg::Twist::ConstSharedPtr msg){
        const double now=clock_->now().seconds();
        if (!std::isfinite(msg->angular.z)) return;
        std::lock_guard<std::mutex> guard(applied_mutex_);
        if (!applied_.empty() && now<applied_.back().first) applied_.clear();
        applied_.emplace_back(now,msg->angular.z);
        while (!applied_.empty() && applied_.front().first<now-.6) applied_.pop_front();
      });
    alignment_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/pharmacy/lidar_map_from_odom",2,[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg){
        std::lock_guard<std::mutex> guard(alignment_mutex_);
        alignment_=*msg;
      });
    const auto key = name + ".reference";
    if (!node->has_parameter(key)) node->declare_parameter<std::string>(key, "");
    const auto reference = std::filesystem::path(node->get_parameter(key).as_string());
    const auto config = reference.parent_path();
    model_ = std::make_unique<Dynamics>(YAML::LoadFile(config/"vehicle.yaml"),
                             YAML::LoadFile(config/"r3plus_simulation.json")["profile"]);
    const auto data = YAML::LoadFile(reference);
    sections_.clear();
    for (const auto &leg : data) for (const auto &sec : leg["sections"]) {
      Section section;
      for (const auto &line : sec["trace"]) {
        const auto p = line.as<std::vector<double>>();
        if (p.size() != 6 || !std::all_of(p.begin(),p.end(),[](double v){return std::isfinite(v);}))
          throw std::runtime_error("Invalid dynamic reference");
        section.push_back({p[0],p[1],p[2],p[3],p[4],p[5]});
      }
      if (section.size() < 2) throw std::runtime_error("Empty dynamic section");
      section.direction = sec["sign"].as<int>();
      section.approach_c = leg["station"].as<std::string>() == "C";
      if (std::abs(sec["sample_period"].as<double>()-.1)>1e-6)
        throw std::runtime_error("Unexpected trajectory sample period");
      sections_.push_back(std::move(section));
    }
  }
  void setPlan(const nav_msgs::msg::Path &path) override {
    Parent::setPlan(path);
    active_ = nullptr;
    docking_ = false;
    if (path.poses.empty()) return;
    const auto &start = path.poses.front().pose.position;
    const auto &end = path.poses.back().pose.position;
    for (const auto &s : sections_) {
      if (std::hypot(start.x-s.front().x,start.y-s.front().y)<.025 &&
          std::hypot(end.x-s.back().x,end.y-s.back().y)<.025) {
        active_ = &s;
        index_ = 0.;
        fresh_ = true;
        recent_.fill(0.);
        prev_tx_ = 0.;
        last_ = clock_->now().seconds();
        RCLCPP_INFO(logger_,"Tracking dynamic section with %zu samples",s.size());
        break;
      }
    }
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose, const geometry_msgs::msg::Twist &velocity,
    nav2_core::GoalChecker *checker) override {
    if (!active_) return Parent::computeVelocityCommands(pose,velocity,checker);
    geometry_msgs::msg::PoseStamped map_pose;
    if (!transformPose(global_plan_.header.frame_id,pose,map_pose))
      throw nav2_core::PlannerException("Missing tracking pose");
    geometry_msgs::msg::PoseStamped anchor, odom_pose;
    {
      std::lock_guard<std::mutex> guard(alignment_mutex_);
      anchor=alignment_;
    }
    const double age=clock_->now().seconds()-rclcpp::Time(anchor.header.stamp).seconds();
    if (anchor.header.frame_id=="map" && age>=0. && age<.27 && transformPose("odom",pose,odom_pose)) {
      const auto &t=anchor.pose, &b=odom_pose.pose;
      const double rotation=2.*std::atan2(t.orientation.z,t.orientation.w);
      const double c=std::cos(rotation),s=std::sin(rotation);
      const double heading=rotation+2.*std::atan2(b.orientation.z,b.orientation.w);
      map_pose.pose.position.x=t.position.x+c*b.position.x-s*b.position.y;
      map_pose.pose.position.y=t.position.y+s*b.position.x+c*b.position.y;
      map_pose.pose.orientation.z=std::sin(heading/2);
      map_pose.pose.orientation.w=std::cos(heading/2);
    }
    const auto &p = map_pose.pose.position;
    const auto &q = map_pose.pose.orientation;
    double yaw = 2*std::atan2(q.z,q.w);
    if (fresh_) {
      adjusted_ = *active_;
      rolling_ = State{};
      last_v_=last_k_=0.;
      fresh_ = false;
    }
    auto &s = adjusted_;
    auto i = std::min(s.size()-1,static_cast<size_t>(index_));
    index_=projected_progress(s,index_,p.x,p.y);
    i=static_cast<size_t>(index_);
    const auto &ref = s[i];
    double dx = ref.x-p.x, dy = ref.y-p.y;
    double along = dx*std::cos(ref.yaw)+dy*std::sin(ref.yaw);
    double cross = -dx*std::sin(ref.yaw)+dy*std::cos(ref.yaw);
    double angle = std::remainder(ref.yaw-yaw,2*M_PI);
    if (std::hypot(dx,dy)>.23 || std::abs(angle)>.65)
      throw nav2_core::PlannerException("Dynamic tracking error exceeded recoverable range");
    double sign = std::copysign(1.,s.front().command);
    double magnitude = std::clamp(std::abs(ref.command) + sign*.5*along,0.,
                                  sign>0?std::min(.5103,desired_linear_vel_):.15);
    double linear = ref.command == 0 ? 0. : sign*magnitude;
    // Steering response is asymmetric. Bound feedback near a change of sign.
    double curvature = ref.curvature + std::clamp(2.4*cross + sign*1.4*angle,-.38,.38);
    rolling_.step(*model_,last_v_,last_k_,.05);
    rolling_.x=p.x; rolling_.y=p.y; rolling_.yaw=yaw;
    rolling_.speed=velocity.linear.x; rolling_.omega=velocity.angular.z;
    const double now = clock_->now().seconds();
    {
      std::lock_guard<std::mutex> guard(applied_mutex_);
      auto &history=rolling_.forward_yaw.pending;
      for (size_t j=0;j<history.size();++j) {
        const double stamp=now-.05*(history.size()-j);
        for(auto it=applied_.rbegin();it!=applied_.rend();++it) {
          if(it->first>stamp) continue;
          if(stamp-it->first<.12) history[j]=it->second;
          break;
        }
      }
    }
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    const double elapsed = std::clamp(now-last_,0.,.20);
    last_ = now;
    if ((index_>=s.size()-1 || (ref.command==0. && i>s.size()/2))
        && std::abs(velocity.linear.x)<.02) {
      docking_ = true;
    }
    if (docking_) {
      const auto &end = s.back();
      const double dx = end.x-p.x, dy = end.y-p.y;
      const double along = dx*std::cos(yaw)+dy*std::sin(yaw);
      const double cross = -dx*std::sin(yaw)+dy*std::cos(yaw);
      // Approach on a realizable arc. Brake using measured velocity before changing direction.
      linear = std::copysign(std::min(.10,.85*std::abs(along)),along);
      if ((std::hypot(dx,dy)<.05 && std::abs(std::remainder(end.yaw-yaw,2*M_PI))<.28)
          || (linear*velocity.linear.x<0. && std::abs(velocity.linear.x)>.02))
        linear=0.;
      curvature=2.*cross/std::max(.001,dx*dx+dy*dy);
    } else {
      shoot(s,i,pose,linear,curvature);
    }
    curvature = std::clamp(curvature,-1./model_->radius,1./model_->radius);
    double angular = std::clamp(linear*curvature,-model_->yaw_limit,model_->yaw_limit);
    if (isCollisionImminent(pose,linear,angular,.85) ||
        (docking_ && !safe_stop(pose,linear,curvature))) {
      bool safe = false;
      for (double scale : {.75, .5, .25, 0.}) {
        if (isCollisionImminent(pose,linear*scale,angular*scale,.85)) continue;
        if (!safe_stop(pose,linear*scale,curvature)) continue;
        linear *= scale;
        angular *= scale;
        safe = true;
        break;
      }
      if (!safe) {
        RCLCPP_WARN(logger_,"Unsafe projection: frame=%s local=(%.3f,%.3f) laser=(%.3f,%.3f) speed=%.3f current_collision=%d",
          pose.header.frame_id.c_str(),pose.pose.position.x,pose.pose.position.y,p.x,p.y,velocity.linear.x,
          int(isCollisionImminent(pose,0.,0.,0.)));
        throw nav2_core::PlannerException("Collision predicted on dynamic tracking command");
      }
    }
    geometry_msgs::msg::TwistStamped target;
    target.header = pose.header;
    target.twist.linear.x = linear;
    target.twist.angular.z = angular;
    last_v_=linear;
    last_k_=std::abs(linear)>1e-6?angular/linear:0.;
    if (now-last_sample_time_ >= .1-1e-5 || now < last_sample_time_) {
      std::rotate(recent_.begin(),recent_.begin()+1,recent_.end());
      recent_.back() = prev_tx_;
      last_sample_time_ = now;
    }
    const double rate=std::abs(linear)<std::abs(prev_tx_)?1.2:.8;
    prev_tx_ += std::clamp(linear-prev_tx_,-rate*elapsed,rate*elapsed);
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 400, "pace: i=%zu p=%.3f,%.3f,%.3f r=%.3f,%.3f,%.3f v=%.3f w=%.3f cmd=%.3f,%.3f",
      i,p.x,p.y,yaw,ref.x,ref.y,ref.yaw,velocity.linear.x,velocity.angular.z,linear,angular);
    return target;
  }
private:
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr applied_sub_;
  std::mutex applied_mutex_;
  std::deque<std::pair<double,double>> applied_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr alignment_sub_;
  geometry_msgs::msg::PoseStamped alignment_;
  std::mutex alignment_mutex_;
  std::unique_ptr<Dynamics> model_;
  State rolling_;
  double last_v_=0.,last_k_=0.;
  bool safe_stop(const geometry_msgs::msg::PoseStamped &pose,double command,double curvature) {
    State state=rolling_;
    state.x=pose.pose.position.x;
    state.y=pose.pose.position.y;
    state.yaw=2*std::atan2(pose.pose.orientation.z,pose.pose.orientation.w);
    for(int tick=0;tick<60;++tick) {
      state.step(*model_,tick<2?command:0.,curvature,.05);
      if(inCollision(state.x,state.y,state.yaw)) return false;
      if(tick>10 && std::abs(state.speed)<.01 && !state.tx) return true;
    }
    return false;
  }
  void shoot(const Section &s,size_t i,const geometry_msgs::msg::PoseStamped &pose,double &v,double &k) {
    const double direction=s.direction;
    const double maximum=direction>0?model_->vmax:model_->reverse;
    double best=std::numeric_limits<double>::infinity();
    const double initial_v=v,initial_k=k;
    const auto &q=pose.pose.orientation;
    const double offset=2*std::atan2(q.z,q.w)-rolling_.yaw;
    const double co=std::cos(offset),si=std::sin(offset);
    for(double speed_shift : {0.,-.12,.12}) for(double bend : {0.,-.65,.65,-1.6,1.6})
      for(double phase : {0.,-.3,.3}) {
        auto state=rolling_;
        double cost=.025*bend*bend+.4*speed_shift*speed_shift+.06*phase*phase;
        double first_v=0.,first_k=0.;
        for(size_t tick=0;tick<60;++tick) {
          const auto n=std::min(s.size()-1,i+tick/2);
          const int index=std::clamp<int>(static_cast<int>(n)+std::lround(phase*10),0,s.size()-1);
          const auto &command=s[index];
          const double scale=std::max(0.,1.-tick/35.);
          double requested=direction*std::clamp(direction*command.command+speed_shift*scale,0.,maximum);
          if (s.approach_c && direction>0) {
            const auto &end=s.back();
            const double distance=std::hypot(end.x-state.x,end.y-state.y);
            // Account for command delay and measured ground speed before station braking.
            const double response=model_->delay+model_->tau;
            const double speed=model_->decel*(std::sqrt(response*response+
                2.*distance/model_->decel)-response);
            requested=std::min(requested,speed/model_->scale);
          }
          double curve=std::clamp(command.curvature+bend*scale,-1./model_->radius,1./model_->radius);
          if (!tick) {first_v=requested;first_k=curve;}
          if (requested) curve=std::clamp(curve,-model_->yaw_limit/std::abs(requested),model_->yaw_limit/std::abs(requested));
          state.step(*model_,requested,curve,.05);
          if (tick%3==0 && tick<=27) {
            const double dx=state.x-rolling_.x,dy=state.y-rolling_.y;
            if (inCollision(pose.pose.position.x+co*dx-si*dy,pose.pose.position.y+si*dx+co*dy,state.yaw+offset)) {
              cost+=1000.-tick;
              break;
            }
          }
          const auto &target=s[std::min(s.size()-1,i+(tick+1)/2)];
          double angle=std::remainder(state.yaw-target.yaw,2*M_PI);
          double dx=state.x-target.x,dy=state.y-target.y;
          double weight=(1.+tick*.025)*(target.command==0?2.:1.);
          cost+=weight*(dx*dx+dy*dy+.08*angle*angle+.035*std::pow(state.speed-target.speed,2));
        }
        if (cost<best) {best=cost;v=first_v;k=first_k;}
      }
    if (!std::isfinite(best)) {v=initial_v;k=initial_k;}
  }
  void predict(const Section &s,size_t i,double x,double y,double yaw,
               const geometry_msgs::msg::Twist &velocity,double &v,double &k) {
    const double sign = s.direction;
    double best=std::numeric_limits<double>::infinity(), choice_v=v, choice_k=k;
    for (double dv : {0.,-.075,.075,-.17,.17}) for (double dk : {0.,-.6,.6,-1.5,1.5}) {
      double px=x,py=y,heading=yaw,speed=velocity.linear.x;
      double rate=velocity.angular.z;
      double old_k=std::abs(speed)>.055 ? rate/speed : s[i].curvature;
      double tx=prev_tx_,first_v=0.,first_k=0.,cost=.012*dk*dk+.35*dv*dv;
      auto history=recent_;
      for (size_t n=0;n<23;++n) {
        const auto &ref=s[std::min(i+n,s.size()-1)];
        const auto &next=s[std::min(i+n+1,s.size()-1)];
        double taper=std::max(0.,1.-n/20.);
        double cmd=sign*std::clamp(sign*(n?ref.command:v)+dv*taper,0.,sign>0?.5103:.15);
        double curve=std::clamp((n?ref.curvature:k)+dk*taper,-3.,3.);
        if (n==0) { first_v=cmd; first_k=curve; }
        if (std::abs(curve)>1.25) cmd=sign*std::min(.45,std::abs(cmd));
        tx+=std::clamp(cmd-tx,-(std::abs(cmd)<std::abs(tx)?.12:.08),
                               std::abs(cmd)<std::abs(tx)?.12:.08);
        speed+=(1.-std::exp(-.1/.275))*(history.front()*1.27383-speed);
        std::rotate(history.begin(),history.begin()+1,history.end());
        history.back()=tx;
        double requested=std::clamp(curve,-3.129,1.52);
        double tau=old_k*(requested-old_k)<0.?1.509:.42;
        old_k+=(1.-std::exp(-.1/tau))*(requested-old_k);
        rate=old_k*speed;
        double mid=heading+.05*rate;
        px+=.1*(speed*std::cos(mid)+.02023*rate*std::sin(mid));
        py+=.1*(speed*std::sin(mid)-.02023*rate*std::cos(mid));
        heading+=.1*rate;
        const double distance=std::hypot(px-next.x,py-next.y);
        const double angle=std::remainder(heading-next.yaw,2*M_PI);
        cost+=(1.+n*.05)*(distance*distance+.055*angle*angle+.04*std::pow(speed-next.speed,2));
      }
      if (cost<best) {best=cost; choice_v=first_v; choice_k=first_k;}
    }
    v=choice_v; k=choice_k;
  }
  void adjust_departure(double x,double y,double yaw) {
    const auto &ref = *active_;
    const auto &origin = ref.front();
    Error e{x-origin.x,y-origin.y,std::remainder(yaw-origin.yaw,2*M_PI)};
    Parameters p = ref.parameters;
    const Parameters limit{.4,.06,.8,.8,.8,.8,.8,.8};
    Parameters delta{};
    for (size_t j=0;j<p.size();++j) {
      for (size_t axis=0;axis<3;++axis) delta[j] += ref.gain[j][axis]*e[axis];
      p[j] += std::clamp(delta[j],-limit[j],limit[j]);
    }
    p[1] = std::clamp(p[1],.095,ref.direction>0?.5103:.15);
    for (size_t j=2;j<p.size();++j) p[j]=std::clamp(p[j],-3.,3.);
    for (size_t j=0;j<p.size();++j) delta[j]=p[j]-ref.parameters[j];
    for (size_t i=0;i<ref.size();++i) {
      auto &out=adjusted_[i];
      Error change{e[0]-(ref[i].y-origin.y)*e[2],e[1]+(ref[i].x-origin.x)*e[2],e[2]};
      for (size_t axis=0;axis<3;++axis) for(size_t j=0;j<p.size();++j)
        change[axis]+=ref.jacobian[i][axis][j]*delta[j];
      out.x+=change[0]; out.y+=change[1]; out.yaw+=change[2];
      const double t=.1*i, u=std::min(5.,t/p[0]*5.);
      const size_t k=std::min<size_t>(4,u);
      out.curvature=p[k+2]+(u-k)*(p[k+3]-p[k+2]);
      out.command=ref.direction*p[1]*std::clamp((p[0]-t)/.1,0.,1.);
    }
  }
  static double speed_for_braking(double measured) {
    const double speed = std::abs(measured);
    return .02 + speed*(.55 + speed/(2.*1.2*1.27383));
  }
  std::vector<Section> sections_;
  Section adjusted_;
  bool fresh_ = false;
  bool docking_ = false;
  std::array<double,3> recent_{};
  double prev_tx_=0.,last_sample_time_=0.;
  const Section *active_ = nullptr;
  double index_ = 0., last_ = 0.;
};
}
PLUGINLIB_EXPORT_CLASS(pharmacy::Pace, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(pharmacy::AckermannTransit, nav2_core::Controller)
