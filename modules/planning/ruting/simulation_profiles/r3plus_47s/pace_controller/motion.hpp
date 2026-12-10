#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <yaml-cpp/yaml.h>

namespace pharmacy {
struct Dynamics {
  double wheelbase, radius, vmax, reverse, yaw_limit, turn_speed, accel, decel, lat, slew;
  double track, inner, gain, left, right, dead, delay, tau, scale, steer_tau, return_tau;
  double wheel_limit, stop_dead, yaw_left, yaw_right, slow_gain, curvature_right, curvature_left, bias, lag;
  explicit Dynamics(const YAML::Node &v, const YAML::Node &m) :
    wheelbase(v["wheelbase"].as<double>()),radius(v["minimum_turning_radius"].as<double>()),
    vmax(v["max_speed"].as<double>()),reverse(v["max_reverse_speed"].as<double>()),
    yaw_limit(v["max_angular_speed"].as<double>()),turn_speed(v["max_turn_speed"].as<double>()),
    accel(v["linear_acceleration"].as<double>()),decel(v["linear_deceleration"].as<double>()),
    lat(v["max_lateral_acceleration"].as<double>()),slew(v["curvature_slew_rate"].as<double>()),
    track(v["rear_track"].as<double>()),inner(v["min_inner_wheel_speed"].as<double>()),
    gain(v["curvature_feedback_gain"].as<double>()),left(v["steering_response_left"].as<double>()),
    right(v["steering_response_right"].as<double>()),dead(v["steering_deadband"].as<double>()),
    delay(v["linear_response_delay"].as<double>()),tau(v["linear_response_time_constant"].as<double>()),
    scale(m["sim_ground_speed_scale"].as<double>()),steer_tau(m["sim_steering_time_constant"].as<double>()),
    return_tau(m["sim_steering_return_time_constant"].as<double>()),wheel_limit(v["max_steering_angle"].as<double>()),
    stop_dead(m["sim_steering_deadband"].as<double>()),yaw_left(m["sim_left_curvature_scale"].as<double>()),
    yaw_right(m["sim_right_curvature_scale"].as<double>()),slow_gain(m["sim_slow_forward_left_gain"].as<double>()),
    curvature_right(m["sim_ground_curvature_limit"].as<double>()),curvature_left(m["sim_left_curvature_limit"].as<double>()),
    bias(m["sim_curvature_bias"].as<double>()),lag(m["sim_lateral_lag_arm_m"].as<double>()) {}
};

struct State {
  ForwardYaw forward_yaw;
  double x=0.,y=0.,yaw=0.,speed=0.,omega=0.,tx=0.,k=0.,wheel=0.;
  std::array<double,32> history{};
  unsigned cursor=0;
  void step(const Dynamics &d,double wanted,double curve,double dt) {
    wanted=std::clamp(wanted,-d.reverse,d.vmax);
    if (speed*wanted>0 && std::abs(speed)>.07)
      curve+=std::clamp(d.gain*(curve-omega/speed),-1.,1.);
    double target_k=k;
    if (std::abs(wanted)>1e-6) {
      double angle=std::atan(d.wheelbase*curve/(curve>0?d.left:d.right))
        +std::copysign(d.dead*std::min(1.,std::abs(curve)),curve);
      double cap=std::min(1/d.radius,d.yaw_limit/std::abs(wanted));
      target_k=std::clamp(std::tan(angle)/d.wheelbase,-cap,cap);
      if (std::abs(target_k)>1e-6) {
        cap=std::sqrt(d.lat/std::abs(target_k));
        if (std::abs(target_k)>=1.25) cap=std::min(cap,d.turn_speed);
        wanted=std::clamp(wanted,-cap,cap);
      }
    }
    if (wanted*tx<0.) {wanted=0.;target_k=k;}
    const double dv=(std::abs(wanted)<std::abs(tx)?d.decel:d.accel)*dt;
    tx+=std::clamp(wanted-tx,-dv,dv);
    const double old=k;
    k+=std::clamp(target_k-k,-d.slew*dt,d.slew*dt);
    if (std::abs(tx)<1e-6) {tx=0.;k=0.;}
    else {
      double limit=std::min(1./d.radius,d.lat/(tx*tx));
      limit=std::min(limit,std::max(2*std::max(0.,1.-d.inner/std::abs(tx))/d.track,
                                     std::abs(old)-d.slew*dt));
      k=std::clamp(k,-limit,limit);
    }
    const double target_wheel=std::clamp(std::atan(d.wheelbase*k),-d.wheel_limit,d.wheel_limit);
    const double lag=tx && wheel*(target_wheel-wheel)<0? d.return_tau : d.steer_tau;
    wheel+=(1.-std::exp(-dt/lag))*(target_wheel-wheel);
    history[cursor%32]=tx;
    const unsigned ticks=std::clamp<unsigned>(std::lround(d.delay/dt),0,31);
    speed+=(1.-std::exp(-dt/d.tau))*(history[(cursor+32-ticks)%32]*d.scale-speed);
    ++cursor;
    const double angle=std::copysign(std::max(0.,std::abs(wheel)-d.stop_dead),wheel);
    double curvature=std::clamp(std::tan(angle)*(wheel>=0?d.yaw_left:d.yaw_right)/d.wheelbase+d.bias,
                                -d.curvature_right,d.curvature_left);
    if (speed>0 && angle>0 && curvature>0)
      curvature*=1.+std::clamp((.30-speed)/.15,0.,1.)*(d.slow_gain-1.);
    const double lagged_omega=forward_yaw.step(omega,
      std::clamp(tx*k,-d.yaw_limit,d.yaw_limit),dt);
    omega=(speed>0.02 && tx>=0.) ? lagged_omega : speed*curvature;
    const double mid=yaw+dt*omega/2;
    x+=dt*(speed*std::cos(mid)+d.lag*omega*std::sin(mid));
    y+=dt*(speed*std::sin(mid)-d.lag*omega*std::cos(mid));
    yaw+=dt*omega;
  }
};
}
