#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace incremental_map {
// The FAST-LIO posterior pose covariance is correlated across scans. Do not
// sum it as if it were independent process noise. Instead use its positive
// growth above the anchor plus a monotone, quality-scaled drift allowance
// accumulated along the actual sampled path. This is a conservative tuning
// proxy, NOT a statistically calibrated covariance or guaranteed error bound.
struct LioUncertainty {
  double position_std_m=0., angle_std_rad=0.;
  bool valid() const {
    return std::isfinite(position_std_m)&&position_std_m>0.&&
           std::isfinite(angle_std_rad)&&angle_std_rad>0.;
  }
};
struct DriftConfig {
  double position_per_second=.003, position_per_meter=.012, position_per_radian=.01;
  double angle_per_second=.0008, angle_per_meter=.003, angle_per_radian=.012;
  double max_position=.50,max_angle=.20;
  double promotion_position=.30,promotion_angle=.10;
  double max_gap_seconds=2.;
  double covariance_position_limit=.25,covariance_angle_limit=.15;
  bool valid() const {
    const double values[]={position_per_second,position_per_meter,position_per_radian,
      angle_per_second,angle_per_meter,angle_per_radian,max_position,max_angle,
      promotion_position,promotion_angle,max_gap_seconds,covariance_position_limit,covariance_angle_limit};
    for(double v:values)if(!std::isfinite(v)||v<=0.)return false;
    return promotion_position<=max_position&&promotion_angle<=max_angle&&max_gap_seconds<=10.&&
      max_position<=10.&&max_angle<=3.2&&covariance_position_limit<=10.&&covariance_angle_limit<=3.2&&
      position_per_second<=1.&&position_per_meter<=1.&&position_per_radian<=1.&&
      angle_per_second<=1.&&angle_per_meter<=1.&&angle_per_radian<=1.;
  }
};
enum class DriftResult { Accepted, Invalid, NonMonotonic, InputGap, Uncertainty };
struct DriftBudget {
  int64_t stamp=0;
  LioUncertainty anchor,last;
  double path_m=0.,turn_rad=0.,elapsed_s=0.;
  double process_position=0.,process_angle=0.,growth_position=0.,growth_angle=0.;
  bool usable=false;

  void reset(int64_t t,LioUncertainty u){
    *this=DriftBudget{};
    if(t>0&&u.valid()){stamp=t;anchor=last=u;usable=true;}
  }
  double position()const{return process_position+growth_position;}
  double angle()const{return process_angle+growth_angle;}
  static double positive_growth(double current,double base){
    return std::sqrt(std::max(0.,current*current-base*base));
  }
  bool within(const DriftConfig &cfg)const {
    return usable&&position()<=cfg.max_position&&angle()<=cfg.max_angle;
  }
  bool can_promote(const DriftConfig &cfg)const {
    return within(cfg)&&position()<=cfg.promotion_position&&angle()<=cfg.promotion_angle;
  }
  DriftResult advance(int64_t t,double distance,double rotation,LioUncertainty u,const DriftConfig &cfg){
    if(!usable||!u.valid()||!std::isfinite(distance)||distance<0.||!std::isfinite(rotation)||rotation<0.){
      usable=false;return DriftResult::Invalid;
    }
    if(t<=stamp)return DriftResult::NonMonotonic;
    const double dt=double(t-stamp)*1e-9;
    if(dt>cfg.max_gap_seconds){usable=false;return DriftResult::InputGap;}
    if(u.position_std_m>cfg.covariance_position_limit||u.angle_std_rad>cfg.covariance_angle_limit){
      usable=false;return DriftResult::Invalid;
    }
    // Use the worse endpoint quality. Never let decreasing posterior
    // covariance undo drift accumulated since the last independent NDT anchor.
    const double scale=1.+std::max({u.position_std_m/cfg.covariance_position_limit,
        last.position_std_m/cfg.covariance_position_limit,
        u.angle_std_rad/cfg.covariance_angle_limit,last.angle_std_rad/cfg.covariance_angle_limit});
    path_m+=distance;turn_rad+=rotation;elapsed_s+=dt;
    process_position+=scale*(cfg.position_per_second*dt+cfg.position_per_meter*distance+cfg.position_per_radian*rotation);
    process_angle+=scale*(cfg.angle_per_second*dt+cfg.angle_per_meter*distance+cfg.angle_per_radian*rotation);
    growth_position=std::max(growth_position,positive_growth(u.position_std_m,anchor.position_std_m));
    growth_angle=std::max(growth_angle,positive_growth(u.angle_std_rad,anchor.angle_std_rad));
    stamp=t;last=u;
    if(!std::isfinite(position())||!std::isfinite(angle())||!std::isfinite(path_m)||!std::isfinite(turn_rad)){
      // Saturation keeps the status JSON finite even for malformed poses.
      process_position=cfg.max_position;growth_position=cfg.max_position;
      process_angle=cfg.max_angle;growth_angle=cfg.max_angle;
      path_m=std::isfinite(path_m)?path_m:0.;turn_rad=std::isfinite(turn_rad)?turn_rad:0.;
      usable=false;return DriftResult::Invalid;
    }
    if(!within(cfg)){usable=false;return DriftResult::Uncertainty;}
    return DriftResult::Accepted;
  }
};
}
