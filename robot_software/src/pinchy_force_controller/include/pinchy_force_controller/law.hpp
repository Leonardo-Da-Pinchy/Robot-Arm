#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pinchy_force_controller {
enum class Phase {idle, armed, acquiring, drawing, recovering, unloading, complete, fault};
struct Limits {
  double low=2.58, high=2.98, contact=3.29, overload=2.13;
  double seek=.0005, speed=.0002, accel=.001, gain=.0004, stale=.15;
  double acquire_timeout=45., recovery_timeout=5., min_offset=-.01, max_offset=.001;
};
struct Sample {double at=0., voltage=0., raw=0.; bool valid=false, contact=false, overload=false;};
struct Law {
  Limits limits; Phase phase=Phase::idle;
  double offset=0., velocity=0., elapsed=0., stable=0., scale=0.;
  int error=0;
  void fail(int code) {error=code; phase=Phase::fault; velocity=0.;scale=0.;}
  void start() {phase=Phase::acquiring;offset=velocity=elapsed=stable=scale=0.;error=0;}
  void step(const Sample &s,double now,double dt,bool done) {
    if(phase==Phase::fault||phase==Phase::complete||phase==Phase::idle||phase==Phase::armed)return;
    if(!std::isfinite(dt)||dt<=0||dt>.06){fail(1);return;}
    if(!s.valid||!std::isfinite(s.at)||now-s.at<0||now-s.at>limits.stale||!std::isfinite(s.voltage)||!std::isfinite(s.raw)){fail(2);return;}
    if(s.overload||std::min(s.raw,s.voltage)<=limits.overload){fail(3);return;}
    elapsed+=dt;
    if(done&&phase==Phase::drawing){phase=Phase::unloading;elapsed=stable=0.;}
    if(phase==Phase::drawing&&!s.contact){phase=Phase::recovering;elapsed=stable=0.;}
    if(phase==Phase::acquiring||phase==Phase::recovering){
      if(elapsed>(phase==Phase::acquiring?limits.acquire_timeout:limits.recovery_timeout)){fail(4);return;}
      stable=(s.contact&&s.voltage>=limits.low&&s.voltage<=limits.high)?stable+dt:0.;
      if(stable>=.1&&std::abs(velocity)<=limits.speed){phase=Phase::drawing;elapsed=stable=0.;}
    }
    double target=0.;
    if(phase==Phase::unloading){
      const double speed=s.contact?limits.speed:limits.seek;
      target=std::copysign(std::min(speed,std::sqrt(2*limits.accel*std::abs(offset))),-offset);
      if(std::abs(offset)<1e-7&&std::abs(velocity)<1e-6){offset=velocity=0.;phase=Phase::complete;scale=0.;return;}
      if(elapsed>60.){fail(4);return;}
    }else if(!s.contact){target=-limits.seek;}
    else if(s.voltage>limits.high){target=std::max(-limits.speed,((limits.low+limits.high)/2-s.voltage)*limits.gain);}
    else if(s.voltage<limits.low){target=std::min(limits.speed,((limits.low+limits.high)/2-s.voltage)*limits.gain);}
    velocity+=std::clamp(target-velocity,-limits.accel*dt,limits.accel*dt);
    double proposed=offset+velocity*dt;
    if(phase==Phase::unloading&&offset*proposed<0){proposed=0.;velocity=0.;}
    const double brake=velocity*velocity/(2*limits.accel);
    if(proposed-std::max(0.,-velocity)*std::abs(velocity)/(2*limits.accel)<limits.min_offset||proposed+std::max(0.,velocity)*std::abs(velocity)/(2*limits.accel)>limits.max_offset){fail(5);return;}
    (void)brake;offset=proposed;
    // Nominal progress is paused for acquisition/recovery; ramp transitions.
    const double requested=phase==Phase::drawing?1.:0.;
    scale+=std::clamp(requested-scale,-5*dt,5*dt);
  }
};
inline const char * phase_name(Phase p){
  switch(p){case Phase::idle:return "idle";case Phase::armed:return "armed";case Phase::acquiring:return "acquiring_contact";case Phase::drawing:return "regulating";case Phase::recovering:return "recovering_contact";case Phase::unloading:return "unloading";case Phase::complete:return "complete";default:return "fault";}
}
inline const char * error_name(int code){
  switch(code){case 0:return "";case 1:return "Control deadline missed";case 2:return "Force sensor stale/invalid or changed";case 3:return "Pressure overload";case 4:return "Contact acquisition/recovery timed out";case 5:return "Checked normal travel exhausted";case 6:return "Joint position/rate/acceleration envelope exhausted";case 7:return "Stop/cancel/preemption";default:return "Force trajectory/envelope mismatch";}
}
}
