#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pinchy_force_controller {
enum class Phase {idle, armed, acquiring, drawing, recovering, unloading, complete, fault};
struct Limits {
  // December 9 (owner): stay light, in about 3.1-3.3 V with 3.41 V free air: touch 3.31, light
  // (push deeper) above 3.30, back off below 3.10. The request sets these from free air.
  double low=3.10, high=3.30, contact=3.31, overload=2.41;
  // Contact is judged here from the request's own thresholds, which the planner
  // sets relative to the in-air reading taken just before each stroke. Once
  // touching, contact holds until the voltage rises `release` above `contact`.
  double release=.03;
  double seek=.0005, speed=.0002, accel=.001, gain=.0004, stale=.15;
  double acquire_timeout=45., recovery_timeout=5., min_offset=-.01, max_offset=.001;
  // Touch must stay below `contact` this long (in-air spikes of 0.1 V lasting a
  // few samples were recorded on December 9). The path starts once the reading has
  // stayed below `contact` for `settle` seconds without a break (owner: 0.3 s, was a
  // 1 s hold at the pressed load).
  double debounce=.1, settle=.3;
  // While drawing, contact is judged from the last `window` seconds of readings, and
  // the depth may move at most `deeper` below / `shallower` above the depth reached at
  // the end of the hold. Recorded December 9 while dragging: 17 of 19 false "in-air"
  // readings lasted <= 0.7 s, two lasted 2.2 s and 4.5 s with the pen on the paper.
  // Owner, December 9 (11:13 run): a pen side-loaded while dragging read 3.41 V on the paper and was
  // pushed the full 3 mm deeper, which pulled it sideways more. With the tilted face fit (corners within
  // 0.2 mm) only small corrections are needed: at most 1.5 mm deeper.
  double window=.5, deeper=.0015, shallower=.0015;
  // December 9 (night): after touch, press this far past the touch depth before the hold, so the
  // pen sits inside its spring block's travel. Recorded on the 49.5 degree slope: the reading falls
  // 3.41 -> ~2.72 V over the first 1-2 mm of contact, then only ~0.03 V per mm over the spring's
  // ~5 mm. A hold just past touch sat on that steep edge, where 0.5 mm of surface or servo error
  // lost the paper; 1.5 mm in, +-1.5 mm changes the load by ~0.05 V. 0 keeps the former behaviour
  // (press until the reading reaches `high`). A touch that does not last until the pressed hold
  // completes (reading back above contact for `debounce`) is treated as a transient: start over.
  double press=0.;
  // Owner, December 9 (12:08 run drew pressed at ~2.8 V): once touch has registered (`settle`
  // seconds below contact), back off slowly until the reading is at least `high` (3.30 V), and start
  // drawing there; the band regulation then runs during the stroke. Back-off at `back_speed` (slow:
  // the first ~1.5 mm of contact changes the reading 0.46 V/mm). If the reading is still pressed
  // `back_most` past the touch (a spring block stuck pressed), draw from there instead of stopping:
  // when it lets go, the reading goes light and the drawing regulation pushes back to the paper.
  double back_speed=.0003, back_most=.001;
};
// December 9 (night): a false "in-air" reading (the pen block sticking while dragging) must not
// ratchet the pen deeper. A real loss of contact is regained gradually: seeking at <= 1 mm/s, the
// reading needs ~1 s to fall from `contact` to `high` (0.46 V/mm). A false one ends with the pen
// still pressed, back at or below `high` within the filter time. After a false loss the depth goes
// back to where the loss began: during the pre-hold press to the first touch's press depth, and
// while drawing to the depth before the loss. `quick` is the time allowed for that. These checks use
// the unfiltered reading: a false one jumps straight between ~2.7 and 3.41 V, while the 40 ms filter
// (the controller's `voltage`) passes through the light range on the way.
constexpr double quick=.3;
struct Sample {double at=0., voltage=0., raw=0.; bool valid=false, contact=false, overload=false;};
struct Law {
  Limits limits; Phase phase=Phase::idle;
  double offset=0., velocity=0., elapsed=0., stable=0., scale=0.;
  int error=0; bool touching=false;
  // December 9: touch, press to `high`, hold `settle` seconds, then draw without
  // pausing while correcting in real time from the windowed estimate below, within
  // [lock-deeper, lock+shallower]. Before, every momentary in-air reading while
  // dragging pushed the pen deeper at ~1 mm/s with no bound, to the 12 mm limit.
  double below=0., above=0., touch_offset=0., lock=0., estimate=0.; bool have_touch=false;
  static constexpr int history=64; double seen_at[history]{}, seen_v[history]{}; int seen=0, next=0; double last_at=-1.;
  // Median of the loaded (unfiltered) readings in the window, or the newest reading if none are loaded.
  bool windowed(double now,double newest){
    double loaded[history];int n=0;const double line=limits.contact+limits.release;
    for(int i=0;i<seen;i++)if(now-seen_at[i]<=limits.window&&seen_v[i]<=line)loaded[n++]=seen_v[i];
    if(!n){estimate=newest;return false;}
    std::nth_element(loaded,loaded+n/2,loaded+n);estimate=loaded[n/2];return true;
  }
  // See the note above Sample. prev_touch: touch depth kept across a transient; restored: the
  // current touch depth is that kept one. anchor: drawing depth when contact was last lost.
  double prev_touch=0., anchor=0., light=0., regained=-1.; bool backing=false, have_prev=false, restored=false, was_touching=false, lost=false, restoring=false;
  // Where the press after touch ends: never past the checked corridor (a late touch presses less).
  double press_goal()const{return std::max(touch_offset-limits.press,limits.min_offset+2e-4);}
  void fail(int code) {error=code; phase=Phase::fault; velocity=0.;scale=0.;}
  void start() {phase=Phase::acquiring;offset=velocity=elapsed=stable=scale=below=above=touch_offset=lock=estimate=prev_touch=anchor=light=0.;regained=-1.;error=0;touching=false;have_touch=false;backing=have_prev=restored=was_touching=lost=restoring=false;seen=next=0;last_at=-1.;}
  void step(const Sample &s,double now,double dt,bool done) {
    if(phase==Phase::fault||phase==Phase::complete||phase==Phase::idle||phase==Phase::armed)return;
    if(!std::isfinite(dt)||dt<=0||dt>.06){fail(1);return;}
    if(!s.valid||!std::isfinite(s.at)||now-s.at<0||now-s.at>limits.stale||!std::isfinite(s.voltage)||!std::isfinite(s.raw)){fail(2);return;}
    // All thresholds are fixed from the free-air reading (force_control.referenced). They used to
    // follow the reading before the stroke, which was 2.70 V when the pen landed on the paper during
    // the pen-up approach (December 9, 10:52): touch then needed 2.60 V, 3 mm deeper in the spring,
    // and the pen was pushed to the end of the checked travel.
    if(std::min(s.raw,s.voltage)<=limits.overload){fail(3);return;}
    const bool pressed=s.voltage<=limits.contact+(touching?limits.release:0.);
    if(s.at!=last_at){seen_at[next]=s.at;seen_v[next]=s.raw;next=(next+1)%history;seen=std::min(history,seen+1);last_at=s.at;}
    if(phase==Phase::acquiring&&!have_touch){below=pressed?below+dt:0.;touching=below>=limits.debounce;}
    else if(phase==Phase::drawing)touching=windowed(now,s.raw);   // unfiltered: a false 'in air' jump is excluded whole; the 40 ms filter's way there and back read as light
    else touching=pressed;
    if(phase==Phase::acquiring&&have_touch&&limits.press>0.){
      above=pressed?0.:above+dt;
      if(above>=limits.debounce){prev_touch=touch_offset;have_prev=true;restored=false;have_touch=false;touching=false;below=above=stable=0.;}  // transient: keep seeking
    }
    if(touching&&!have_touch){
      have_touch=true;stable=below;   // the settle time counts from the first reading below contact
      restored=limits.press>0.&&have_prev&&s.raw<=limits.high&&prev_touch>offset;
      touch_offset=restored?prev_touch:offset;   // firm at once: the earlier touch was real
    }
    // Light but still pressed for `debounce` while lifting back: the surface is here.
    light=(phase==Phase::acquiring&&restored&&s.raw<=limits.contact+limits.release&&s.raw>limits.high)?light+dt:0.;
    if(light>=limits.debounce){restored=false;touch_offset=offset;light=0.;}
    if(phase==Phase::drawing){
      if(was_touching&&!touching){anchor=restoring?std::max(anchor,offset):offset;lost=true;restoring=false;regained=-1.;}
      else if(!was_touching&&touching&&lost)regained=0.;
      if(lost&&touching&&regained>=0.){
        regained+=dt;
        if(s.raw<=limits.low){restoring=offset<anchor-3e-5;lost=false;}   // back firmer than the band at once: a false loss
        else if(regained>quick)lost=false;   // regained gradually: the paper really is lower
      }
      if(restoring&&((s.raw>limits.low&&s.raw<=limits.contact+limits.release)||offset>=anchor-1e-5))restoring=false;   // back in the band on the way up: stop there
      was_touching=touching;
    }
    elapsed+=dt;
    if(done&&phase==Phase::drawing){phase=Phase::unloading;elapsed=stable=0.;}
    if(phase==Phase::acquiring){
      if(elapsed>limits.acquire_timeout){fail(4);return;}
      const bool reached=limits.press<=0.||(offset<=press_goal()+5e-5&&!(restored&&offset<press_goal()-1.5e-4));
      if(backing&&(s.voltage>=limits.high||offset>=touch_offset+limits.back_most)){phase=Phase::drawing;elapsed=stable=0.;lock=offset;was_touching=true;lost=restoring=backing=false;}   // light touch reached
      else if(!backing){
        if(have_touch&&!pressed)stable=0.;else if(have_touch&&reached)stable+=dt;   // continuous time below contact
        if(stable>=limits.settle&&std::abs(velocity)<=limits.speed){
          if(limits.press>0.){phase=Phase::drawing;elapsed=stable=0.;lock=offset;was_touching=true;lost=restoring=false;}
          else backing=true;   // touch registered: now back off to a light touch
        }
      }
    }
    double target=0.;
    if(phase==Phase::unloading){
      const double speed=touching?limits.speed:limits.seek;
      target=std::copysign(std::min(speed,std::sqrt(2*limits.accel*std::abs(offset))),-offset);
      if(std::abs(offset)<1e-7&&std::abs(velocity)<1e-6){offset=velocity=0.;phase=Phase::complete;scale=0.;return;}
      if(elapsed>60.){fail(4);return;}
    }else{
      const double v=phase==Phase::drawing?estimate:s.voltage,mid=(limits.low+limits.high)/2;
      if(phase==Phase::acquiring&&backing)target=std::min(limits.speed,limits.back_speed);   // slowly back off until the reading is >= high
      else if(!touching)target=phase==Phase::drawing?-limits.speed:-limits.seek;
      else if(phase==Phase::acquiring&&have_touch&&limits.press<=0.)target=0.;   // registering the touch: hold still
      else if(v>limits.high)target=std::max(-limits.speed,(mid-v)*limits.gain);
      else if(v<limits.low)target=std::min(limits.speed,(mid-v)*limits.gain);
    }
    if(phase==Phase::acquiring&&have_touch&&limits.press>0.&&s.voltage>=limits.low){
      const double goal=press_goal();   // press into the spring at up to the seek speed, braking to stop there
      if(offset>goal)target=std::min(target,-std::min(limits.seek,std::sqrt(2*limits.accel*(offset-goal))));
      else if(restored&&touching&&offset<goal-1e-4)target=std::min(limits.speed,std::sqrt(2*limits.accel*(goal-offset)));  // back up after a false release
    }
    if(phase==Phase::drawing&&restoring&&touching&&estimate>=limits.low)target=std::min(limits.speed,std::sqrt(2*limits.accel*(anchor-offset)));
    if(phase==Phase::acquiring&&have_touch&&limits.press>0.&&target>0&&offset>=touch_offset&&s.voltage>=limits.low)target=0.;   // over-pressed (landed on the paper): may back off
    velocity+=std::clamp(target-velocity,-limits.accel*dt,limits.accel*dt);
    double proposed=offset+velocity*dt;
    if(phase==Phase::unloading&&offset*proposed<0){proposed=0.;velocity=0.;}
    const double brake=velocity*velocity/(2*limits.accel);
    if(phase==Phase::acquiring&&have_touch&&limits.press>0.&&proposed>touch_offset&&velocity>0&&s.voltage>=limits.low){proposed=std::max(offset,touch_offset);velocity=0.;}
    if(phase==Phase::drawing){
      const double deepest=lock-limits.deeper,highest=lock+limits.shallower;
      if((proposed<deepest&&velocity<0)||(proposed>highest&&velocity>0)){proposed=std::clamp(proposed,std::min(offset,deepest),std::max(offset,highest));velocity=0.;}
    }
    if(proposed-std::max(0.,-velocity)*std::abs(velocity)/(2*limits.accel)<limits.min_offset||proposed+std::max(0.,velocity)*std::abs(velocity)/(2*limits.accel)>limits.max_offset){
      // While drawing, the deepest checked offset is a stop for the pen, not a reason
      // to abandon the path: hold there and keep going.
      if(phase!=Phase::drawing){fail(5);return;}
      proposed=std::clamp(proposed,limits.min_offset,limits.max_offset);velocity=0.;
    }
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
