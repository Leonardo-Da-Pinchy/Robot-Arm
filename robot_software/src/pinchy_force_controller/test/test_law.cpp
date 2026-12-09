#include <gtest/gtest.h>
#include "pinchy_force_controller/law.hpp"
using namespace pinchy_force_controller;
TEST(ForceLaw,TouchesHoldsOneSecondThenNeverLiftsAboveTouchDepth){
 Law law;law.start();double now=1.;Sample s{now,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){now+=.02;s.at=now;law.step(s,now,.02,false);}};
 run(3.41,20);EXPECT_LT(law.offset,0.);EXPECT_EQ(law.phase,Phase::acquiring);EXPECT_EQ(law.scale,0.);
 run(3.2,2);EXPECT_FALSE(law.touching);              // a 0.04 s dip is not touch
 run(2.8,40);EXPECT_EQ(law.phase,Phase::acquiring);   // pressed, still settling (0.8 s)
 run(2.8,30);EXPECT_EQ(law.phase,Phase::drawing);const double touch=law.touch_offset;EXPECT_LE(law.offset,touch);
 EXPECT_NEAR(law.lock,law.offset,1e-5);EXPECT_LE(law.lock,touch);
 EXPECT_GT(law.scale,.99);
}
TEST(ForceLaw,DrawingIgnoresShortDropoutsAndCorrectsWithinBounds){
 Law l;l.limits.speed=.0003;l.limits.gain=.003;l.limits.accel=.006;l.start();double t=1.;Sample s{t,2.8,2.8,true,true,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(2.8,80);ASSERT_EQ(l.phase,Phase::drawing);const double lock=l.lock;
 for(int k=0;k<10;k++){run(3.41,15);run(2.8,15);}          // 0.3 s in-air dropouts while dragging
 EXPECT_NEAR(l.offset,lock,1e-5);EXPECT_GT(l.scale,.99);     // in band: no correction
 run(3.41,1000);EXPECT_EQ(l.phase,Phase::drawing);           // long light stretch: push, but only 3 mm
 EXPECT_NEAR(l.offset,lock-l.limits.deeper,1e-9);
 run(2.4,1500);EXPECT_NEAR(l.offset,std::min(lock+l.limits.shallower,l.limits.max_offset),1e-9);  // heavy: back off, at most 1.5 mm
 run(3.0,100);const double light=l.offset;run(3.0,50);EXPECT_LT(l.offset,light);  // lighter than band: push down
 s.voltage=s.raw=2.0;t+=.02;s.at=t;l.step(s,t,.02,false);EXPECT_EQ(l.phase,Phase::fault);EXPECT_EQ(l.error,3);
}
TEST(ForceLaw,StaleOverloadAndTravelFailClosed){
 for(int reason=0;reason<3;reason++){Law l;l.start();Sample s{1.,3.41,3.41,true,false,false};
 if(reason==0)l.step(s,2.,.02,false);
 if(reason==1){s.raw=1.9;l.step(s,1.,.02,false);}
 if(reason==2){l.limits.min_offset=-.00005;for(int i=0;i<100;i++){s.at=1.+i*.02;l.step(s,s.at,.02,false);}}
 EXPECT_EQ(l.phase,Phase::fault);const auto held=l.offset;l.step(s,1.,.02,false);EXPECT_EQ(l.offset,held);
 }
}
TEST(ForceLaw,CompletesByReturningNormalOffsetToZero){
 Law l;l.start();l.phase=Phase::drawing;l.offset=-.0002;double t=1.;Sample s{t,2.8,2.8,true,true,false};
 for(int i=0;i<200;i++){t+=.02;s.at=t;l.step(s,t,.02,true);}
 EXPECT_EQ(l.phase,Phase::complete);EXPECT_EQ(l.offset,0.);
}
TEST(ForceLaw,MissingPaperAndControlDeadlineLatchUntilNewStart){
 for(bool deadline:{false,true}){
  Law l;l.start();l.limits.acquire_timeout=.2;Sample s{1.,3.41,3.41,true,false,false};
  if(deadline)l.step(s,1.,.07,false);
  else for(int i=0;i<20;i++){s.at=1.+i*.02;l.step(s,s.at,.02,false);}
  EXPECT_EQ(l.phase,Phase::fault);EXPECT_EQ(l.error,deadline?1:4);
  const double held=l.offset;s.voltage=s.raw=2.8;s.contact=true;
  l.step(s,s.at,.02,false);EXPECT_EQ(l.phase,Phase::fault);EXPECT_EQ(l.offset,held);
 }
}
TEST(ForceLaw,PreloadedSensorStillSeeksUntilDropFromItsOwnReference){
 // In-air reading 2.66 V (load trapped in the grip); thresholds are drops from it.
 Law l;l.limits.contact=1.86;l.limits.high=1.81;l.limits.low=1.56;l.limits.overload=1.36;l.limits.release=.2;l.start();double t=1.;Sample s{t,2.66,2.66,true,true,false};
 for(int i=0;i<50;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 EXPECT_EQ(l.phase,Phase::acquiring);EXPECT_LT(l.offset,-.0002);
 s.voltage=s.raw=1.7;for(int i=0;i<400&&l.phase!=Phase::drawing;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 EXPECT_EQ(l.phase,Phase::drawing);
 s.voltage=s.raw=2.2;for(int i=0;i<40;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}EXPECT_EQ(l.phase,Phase::drawing);EXPECT_FALSE(l.touching); // light for > window: keeps drawing
}
TEST(ForceLaw,ThresholdsFollowARisingInAirReadingWhileSeeking){
 // Recorded December 9: 2.84 V at rest rose to 2.91 V once the arm moved, then fell on touch.
 Law l;l.limits.contact=2.74;l.limits.high=2.72;l.limits.low=2.39;l.limits.overload=2.04;l.limits.release=.06;l.start();double t=1.;Sample s{t,2.84,2.84,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(2.84,5);run(2.91,20);EXPECT_NEAR(l.limits.contact,2.81,1e-9);EXPECT_EQ(l.phase,Phase::acquiring);
 run(2.83,10);EXPECT_FALSE(l.touching);            // 0.08 V below the peak: not yet touch
 run(2.78,200);EXPECT_EQ(l.phase,Phase::drawing);   // 0.13 V below the peak: touch, inside the hold band
 EXPECT_NEAR(l.limits.contact,2.81,1e-9);
}
