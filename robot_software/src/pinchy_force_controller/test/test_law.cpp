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
TEST(ForceLaw,PressesASetDistancePastTouchBeforeTheHold){
 // December 9: touch, then press 1.5 mm into the spring block, then the 1 s hold.
 Law l;l.limits.press=.0015;l.limits.seek=.001;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,40);ASSERT_TRUE(l.phase==Phase::acquiring);run(2.9,10);ASSERT_TRUE(l.have_touch);const double touch=l.touch_offset;
 run(2.75,40);EXPECT_EQ(l.phase,Phase::acquiring);EXPECT_LT(l.offset,touch-.0007);   // still pressing (1 mm/s)
 run(2.75,150);ASSERT_EQ(l.phase,Phase::drawing);EXPECT_NEAR(l.lock,touch-.0015,1e-4);
}
TEST(ForceLaw,ATouchThatGoesAwayBeforeTheHoldIsATransient){
 Law l;l.limits.press=.0015;l.limits.seek=.001;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(3.2,8);ASSERT_TRUE(l.have_touch);const double first=l.touch_offset;
 run(3.41,10);EXPECT_FALSE(l.have_touch);EXPECT_EQ(l.phase,Phase::acquiring);   // spike gone: start over, keep seeking
 // A real new touch at <= 1 mm/s first reads light (just under contact), then pressed.
 run(3.41,40);run(3.25,6);ASSERT_TRUE(l.have_touch);EXPECT_FALSE(l.restored);EXPECT_LT(l.touch_offset,first-.0005);
 run(2.75,200);EXPECT_EQ(l.phase,Phase::drawing);EXPECT_NEAR(l.lock,l.touch_offset-.0015,1e-4);
}
TEST(ForceLaw,AFalseReleaseDuringThePressKeepsTheFirstTouchDepth){
 // The block sticking reads "in air" for 0.3 s while the pen is pressed: no deeper re-anchoring.
 Law l;l.limits.press=.0015;l.limits.seek=.001;l.limits.speed=.001;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(3.25,6);ASSERT_TRUE(l.have_touch);const double touch=l.touch_offset;
 run(2.75,30);run(3.41,15);EXPECT_FALSE(l.have_touch);const double deep=l.offset;EXPECT_LT(deep,touch-.0009);
 run(2.75,6);ASSERT_TRUE(l.have_touch);EXPECT_TRUE(l.restored);EXPECT_DOUBLE_EQ(l.touch_offset,touch);
 run(2.75,200);ASSERT_EQ(l.phase,Phase::drawing);EXPECT_NEAR(l.lock,touch-.0015,2e-4);
}
TEST(ForceLaw,AFalseReleaseWhileDrawingReturnsToTheDepthBeforeIt){
 Law l;l.limits.press=.0015;l.limits.seek=.001;l.limits.speed=.001;l.limits.gain=.003;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(3.25,6);run(2.75,200);ASSERT_EQ(l.phase,Phase::drawing);const double lock=l.lock;
 run(3.41,110);EXPECT_LT(l.offset,lock-.001);                 // 2.2 s "in air": pushed deeper meanwhile
 run(2.75,200);EXPECT_NEAR(l.offset,lock,1e-4);EXPECT_FALSE(l.restoring);   // came back pressed: false, undo it
 run(3.41,110);const double searched=l.offset;EXPECT_LT(searched,lock-.001);
 run(3.25,25);run(2.85,200);EXPECT_LT(l.offset,searched+1e-4);   // came back light (0.5 s): the paper really was lower
}
TEST(ForceLaw,PressingStopsEarlyWhenTheLoadIsAlreadyHigh){
 Law l;l.limits.press=.003;l.limits.seek=.001;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(2.8,10);const double touch=l.touch_offset;run(2.45,60);   // near overload: no deeper press
 EXPECT_GT(l.offset,touch-.001);EXPECT_EQ(l.phase,Phase::acquiring);
}
TEST(ForceLaw,AStuckBlockThatComesFreeDoesNotRaiseTheLoadLimits){
 // Block stuck at 3.18 V in the air, then a dropout to 3.41 V during the press (mock, December 9 night):
 // touch is re-judged from 3.41 V, but the plateau reading (~2.71 V) must stay inside the hold band.
 Law l;l.limits.press=.0015;l.limits.seek=.001;l.limits.speed=.001;l.limits.accel=.01;l.limits.contact=3.08;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.18,3.18,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.18,20);run(3.0,6);ASSERT_TRUE(l.have_touch);run(2.72,30);run(3.41,10);
 EXPECT_NEAR(l.limits.contact,3.31,1e-9);EXPECT_DOUBLE_EQ(l.limits.low,2.51);EXPECT_DOUBLE_EQ(l.limits.high,2.91);EXPECT_DOUBLE_EQ(l.limits.overload,2.41);
 run(2.71,150);EXPECT_EQ(l.phase,Phase::drawing);
}
