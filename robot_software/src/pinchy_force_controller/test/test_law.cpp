#include <gtest/gtest.h>
#include "pinchy_force_controller/law.hpp"
using namespace pinchy_force_controller;
TEST(ForceLaw,DrawsAfterThreeTenthsOfASecondContinuouslyBelowTouch){
 // Owner, December 9: touch 3.31 V (free 3.41 V); draw once it has stayed below that 0.3 s without a break.
 Law law;law.start();double now=1.;Sample s{now,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){now+=.02;s.at=now;law.step(s,now,.02,false);}};
 run(3.41,20);EXPECT_LT(law.offset,0.);EXPECT_EQ(law.phase,Phase::acquiring);EXPECT_EQ(law.scale,0.);
 run(3.25,2);EXPECT_FALSE(law.touching);              // a 0.04 s dip is not touch
 run(3.41,5);run(3.25,10);EXPECT_TRUE(law.touching);run(3.41,1);   // touched 0.2 s, then a break
 run(3.25,14);EXPECT_EQ(law.phase,Phase::acquiring);  // 0.28 s since the break
 run(3.25,2);EXPECT_TRUE(law.backing);EXPECT_EQ(law.phase,Phase::acquiring);   // touch registered: back off
 const double touch=law.offset;run(3.25,20);EXPECT_GT(law.offset,touch);EXPECT_EQ(law.phase,Phase::acquiring);   // still pressed: keep backing off
 run(3.30,1);EXPECT_EQ(law.phase,Phase::drawing);EXPECT_NEAR(law.lock,law.offset,1e-5);   // light touch: draw from here
}
TEST(ForceLaw,APenThatLandedOnThePaperBacksOffIntoTheBand){
 // December 9, 10:52: the pen reached the paper during the pen-up approach and read 2.70 V at the stroke start.
 Law l;l.limits.seek=.001;l.limits.speed=.001;l.limits.gain=.003;l.limits.accel=.01;l.limits.max_offset=.002;l.start();
 double t=1.;Sample s{t,2.7,2.7,true,true,false};
 auto plant=[&](){const double depth=1.55-l.offset*1000;return depth<=0?3.41:3.41-.46*depth;};   // steep first 1.5 mm
 for(int i=0;i<400;i++){t+=.02;s.at=t;s.voltage=s.raw=plant();l.step(s,t,.02,false);ASSERT_NE(l.phase,Phase::fault);}
 EXPECT_EQ(l.phase,Phase::drawing);EXPECT_GE(plant(),l.limits.low-.01);EXPECT_LE(plant(),l.limits.contact);
 EXPECT_DOUBLE_EQ(l.limits.contact,3.31);
}
TEST(ForceLaw,DrawingIgnoresShortDropoutsAndCorrectsWithinBounds){
 Law l;l.limits.speed=.0003;l.limits.gain=.003;l.limits.accel=.006;l.start();double t=1.;Sample s{t,3.2,3.2,true,true,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.2,20);run(3.30,1);run(3.2,60);ASSERT_EQ(l.phase,Phase::drawing);const double lock=l.lock;
 for(int k=0;k<10;k++){run(3.41,15);run(3.2,15);}          // 0.3 s in-air dropouts while dragging
 EXPECT_NEAR(l.offset,lock,3e-5);EXPECT_GT(l.scale,.99);     // in band: no correction
 run(3.41,1000);EXPECT_EQ(l.phase,Phase::drawing);           // long light stretch: push, but only 3 mm
 EXPECT_NEAR(l.offset,lock-l.limits.deeper,1e-9);
 run(2.9,1500);EXPECT_NEAR(l.offset,std::min(lock+l.limits.shallower,l.limits.max_offset),1e-9);  // heavier than 3.10 V: back off, at most 1.5 mm
 run(3.305,100);const double light=l.offset;run(3.305,50);EXPECT_LT(l.offset,light);  // lighter than 3.30 V: push down
 s.voltage=s.raw=2.3;t+=.02;s.at=t;l.step(s,t,.02,false);EXPECT_EQ(l.phase,Phase::fault);EXPECT_EQ(l.error,3);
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
 s.voltage=s.raw=1.7;for(int i=0;i<400&&!l.backing;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 s.voltage=s.raw=1.81;t+=.02;s.at=t;l.step(s,t,.02,false);
 EXPECT_EQ(l.phase,Phase::drawing);
 s.voltage=s.raw=2.2;for(int i=0;i<40;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}EXPECT_EQ(l.phase,Phase::drawing);EXPECT_FALSE(l.touching); // light for > window: keeps drawing
}
TEST(ForceLaw,ThresholdsStayWhereFreeAirPutsThem){
 // Starting pressed (2.70 V) and then reading free air must not move touch away from 3.31 V.
 Law l;l.limits.max_offset=.002;l.start();double t=1.;Sample s{t,2.7,2.7,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(2.7,3);run(3.41,20);EXPECT_DOUBLE_EQ(l.limits.contact,3.31);EXPECT_DOUBLE_EQ(l.limits.high,3.30);EXPECT_DOUBLE_EQ(l.limits.low,3.10);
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
 // Band 3.10-3.30 V on the steep first 1.5 mm (0.46 V/mm). A false "in air" reading pushes the pen
 // deeper; when it ends the reading is heavier than the band at once, and the depth goes back.
 Law l;l.limits.seek=.001;l.limits.speed=.001;l.limits.gain=.003;l.limits.accel=.01;l.start();
 double t=1.,face=-.0005;bool air=false;Sample s{t,3.41,3.41,true,false,false};
 auto plant=[&](){const double depth=(face-l.offset)*1000;return air||depth<=0?3.41:3.41-.46*std::min(depth,1.5)-.03*std::max(0.,depth-1.5);};
 auto run=[&](int n){for(int i=0;i<n;i++){t+=.02;s.at=t;s.voltage=s.raw=plant();l.step(s,t,.02,false);ASSERT_NE(l.phase,Phase::fault);}};
 run(150);ASSERT_EQ(l.phase,Phase::drawing);run(150);const double settled=l.offset;
 air=true;run(110);EXPECT_LT(l.offset,settled-.001);air=false;            // 2.2 s "in air": pushed deeper meanwhile
 run(200);EXPECT_NEAR(l.offset,settled,3e-4);EXPECT_FALSE(l.restoring);EXPECT_GE(plant(),l.limits.low);   // came back heavy at once: undone, back in the band
 const double before=l.offset;face-=.001;run(400);                         // the paper really is 1 mm lower (within the 1.5 mm cap)
 EXPECT_LT(l.offset,before-.0007);EXPECT_LE(plant(),l.limits.contact);EXPECT_GE(plant(),l.limits.low-.02);
}
TEST(ForceLaw,PressingStopsEarlyWhenTheLoadIsAlreadyHigh){
 Law l;l.limits.press=.003;l.limits.seek=.001;l.limits.accel=.01;l.limits.contact=3.31;l.limits.high=2.91;l.limits.low=2.51;l.limits.overload=2.41;l.start();
 double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(2.8,10);const double touch=l.touch_offset;run(2.45,60);   // near overload: no deeper press
 EXPECT_GT(l.offset,touch-.001);EXPECT_EQ(l.phase,Phase::acquiring);
}
TEST(ForceLaw,AfterTouchBacksOffSlowlyToALightTouchBeforeDrawing){
 // Owner, December 9 (12:08 drew pressed at ~2.8 V): register touch, then back off slowly until the
 // reading is 3.30 V or lighter, and draw from there. Controller settings as the planner sends them.
 for(double face:{-.004,-.0002,.0011}){   // paper 4 mm beyond the path; at it; 1.1 mm short (pen starts at ~2.9 V)
  Law l;l.limits.gain=.01;l.start();double t=1.;Sample s{t,3.41,3.41,true,false,false};
  auto plant=[&](){const double depth=(face-l.offset)*1000;return depth<=0?3.41:3.41-.46*std::min(depth,1.5)-.03*std::max(0.,depth-1.5);};
  int n=0;for(;n<2500&&l.phase==Phase::acquiring;n++){t+=.02;s.at=t;s.voltage=s.raw=plant();l.step(s,t,.02,false);ASSERT_NE(l.phase,Phase::fault)<<face<<' '<<l.error;}
  ASSERT_EQ(l.phase,Phase::drawing)<<face;EXPECT_GE(plant(),3.29)<<face;EXPECT_LE(plant(),3.31)<<face;EXPECT_NEAR(l.lock,l.offset,1e-5);
 }
}
TEST(ForceLaw,AStuckBlockDuringTheBackOffDrawsInsteadOfStopping){
 Law l;l.limits.gain=.01;l.limits.speed=.001;l.start();double t=1.;Sample s{t,3.41,3.41,true,false,false};
 auto run=[&](double v,int n){s.voltage=s.raw=v;for(int i=0;i<n&&l.phase!=Phase::fault;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}};
 run(3.41,20);run(3.0,20);ASSERT_TRUE(l.backing);const double touch=l.touch_offset;
 run(3.0,400);EXPECT_EQ(l.phase,Phase::drawing);EXPECT_NEAR(l.lock,touch+l.limits.back_most,5e-5);   // stuck pressed: draws, no fault
}
