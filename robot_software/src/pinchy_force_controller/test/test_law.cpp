#include <gtest/gtest.h>
#include "pinchy_force_controller/law.hpp"
using namespace pinchy_force_controller;
TEST(ForceLaw,AcquiresContactAndRegulatesBothDirections){
 Law law;law.start();double now=1.;Sample s{now,3.41,3.41,true,false,false};
 for(int i=0;i<20;i++){now+=.02;s.at=now;law.step(s,now,.02,false);}
 EXPECT_LT(law.offset,0.);EXPECT_EQ(law.phase,Phase::acquiring);EXPECT_EQ(law.scale,0.);
 s.contact=true;s.voltage=s.raw=2.8;
 // Acquired pressure must also brake from seek speed to correction speed.
 for(int i=0;i<30;i++){now+=.02;s.at=now;law.step(s,now,.02,false);}
 EXPECT_EQ(law.phase,Phase::drawing);const double old=law.offset;
 s.voltage=s.raw=2.4;
 for(int i=0;i<30;i++){now+=.02;s.at=now;law.step(s,now,.02,false);}
 EXPECT_GT(law.offset,old);EXPECT_EQ(law.phase,Phase::drawing);
}
TEST(ForceLaw,LossPausesAndRecoversWithoutResettingTravel){
 Law l;l.start();double t=1.;Sample s{t,2.8,2.8,true,true,false};
 for(int i=0;i<20;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 EXPECT_EQ(l.phase,Phase::drawing);s.contact=false;s.voltage=s.raw=3.41;
 for(int i=0;i<20;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 EXPECT_EQ(l.phase,Phase::recovering);EXPECT_EQ(l.scale,0.);EXPECT_LT(l.offset,0.);
 s.contact=true;s.voltage=s.raw=2.8;
 for(int i=0;i<30;i++){t+=.02;s.at=t;l.step(s,t,.02,false);}
 EXPECT_EQ(l.phase,Phase::drawing);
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
