#include "../src/imu_sync.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
using namespace nomad_oak;
void check(bool condition,const char* label) {if(!condition){std::cerr<<label<<'\n';std::exit(1);}}
ImuReport report(std::int64_t t,double x=0){return {t,{x,x+1,x+2}};}
int main(){
 SyncedImu out;
 ImuSynchronizer s(100);
 s.accel(report(1000000,0));s.gyro(report(6000000,7));
 check(!s.pop(out),"No extrapolation before second accelerometer capture");
 s.accel(report(11000000,10));check(s.pop(out),"Bracketed gyro emitted");
 check(out.ns==6000000 && std::abs(out.acceleration[0]-5)<1e-12 && out.angular_velocity[0]==7,"Interpolate accel at original gyro timestamp");
 s.gyro(report(6000000));s.gyro(report(5000000));s.accel(report(11000000));s.accel(report(10000000));
 check(s.duplicate_gyro==1&&s.reordered_gyro==1&&s.duplicate_accel==1&&s.reordered_accel==1,"Repeated and reversed reports excluded independently");
 check(!s.pop(out),"No duplicate output");
 ImuSynchronizer rate(100);std::int64_t previous=0;int count=0;
 for(int i=0;i<=200;++i){
   const auto t=1000000000LL+i*5000000LL;
   rate.accel(report(t,double(i)));rate.gyro(report(t));
   while(rate.pop(out)){check(out.ns>previous,"Strict capture ordering at 200 Hz input");previous=out.ns;++count;}
 }
 check(count==101&&rate.rate_skipped==100,"200 Hz captures sampled to 100 Hz including both endpoints");
 ImuSynchronizer jitter(100);count=0;previous=0;
 for(int i=0;i<=1000;++i){
   const auto t=1000000000LL+i*10000000LL+(i%2?50000:-50000);
   jitter.accel(report(t));jitter.gyro(report(t));
   while(jitter.pop(out)){check(out.ns>previous,"Strict capture ordering under jitter");previous=out.ns;++count;}
 }
 check(count>=999&&count<=1001,"100 Hz jitter does not halve rate");
 ImuSynchronizer rounded(100);count=0;
 for(int i=0;i<=125;++i){const auto t=1000000000LL+i*8000000LL;rounded.accel(report(t));rounded.gyro(report(t));while(rounded.pop(out))++count;}
 check(count==101,"125 Hz rounded ODR preserves 100 Hz output schedule");
 ImuSynchronizer gap(100);gap.accel(report(1000000000));gap.gyro(report(1010000000));gap.accel(report(1100000000));
 check(!gap.pop(out)&&gap.unbracketed==1,"Long communication gap never interpolated");
 ImuSynchronizer bounded(100,30000000,4);for(int i=0;i<20;++i)bounded.gyro(report(1000000000+i*10000000LL));
 check(bounded.pending()==4&&bounded.queue_dropped==16,"Missing accelerometer cannot grow gyro memory indefinitely");
 ImuSynchronizer sparse(100);sparse.accel(report(1000000000));sparse.accel(report(1010000000));sparse.gyro(report(900000000));
 check(!sparse.pop(out)&&sparse.unbracketed==1,"Gyro preceding retained acceleration excluded");
 std::cout<<"IMU synchronization bounds, interpolation, monotonicity and 100 Hz sampling PASS\n";
}
