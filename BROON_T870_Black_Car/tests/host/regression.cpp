#include <cassert>
#include <iostream>
#include "../../BroonT870Core.cpp"
#include "../BroonT870ControlSelfTest/BroonT870ControlSelfTest.ino"
uint32_t testMicros=0;
uint8_t PINC=0,PCMSK1=0,PCIFR=0,PCICR=0;
TestSerial Serial;
void edge(uint8_t levels,uint32_t t) {testMicros=t;PINC=levels;PCINT1_vect();}
void frame(uint32_t t,uint16_t steer=900,uint16_t throttle=1500,uint16_t aux=1500) {
 edge(1,t);edge(0,t+steer);
 edge(2,t+3000);edge(0,t+3000+throttle);
 edge(4,t+6000);edge(0,t+6000+aux);
}
int main(){
 setup();assert(failCount==0);
 using namespace BroonT870;
 using namespace BroonT870Controller;
 BroonT870RcInput input;input.begin(A0,A1,A2);
 assert((PCMSK1&7)==7 && (PCICR&_BV(PCIE1)));
 assert(!input.snapshot(0,100).throttleValid);
 frame(1000);
 auto rc=input.snapshot(0,100); // Deliberately stale caller timestamp.
 assert(rc.steerValid&&rc.throttleValid&&rc.auxValid);
 assert(rc.steerPulseUs==900&&rc.throttlePulseUs==1500);
 testMicros=105499;assert(input.snapshot(0,100).throttleValid);
 testMicros=105500;assert(!input.snapshot(0,100).throttleValid);
 frame(110000,900,900);rc=input.snapshot(0,100);
 assert(rc.throttleValid&&rc.throttlePulseUs<kRcStopThresholdUs);
 frame(130000,500);assert(!input.snapshot(0,100).steerValid);
 frame(150000);assert(input.snapshot(0,100).steerValid);
 input.begin(A0,A1,A2);frame(0xffffe000U);
 testMicros=2000;rc=input.snapshot(0,100);assert(rc.steerValid&&rc.throttleValid&&rc.auxValid);
 testMicros=110000;assert(!input.snapshot(0,100).throttleValid);
 auto cal=kSteeringCalibration;
 int16_t target=rcSteerToTargetAdc(900,kRcSteerCalibration.minimumUs,
   kRcSteerCalibration.centerUs,kRcSteerCalibration.maximumUs,
   cal.leftSafeAdc,cal.centerAdc,cal.rightSafeAdc);
 assert(target==1000&&isSteeringEndpointTarget(target,cal.leftSafeAdc,cal.rightSafeAdc,5));
 auto stabilizer=initialSteeringStabilizerState();
 // Synthetic endpoint bounce within the black car electrical range.
 int captured[]={958,992,986,1000,995,993,966,930,938,950,992,994,973};
 for(unsigned i=0;i<sizeof(captured)/sizeof(captured[0]);++i){
  int pwm=computeNormalizedSteeringPwm(target,captured[i],cal.leftSafeAdc,cal.centerAdc,cal.rightSafeAdc,
    kSteeringDeadbandAdc,kSteeringMinimumPwm,kSteeringMaximumPwm,kSteeringFullPwmErrorPermille);
  pwm=stabilizeSteeringPwm(stabilizer,pwm,target,captured[i],kSteeringEndpointSettleErrorAdc,
    kSteeringEndpointRestartErrorAdc,kSteeringRestartConfirmSamples);
  if(i>=1)assert(pwm==0); // No re-energizing after reaching target in synthetic trace.
 }
 // A sustained inward displacement must still be corrected after confirmation.
 assert(stabilizeSteeringPwm(stabilizer,-100,target,820,25,60,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,target,820,25,60,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,target,820,25,60,3)==-100);
 SafetyState safety={STATE_ARMED,FAULT_NONE,0,false};
 SafetyInputs in={true,true,true,false,true,false,false,false,false,false,false,false,MODE_RC,500};
 in.commandValid=false;assert(updateSafetyState(safety,in,0).state==STATE_DISARMED);
 in.commandValid=true;assert(updateSafetyState(safety,in,1000).state==STATE_DISARMED);
 in.throttleNeutral=true;assert(updateSafetyState(safety,in,1020).state==STATE_DISARMED);
 assert(updateSafetyState(safety,in,1519).state==STATE_DISARMED);
 assert(updateSafetyState(safety,in,1520).state==STATE_ARMED);
 safety={STATE_DISARMED,FAULT_NONE,0,false};
 in.selectedMode=MODE_ROS;in.throttleNeutral=false;
 auto rosArm=updateSafetyState(safety,in,1530);
 assert(rosArm.state==STATE_ARMED&&rosArm.outputsAllowed&&!rosArm.immediateStop);
 in.steeringSensorFault=true;assert(updateSafetyState(safety,in,1540).state==STATE_FAULT_LATCHED);
 in.steeringSensorFault=false;assert(updateSafetyState(safety,in,3000).state==STATE_FAULT_LATCHED);
 // Left-side slowdown limits correction in both directions, but leaves
 // distant approaches unrestricted. ADC calibration and RC mapper unchanged.
 assert(limitSteeringPwmNearTarget(-184,940,844,180,100)==-100);
 assert(limitSteeringPwmNearTarget(141,940,1011,180,100)==100);
 assert(limitSteeringPwmNearTarget(-220,940,630,180,100)==-220);
 assert(limitSteeringPwmNearTarget(-70,940,900,180,100)==-70);
 assert(limitSteeringPwmNearTarget(0,940,940,180,100)==0);
 assert(limitSteeringPwmNearTarget(-220,940,760,180,100)==-100);
 assert(limitSteeringPwmNearTarget(-220,940,759,180,100)==-220);
 for(int t : {920,927,934,937,940,944,947,950})
   assert(abs(t-cal.leftSafeAdc)<=kSteeringLeftEndpointTargetBandAdc);
 // At the captured reversal, old 25-count restart treated overshoot as
 // a reverse command. The left 80-count band settles it instead.
 stabilizer={false,-1,0};
 assert(stabilizeSteeringPwm(stabilizer,100,940,1011,30,80,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,944,868,30,80,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,940,912,30,80,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,940,845,30,80,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,940,845,30,80,3)==0);
 assert(stabilizeSteeringPwm(stabilizer,-100,940,845,30,80,3)==-100);
 std::cout<<"PASS left approach cap, overshoot settling and sustained correction\n";
 // Apply the same AUX validity gate used by updateInputCommands.
 ControlMode auxMode=MODE_RC;
 auto auxSwitch=[&](uint16_t pulse,bool captureValid) {
   if(captureValid&&isRcPulseWithinCalibration(pulse,kRcAuxCalibration))
     auxMode=updateModeFromAux(auxMode,pulse,kAuxRosThresholdUs,kAuxRcThresholdUs);
   return auxMode;
 };
 assert(auxSwitch(1100,true)==MODE_ROS);
 assert(auxSwitch(1490,true)==MODE_ROS); // Hysteresis region intentionally holds.
 assert(auxSwitch(1900,true)==MODE_RC);
 assert(auxSwitch(1490,true)==MODE_RC);
 assert(auxSwitch(1100,true)==MODE_ROS);
 assert(auxSwitch(1900,false)==MODE_ROS); // Missing/stale input cannot change mode.
 assert(auxSwitch(2200,true)==MODE_ROS); // Outside validity envelope.
 assert(auxSwitch(1900,true)==MODE_RC);
 std::cout<<"PASS AUX 1100/1900 ROS-RC round trip and invalid input gate\n";
 assert(!shouldHoldRcDriveCommand(false,false,100,0,500));
 assert(!shouldHoldRcDriveCommand(true,true,100,0,500));
 assert(shouldHoldRcDriveCommand(true,false,499,0,500));
 assert(!shouldHoldRcDriveCommand(true,false,500,0,500));
 assert(shouldHoldRcDriveCommand(true,false,20,0xfffffff0U,500));
 std::cout<<"PASS RC drive grace, throttle-cut bypass and rollover\n";
 // ADC validity controls steering only; it must never disarm drive.
 SteeringAdcGuardState adcState={0,false,false,false};
 safety={STATE_ARMED,FAULT_NONE,0,false};
 in={true,true,true,false,true,false,true,false,false,false,false,false,MODE_RC,500};
 SteeringAdcGuardResult lastAdcGuard={false,false};
 auto tick=[&](uint32_t now,int adc,bool neutral) {
   lastAdcGuard=updateSteeringAdcGuard(adcState,adc,1,1022,
       kSteeringAdcFaultConfirmMs,kSteeringAdcHealthyHoldMs,now);
   in.commandValid=true;in.steeringSensorFault=false;
   in.throttleNeutral=neutral;
   return updateSafetyState(safety,in,now);
 };
 for(unsigned i=0;i<sizeof(captured)/sizeof(captured[0]);++i)
   assert(tick(i*20,captured[i],true).state==STATE_ARMED);
 auto result=tick(300,0,true);
 assert(lastAdcGuard.inhibit && result.outputsAllowed && result.state==STATE_ARMED);
 assert(tick(320,936,false).outputsAllowed && lastAdcGuard.inhibit);
 assert(tick(420,936,false).outputsAllowed && !lastAdcGuard.inhibit);
 assert(tick(1000,1023,false).outputsAllowed && lastAdcGuard.inhibit);
 assert(tick(1100,1023,false).outputsAllowed && lastAdcGuard.fault);
 assert(tick(5000,936,false).state==STATE_ARMED);
 adcState={0,false,false,false};
 assert(updateSteeringAdcGuard(adcState,0,1,1022,100,100,0xfffffff0U).inhibit);
 assert(!updateSteeringAdcGuard(adcState,0,1,1022,100,100,83).fault);
 assert(updateSteeringAdcGuard(adcState,0,1,1022,100,100,84).fault);
 // Alternating invalid/healthy samples must never release the inhibit.
 adcState={0,false,false,false};
 for(unsigned i=0;i<100;++i)
   assert(updateSteeringAdcGuard(adcState,i%2?936:0,1,1022,100,100,i*20).inhibit);
 std::cout<<"PASS ADC steering-only inhibition, recovery, persistent diagnostic and rollover\n";
 std::cout<<"PASS RC capture, timeout, rollover, endpoint trace, neutral rearm, fault latch regressions\n";
}
