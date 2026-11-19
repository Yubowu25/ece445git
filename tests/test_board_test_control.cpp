#include "../pcb_board_test/board_test_control.h"
#include <cstdio>
#include <cstdlib>
using namespace pcbtest;
static int failures=0, checks=0;
static void check(bool ok,const char* name) { ++checks; if (!ok) { ++failures; std::fprintf(stderr,"FAIL: %s\n",name); } }
static Inputs healthy() { Inputs i; i.estopHealthy=i.powerGood=i.cameraFresh=i.targetValid=true; return i; }
static void start(Control& c,Inputs& i,uint32_t& t) {
  i.startPressed=false; c.tick(t,i); t+=40; c.tick(t,i);
  i.startPressed=true; t+=20; c.tick(t,i); t+=40; c.tick(t,i);
  i.relayLatched=true; t+=20; c.tick(t,i);
  i.startPressed=false;
  for (int n=0;n<25;++n) { t+=20; c.tick(t,i); }
}
int main() {
  Control c; Inputs i=healthy(); uint32_t t=0;
  i.startPressed=true;
  for(int n=0;n<100;++n) { c.tick(t,i); t+=20; }
  check(!c.relayPermit&&!c.pwm,"held START at power-up cannot arm");
  i.startPressed=false;c.tick(t,i);t+=40;c.tick(t,i);
  check(c.relayPermit&&!c.pwm&&c.state==State::WaitStart,"released START permits physical relay but no PWM");
  // Even an already-latched relay cannot replace a fresh physical press.
  i.relayLatched=true; t+=20;c.tick(t,i);check(!c.pwm,"relay alone cannot start motion");
  start(c,i,t);check(c.pwm&&c.state==State::Active,"fresh press and relay confirmation start target demo");
  i.u=0;i.v=23;float previous=c.shoulderUs;
  t+=20;c.tick(t,i);check(c.shoulderUs-previous<=1.601f,"gradual PWM rate limit");
  // Run through more than five minutes, without any host command.
  for(int n=0;n<16000;++n) { t+=20;c.tick(t,i); }
  check(c.pwm&&c.state==State::Active,"standalone persists beyond five minutes without computer");
  check(c.shoulderUs<=2500&&c.elbowUs<=2500,"pulse endpoints bounded");
  i.targetValid=false;t+=20;c.tick(t,i);check(!c.pwm&&c.relayPermit,"target loss disables PWM");
  i.targetValid=true;
  for(int n=0;n<25;++n) {t+=20;c.tick(t,i);}
  check(c.pwm,"stable target reacquisition resumes within started session");
  i.estopHealthy=false;t+=20;c.tick(t,i);check(!c.pwm&&!c.relayPermit,"E-stop drops relay permit and PWM");
  i.estopHealthy=true;
  for(int n=0;n<50;++n){t+=20;c.tick(t,i);}
  check(!c.pwm&&c.state==State::WaitStart,"releasing E-stop never restarts motion");
  start(c,i,t);i.powerGood=false;t+=20;c.tick(t,i);check(!c.pwm&&!c.relayPermit,"power loss stops outputs");
  i.powerGood=true;start(c,i,t);i.relayLatched=false;t+=20;c.tick(t,i);check(!c.pwm&&!c.relayPermit,"relay loss requires restart");
  start(c,i,t);i.cameraFresh=false;t+=20;c.tick(t,i);check(!c.pwm&&c.relayPermit&&c.state==State::Active,"stalled camera disables PWM without dropping relay");
  for(int n=0;n<1000;++n) {t+=20;c.tick(t,i);}
  check(!c.pwm&&c.relayPermit,"prolonged camera outage never enables PWM or drops relay");
  i.cameraFresh=true;t+=20;c.tick(t,i);
  check(!c.pwm,"camera recovery requires stable target before resuming");
  for(int n=0;n<25;++n) {t+=20;c.tick(t,i);}
  check(c.pwm&&c.relayPermit,"stable fresh target resumes detached demo");
  i.cameraFresh=false;i.estopHealthy=false;t+=20;c.tick(t,i);
  check(!c.pwm&&!c.relayPermit,"E-stop still drops relay during camera outage");
  i=healthy();c=Control();t=0;
  c.tick(t,i);t=40;c.tick(t,i);i.startPressed=true;t=60;c.tick(t,i);t=100;c.tick(t,i);t=1100;c.tick(t,i);
  check(!c.relayPermit&&!c.pwm,"relay latch timeout drops permit");
  i=healthy();c=Control();t=0;start(c,i,t);c.stop();
  for(int n=0;n<50;++n){t+=20;c.tick(t,i);}
  check(!c.pwm,"software stop also needs physical restart");
  std::printf("board_test_control: %d checks, %d failures\n",checks,failures);
  return failures?EXIT_FAILURE:EXIT_SUCCESS;
}
