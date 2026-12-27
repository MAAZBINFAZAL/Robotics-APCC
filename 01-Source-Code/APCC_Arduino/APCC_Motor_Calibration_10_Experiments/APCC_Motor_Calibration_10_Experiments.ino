/* APCC: automatic 10-run motor bench calibration | Mega 2560
   WHEELS LIFTED, securely supported; accessible physical power cut.
   Serial 115200. Auto starts once, 5 s after reset. S/X abort.
   Five open-loop PWM runs, then five matched closed-loop PI runs.
   Encoder A CHANGE counts match the existing floor calibration.
   B is sampled on A edges for signed-direction diagnostics only.
   No line following or obstacle avoidance in this bench sketch. */
#include <Arduino.h>
#include <math.h>

const byte RR=6, RL=7, RENR=4, RENL=5;
const byte LR=8, LL=9, LENR=10, LENL=11;
const byte RA=2, RB=3, LA=20, LB=12;
const bool R_INV=true, L_INV=false;
const int MAX_PWM=70;
const int TEST_DIRECTION=1; // +1 forward; -1 reverse (separate suite)
const byte N=5;
const int LEVELS[N]={50,55,60,65,70};
const float CPR_R=279.0f, CPR_L=279.0f; // PROVISIONAL A-edge counts/rev
const unsigned long RUN_MS=8000, SAMPLE_MS=250, WARMUP_MS=2000;
const unsigned long REST_MS=3000, START_MS=5000, STALL_MS=1000;
const float KP=20.0f, KI=12.0f; // normalized speed error -> PWM
const float TARGET_FRACTION=0.95f;

volatile unsigned long edgesR=0, edgesL=0;
volatile long signedR=0, signedL=0;
volatile unsigned long bHighR=0,bHighL=0;
bool aborted=false;
float openR[N]={0},openL[N]={0}; // steady A edges/s
bool openOK[N]={false};

void isrR(){
  bool a=digitalRead(RA), b=digitalRead(RB);
  edgesR++; if(b) bHighR++;
  signedR += (a==b)?1:-1;
}
void isrL(){
  bool a=digitalRead(LA), b=digitalRead(LB);
  edgesL++; if(b) bHighL++;
  signedL += (a==b)?1:-1;
}
void snapshot(unsigned long &r,unsigned long &l,long &sr,long &sl,
              unsigned long &br,unsigned long &bl){
  noInterrupts(); r=edgesR; l=edgesL; sr=signedR; sl=signedL;
  br=bHighR; bl=bHighL; interrupts();
}
void resetCounts(){
  noInterrupts(); edgesR=edgesL=bHighR=bHighL=0;
  signedR=signedL=0; interrupts();
}
void stopMotors(){
  analogWrite(RR,0); analogWrite(RL,0);
  analogWrite(LR,0); analogWrite(LL,0);
}
void disableDrivers(){
  stopMotors(); digitalWrite(RENR,LOW); digitalWrite(RENL,LOW);
  digitalWrite(LENR,LOW); digitalWrite(LENL,LOW);
}
void enableDrivers(){
  stopMotors(); digitalWrite(RENR,HIGH); digitalWrite(RENL,HIGH);
  digitalWrite(LENR,HIGH); digitalWrite(LENL,HIGH);
}
void motor(byte rp,byte lp,int cmd,bool inv){
  cmd=constrain(cmd,-MAX_PWM,MAX_PWM); if(inv) cmd=-cmd;
  if(cmd>0){analogWrite(lp,0);analogWrite(rp,cmd);}
  else if(cmd<0){analogWrite(rp,0);analogWrite(lp,-cmd);}
  else {analogWrite(rp,0);analogWrite(lp,0);}
}
void drive(int r,int l){
  motor(RR,RL,TEST_DIRECTION*r,R_INV);
  motor(LR,LL,TEST_DIRECTION*l,L_INV);
}
void abortAll(const char *why){
  disableDrivers(); aborted=true;
  Serial.print(F("ABORT,")); Serial.println(why);
}
bool checkStop(){
  if(aborted) return true;
  while(Serial.available()){
    char c=Serial.read();
    if(c=='s'||c=='S'||c=='x'||c=='X'){
      abortAll("operator stop"); return true;
    }
  }
  return false;
}
bool waitStopped(unsigned long ms){
  disableDrivers(); unsigned long start=millis();
  while(millis()-start<ms){ if(checkStop()) return false; delay(1); }
  return !checkStop();
}
float clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
float piStep(float target,float measured,float ff,float dt,float &integ){
  if(target<=0) return 0;
  float e=(target-measured)/target;
  float candidate=clip(integ+KI*e*dt,-30,30);
  float raw=ff+KP*e+candidate;
  if(!((raw>MAX_PWM && e>0)||(raw<0 && e<0))) integ=candidate;
  return clip(ff+KP*e+integ,0,MAX_PWM);
}
void comma(){Serial.print(',');}
void fcol(float v){Serial.print(v,3);comma();}
void ucol(unsigned long v){Serial.print(v);comma();}
void scol(long v){Serial.print(v);comma();}
void header(){
  Serial.println(F("DATA_HEADER,run,mode,direction,pwm_reference,time_ms,dt_ms,target_R_cps,target_L_cps,R_edges,L_edges,R_signed,L_signed,R_total_edges,L_total_edges,R_cps,L_cps,R_RPM_est,L_RPM_est,R_PWM_applied,L_PWM_applied,R_PWM_next,L_PWM_next,R_error_cps,L_error_cps"));
  Serial.println(F("SUMMARY_HEADER,run,mode,direction,pwm_reference,status,samples,steady_samples,elapsed_ms,R_total_edges,L_total_edges,R_signed_total,L_signed_total,R_B_high,L_B_high,R_coherence,L_coherence,R_mean_cps,L_mean_cps,R_RPM_est,L_RPM_est,R_mean_PWM,L_mean_PWM,R_MAE_cps,L_MAE_cps,R_MAE_RPM_est,L_MAE_RPM_est,speed_mismatch_pct"));
}
// Each run has a fixed maximum duration. No custom types in signatures.
void runTest(byte i,bool closed){
  if(checkStop()) return;
  byte run=i+1+(closed?N:0);
  int level=LEVELS[i];
  const char *mode=closed?"CLOSED_PI":"OPEN";
  if(closed && !openOK[i]){
    Serial.print(F("SKIP,"));Serial.print(run);comma();
    Serial.println(F("No valid open-loop reference"));return;
  }
  float targetR=0,targetL=0,ffR=level,ffL=level;
  if(closed){
    float rpmR=openR[i]*60.0f/CPR_R, rpmL=openL[i]*60.0f/CPR_L;
    float targetRPM=TARGET_FRACTION*(rpmR<rpmL?rpmR:rpmL);
    targetR=targetRPM*CPR_R/60.0f; targetL=targetRPM*CPR_L/60.0f;
    ffR=clip(level*targetR/openR[i],0,MAX_PWM);
    ffL=clip(level*targetL/openL[i],0,MAX_PWM);
  }
  float intR=0,intL=0;
  int pwmR=(int)(ffR+0.5f),pwmL=(int)(ffL+0.5f);
  unsigned long r=0,l=0,br=0,bl=0,pr=0,pl=0;
  long sr=0,sl=0,psr=0,psl=0;
  float steadyR=0,steadyL=0,steadyPR=0,steadyPL=0,maeR=0,maeL=0;
  float steadySeconds=0;
  unsigned int samples=0,steadySamples=0;
  bool complete=false;
  Serial.print(F("BEGIN,"));Serial.print(run);comma();Serial.print(mode);comma();Serial.println(level);
  if(checkStop()) return;
  enableDrivers();resetCounts();
  unsigned long start=millis(),last=start,lastR=start,lastL=start;
  unsigned long elapsed=0;
  drive(pwmR,pwmL);
  while(!aborted){
    if(checkStop()) break;
    unsigned long now=millis(); elapsed=now-start;
    if(now-last<SAMPLE_MS && elapsed<RUN_MS){delay(1);continue;}
    unsigned long dtms=now-last; if(dtms==0) continue;
    float dt=dtms/1000.0f;
    snapshot(r,l,sr,sl,br,bl);
    unsigned long dr=r-pr,dl=l-pl;
    long dsr=sr-psr,dsl=sl-psl;
    if(dr>0) lastR=now;
    if(dl>0) lastL=now;
    float cpsR=dr/dt,cpsL=dl/dt;
    int appliedR=pwmR,appliedL=pwmL;
    float errR=closed?targetR-cpsR:0,errL=closed?targetL-cpsL:0;
    // Abort on missing encoder activity when a wheel is being driven.
    if((appliedR>0 && now-lastR>=STALL_MS)||(appliedL>0 && now-lastL>=STALL_MS)){
      abortAll("wheel stalled or encoder A missing");break;
    }
    if(elapsed>=RUN_MS){disableDrivers();pwmR=pwmL=0;complete=true;}
    else if(closed){
      pwmR=(int)(piStep(targetR,cpsR,ffR,dt,intR)+0.5f);
      pwmL=(int)(piStep(targetL,cpsL,ffL,dt,intL)+0.5f);
      drive(pwmR,pwmL);
    }
    samples++;
    // Only complete sample windows after the 2 s warm-up are included.
    if(last-start>=WARMUP_MS){
      steadySamples++; steadySeconds+=dt;
      steadyR+=cpsR*dt;steadyL+=cpsL*dt;
      steadyPR+=appliedR*dt;steadyPL+=appliedL*dt;
      maeR+=fabs(errR)*dt;maeL+=fabs(errL)*dt;
    }
    Serial.print(F("DATA,"));ucol(run);Serial.print(mode);comma();
    scol(TEST_DIRECTION);ucol(level);ucol(elapsed);ucol(dtms);
    fcol(targetR);fcol(targetL);ucol(dr);ucol(dl);scol(dsr);scol(dsl);
    ucol(r);ucol(l);fcol(cpsR);fcol(cpsL);
    fcol(cpsR*60.0f/CPR_R);fcol(cpsL*60.0f/CPR_L);
    ucol(appliedR);ucol(appliedL);ucol(pwmR);ucol(pwmL);
    fcol(errR);Serial.println(errL,3);
    pr=r;pl=l;psr=sr;psl=sl;last=now;
    if(complete)break;
  }
  disableDrivers();
  float meanR=steadySeconds>0?steadyR/steadySeconds:0;
  float meanL=steadySeconds>0?steadyL/steadySeconds:0;
  float rpmR=meanR*60.0f/CPR_R,rpmL=meanL*60.0f/CPR_L;
  float mR=steadySeconds>0?maeR/steadySeconds:0;
  float mL=steadySeconds>0?maeL/steadySeconds:0;
  float coherenceR=r?fabs((float)sr)/r:0,coherenceL=l?fabs((float)sl)/l:0;
  float mismatch=(rpmR+rpmL)>0?200.0f*fabs(rpmR-rpmL)/(rpmR+rpmL):0;
  bool valid=complete && !aborted && steadySeconds>0 && meanR>0 && meanL>0;
  if(!closed){openR[i]=meanR;openL[i]=meanL;openOK[i]=valid;}
  Serial.print(F("SUMMARY,"));ucol(run);Serial.print(mode);comma();scol(TEST_DIRECTION);ucol(level);
  Serial.print(valid?"COMPLETE":"ABORTED_OR_INVALID");comma();
  ucol(samples);ucol(steadySamples);ucol(elapsed);ucol(r);ucol(l);scol(sr);scol(sl);
  ucol(br);ucol(bl);fcol(coherenceR);fcol(coherenceL);fcol(meanR);fcol(meanL);fcol(rpmR);fcol(rpmL);
  fcol(steadySeconds>0?steadyPR/steadySeconds:0);fcol(steadySeconds>0?steadyPL/steadySeconds:0);
  fcol(mR);fcol(mL);fcol(mR*60.0f/CPR_R);fcol(mL*60.0f/CPR_L);Serial.println(mismatch,3);
  if(coherenceR<0.85f || coherenceL<0.85f){
    Serial.println(F("WARNING,Low signed encoder coherence; inspect A/B wiring and noise. Unsigned edges used for PI; speed validity not established."));
  }
  if(br==0 || br==r || bl==0 || bl==l){
    Serial.println(F("WARNING,B channel sampled only one level; check encoder B wiring."));
  }
  if(!aborted) waitStopped(REST_MS);
}
void setup(){
  Serial.begin(115200);
  const byte outputs[]={RR,RL,RENR,RENL,LR,LL,LENR,LENL};
  for(byte i=0;i<sizeof(outputs);i++){digitalWrite(outputs[i],LOW);pinMode(outputs[i],OUTPUT);}
  disableDrivers();
  pinMode(RA,INPUT_PULLUP);pinMode(RB,INPUT_PULLUP);
  pinMode(LA,INPUT_PULLUP);pinMode(LB,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RA),isrR,CHANGE);
  attachInterrupt(digitalPinToInterrupt(LA),isrL,CHANGE);
  Serial.println(F("APCC AUTO BENCH CALIBRATION: 10 RUNS"));
  Serial.println(F("WHEELS LIFTED. S or X aborts. Automatic start in 5 seconds."));
  Serial.println(F("RPM ESTIMATES ONLY: verify 279 A edges per revolution independently."));
  Serial.println(F("OPEN MAE/target fields = 0 (not applicable). Summary uses steady samples."));
  header();
  if(!waitStopped(START_MS))return;
  for(byte i=0;i<N && !aborted;i++)runTest(i,false);
  for(byte i=0;i<N && !aborted;i++)runTest(i,true);
  disableDrivers();
  Serial.println(aborted?F("SUITE ABORTED - RESET REQUIRED"):F("SUITE FINISHED - MOTORS DISABLED"));
}
void loop(){disableDrivers();checkStop();delay(10);}
