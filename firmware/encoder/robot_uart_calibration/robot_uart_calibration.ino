#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

// ESP32-WROOM 38-pin; UART0 qua USB, Serial Monitor KHONG mo dong thoi GUI.
// XY-160D: active LOW, inactive = HIGH/open drain (theo ban test).
// DAY LA CHUONG TRINH HIEU CHUAN, KHONG PHAI BO DIEU KHIEN AN TOAN CHUNG NHAN.

const uint8_t M1[4]={25,32,18,16};
const uint8_t M2[4]={26,33,19,17};
const uint8_t EA[4]={34,36,13,23}; // 36=VP
const uint8_t EB[4]={35,39,14,27}; // 39=VN
volatile int32_t ec[4]={0,0,0,0};
volatile uint8_t states[4]={0,0,0,0};
const int8_t TRANS[16]={0,-1,+1,0,+1,0,0,-1,-1,0,0,+1,0,+1,-1,0};
const int8_t DEFAULT_PAT[8][4]={
 {+1,+1,+1,+1}, // FWD
 {-1,-1,-1,-1}, // BACK
 {-1,+1,+1,-1}, // LEFT strafe
 {+1,-1,-1,+1}, // RIGHT strafe
 {-1,+1,-1,+1}, // SPIN LEFT / CCW
 {+1,-1,+1,-1}, // SPIN RIGHT / CW
 {+1,+1,0,0},   // ARC LEFT: outside right faster? override in motion code
 {+1,+1,0,0}    // ARC RIGHT
};
const char *NAMES[8]={"FWD","BACK","LEFT","RIGHT","SPINL","SPINR","ARCL","ARCR"};
int8_t patterns[8][4];
int8_t motorInv[4]={-1,+1,+1,-1}; // validated: FL & RR inverted
int8_t encInv[4]={+1,+1,+1,+1}; // to calibrate separately
Preferences prefs;

// Mutable tuning
float cpr=1320, wheelMM=80, wheelbase=200, track=200, strafeFactor=1.0f, turnFactor=1.0f;
int speedPct=60, minDuty=26, maxAccelPctPerSec=130;
int brakeMode=0; // 0 release/coast; 1 both inputs LOW (TEST ONLY, may brake depending on driver!)
int motion= -1; // -1 idle, 0..7 preset
bool manual=false, moving=false, fault=false;
uint32_t lastHeartbeat=0,lastTelemetry=0,lastControl=0,lastPWM=0,lastActivity=0;
const uint32_t PWM_PERIOD_US=2500; // 400Hz, software PWM for validation
int8_t commandDir[4]={0,0,0,0};
int duty[4]={0,0,0,0};
int desiredDuty[4]={0,0,0,0};
bool lastPinActive[4]={false,false,false,false};
int8_t lastPinDir[4]={0,0,0,0};
int32_t startCount[4]={0,0,0,0},targetCount[4]={0,0,0,0};
float lastRPM[4]={0,0,0,0};
int32_t previousCounts[4]={0,0,0,0};
uint32_t startedMs=0,timeoutMs=0;
String line;

void enc0(){ uint8_t s=(digitalRead(EA[0])<<1)|digitalRead(EB[0]); ec[0]+=TRANS[(states[0]<<2)|s]; states[0]=s; }
void enc1(){ uint8_t s=(digitalRead(EA[1])<<1)|digitalRead(EB[1]); ec[1]+=TRANS[(states[1]<<2)|s]; states[1]=s; }
void enc2(){ uint8_t s=(digitalRead(EA[2])<<1)|digitalRead(EB[2]); ec[2]+=TRANS[(states[2]<<2)|s]; states[2]=s; }
void enc3(){ uint8_t s=(digitalRead(EA[3])<<1)|digitalRead(EB[3]); ec[3]+=TRANS[(states[3]<<2)|s]; states[3]=s; }
void (*isrs[4])()={enc0,enc1,enc2,enc3};
void snapshot(int32_t out[4]) { noInterrupts(); for(int i=0;i<4;i++)out[i]=ec[i]; interrupts(); }
void pinRelease(uint8_t pin){digitalWrite(pin,HIGH);}
void outputWheel(int i,bool active){
  int8_t dir=commandDir[i]*motorInv[i];
  bool drive=active && dir!=0 && duty[i]>0;
  // During testing, 0=coast is safest. Both LOW is EXPERIMENTAL on this board.
  if(!drive){
    if(brakeMode && commandDir[i]==0){digitalWrite(M1[i],LOW);digitalWrite(M2[i],LOW);}
    else {pinRelease(M1[i]);pinRelease(M2[i]);}
  }else if(dir>0){ digitalWrite(M2[i],HIGH); digitalWrite(M1[i],LOW); }
  else { digitalWrite(M1[i],HIGH); digitalWrite(M2[i],LOW); }
}
void stopNow(const char* reason){
  moving=false;manual=false;motion=-1;
  for(int i=0;i<4;i++){commandDir[i]=0; duty[i]=desiredDuty[i]=0;outputWheel(i,false);}
  Serial.printf("EVENT,STOP,%s\n",reason);
}
void pwmService(){
  uint32_t now=micros();
  bool phaseChanged=(now-lastPWM>=PWM_PERIOD_US);
  if(phaseChanged)lastPWM=now-(now-lastPWM)%PWM_PERIOD_US;
  uint32_t phase=now-lastPWM;
  for(int i=0;i<4;i++){
    bool on=phase<((uint32_t)duty[i]*PWM_PERIOD_US/100);
    int8_t dir=commandDir[i]*motorInv[i];
    if(on!=lastPinActive[i]||dir!=lastPinDir[i]||phaseChanged){outputWheel(i,on);lastPinActive[i]=on;lastPinDir[i]=dir;}
  }
}
int findMotion(const String &s){for(int i=0;i<8;i++)if(s==NAMES[i])return i;return -1;}
void setMotionDirs(int m){
 for(int i=0;i<4;i++)commandDir[i]=patterns[m][i];
 // Arc: left side slower for ARCL, right side slower for ARCR.
 if(m==6||m==7){for(int i=0;i<4;i++)commandDir[i]=1;}
}
void saveSettings(){
 prefs.begin("robot-test",false);
 for(int i=0;i<4;i++){prefs.putChar((String("mi")+i).c_str(),motorInv[i]);prefs.putChar((String("ei")+i).c_str(),encInv[i]);}
 for(int m=0;m<8;m++)for(int i=0;i<4;i++)prefs.putChar((String("p")+m+"x"+i).c_str(),patterns[m][i]);
 prefs.putFloat("cpr",cpr);prefs.putFloat("dia",wheelMM);prefs.putFloat("wb",wheelbase);prefs.putFloat("tw",track);
 prefs.putFloat("sf",strafeFactor);prefs.putFloat("tf",turnFactor);prefs.putInt("min",minDuty);
 prefs.end();Serial.println("EVENT,SAVED");
}
void defaults(){
 for(int m=0;m<8;m++)for(int i=0;i<4;i++)patterns[m][i]=DEFAULT_PAT[m][i];
 motorInv[0]=-1;motorInv[1]=1;motorInv[2]=1;motorInv[3]=-1;
 for(int i=0;i<4;i++)encInv[i]=1;
 cpr=1320;wheelMM=80;wheelbase=track=200;strafeFactor=turnFactor=1;minDuty=26;
}
void loadSettings(){
 defaults();prefs.begin("robot-test",true);
 for(int i=0;i<4;i++){
  motorInv[i]=prefs.getChar((String("mi")+i).c_str(),motorInv[i]);
  encInv[i]=prefs.getChar((String("ei")+i).c_str(),encInv[i]);
 }
 for(int m=0;m<8;m++)for(int i=0;i<4;i++)patterns[m][i]=prefs.getChar((String("p")+m+"x"+i).c_str(),patterns[m][i]);
 cpr=prefs.getFloat("cpr",cpr);wheelMM=prefs.getFloat("dia",wheelMM);
 wheelbase=prefs.getFloat("wb",wheelbase);track=prefs.getFloat("tw",track);
 strafeFactor=prefs.getFloat("sf",strafeFactor);turnFactor=prefs.getFloat("tf",turnFactor);
 minDuty=prefs.getInt("min",minDuty);prefs.end();
}
void printSettings(){
 Serial.printf("CFG,SPEED,%d,MIN,%d,CPR,%.2f,DIA,%.2f,WB,%.2f,TW,%.2f,SF,%.3f,TF,%.3f,BRAKE,%d\n",speedPct,minDuty,cpr,wheelMM,wheelbase,track,strafeFactor,turnFactor,brakeMode);
 Serial.printf("INV,%d,%d,%d,%d\n",motorInv[0],motorInv[1],motorInv[2],motorInv[3]);
 Serial.printf("EINV,%d,%d,%d,%d\n",encInv[0],encInv[1],encInv[2],encInv[3]);
 for(int m=0;m<8;m++)Serial.printf("PAT,%s,%d,%d,%d,%d\n",NAMES[m],patterns[m][0],patterns[m][1],patterns[m][2],patterns[m][3]);
}
void startManual(int m){
 stopNow("NEW"); setMotionDirs(m);motion=m;manual=true;moving=true;lastActivity=millis();
 for(int i=0;i<4;i++){desiredDuty[i]=speedPct; if(m==6 && (i==0||i==2))desiredDuty[i]=max(0,speedPct/3);if(m==7&&(i==1||i==3))desiredDuty[i]=max(0,speedPct/3);}
 Serial.printf("EVENT,MANUAL,%s\n",NAMES[m]);
}
void startOne(int wheel,int dir){
 stopNow("NEW");manual=moving=true;motion=-2;commandDir[wheel]=dir;desiredDuty[wheel]=speedPct;lastActivity=millis();
 Serial.printf("EVENT,WHEEL,%d,%d\n",wheel,dir);
}
void startTarget(int m,float value){
 if(m<0||value<=0||!isfinite(value)){Serial.println("ERR,TARGET");return;}
 if(m>=6){Serial.println("ERR,ARC_TARGET_NOT_SUPPORTED");return;}
 stopNow("NEW");int32_t c[4];snapshot(c);
 float wheelTravel=value;
 if(m==2||m==3) wheelTravel*=strafeFactor;
 if(m==4||m==5)wheelTravel=value*PI/180.0f*(wheelbase+track)*0.5f*turnFactor;
 int32_t target=(int32_t)roundf(wheelTravel*cpr/(PI*wheelMM));
 if(target<5||target>2000000){Serial.println("ERR,TARGET_RANGE");return;}
 for(int i=0;i<4;i++){startCount[i]=c[i];targetCount[i]=target;desiredDuty[i]=speedPct;}
 setMotionDirs(m);motion=m;moving=true;manual=false;startedMs=millis();lastActivity=startedMs;
 timeoutMs=constrain((uint32_t)(3000+wheelTravel*90),5000UL,60000UL);
 Serial.printf("EVENT,TARGET,%s,%ld\n",NAMES[m],(long)target);
}
void controlService(){
 uint32_t now=millis();if(now-lastControl<20)return;
 float dt=(now-lastControl)*0.001f;lastControl=now;
 if(moving&&manual && now-lastActivity>350){stopNow("DEADMAN");}
 if(moving&&!manual){
  if(now-startedMs>timeoutMs){fault=true;stopNow("TIMEOUT");}
  else{
   int32_t c[4];snapshot(c);bool done=true;
   for(int i=0;i<4;i++){
    int32_t left=targetCount[i]-abs(c[i]-startCount[i]);
    // Stop earlier to compensate coasting. Tune with STOP_MARGIN and deceleration.
    const int32_t STOP_MARGIN=16; // counts, ~3 mm wheel travel nominal
    if(left<=STOP_MARGIN){commandDir[i]=0;desiredDuty[i]=0;continue;}
    done=false;
    // speed profile: slowdown starts with larger wheel travel remaining (~200 mm)
    float remainingMM=left*PI*wheelMM/cpr;
    float factor=constrain(remainingMM/200.0f,0.0f,1.0f);
    // low last portion; high speed cannot be expected to stop instantly
    desiredDuty[i]=constrain((int)roundf(minDuty+(speedPct-minDuty)*factor),minDuty,speedPct);
   }
   if(done)stopNow("DONE");
  }
 }
 // controlled duty slew, except STOP which releases immediately
 int step=max(1,(int)(maxAccelPctPerSec*dt));
 for(int i=0;i<4;i++){
  if(desiredDuty[i]>duty[i])duty[i]=min(desiredDuty[i],duty[i]+step);
  else if(desiredDuty[i]<duty[i])duty[i]=max(desiredDuty[i],duty[i]-step);
 }
}
void telemetry(){
 uint32_t now=millis();if(now-lastTelemetry<100)return;
 float dt=(now-lastTelemetry)*0.001f;lastTelemetry=now;
 int32_t c[4];snapshot(c);
 for(int i=0;i<4;i++) {lastRPM[i]=(c[i]-previousCounts[i])*60.0f/(cpr*dt)*encInv[i];previousCounts[i]=c[i];}
 Serial.printf("TEL,%ld,%ld,%ld,%ld,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d\n",(long)c[0],(long)c[1],(long)c[2],(long)c[3],lastRPM[0],lastRPM[1],lastRPM[2],lastRPM[3],duty[0],duty[1],duty[2],duty[3],moving?motion:-1);
}
void handle(String s){
 s.trim();s.toUpperCase();if(!s.length())return;
 if(s=="STOP"){stopNow("USER");return;}
 if(s=="PING"){lastActivity=millis();Serial.println("PONG");return;}
 if(s=="STATUS"){printSettings();return;}
 if(s=="SAVE"){if(moving){Serial.println("ERR,STOP_FIRST");return;}saveSettings();return;}
 if(s=="DEFAULT"){if(moving){Serial.println("ERR,STOP_FIRST");return;}defaults();printSettings();return;}
 if(s=="ZERO"){if(moving){Serial.println("ERR,STOP_FIRST");return;}noInterrupts();for(int i=0;i<4;i++)ec[i]=0;interrupts();for(int i=0;i<4;i++)previousCounts[i]=0;Serial.println("EVENT,ZERO");return;}
 int vals[4];
 if(sscanf(s.c_str(),"INV,%d,%d,%d,%d",&vals[0],&vals[1],&vals[2],&vals[3])==4){
  if(moving){Serial.println("ERR,STOP_FIRST");return;}for(int i=0;i<4;i++)motorInv[i]=vals[i]<0?-1:1;printSettings();return;
 }
 if(sscanf(s.c_str(),"EINV,%d,%d,%d,%d",&vals[0],&vals[1],&vals[2],&vals[3])==4){
  if(moving){Serial.println("ERR,STOP_FIRST");return;}for(int i=0;i<4;i++)encInv[i]=vals[i]<0?-1:1;printSettings();return;
 }
 if(s.startsWith("PAT,")){
  int cut=s.indexOf(',',4);if(cut<0){Serial.println("ERR,PAT");return;}
  int m=findMotion(s.substring(4,cut));
  if(m<0||sscanf(s.c_str()+cut+1,"%d,%d,%d,%d",&vals[0],&vals[1],&vals[2],&vals[3])!=4){Serial.println("ERR,PAT");return;}
  if(moving){Serial.println("ERR,STOP_FIRST");return;}
  for(int i=0;i<4;i++)patterns[m][i]=constrain(vals[i],-1,1);
  printSettings();return;
 }
 if(s.startsWith("SPD,")){int x=s.substring(4).toInt();if(x<15||x>100){Serial.println("ERR,SPD");return;}speedPct=x;if(manual)for(int i=0;i<4;i++)desiredDuty[i]=commandDir[i]?x:0;Serial.printf("EVENT,SPEED,%d\n",x);return;}
 if(s.startsWith("MIN,")){int x=s.substring(4).toInt();if(x<0||x>70){Serial.println("ERR,MIN");return;}minDuty=x;printSettings();return;}
 if(s.startsWith("BRAKE,")){if(moving){Serial.println("ERR,STOP_FIRST");return;}brakeMode=constrain(s.substring(6).toInt(),0,1);Serial.printf("EVENT,BRAKE,%d\n",brakeMode);return;}
 if(s.startsWith("SET,")){
  if(moving){Serial.println("ERR,STOP_FIRST");return;}
  int comma=s.indexOf(',',4);if(comma<0)return;String key=s.substring(4,comma);float x=s.substring(comma+1).toFloat();
  if(!isfinite(x)||x<=0){Serial.println("ERR,SET");return;}
  if(key=="CPR"&&x>=100&&x<=100000)cpr=x;
  else if(key=="DIA"&&x>=20&&x<=500)wheelMM=x;
  else if(key=="WB"&&x>=50&&x<=3000)wheelbase=x;
  else if(key=="TW"&&x>=50&&x<=3000)track=x;
  else if(key=="SF"&&x>=0.1&&x<=5)strafeFactor=x;
  else if(key=="TF"&&x>=0.1&&x<=5)turnFactor=x;
  else{Serial.println("ERR,SET_RANGE");return;}printSettings();return;
 }
 if(s.startsWith("MAN,")){int m=findMotion(s.substring(4));if(m<0){Serial.println("ERR,MAN");return;}startManual(m);return;}
 if(s.startsWith("WHEEL,")){int i=0,d=0;if(sscanf(s.c_str(),"WHEEL,%d,%d",&i,&d)==2&&i>=0&&i<4&&abs(d)==1)startOne(i,d);else Serial.println("ERR,WHEEL");return;}
 if(s.startsWith("GO,")){int cut=s.indexOf(',',3);if(cut<0)return;int m=findMotion(s.substring(3,cut));float x=s.substring(cut+1).toFloat();startTarget(m,x);return;}
 Serial.println("ERR,UNKNOWN");
}
void setup(){
 Serial.begin(230400);Serial.setRxBufferSize(1024);
 for(int i=0;i<4;i++){pinMode(M1[i],OUTPUT_OPEN_DRAIN);pinMode(M2[i],OUTPUT_OPEN_DRAIN);pinRelease(M1[i]);pinRelease(M2[i]);}
 loadSettings();
 for(int i=0;i<4;i++){pinMode(EA[i],INPUT);pinMode(EB[i],INPUT);states[i]=(digitalRead(EA[i])<<1)|digitalRead(EB[i]);attachInterrupt(digitalPinToInterrupt(EA[i]),isrs[i],CHANGE);attachInterrupt(digitalPinToInterrupt(EB[i]),isrs[i],CHANGE);}
 lastControl=lastTelemetry=lastActivity=millis();lastPWM=micros();
 Serial.println("READY,ROBOT_UART_CAL_V1");printSettings();
}
void loop(){
 while(Serial.available()){
  char c=(char)Serial.read();if(c=='\n'||c=='\r'){if(line.length()){handle(line);line="";}}
  else if(line.length()<110)line+=c;else line="";
 }
 controlService();pwmService();telemetry();
}
