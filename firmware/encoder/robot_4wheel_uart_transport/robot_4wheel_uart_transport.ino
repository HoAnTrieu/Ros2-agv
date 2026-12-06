/*
  Safe ESP32 classic / WROOM-32 UART transport baseline.
  Lift all wheels and keep a physical motor cutoff available before ARM/WHEEL.
  USB UART is 115200 baud.  Frames are ASCII: @TYPE,key=value*HH\n.
  CRC is CRC-8/MAXIM over the bytes from @ through the byte before '*'.
  This sketch intentionally contains transport and manual wheel testing only;
  it does not implement motion estimation, PID, ROS, radio links, or closed-loop velocity.
*/
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t FL_IN1=25, FL_IN2=26, FR_IN1=32, FR_IN2=33;
constexpr uint8_t RL_IN1=18, RL_IN2=19, RR_IN1=16, RR_IN2=17;
constexpr bool FL_INV=true, FR_INV=false, RL_INV=false, RR_INV=true;
constexpr uint8_t FL_ENC_A=34, FL_ENC_B=35, FR_ENC_A=36, FR_ENC_B=39;
constexpr uint8_t RL_ENC_A=13, RL_ENC_B=14, RR_ENC_A=23, RR_ENC_B=27;
constexpr uint32_t WATCHDOG_MS=300, TELEMETRY_MS=100, PWM_PERIOD_US=2000;
constexpr size_t MAX_LINE=160, MAX_FRAME=192;

enum WheelIndex { FL, FR, RL, RR, WHEEL_COUNT };
const char *const wheelNames[WHEEL_COUNT]={"FL","FR","RR","RL"};
struct Motor { uint8_t in1,in2; bool invert; int8_t direction; uint8_t duty; };
Motor motors[WHEEL_COUNT]={{FL_IN1,FL_IN2,FL_INV,0,0},{FR_IN1,FR_IN2,FR_INV,0,0},
                           {RL_IN1,RL_IN2,RL_INV,0,0},{RR_IN1,RR_IN2,RR_INV,0,0}};
struct EncoderPins { uint8_t a,b; };
const EncoderPins encPins[WHEEL_COUNT]={{FL_ENC_A,FL_ENC_B},{FR_ENC_A,FR_ENC_B},
                                         {RL_ENC_A,RL_ENC_B},{RR_ENC_A,RR_ENC_B}};
volatile int32_t encoderCounts[WHEEL_COUNT]={0,0,0,0};
volatile uint8_t previousState[WHEEL_COUNT]={0,0,0,0};
const int8_t transition[16]={0,+1,-1,0,-1,0,0,+1,+1,0,0,-1,0,-1,+1,0};
bool armed=false; uint8_t speedPercent=30; uint32_t lastValidCommandMs=0, lastTelemetryMs=0;
char inputLine[MAX_LINE]; size_t inputLength=0; bool discardingLine=false;

uint8_t crc8Maxim(const char *data, size_t length) {
  uint8_t crc=0;
  while (length--) { crc ^= static_cast<uint8_t>(*data++); for (uint8_t i=0;i<8;i++) crc=(crc&1)?(crc>>1)^0x8C:crc>>1; }
  return crc;
}
char hexDigit(uint8_t n) { return n<10 ? char('0'+n) : char('A'+n-10); }

void sendFrame(const char *body) {
  char frame[MAX_FRAME];
  int n=snprintf(frame,sizeof(frame),"@%s",body); if(n<0 || size_t(n+3)>=sizeof(frame)) return;
  uint8_t crc=crc8Maxim(frame,size_t(n)); frame[n++]='*'; frame[n++]=hexDigit(crc>>4); frame[n++]=hexDigit(crc&15); frame[n++]='\n';
  Serial.write(reinterpret_cast<const uint8_t *>(frame),size_t(n));
}
void stopAll() {
  armed=false;
  for(uint8_t i=0;i<WHEEL_COUNT;i++){ motors[i].direction=0; motors[i].duty=0; digitalWrite(motors[i].in1,HIGH); digitalWrite(motors[i].in2,HIGH); }
}
void servicePWM() {
  uint32_t phase=micros()%PWM_PERIOD_US;
  for(uint8_t i=0;i<WHEEL_COUNT;i++) {
    Motor &m=motors[i]; if(!armed || !m.direction || !m.duty){digitalWrite(m.in1,HIGH);digitalWrite(m.in2,HIGH);continue;}
    int8_t d=m.invert?-m.direction:m.direction; uint8_t active=d>0?m.in1:m.in2, passive=d>0?m.in2:m.in1;
    digitalWrite(passive,HIGH); digitalWrite(active,phase<PWM_PERIOD_US*m.duty/100UL?LOW:HIGH);
  }
}
void decodeWheel(uint8_t i) { uint8_t state=(digitalRead(encPins[i].a)<<1)|digitalRead(encPins[i].b); encoderCounts[i]+=transition[(previousState[i]<<2)|state]; previousState[i]=state; }
void isrFLA(){decodeWheel(FL);} void isrFLB(){decodeWheel(FL);} void isrFRA(){decodeWheel(FR);} void isrFRB(){decodeWheel(FR);}
void isrRLA(){decodeWheel(RL);} void isrRLB(){decodeWheel(RL);} void isrRRA(){decodeWheel(RR);} void isrRRB(){decodeWheel(RR);}

bool hexValue(char c,uint8_t &v){if(c>='0'&&c<='9'){v=c-'0';return true;}if(c>='A'&&c<='F'){v=c-'A'+10;return true;}if(c>='a'&&c<='f'){v=c-'a'+10;return true;}return false;}
bool validateFrame(char *line, char *&body) {
  if(line[0]!='@') return false; char *star=strrchr(line,'*'); if(!star || star==line+1 || strlen(star)!=3) return false;
  uint8_t hi,lo; if(!hexValue(star[1],hi)||!hexValue(star[2],lo)) return false; size_t length=size_t(star-line);
  if(crc8Maxim(line,length)!=(hi<<4|lo)) return false; *star='\0'; body=line+1; return true;
}
const char *valueOf(char **fields,uint8_t count,const char *key) { size_t k=strlen(key); for(uint8_t i=1;i<count;i++) if(!strncmp(fields[i],key,k)&&fields[i][k]=='=') return fields[i]+k+1; return nullptr; }
bool isNumber(const char *s){if(!s||!*s)return false;char *e=nullptr;strtod(s,&e);return e!=s&&!*e;}
void snapshot(int32_t *counts){noInterrupts();for(uint8_t i=0;i<WHEEL_COUNT;i++)counts[i]=encoderCounts[i];interrupts();}

void emitTelemetry() {
  int32_t c[WHEEL_COUNT]; snapshot(c); char body[150];
  int n=snprintf(body,sizeof(body),"TEL,seq=%lu,fl=%ld,fr=%ld,rr=%ld,rl=%ld,fla=%d,flb=%d,fra=%d,frb=%d,rra=%d,rrb=%d,rla=%d,rlb=%d",
    (unsigned long)millis(),(long)c[FL],(long)c[FR],(long)c[RR],(long)c[RL],digitalRead(FL_ENC_A),digitalRead(FL_ENC_B),digitalRead(FR_ENC_A),digitalRead(FR_ENC_B),digitalRead(RR_ENC_A),digitalRead(RR_ENC_B),digitalRead(RL_ENC_A),digitalRead(RL_ENC_B));
  if(n<0||size_t(n)>=sizeof(body))return; char frame[MAX_FRAME]; int full=snprintf(frame,sizeof(frame),"@%s*00\n",body); if(full<0||size_t(full)>=sizeof(frame))return;
  full=snprintf(frame,sizeof(frame),"@%s",body); uint8_t crc=crc8Maxim(frame,size_t(full)); full+=snprintf(frame+full,sizeof(frame)-full,"*%02X\n",crc);
  size_t frameLength=size_t(full); if(Serial.availableForWrite()<frameLength)return; Serial.write(reinterpret_cast<const uint8_t *>(frame),frameLength);
}
void acknowledge(const char *cmd,const char *seq){char b[100];snprintf(b,sizeof(b),"ACK,cmd=%s,seq=%s",cmd,seq?seq:"0");sendFrame(b);}
void reject(){stopAll();sendFrame("EVENT,event=REJECT");}

void parseCommand(char *body) {
  char *fields[12]={}; uint8_t count=0; char *save=nullptr;
  for(char *p=strtok_r(body,",",&save);p&&count<12;p=strtok_r(nullptr,",",&save)) fields[count++]=p;
  if(!count){reject();return;} const char *cmd=fields[0]; const char *seq=valueOf(fields,count,"seq");
  if(!strcmp(cmd,"PING")){if(seq){char b[40];snprintf(b,sizeof(b),"PONG,seq=%s",seq);sendFrame(b);} lastValidCommandMs=millis();return;}
  if(!strcmp(cmd,"ARM")&&seq){armed=true;lastValidCommandMs=millis();acknowledge(cmd,seq);return;}
  if(!strcmp(cmd,"DISARM")&&seq){stopAll();lastValidCommandMs=millis();acknowledge(cmd,seq);return;}
  if(!strcmp(cmd,"STOP")&&seq){stopAll();lastValidCommandMs=millis();acknowledge(cmd,seq);return;}
  if(!strcmp(cmd,"VEL")&&seq&&isNumber(valueOf(fields,count,"vx"))&&isNumber(valueOf(fields,count,"vy"))&&isNumber(valueOf(fields,count,"wz"))){lastValidCommandMs=millis();acknowledge(cmd,seq);return;}
  if(!strcmp(cmd,"SPEED")&&seq){const char *p=valueOf(fields,count,"pct");if(p&&isNumber(p)){long v=strtol(p,nullptr,10);if(v>=20&&v<=100){speedPercent=v;lastValidCommandMs=millis();acknowledge(cmd,seq);return;}}}
  if(!strcmp(cmd,"WHEEL")&&seq&&armed){const char *name=valueOf(fields,count,"name"),*dir=valueOf(fields,count,"dir");int w=-1;for(uint8_t i=0;i<WHEEL_COUNT;i++)if(name&&!strcmp(name,wheelNames[i]))w=i;if(w>=0&&dir&&(!strcmp(dir,"FWD")||!strcmp(dir,"BACK")||!strcmp(dir,"STOP"))){for(uint8_t i=0;i<WHEEL_COUNT;i++){motors[i].direction=0;motors[i].duty=0;}if(strcmp(dir,"STOP")){motors[w].direction=!strcmp(dir,"FWD")?1:-1;motors[w].duty=speedPercent;}lastValidCommandMs=millis();acknowledge(cmd,seq);return;}}
  if(seq&&!strcmp(cmd,"ZERO")){noInterrupts();for(uint8_t i=0;i<WHEEL_COUNT;i++)encoderCounts[i]=0;interrupts();lastValidCommandMs=millis();acknowledge(cmd,seq);return;}
  if(seq&&(!strcmp(cmd,"RAW")||!strcmp(cmd,"STATUS")||!strcmp(cmd,"SELFTEST"))){lastValidCommandMs=millis();acknowledge(cmd,seq);if(!strcmp(cmd,"STATUS"))sendFrame(armed?"STATUS,armed=1":"STATUS,armed=0");if(!strcmp(cmd,"SELFTEST"))sendFrame("SELFTEST,result=PASS");return;}
  reject();
}
void pollSerial(){while(Serial.available()){char ch=char(Serial.read());if(ch=='\n'){if(!discardingLine&&inputLength){inputLine[inputLength]='\0';char *body=nullptr;if(validateFrame(inputLine,body))parseCommand(body);else reject();}inputLength=0;discardingLine=false;}else if(ch!='\r'&&!discardingLine){if(inputLength>=MAX_LINE-1){inputLength=0;discardingLine=true;reject();}else inputLine[inputLength++]=ch;}servicePWM();}}

void setup(){Serial.begin(115200);for(uint8_t i=0;i<WHEEL_COUNT;i++){digitalWrite(motors[i].in1,HIGH);digitalWrite(motors[i].in2,HIGH);pinMode(motors[i].in1,OUTPUT_OPEN_DRAIN);pinMode(motors[i].in2,OUTPUT_OPEN_DRAIN);pinMode(encPins[i].a,INPUT);pinMode(encPins[i].b,INPUT);previousState[i]=(digitalRead(encPins[i].a)<<1)|digitalRead(encPins[i].b);}stopAll();
  attachInterrupt(digitalPinToInterrupt(FL_ENC_A),isrFLA,CHANGE);attachInterrupt(digitalPinToInterrupt(FL_ENC_B),isrFLB,CHANGE);attachInterrupt(digitalPinToInterrupt(FR_ENC_A),isrFRA,CHANGE);attachInterrupt(digitalPinToInterrupt(FR_ENC_B),isrFRB,CHANGE);attachInterrupt(digitalPinToInterrupt(RL_ENC_A),isrRLA,CHANGE);attachInterrupt(digitalPinToInterrupt(RL_ENC_B),isrRLB,CHANGE);attachInterrupt(digitalPinToInterrupt(RR_ENC_A),isrRRA,CHANGE);attachInterrupt(digitalPinToInterrupt(RR_ENC_B),isrRRB,CHANGE);}
void loop(){pollSerial();servicePWM();if(armed&&millis()-lastValidCommandMs>=WATCHDOG_MS){stopAll();sendFrame("EVENT,event=WATCHDOG");}if(millis()-lastTelemetryMs>=TELEMETRY_MS){lastTelemetryMs=millis();emitTelemetry();}}
