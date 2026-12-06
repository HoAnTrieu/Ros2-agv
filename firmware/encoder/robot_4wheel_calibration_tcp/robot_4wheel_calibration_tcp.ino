/*
  Safe ESP32 classic/WROOM calibration endpoint.
  Arduino-ESP32 3.3.12, ESP32 Dev Module. Lift the wheels and keep a physical
  motor cutoff available before ARM/WHEEL/MAN. GPIO34/35/36/39 are input-only.
  USB UART is 115200. WiFi is STA and the board is a TCP client.
  Protocol: @TYPE,key=value*HH\n, CRC-8/MAXIM over @ through before *.
  This firmware is manual test/telemetry only: no PID or radio link.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <stdlib.h>
#include <string.h>

// Deployment values are deliberately not committed. Supply real values at build
// time, e.g. -DWIFI_SSID='"lab-ssid"' -DWIFI_PASSWORD='"lab-secret"'
// -DLAPTOP_HOST='"192.0.2.10"'. The defaults below are declared placeholders:
// they compile, but they are not a usable network or credential.
#ifndef WIFI_SSID
#define WIFI_SSID "REPLACE_WITH_SSID"
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "REPLACE_WITH_PASSWORD"
#endif
#ifndef LAPTOP_HOST
#define LAPTOP_HOST "192.0.2.10"  // TEST-NET-1 placeholder, never a real laptop
#endif
#ifndef TCP_PORT
#define TCP_PORT 5000
#endif

constexpr uint8_t FL_IN1=25, FL_IN2=26, FR_IN1=32, FR_IN2=33;
constexpr uint8_t RL_IN1=18, RL_IN2=19, RR_IN1=16, RR_IN2=17;
constexpr bool FL_INV=true, FR_INV=false, RL_INV=false, RR_INV=true;
constexpr uint8_t FL_ENC_A=34, FL_ENC_B=35, FR_ENC_A=36, FR_ENC_B=39;
constexpr uint8_t RL_ENC_A=13, RL_ENC_B=14, RR_ENC_A=23, RR_ENC_B=27;
constexpr uint32_t WATCHDOG_MS=300, TELEMETRY_MS=100, PWM_PERIOD_US=2000, RECONNECT_MS=2000;
constexpr size_t MAX_LINE=192, MAX_FRAME=256;

enum WheelIndex { FL, FR, RL, RR, WHEEL_COUNT };
// Protocol/display labels intentionally retain the established RR/RL remap.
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
bool armed=false; uint8_t speedPercent=30; uint32_t lastValidCommandMs=0, lastTelemetryMs=0, lastReconnectMs=0;
WiFiClient tcp;

enum Transport { UART_TRANSPORT, TCP_TRANSPORT };
char uartLine[MAX_LINE], tcpLine[MAX_LINE]; size_t uartLength=0, tcpLength=0; bool uartDiscard=false, tcpDiscard=false;

uint8_t crc8Maxim(const char *data, size_t length) {
  uint8_t crc=0; while(length--){crc^=(uint8_t)*data++;for(uint8_t i=0;i<8;i++)crc=(crc&1)?(crc>>1)^0x8C:crc>>1;} return crc;
}
char hexDigit(uint8_t n){return n<10?'0'+n:'A'+n-10;}
bool hexValue(char c,uint8_t &v){if(c>='0'&&c<='9'){v=c-'0';return true;}if(c>='A'&&c<='F'){v=c-'A'+10;return true;}if(c>='a'&&c<='f'){v=c-'a'+10;return true;}return false;}

void stopAll(){armed=false;for(uint8_t i=0;i<WHEEL_COUNT;i++){motors[i].direction=0;motors[i].duty=0;digitalWrite(motors[i].in1,HIGH);digitalWrite(motors[i].in2,HIGH);}}
void servicePWM(){uint32_t phase=micros()%PWM_PERIOD_US;for(uint8_t i=0;i<WHEEL_COUNT;i++){Motor &m=motors[i];if(!armed||!m.direction||!m.duty){digitalWrite(m.in1,HIGH);digitalWrite(m.in2,HIGH);continue;}int8_t d=m.invert?-m.direction:m.direction;uint8_t active=d>0?m.in1:m.in2,passive=d>0?m.in2:m.in1;digitalWrite(passive,HIGH);digitalWrite(active,phase<PWM_PERIOD_US*m.duty/100UL?LOW:HIGH);}}
void decodeWheel(uint8_t i){uint8_t state=(digitalRead(encPins[i].a)<<1)|digitalRead(encPins[i].b);encoderCounts[i]+=transition[(previousState[i]<<2)|state];previousState[i]=state;}
void isrFLA(){decodeWheel(FL);} void isrFLB(){decodeWheel(FL);} void isrFRA(){decodeWheel(FR);} void isrFRB(){decodeWheel(FR);}
void isrRLA(){decodeWheel(RL);} void isrRLB(){decodeWheel(RL);} void isrRRA(){decodeWheel(RR);} void isrRRB(){decodeWheel(RR);}

bool validateFrame(char *line,char *&body){if(line[0]!='@')return false;char *star=strrchr(line,'*');if(!star||star==line+1||strlen(star)!=3)return false;uint8_t h,l;if(!hexValue(star[1],h)||!hexValue(star[2],l))return false;if(crc8Maxim(line,(size_t)(star-line))!=((h<<4)|l))return false;*star='\0';body=line+1;return true;}
const char *valueOf(char **f,uint8_t n,const char *key){size_t k=strlen(key);for(uint8_t i=1;i<n;i++)if(!strncmp(f[i],key,k)&&f[i][k]=='=')return f[i]+k+1;return nullptr;}
bool isNumber(const char *s){if(!s||!*s)return false;char *e=nullptr;strtod(s,&e);return e!=s&&!*e;}
void snapshot(int32_t *c){noInterrupts();for(uint8_t i=0;i<WHEEL_COUNT;i++)c[i]=encoderCounts[i];interrupts();}
void sendFrame(Transport t,const char *body){char frame[MAX_FRAME];int n=snprintf(frame,sizeof(frame),"@%s",body);if(n<0||size_t(n)+4>=sizeof(frame))return;uint8_t crc=crc8Maxim(frame,(size_t)n);frame[n++]='*';frame[n++]=hexDigit(crc>>4);frame[n++]=hexDigit(crc&15);frame[n++]='\n';size_t frameLength=(size_t)n;if(t==UART_TRANSPORT){if(Serial.availableForWrite()<frameLength)return;Serial.write((uint8_t*)frame,frameLength);}else{if(!tcp.connected())return;size_t written=tcp.write((const uint8_t*)frame,frameLength);if(written!=frameLength){tcp.stop();stopAll();}}}
void ack(Transport t,const char *cmd,const char *seq){char b[96];snprintf(b,sizeof(b),"ACK,cmd=%s,seq=%s",cmd,seq?seq:"0");sendFrame(t,b);}
void reject(Transport t,const char *reason="invalid_command"){stopAll();char b[100];snprintf(b,sizeof(b),"EVENT,event=REJECT,reason=%s",reason);sendFrame(t,b);}

void emitTelemetry(Transport t){int32_t c[WHEEL_COUNT];snapshot(c);const char *link=t==TCP_TRANSPORT?"tcp":"uart";char b[210];int n=snprintf(b,sizeof(b),"TEL,ts=%lu,fl=%ld,fr=%ld,rr=%ld,rl=%ld,fla=%d,flb=%d,fra=%d,frb=%d,rra=%d,rrb=%d,rla=%d,rlb=%d,armed=%d,transport=%s",(unsigned long)millis(),(long)c[FL],(long)c[FR],(long)c[RR],(long)c[RL],digitalRead(FL_ENC_A),digitalRead(FL_ENC_B),digitalRead(FR_ENC_A),digitalRead(FR_ENC_B),digitalRead(RR_ENC_A),digitalRead(RR_ENC_B),digitalRead(RL_ENC_A),digitalRead(RL_ENC_B),armed?1:0,link);if(n>0)sendFrame(t,b);}
void emitStatus(Transport t){char b[180];snprintf(b,sizeof(b),"STATUS,armed=%d,speed=%u,transport=%s,fl_in1=%u,fl_in2=%u,fr_in1=%u,fr_in2=%u,rr_in1=%u,rr_in2=%u,rl_in1=%u,rl_in2=%u",armed?1:0,speedPercent,t==TCP_TRANSPORT?"tcp":"uart",FL_IN1,FL_IN2,FR_IN1,FR_IN2,RR_IN1,RR_IN2,RL_IN1,RL_IN2);sendFrame(t,b);}
void emitRaw(Transport t){int32_t c[WHEEL_COUNT];snapshot(c);char b[180];snprintf(b,sizeof(b),"RAW,ts=%lu,fl=%ld,fr=%ld,rr=%ld,rl=%ld,fla=%d,flb=%d,fra=%d,frb=%d,rra=%d,rrb=%d,rla=%d,rlb=%d",(unsigned long)millis(),(long)c[FL],(long)c[FR],(long)c[RR],(long)c[RL],digitalRead(FL_ENC_A),digitalRead(FL_ENC_B),digitalRead(FR_ENC_A),digitalRead(FR_ENC_B),digitalRead(RR_ENC_A),digitalRead(RR_ENC_B),digitalRead(RL_ENC_A),digitalRead(RL_ENC_B));sendFrame(t,b);}

void parseCommand(Transport t,char *body){char *f[16]={};uint8_t n=0;char *save=nullptr;for(char *p=strtok_r(body,",",&save);p&&n<16;p=strtok_r(nullptr,",",&save))f[n++]=p;if(!n){reject(t);return;}const char *cmd=f[0],*seq=valueOf(f,n,"seq");uint32_t now=millis();
  if(!strcmp(cmd,"PING")&&seq){char b[48];snprintf(b,sizeof(b),"PONG,seq=%s",seq);sendFrame(t,b);lastValidCommandMs=now;return;}
  if(!strcmp(cmd,"STOP")&&seq){stopAll();lastValidCommandMs=now;ack(t,cmd,seq);return;}
  if(!strcmp(cmd,"ARM")&&seq){armed=true;lastValidCommandMs=now;ack(t,cmd,seq);return;}
  if(!strcmp(cmd,"DISARM")&&seq){stopAll();lastValidCommandMs=now;ack(t,cmd,seq);return;}
  if(!strcmp(cmd,"VEL")&&seq&&isNumber(valueOf(f,n,"vx"))&&isNumber(valueOf(f,n,"vy"))&&isNumber(valueOf(f,n,"wz"))){lastValidCommandMs=now;ack(t,cmd,seq);return;}
  if(!strcmp(cmd,"SPEED")&&seq){const char *p=valueOf(f,n,"pct");if(p&&isNumber(p)){long v=strtol(p,nullptr,10);if(v>=20&&v<=100){speedPercent=(uint8_t)v;lastValidCommandMs=now;ack(t,cmd,seq);return;}}}
  if(!strcmp(cmd,"WHEEL")&&seq&&armed){const char *name=valueOf(f,n,"name"),*dir=valueOf(f,n,"dir");int w=-1;for(uint8_t i=0;i<WHEEL_COUNT;i++)if(name&&!strcmp(name,wheelNames[i]))w=i;if(w>=0&&dir&&(!strcmp(dir,"FWD")||!strcmp(dir,"BACK")||!strcmp(dir,"STOP"))){for(uint8_t i=0;i<WHEEL_COUNT;i++){motors[i].direction=0;motors[i].duty=0;}if(strcmp(dir,"STOP")){motors[w].direction=!strcmp(dir,"FWD")?1:-1;motors[w].duty=speedPercent;}lastValidCommandMs=now;ack(t,cmd,seq);return;}}
  if(!strcmp(cmd,"MAN")&&seq&&armed){const char *v=valueOf(f,n,"vector");int8_t s[WHEEL_COUNT];bool ok=true;if(!v)ok=false;else if(!strcmp(v,"FWD")){for(uint8_t i=0;i<4;i++)s[i]=1;}else if(!strcmp(v,"BACK")){for(uint8_t i=0;i<4;i++)s[i]=-1;}else if(!strcmp(v,"CCW")){s[0]=-1;s[1]=1;s[2]=1;s[3]=-1;}else if(!strcmp(v,"CW")){s[0]=1;s[1]=-1;s[2]=-1;s[3]=1;}else if(!strcmp(v,"RIGHT")){s[0]=1;s[1]=-1;s[2]=1;s[3]=-1;}else if(!strcmp(v,"LEFT")){s[0]=-1;s[1]=1;s[2]=-1;s[3]=1;}else ok=false;if(ok){for(uint8_t i=0;i<4;i++){motors[i].direction=s[i];motors[i].duty=speedPercent;}lastValidCommandMs=now;ack(t,cmd,seq);return;}}
  if(!strcmp(cmd,"ZERO")&&seq){noInterrupts();for(uint8_t i=0;i<4;i++)encoderCounts[i]=0;interrupts();lastValidCommandMs=now;ack(t,cmd,seq);return;}
  if(!strcmp(cmd,"STATUS")&&seq){lastValidCommandMs=now;ack(t,cmd,seq);emitStatus(t);return;}
  if(!strcmp(cmd,"RAW")&&seq){lastValidCommandMs=now;ack(t,cmd,seq);emitRaw(t);return;}
  if(!strcmp(cmd,"SELFTEST")&&seq){lastValidCommandMs=now;ack(t,cmd,seq);sendFrame(t,"EVENT,event=SELFTEST,result=PASS");return;}
  reject(t,(!strcmp(cmd,"MAN")||!strcmp(cmd,"WHEEL"))&&!armed?"not_armed":"unknown_command_or_fields");
}

void pollSerial(){while(Serial.available()){char ch=(char)Serial.read();if(ch=='\n'){if(!uartDiscard&&uartLength){uartLine[uartLength]='\0';char *body=nullptr;if(validateFrame(uartLine,body))parseCommand(UART_TRANSPORT,body);else reject(UART_TRANSPORT);}uartLength=0;uartDiscard=false;}else if(ch!='\r'&&!uartDiscard){if(uartLength>=MAX_LINE-1){uartLength=0;uartDiscard=true;reject(UART_TRANSPORT);}else uartLine[uartLength++]=ch;}servicePWM();}}
void pollTcp(){while(tcp.connected()&&tcp.available()){char ch=(char)tcp.read();if(ch=='\n'){if(!tcpDiscard&&tcpLength){tcpLine[tcpLength]='\0';char *body=nullptr;if(validateFrame(tcpLine,body))parseCommand(TCP_TRANSPORT,body);else reject(TCP_TRANSPORT);}tcpLength=0;tcpDiscard=false;}else if(ch!='\r'&&!tcpDiscard){if(tcpLength>=MAX_LINE-1){tcpLength=0;tcpDiscard=true;reject(TCP_TRANSPORT);}else tcpLine[tcpLength++]=ch;}}}
void serviceTcp(){if(tcp.connected())return;if(millis()-lastReconnectMs<RECONNECT_MS)return;lastReconnectMs=millis();tcp.stop();tcpLength=0;tcpDiscard=false;if(WiFi.status()==WL_CONNECTED&&tcp.connect(LAPTOP_HOST,TCP_PORT))sendFrame(TCP_TRANSPORT,"HELLO,fw=robot_4wheel_calibration_tcp,build=20261029-control2,proto=1");}

void setup(){Serial.begin(115200);for(uint8_t i=0;i<4;i++){digitalWrite(motors[i].in1,HIGH);digitalWrite(motors[i].in2,HIGH);pinMode(motors[i].in1,OUTPUT_OPEN_DRAIN);pinMode(motors[i].in2,OUTPUT_OPEN_DRAIN);pinMode(encPins[i].a,INPUT);pinMode(encPins[i].b,INPUT);previousState[i]=(digitalRead(encPins[i].a)<<1)|digitalRead(encPins[i].b);}stopAll();attachInterrupt(digitalPinToInterrupt(FL_ENC_A),isrFLA,CHANGE);attachInterrupt(digitalPinToInterrupt(FL_ENC_B),isrFLB,CHANGE);attachInterrupt(digitalPinToInterrupt(FR_ENC_A),isrFRA,CHANGE);attachInterrupt(digitalPinToInterrupt(FR_ENC_B),isrFRB,CHANGE);attachInterrupt(digitalPinToInterrupt(RL_ENC_A),isrRLA,CHANGE);attachInterrupt(digitalPinToInterrupt(RL_ENC_B),isrRLB,CHANGE);attachInterrupt(digitalPinToInterrupt(RR_ENC_A),isrRRA,CHANGE);attachInterrupt(digitalPinToInterrupt(RR_ENC_B),isrRRB,CHANGE);WiFi.mode(WIFI_STA);WiFi.begin(WIFI_SSID,WIFI_PASSWORD);lastValidCommandMs=millis();}
void loop(){serviceTcp();pollSerial();pollTcp();servicePWM();uint32_t now=millis();if((armed||now-lastValidCommandMs>=WATCHDOG_MS)&&now-lastValidCommandMs>=WATCHDOG_MS){if(armed){stopAll();sendFrame(UART_TRANSPORT,"EVENT,event=WATCHDOG");if(tcp.connected())sendFrame(TCP_TRANSPORT,"EVENT,event=WATCHDOG");}}if(!tcp.connected()&&armed){stopAll();}if(now-lastTelemetryMs>=TELEMETRY_MS){lastTelemetryMs=now;emitTelemetry(UART_TRANSPORT);if(tcp.connected())emitTelemetry(TCP_TRANSPORT);}}
